#include "motion_planning/kino_reference.h"

#include <mrs_lib/attitude_converter.h>

#include <algorithm>
#include <limits>

namespace kino_reference {

namespace {

template <typename Message>
Message toMessage(const Eigen::Vector3d& v) {
    Message message;
    message.x = v.x();
    message.y = v.y();
    message.z = v.z();
    return message;
}

constexpr double kCorrectSec = 0.5;
constexpr double kCorrectCheckSec = 0.05;
constexpr double kMaxStateAgeSec = 0.1;

std::unique_ptr<KinoMirror> loadMirror(const ros::NodeHandle& nh, const KinoTracking& tracking, const std::string& tag) {
    mrs_lib::ParamLoader param_loader(nh, tag);
    auto values = [&param_loader](const std::string& name) { return param_loader.loadParamReusable2<std::vector<double>>("response/" + name); };
    const std::vector<double> h = values("horizontal");
    const std::vector<double> v = values("vertical");
    const std::vector<double> y = values("heading");
    return std::make_unique<KinoMirror>(KinoAirframe{h.at(0), h.at(1), h.at(2), h.at(3)}, KinoAirframe{v.at(0), v.at(1), v.at(2), v.at(3)}, KinoHeading{y.at(0), y.at(1), y.at(2), y.at(3), y.at(4)}, tracking);
}

}

Corrector::Corrector(const ros::NodeHandle& nh, const KinoTracking& tracking, const std::string& frame_id, const std::string& tag)
    : frame_id_(frame_id), tag_(tag), mirror_(loadMirror(nh, tracking, tag)), nh_(nh), spinner_(1, &queue_) {
    nh_.setCallbackQueue(&queue_);
    sub_uav_state_ = nh_.subscribe("uav_state_in", 1, &Corrector::callbackUavState, this, ros::TransportHints().tcpNoDelay());
    sub_tracker_cmd_ = nh_.subscribe("tracker_cmd_in", 1, &Corrector::callbackTrackerCommand, this, ros::TransportHints().tcpNoDelay());
    sc_trajectory_reference_ = nh_.serviceClient<mrs_msgs::TrajectoryReferenceSrv>("trajectory_reference_out");
    timer_correct_ = nh_.createTimer(ros::Duration(kCorrectCheckSec), &Corrector::timerCorrect, this);
    spinner_.start();
}

void Corrector::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    mirror_->reset();
    planned_.points.clear();
}

const KinoMirror::Measured* Corrector::measured(double now) const {
    return now - std::min(measured_.flown_at, measured_.commanded_at) < kMaxStateAgeSec ? &measured_ : nullptr;
}

kino_rrt_star::TimedReference Corrector::shift(const kino_rrt_star::TimedReference& planned, double now, int input_id, const RoomFn& room) {
    std::lock_guard<std::mutex> lock(mutex_);
    planned_ = planned;
    room_.clear();
    for (const Eigen::Vector4d& point : planned_.points) {
        room_.push_back(std::max(0.0, room(point)));
    }
    sent_ = mirror_->shift(planned_, now, measured(now), room_);
    shifted_at_ = now;
    input_id_ = input_id;
    return sent_;
}

void Corrector::callbackUavState(const mrs_msgs::UavState::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& p = msg->pose.position;
    const auto& v = msg->velocity.linear;
    measured_.position << p.x, p.y, p.z, mrs_lib::AttitudeConverter(msg->pose.orientation).getYaw();
    measured_.velocity << v.x, v.y, v.z, msg->velocity.angular.z;
    measured_.flown_at = msg->header.stamp.toSec();
}

void Corrector::callbackTrackerCommand(const mrs_msgs::TrackerCommand::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& p = msg->position;
    const auto& v = msg->velocity;
    const auto& a = msg->acceleration;
    const auto& j = msg->jerk;
    measured_.command << p.x, v.x, a.x, j.x, p.y, v.y, a.y, j.y, p.z, v.z, a.z, j.z, msg->heading, msg->heading_rate, msg->heading_acceleration, msg->heading_jerk;
    measured_.commanded_at = msg->header.stamp.toSec();
}

void Corrector::timerCorrect(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = ros::Time::now().toSec();
    const double end = planned_.t0 + (static_cast<int>(planned_.points.size()) - 1) * planned_.dt;
    const KinoMirror::Measured* flown = measured(now);
    if (planned_.points.empty() || !flown || now - shifted_at_ < kCorrectSec || now > end - kCorrectSec) {
        return;
    }
    const kino_rrt_star::TimedReference corrected = mirror_->shift(planned_, now, flown, room_);
    double moved = 0.0;
    for (size_t i = 0; i < corrected.points.size(); ++i) {
        moved = std::max(moved, (corrected.points[i] - sent_.points[i]).head<3>().norm());
    }
    sent_ = corrected;
    shifted_at_ = now;
    mrs_msgs::TrajectoryReferenceSrv srv;
    srv.request.trajectory = makeTrajectory(corrected, now, frame_id_, input_id_);
    if (!sc_trajectory_reference_.call(srv) || !srv.response.success) {
        ROS_WARN("[%s]: correction refused: '%s'", tag_.c_str(), srv.response.message.c_str());
        return;
    }
    ROS_INFO("[%s]: Corrected the sent reference by up to %.3f m", tag_.c_str(), moved);
}

mrs_msgs::TrajectoryReference makeTrajectory(const kino_rrt_star::TimedReference& reference, double now, const std::string& frame_id, int input_id) {
    const kino_rrt_star::TimedReference resampled = kino_rrt_star::resampleReference(reference, now);
    mrs_msgs::TrajectoryReference trajectory;
    trajectory.header.frame_id = frame_id;
    trajectory.header.stamp = ros::Time(resampled.t0);
    trajectory.input_id = input_id;
    trajectory.fly_now = true;
    trajectory.use_heading = true;
    trajectory.dt = resampled.dt;
    for (const Eigen::Vector4d& p : resampled.points) {
        mrs_msgs::Reference point;
        point.position.x = p[0];
        point.position.y = p[1];
        point.position.z = p[2];
        point.heading = p[3];
        trajectory.points.push_back(point);
    }
    return trajectory;
}

bool send(mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>& client, const mrs_msgs::TrajectoryReference& trajectory, const ros::Publisher& sent_pub, const std::string& tag) {
    mrs_msgs::TrajectoryReferenceSrv srv;
    srv.request.trajectory = trajectory;
    if (!client.call(srv)) {
        ROS_ERROR("[%s]: service call for trajectory reference failed", tag.c_str());
        return false;
    }
    if (!srv.response.success) {
        ROS_ERROR("[%s]: service call for trajectory reference failed: '%s'", tag.c_str(), srv.response.message.c_str());
        return false;
    }
    sent_pub.publish(trajectory);
    return true;
}

std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> safeTail(const std::vector<const kino_rrt_star::Trajectory*>& tail, const kino_rrt_star::DistanceFn& distance_at, double uav_radius, bool optimistic) {
    const int max_states = static_cast<int>(std::lround(kTailMaxSec / kino_rrt_star::kDt));
    std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> safe;
    int states = 0;
    int states_at_last_known = 0;
    bool stop = false;
    for (const kino_rrt_star::Trajectory* edge : tail) {
        if (stop) {
            break;
        }
        auto copy = std::make_unique<kino_rrt_star::Trajectory>();
        for (const auto& node : edge->TrajectoryPoints) {
            double distance = 0.0;
            const bool known = distance_at(node->point.head<3>(), &distance);
            if (states >= max_states) {
                stop = true;
                break;
            }
            copy->TrajectoryPoints.push_back(std::make_unique<kino_rrt_star::Node>(*node));
            ++states;
            if (known) {
                states_at_last_known = states;
            }
        }
        if (!copy->TrajectoryPoints.empty()) {
            safe.push_back(std::move(copy));
        }
    }
    for (int extra = states - states_at_last_known; extra > 0 && !safe.empty();) {
        auto& points = safe.back()->TrajectoryPoints;
        const int drop = std::min<int>(extra, static_cast<int>(points.size()));
        points.erase(points.end() - drop, points.end());
        extra -= drop;
        if (points.empty()) {
            safe.pop_back();
        }
    }
    return safe;
}

void logSend(const Send& send, size_t committed_states, size_t tail_states, const std::string& tag) {
    ROS_INFO("[%s]: Sent root at planned time %.3f, %zu committed and %zu tail states", tag.c_str(), send.reference.t0 + send.root_index * send.reference.dt, committed_states, tail_states);
}

mrs_msgs::MpcPredictionFullState makePlannedStates(const Send& send, const std::vector<kino_rrt_star::Node>& committed, const std::string& frame_id, int input_id) {
    mrs_msgs::MpcPredictionFullState planned;
    planned.header.frame_id = frame_id;
    planned.header.stamp = ros::Time::now();
    planned.input_id = input_id;
    planned.use_orientation = true;
    const int first = send.root_index - static_cast<int>(committed.size()) + 1;
    for (size_t i = 0; i < committed.size(); ++i) {
        const kino_rrt_star::Node& node = committed[i];
        const Eigen::Quaterniond attitude = kino_rrt_star::attitudeFrom(node.acceleration, node.point[3]);
        geometry_msgs::Quaternion orientation = toMessage<geometry_msgs::Quaternion>(attitude.vec());
        orientation.w = attitude.w();
        planned.stamps.push_back(ros::Time(send.reference.t0 + (first + static_cast<int>(i)) * send.reference.dt));
        planned.position.push_back(toMessage<geometry_msgs::Point>(node.point.head<3>()));
        planned.orientation.push_back(orientation);
        planned.velocity.push_back(toMessage<geometry_msgs::Vector3>(node.velocity));
        planned.acceleration.push_back(toMessage<geometry_msgs::Vector3>(node.acceleration));
        planned.jerk.push_back(toMessage<geometry_msgs::Vector3>(node.jerk));
        planned.heading.push_back(node.point[3]);
        planned.heading_rate.push_back(node.heading_rate);
        planned.heading_acceleration.push_back(node.heading_acceleration);
    }
    return planned;
}

double timeLeft(const mrs_msgs::TrackerStatus& status, double dt) {
    if (!status.tracking_trajectory) {
        return 0.0;
    }
    return std::max(0, status.trajectory_length - 1 - status.trajectory_idx) * dt;
}

Send Timeline::next(double now, const std::vector<Eigen::Vector4d>& committed, const std::vector<const kino_rrt_star::Trajectory*>& tail) const {
    std::vector<Eigen::Vector4d> states = committed;
    std::vector<int> tail_end_offsets;
    for (const kino_rrt_star::Trajectory* edge : tail) {
        for (const auto& node : edge->TrajectoryPoints) {
            states.push_back(node->point);
        }
        tail_end_offsets.push_back(static_cast<int>(states.size()) - 1);
    }
    Send send;
    send.reference = kino_rrt_star::buildReference(sent_, now, states, root_index_);
    const int kept = static_cast<int>(send.reference.points.size() - states.size());
    send.root_index = kept + static_cast<int>(committed.size()) - 1;
    for (size_t i = 0; i < tail.size(); ++i) {
        send.tail_ends.push_back({kept + tail_end_offsets[i], *tail[i]->TrajectoryPoints.back()});
    }
    return send;
}

void Timeline::sent(const Send& send, const mrs_msgs::TrackerStatus& status, const ros::Time& when) {
    sent_ = send.reference;
    root_index_ = send.root_index;
    tail_ends_ = send.tail_ends;
    holding_end_ = false;
    sent_length_ = status.trajectory_length;
    sent_index_ = status.trajectory_idx;
    sent_at_ = when;
}

void Timeline::reset() {
    sent_ = kino_rrt_star::TimedReference();
    root_index_ = -1;
    tail_ends_.clear();
    holding_end_ = false;
}

double Timeline::timeToRoot(double now) const {
    if (sent_.points.empty() || root_index_ < 0) {
        return -std::numeric_limits<double>::infinity();
    }
    return sent_.t0 + root_index_ * sent_.dt - now;
}

bool Timeline::due(double now, double lead) const {
    const double time_to_end = sent_.t0 + (static_cast<int>(sent_.points.size()) - 1) * sent_.dt - now;
    return timeToRoot(now) <= lead || time_to_end <= lead;
}

kino_rrt_star::Node Timeline::advanceRoot(double now, double lead) {
    for (size_t i = 0; i < tail_ends_.size(); ++i) {
        if (sent_.t0 + tail_ends_[i].index * sent_.dt - now >= lead) {
            root_index_ = tail_ends_[i].index;
            const kino_rrt_star::Node node = tail_ends_[i].node;
            tail_ends_.erase(tail_ends_.begin(), tail_ends_.begin() + i + 1);
            return node;
        }
    }
    return holdEnd();
}

kino_rrt_star::Node Timeline::holdEnd() {
    root_index_ = static_cast<int>(sent_.points.size()) - 1;
    tail_ends_.clear();
    holding_end_ = true;
    return kino_rrt_star::Node(sent_.points.back(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
}

bool Timeline::holdingEnd() const {
    return holding_end_;
}

bool Timeline::stoppedAtEnd(double now, double uav_speed) const {
    return !sent_.points.empty() && now >= sent_.t0 + (static_cast<int>(sent_.points.size()) - 1) * sent_.dt && uav_speed < kStoppedSpeedMps;
}

bool Timeline::loaded(const mrs_msgs::TrackerStatus& status, const ros::Time& now) const {
    const bool changed = status.trajectory_length != sent_length_ || status.trajectory_idx < sent_index_;
    return changed || (now - sent_at_).toSec() >= kLoadTimeoutSec;
}

}
