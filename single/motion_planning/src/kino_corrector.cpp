#include "motion_planning/kino_corrector.h"
#include "motion_planning/kino_reference.h"

#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/param_loader.h>

#include <algorithm>

namespace kino_reference {

namespace {

constexpr double kCorrectSec = 0.5;
constexpr double kCorrectCheckSec = 0.05;
constexpr double kMaxStateAgeSec = 0.1;

std::unique_ptr<KinoMirror> loadMirror(const ros::NodeHandle& nh, const KinoLimits& limits, const std::string& tag) {
    mrs_lib::ParamLoader param_loader(nh, tag);
    auto values = [&param_loader](const std::string& name) { return param_loader.loadParamReusable2<std::vector<double>>("response/" + name); };
    const std::vector<double> h = values("horizontal");
    const std::vector<double> v = values("vertical");
    const std::vector<double> y = values("heading");
    return std::make_unique<KinoMirror>(KinoAirframe{h.at(0), h.at(1), h.at(2), h.at(3)}, KinoAirframe{v.at(0), v.at(1), v.at(2), v.at(3)}, KinoHeadingResponse{y.at(0), y.at(1), y.at(2), y.at(3), y.at(4)}, limits);
}

}

Corrector::Corrector(const ros::NodeHandle& nh, const KinoLimits& limits, const std::string& frame_id, const std::string& tag)
    : frame_id_(frame_id), tag_(tag), mirror_(loadMirror(nh, limits, tag)), nh_(nh), spinner_(1, &queue_) {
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

}
