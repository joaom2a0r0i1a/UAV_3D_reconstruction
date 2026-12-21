#include "motion_planning/kino_reference.h"

#include <algorithm>

namespace kino_reference {

mrs_msgs::TrajectoryReference makeTrajectory(const kino_rrt_star::TimedReference& reference, const std::string& frame_id, int input_id) {
    mrs_msgs::TrajectoryReference trajectory;
    trajectory.header.frame_id = frame_id;
    trajectory.header.stamp = ros::Time(reference.t0);
    trajectory.input_id = input_id;
    trajectory.fly_now = true;
    trajectory.use_heading = true;
    trajectory.dt = reference.dt;
    for (const Eigen::Vector4d& p : reference.points) {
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

double timeLeft(const mrs_msgs::TrackerStatus& status, double dt) {
    if (!status.tracking_trajectory) {
        return 0.0;
    }
    return std::max(0, status.trajectory_length - 1 - status.trajectory_idx) * dt;
}

kino_rrt_star::TimedReference Timeline::next(double now, const std::vector<Eigen::Vector4d>& branch) const {
    return kino_rrt_star::buildReference(sent_, now, branch);
}

void Timeline::sent(const kino_rrt_star::TimedReference& reference, const mrs_msgs::TrackerStatus& status, const ros::Time& when) {
    sent_ = reference;
    sent_length_ = status.trajectory_length;
    sent_index_ = status.trajectory_idx;
    sent_at_ = when;
}

void Timeline::reset() {
    sent_ = kino_rrt_star::TimedReference();
}

bool Timeline::loaded(const mrs_msgs::TrackerStatus& status, const ros::Time& now) const {
    const bool changed = status.trajectory_length != sent_length_ || status.trajectory_idx < sent_index_;
    return changed || (now - sent_at_).toSec() >= kLoadTimeoutSec;
}

}
