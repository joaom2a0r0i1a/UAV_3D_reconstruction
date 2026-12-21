#include "motion_planning/kino_reference.h"

#include <mrs_lib/attitude_converter.h>

#include <cmath>

namespace kino_reference {

mrs_msgs::TrajectoryReference makeTrajectory(const std::vector<Eigen::Vector4d>& points, const std::string& frame_id, int input_id) {
    mrs_msgs::TrajectoryReference trajectory;
    trajectory.header.frame_id = frame_id;
    trajectory.header.stamp = ros::Time::now();
    trajectory.input_id = input_id;
    trajectory.fly_now = true;
    trajectory.use_heading = true;
    trajectory.dt = kTrajectoryDt;
    for (const Eigen::Vector4d& p : points) {
        mrs_msgs::Reference reference;
        reference.position.x = p[0];
        reference.position.y = p[1];
        reference.position.z = p[2];
        reference.heading = p[3];
        trajectory.points.push_back(reference);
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

bool nearWaypoint(const Eigen::Vector4d& waypoint, const geometry_msgs::Pose& pose, double step_size) {
    const double dist = (waypoint.head<3>() - Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z)).norm();
    const double yaw = mrs_lib::AttitudeConverter(pose.orientation).getYaw();
    const double yaw_difference = std::fabs(std::atan2(std::sin(waypoint[3] - yaw), std::cos(waypoint[3] - yaw)));
    return dist <= 0.6 * step_size && yaw_difference <= 0.4 * M_PI;
}

}
