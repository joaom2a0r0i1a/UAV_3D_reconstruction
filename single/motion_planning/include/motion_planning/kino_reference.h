#ifndef KINO_REFERENCE_H
#define KINO_REFERENCE_H

#include <ros/ros.h>

#include <geometry_msgs/Pose.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/TrajectoryReferenceSrv.h>
#include <mrs_lib/service_client_handler.h>

#include <Eigen/Core>

#include <string>
#include <vector>

/// The reference path of the kinodynamic planners and the tracking bench: how chosen states become an MRS trajectory,
/// how it is sent, and when the next plan starts.
namespace kino_reference {

constexpr double kTrajectoryDt = 0.1;
constexpr double kSettleSec = 1.0;

/// One trajectory through the points (x, y, z, heading), stamped now, flown at once with its headings.
mrs_msgs::TrajectoryReference makeTrajectory(const std::vector<Eigen::Vector4d>& points, const std::string& frame_id, int input_id);

/// Calls the trajectory service and publishes what was sent on sent_pub. False, with the reason logged under tag,
/// when the call fails or MRS refuses the trajectory.
bool send(mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>& client, const mrs_msgs::TrajectoryReference& trajectory, const ros::Publisher& sent_pub, const std::string& tag);

/// The replan trigger: the UAV is within 0.6 step_size of the waypoint and its heading within 0.4 pi of the waypoint's.
bool nearWaypoint(const Eigen::Vector4d& waypoint, const geometry_msgs::Pose& pose, double step_size);

}

#endif
