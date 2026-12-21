#ifndef KINO_REFERENCE_H
#define KINO_REFERENCE_H

#include <ros/ros.h>

#include <mrs_msgs/TrackerStatus.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/TrajectoryReferenceSrv.h>
#include <mrs_lib/service_client_handler.h>

#include <Eigen/Core>
#include <rrt_construction/kino_rrt_star_kd.h>

#include <string>
#include <vector>

/// The reference path of the kinodynamic planners and the tracking bench: one continuous timeline for the MPC
/// tracker. Each send is the unflown part of the last sent trajectory followed by the new branch, stamped with the
/// planned time of its first point, so the tracker neither skips old points nor restarts the clock. The next plan
/// starts when the time left on the tracker's trajectory falls to a threshold (its braking onset plus the planning
/// time), never before the tracker shows the trajectory just sent.
namespace kino_reference {

/// Longest wait for the tracker to show a sent trajectory before the trigger is read again [s].
constexpr double kLoadTimeoutSec = 1.0;

/// One MRS trajectory of the reference, flown at once with its headings.
mrs_msgs::TrajectoryReference makeTrajectory(const kino_rrt_star::TimedReference& reference, const std::string& frame_id, int input_id);

/// Calls the trajectory service and publishes what was sent on sent_pub. False, with the reason logged under tag,
/// when the call fails or MRS refuses the trajectory.
bool send(mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>& client, const mrs_msgs::TrajectoryReference& trajectory, const ros::Publisher& sent_pub, const std::string& tag);

/// Time left on the tracker's trajectory [s]: (trajectory_length - 1 - trajectory_idx) * dt, 0 when it tracks none.
double timeLeft(const mrs_msgs::TrackerStatus& status, double dt);

class Timeline {
  public:
    /// The reference for a new branch (its states after the root, which is the end of the last send) at time now.
    kino_rrt_star::TimedReference next(double now, const std::vector<Eigen::Vector4d>& branch) const;

    /// Records a sent reference and the tracker status at the send, for loaded().
    void sent(const kino_rrt_star::TimedReference& reference, const mrs_msgs::TrackerStatus& status, const ros::Time& when);

    /// Forgets the timeline after the UAV was sent anywhere else (a goto reference): the next send starts now.
    void reset();

    /// True once the tracker shows the last sent trajectory (its length or index changed) or kLoadTimeoutSec passed.
    bool loaded(const mrs_msgs::TrackerStatus& status, const ros::Time& now) const;

  private:
    kino_rrt_star::TimedReference sent_;
    int sent_length_ = 0;
    int sent_index_ = 0;
    ros::Time sent_at_;
};

}

#endif
