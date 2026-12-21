#ifndef KINO_REFERENCE_H
#define KINO_REFERENCE_H

#include <ros/ros.h>

#include <mrs_msgs/TrackerStatus.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/TrajectoryReferenceSrv.h>
#include <mrs_lib/service_client_handler.h>

#include <Eigen/Core>
#include <rrt_construction/kino_rrt_star_kd.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

/// The reference path of the kinodynamic planners and the tracking bench: one continuous timeline for the MPC
/// tracker. Each send is the unflown part of the last sent trajectory up to the root of the new branch, then the new
/// committed part and its tentative tail, stamped with the planned time of its first point, so the tracker neither
/// skips old points nor restarts the clock, and the tail keeps the trajectory's end out of the MPC's view. A planner
/// plans the next branch once per committed part, when the planned time to its root falls to the planning time
/// plus a margin, or earlier when the tail is short (Timeline::due); never before the tracker shows the trajectory
/// just sent.
namespace kino_reference {

/// Longest wait for the tracker to show a sent trajectory before the trigger is read again [s].
constexpr double kLoadTimeoutSec = 1.0;

/// One MRS trajectory of the reference resampled at now (kino_rrt_star::resampleReference), stamped now, flown at
/// once with its headings.
mrs_msgs::TrajectoryReference makeTrajectory(const kino_rrt_star::TimedReference& reference, double now, const std::string& frame_id, int input_id);

/// Calls the trajectory service and publishes what was sent on sent_pub. False, with the reason logged under tag,
/// when the call fails or MRS refuses the trajectory.
bool send(mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>& client, const mrs_msgs::TrajectoryReference& trajectory, const ros::Publisher& sent_pub, const std::string& tag);

/// Longest tentative tail sent after the committed part [s]: enough to keep the trajectory's end out of the MPC's
/// braking view at the trigger, and all a late replan lets the UAV fly past the root.
constexpr double kTailMaxSec = 5.0;

/// Least sent reference after a send lands for the MPC not to brake for its end [s]: in KRH-NBVP smoke run 11 the
/// commanded speed stayed within 0.047 m/s of the plan at every switch whose previous tail was at least 2 s long.
constexpr double kMinTailSec = 2.0;

/// An edge that extends a short tail: duration from the state from with zero acceleration and the heading held (its
/// rate brought to rest), so the tracker does not see the end of the committed part as a stop. Unchecked: pass it
/// through safeTail.
std::unique_ptr<kino_rrt_star::Trajectory> coastEdge(kino_rrt_star& lib, const kino_rrt_star::Node& from, double max_velocity, double max_vertical_velocity, double max_heading_velocity, double max_heading_acceleration, double duration);

/// Copies of the tail edges' states the UAV may fly if the next send is late, checked in the current map with the
/// committed edges' rule: at most kTailMaxSec of them, cut before the first known state closer than uav_radius, and
/// ending on a known state (unknown states inside pass, as in the RA-L code).
std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> safeTail(const std::vector<const kino_rrt_star::Trajectory*>& tail, const kino_rrt_star::DistanceFn& distance_at, double uav_radius);

/// Time left on the tracker's trajectory [s]: (trajectory_length - 1 - trajectory_idx) * dt, 0 when it tracks none.
double timeLeft(const mrs_msgs::TrackerStatus& status, double dt);

/// Least planned time between a send and the root it splices at [s]: a closer root counts as passed, since the
/// tracker may be past it when the trajectory loads.
constexpr double kMinSpliceLeadSec = 0.2;

/// The end of one tail edge: its index in the sent reference and its planned state.
struct TailEnd {
    int index;
    kino_rrt_star::Node node;
};

/// One send: the reference, the index of the next tree's root in it, and the ends of its tail edges.
struct Send {
    kino_rrt_star::TimedReference reference;
    int root_index = -1;
    std::vector<TailEnd> tail_ends;
};

/// Logs a send under tag: the planned time of the next tree's root, read by tracking_metrics.py, and the states sent.
void logSend(const Send& send, size_t committed_states, size_t tail_states, const std::string& tag);

class Timeline {
  public:
    /// The send at time now for a committed part (its states after the root of the last send) and a tentative tail
    /// after it (edges the tracker follows only until the next send replaces them, so it never sees the end of the
    /// committed part as a stop). The end of the committed part is the root of the next tree.
    Send next(double now, const std::vector<Eigen::Vector4d>& committed, const std::vector<const kino_rrt_star::Trajectory*>& tail = {}) const;

    /// Records a send and the tracker status at the send, for loaded().
    void sent(const Send& send, const mrs_msgs::TrackerStatus& status, const ros::Time& when);

    /// Forgets the timeline after the UAV was sent anywhere else (a goto reference): the next send starts now.
    void reset();

    /// True once the tracker shows the last sent trajectory (its length or index changed) or kLoadTimeoutSec passed.
    bool loaded(const mrs_msgs::TrackerStatus& status, const ros::Time& now) const;

    /// Planned time from now to the root of the next tree [s]; minus infinity with no timeline.
    double timeToRoot(double now) const;

    /// True when the next branch is due: the root is at most lead ahead, or the sent reference ends within lead plus
    /// kMinTailSec, so a plan from a root with a short tail still arrives before the MPC brakes for the end.
    bool due(double now, double lead) const;

    /// For a plan that finished with its root under kMinSpliceLeadSec ahead: moves the root to the first tail edge end
    /// at least lead after now and returns that state; none, timeline unchanged, when the tail has no such end.
    std::optional<kino_rrt_star::Node> advanceRoot(double now, double lead);

  private:
    kino_rrt_star::TimedReference sent_;
    int root_index_ = -1;
    std::vector<TailEnd> tail_ends_;
    int sent_length_ = 0;
    int sent_index_ = 0;
    ros::Time sent_at_;
};

}

#endif
