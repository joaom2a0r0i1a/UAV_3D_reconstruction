#ifndef KINO_REFERENCE_H
#define KINO_REFERENCE_H

#include <ros/callback_queue.h>
#include <ros/ros.h>

#include <mrs_msgs/MpcPredictionFullState.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/TrackerStatus.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/TrajectoryReferenceSrv.h>
#include <mrs_msgs/UavState.h>
#include <mrs_lib/param_loader.h>
#include <mrs_lib/service_client_handler.h>

#include <Eigen/Core>
#include <rrt_construction/kino_mirror.h>
#include <rrt_construction/kino_rrt_star_kd.h>

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace kino_reference {

constexpr double kLoadTimeoutSec = 1.0;

/// Shifts every sent reference through a KinoMirror and corrects it between sends from the measured motion, on its own thread.
class Corrector {
  public:
    using RoomFn = std::function<double(const Eigen::Vector4d& point)>;

    Corrector(const ros::NodeHandle& nh, const KinoTracking& tracking, const std::string& frame_id, const std::string& tag);

    /// room: free metres around a planned point, asked once per send and kept for the corrections until the next.
    kino_rrt_star::TimedReference shift(const kino_rrt_star::TimedReference& planned, double now, int input_id, const RoomFn& room);
    void reset();

  private:
    void callbackUavState(const mrs_msgs::UavState::ConstPtr& msg);
    void callbackTrackerCommand(const mrs_msgs::TrackerCommand::ConstPtr& msg);
    void timerCorrect(const ros::TimerEvent& event);
    const KinoMirror::Measured* measured(double now) const;

    std::string frame_id_;
    std::string tag_;
    std::unique_ptr<KinoMirror> mirror_;
    std::mutex mutex_;
    KinoMirror::Measured measured_;
    kino_rrt_star::TimedReference planned_;
    kino_rrt_star::TimedReference sent_;
    std::vector<double> room_;
    double shifted_at_ = 0.0;
    int input_id_ = 0;

    ros::CallbackQueue queue_;
    ros::NodeHandle nh_;
    ros::Subscriber sub_uav_state_;
    ros::Subscriber sub_tracker_cmd_;
    ros::ServiceClient sc_trajectory_reference_;
    ros::Timer timer_correct_;
    ros::AsyncSpinner spinner_;
};

mrs_msgs::TrajectoryReference makeTrajectory(const kino_rrt_star::TimedReference& reference, double now, const std::string& frame_id, int input_id);

bool send(mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>& client, const mrs_msgs::TrajectoryReference& trajectory, const ros::Publisher& sent_pub, const std::string& tag);

// external(mrs_uav_trackers): the MPC repeats a trajectory's last point over its horizon and brakes toward it.
constexpr double kTailMaxSec = 5.0;
// external(mrs_uav_trackers): the MPC starts braking up to this long before a held reference end.
constexpr double kReplanLeadSec = 1.84;


std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> safeTail(const std::vector<const kino_rrt_star::Trajectory*>& tail, const kino_rrt_star::DistanceFn& distance_at, double uav_radius, bool optimistic);

double timeLeft(const mrs_msgs::TrackerStatus& status, double dt);

constexpr double kStoppedSpeedMps = 0.1;

struct TailEnd {
    int index;
    kino_rrt_star::Node node;
};

struct Send {
    kino_rrt_star::TimedReference reference;
    int root_index = -1;
    std::vector<TailEnd> tail_ends;
};

void logSend(const Send& send, size_t committed_states, size_t tail_states, const std::string& tag);

mrs_msgs::MpcPredictionFullState makePlannedStates(const Send& send, const std::vector<kino_rrt_star::Node>& committed, const std::string& frame_id, int input_id);

class Timeline {
  public:
    Send next(double now, const std::vector<Eigen::Vector4d>& committed, const std::vector<const kino_rrt_star::Trajectory*>& tail = {}) const;
    void sent(const Send& send, const mrs_msgs::TrackerStatus& status, const ros::Time& when);
    void reset();
    bool loaded(const mrs_msgs::TrackerStatus& status, const ros::Time& now) const;
    double timeToRoot(double now) const;
    bool due(double now, double lead) const;
    kino_rrt_star::Node advanceRoot(double now, double lead);
    kino_rrt_star::Node holdEnd();
    bool holdingEnd() const;
    bool stoppedAtEnd(double now, double uav_speed) const;

  private:
    kino_rrt_star::TimedReference sent_;
    int root_index_ = -1;
    bool holding_end_ = false;
    std::vector<TailEnd> tail_ends_;
    int sent_length_ = 0;
    int sent_index_ = 0;
    ros::Time sent_at_;
};

}

#endif
