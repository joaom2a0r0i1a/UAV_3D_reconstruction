#ifndef KINO_CORRECTOR_H
#define KINO_CORRECTOR_H

#include <ros/callback_queue.h>
#include <ros/ros.h>

#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>

#include <Eigen/Core>
#include <rrt_construction/kino_mirror.h>
#include <rrt_construction/kino_model.h>
#include <rrt_construction/kino_rrt_star_kd.h>

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace kino_reference {

/// Shifts every sent reference through a KinoMirror and corrects it between sends from the measured motion, on its own thread.
class Corrector {
  public:
    using RoomFn = std::function<double(const Eigen::Vector4d& point)>;

    Corrector(const ros::NodeHandle& nh, const KinoLimits& limits, const std::string& frame_id, const std::string& tag);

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

}

#endif
