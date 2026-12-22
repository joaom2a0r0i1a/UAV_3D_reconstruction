#ifndef PLANNER_REPLAY_H
#define PLANNER_REPLAY_H

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <std_srvs/Trigger.h>
#include <mrs_msgs/TrackerStatus.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <voxblox_ros/esdf_server.h>

#include <Eigen/Core>
#include <rrt_construction/kino_rrt_star_kd.h>
#include "motion_planning/kino_reference.h"

#include <functional>
#include <iosfwd>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace planner_replay {

struct Poll {
    double wall = 0.0;
    double sim = 0.0;
    Eigen::Vector4d pose = Eigen::Vector4d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};

struct Tape {
    unsigned seed = 0;
    std::vector<Poll> polls;
    std::vector<std::vector<Eigen::Vector3d>> frontiers;
};

struct State {
    std::string planner;
    int planner_state = 0;
    int iteration = 0;
    bool reset_velocity = false;
    bool goto_global = false;
    bool goto_active = false;
    bool retreating = false;
    bool restart_from_rest = false;
    double g_zero = 0.0;
    bool has_waypoint = false;
    Eigen::Vector4d waypoint = Eigen::Vector4d::Zero();
    Eigen::Vector4d next_start = Eigen::Vector4d::Zero();
    Eigen::Vector3d next_start_velocity = Eigen::Vector3d::Zero();
    double next_start_heading_rate = 0.0;
    Eigen::Vector4d pose = Eigen::Vector4d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector4d> executed_path;
    std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> best_branch;
    kino_reference::TimelineState timeline;
    Eigen::Vector3d camera_translation = Eigen::Vector3d::Zero();
    Eigen::Vector4d camera_rotation_xyzw = Eigen::Vector4d(0.0, 0.0, 0.0, 1.0);
    mrs_msgs::TrackerStatus tracker;
};

void writeState(std::ostream& out, const State& state);
State readState(std::istream& in);
void writeTape(std::ostream& out, const Tape& tape);
Tape readTape(std::istream& in);
int followReference(const kino_rrt_star::TimedReference& reference, double now, Eigen::Vector4d& pose, Eigen::Vector3d& velocity);
std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> copyBranch(const std::vector<std::unique_ptr<kino_rrt_star::Trajectory>>& branch);

class Session {
  public:
    using StateFn = std::function<State()>;

    void load(ros::NodeHandle& nh_private, const StateFn& state_fn);
    bool replaying() const;
    double wallNow() const;
    void poll(ros::CallbackQueue& queue, Eigen::Vector4d& pose, Eigen::Vector3d& velocity);
    void poll(Eigen::Vector4d& pose, Eigen::Vector3d& velocity);
    void sleep(double seconds);
    std::vector<Eigen::Vector3d> frontiers(const std::function<std::vector<Eigen::Vector3d>()>& call);
    bool send(const mrs_msgs::TrajectoryReference& trajectory, const std::function<bool()>& call);
    void beginReplan(voxblox::EsdfServer& server);
    void endReplan();

    State startReplay(const std::string& capture_dir, double time_scale);
    size_t replansBegun() const;
    size_t slotCount() const;
    const std::vector<mrs_msgs::TrajectoryReference>& sentTrajectories() const;

  private:
    enum class Mode { kLive, kCapture, kReplay };
    struct Slot {
        std::string dir;
        Tape tape;
    };

    bool callbackFreeze(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
    void freeze();
    void setSim(double t);

    Mode mode_ = Mode::kLive;
    StateFn state_fn_;
    ros::ServiceServer ss_freeze_;

    std::string capture_dir_;
    double capture_after_ = 0.0;
    int ring_ = 0;
    double freeze_every_ = 0.0;
    std::optional<double> first_replan_sim_;
    double next_freeze_sim_ = 0.0;
    int freezes_ = 0;
    int replans_ = 0;
    bool recording_ = false;
    std::string slot_dir_;
    Tape tape_;

    std::vector<Slot> slots_;
    size_t next_slot_ = 0;
    Tape replay_tape_;
    size_t poll_cursor_ = 0;
    size_t frontier_cursor_ = 0;
    double time_scale_ = 1.0;
    double wall_ = 0.0;
    double plan_wall0_ = 0.0;
    double plan_sim0_ = 0.0;
    std::vector<mrs_msgs::TrajectoryReference> sent_;
};

}

#endif
