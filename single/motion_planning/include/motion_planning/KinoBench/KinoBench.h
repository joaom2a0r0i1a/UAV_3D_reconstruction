#ifndef KINO_BENCH_H
#define KINO_BENCH_H

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>

#include <mrs_msgs/ControlManagerDiagnostics.h>
#include <mrs_msgs/ReferenceStamped.h>
#include <mrs_msgs/TrajectoryReferenceSrv.h>
#include <mrs_msgs/UavState.h>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/service_client_handler.h>
#include <mrs_lib/subscribe_handler.h>

#include <Eigen/Core>
#include <rrt_construction/kino_rrt_star_kd.h>
#include "motion_planning/kino_reference.h"

#include <memory>
#include <random>
#include <string>
#include <vector>

/// Tracking bench: flies a fixed, seeded set of kinodynamic edges through the planners' reference path
/// (kino_reference) with the planner node's interface (start and stop services, simulation_ready), and logs every
/// edge it sends. Each edge is steered from the planned end state of the one before, so the edge set does not depend
/// on the flight (from rest only after a held trajectory). It climbs to bench/start (x, y, altitude, heading)
/// first; every edge must stay inside bench/box, else it brakes.
class KinoBench {
  public:
    KinoBench(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private);

  private:
    enum class State { Idle, Initialize, Climb, Planning, Moving, Draining, Stopped };

    /// accel is in the bench frame (x along the start heading); a chained command is sent in one trajectory with the
    /// command before it, and a trajectory holding a held command is flown to its end before the next plan. A brake
    /// command decelerates from the planned start velocity to rest over the edge, keeping the heading.
    struct EdgeCommand {
        std::string set;
        Eigen::Vector3d accel;
        double heading_offset;
        bool random;
        bool chained;
        bool hold;
        bool brake;
    };

    void buildScript();
    std::unique_ptr<kino_rrt_star::Trajectory> steerEdge(kino_rrt_star::Trajectory* root, const EdgeCommand& command);
    bool insideBox(const kino_rrt_star::Trajectory& edge) const;
    void initialize();
    void planStep();
    void changeState(State new_state);

    void timerMain(const ros::TimerEvent& event);
    bool callbackStart(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
    bool callbackStop(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
    void callbackUavState(const mrs_msgs::UavState::ConstPtr msg);
    void callbackControlManagerDiag(const mrs_msgs::ControlManagerDiagnostics::ConstPtr msg);

    ros::NodeHandle nh_;
    ros::NodeHandle nh_private_;

    std::string ns_;
    std::string frame_id_;
    double max_velocity_;
    double max_accel_;
    double max_heading_velocity_;
    double max_heading_accel_;
    double replan_time_left_;
    double altitude_;
    double start_x_;
    double start_y_;
    double start_heading_param_;
    double box_min_x_, box_max_x_, box_min_y_, box_max_y_, box_min_z_, box_max_z_;
    int random_edges_;
    int seed_;
    double plan_delay_min_;
    double plan_delay_max_;
    double timer_main_rate_;

    State state_ = State::Idle;
    bool is_initialized_ = false;
    bool ready_to_plan_ = false;
    bool holding_ = false;
    int iteration_ = 0;
    size_t next_command_ = 0;
    std::string current_set_;
    int sets_flown_ = 0;
    double start_heading_ = 0.0;
    Eigen::Vector4d pose_ = Eigen::Vector4d::Zero();
    std::unique_ptr<kino_rrt_star::Node> last_end_;
    kino_reference::Timeline timeline_;
    std::vector<EdgeCommand> script_;
    std::mt19937 gen_;
    kino_rrt_star lib_;
    mrs_msgs::ControlManagerDiagnostics control_manager_diag_;

    ros::Publisher pub_start_;
    ros::Publisher pub_initial_reference_;
    ros::Publisher pub_sent_trajectory_;
    mrs_lib::SubscribeHandler<mrs_msgs::UavState> sub_uav_state_;
    mrs_lib::SubscribeHandler<mrs_msgs::ControlManagerDiagnostics> sub_control_manager_diag_;
    ros::ServiceServer ss_start_;
    ros::ServiceServer ss_stop_;
    mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv> sc_trajectory_reference_;
    ros::Timer timer_main_;
};

#endif
