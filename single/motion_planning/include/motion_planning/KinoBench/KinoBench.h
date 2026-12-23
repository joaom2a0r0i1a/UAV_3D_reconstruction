#ifndef KINO_BENCH_H
#define KINO_BENCH_H

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>

#include <mrs_msgs/ControlManagerDiagnostics.h>
#include <mrs_msgs/ReferenceStamped.h>
#include <mrs_msgs/String.h>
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

class KinoBench {
  public:
    KinoBench(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private);

  private:
    enum class State { Idle, Initialize, Climb, Planning, Moving, Draining, Stopped };

    struct Speed {
        std::string constraints;
        double max_velocity;
        double max_accel;
        double max_jerk;
        double max_snap;
    };

    struct EdgeCommand {
        size_t speed;
        Eigen::Vector3d accel_bench_frame;
        double heading_offset;
        bool random;
        bool brake_to_stop;
    };

    struct ReplaySend {
        double offset = 0.0;
        kino_reference::Send send;
    };

    bool loadReplay();
    void replayStep();
    void buildScript();
    bool setSpeed(size_t speed);
    std::unique_ptr<kino_rrt_star::Trajectory> brakeEdge(kino_rrt_star::Trajectory* from, const Speed& speed);
    std::unique_ptr<kino_rrt_star::Trajectory> steerEdge(kino_rrt_star::Trajectory* root, const EdgeCommand& command);
    bool insideBox(const Eigen::Vector4d& point) const;
    bool insideBox(const kino_rrt_star::Trajectory& edge) const;
    void initialize();
    void flyToStart();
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
    double max_heading_velocity_;
    double max_heading_accel_;
    double replan_time_left_;
    double altitude_;
    double start_x_;
    double start_y_;
    double start_heading_;
    double box_min_x_, box_max_x_, box_min_y_, box_max_y_, box_min_z_, box_max_z_;
    std::vector<Speed> speeds_;
    std::string kino_model_;
    int random_edges_;
    int seed_;
    double plan_delay_min_;
    double plan_delay_max_;
    int late_every_;
    double late_plan_delay_;
    double timer_main_rate_;
    std::string replay_file_;

    std::vector<ReplaySend> replay_;
    size_t next_replay_ = 0;
    double replay_start_ = 0.0;

    State state_ = State::Idle;
    bool is_initialized_ = false;
    bool ready_to_plan_ = false;
    bool holding_ = false;
    int iteration_ = 0;
    size_t next_command_ = 0;
    size_t speeds_flown_ = 0;
    Eigen::Vector4d pose_ = Eigen::Vector4d::Zero();
    std::unique_ptr<kino_rrt_star::Node> last_end_;
    kino_reference::Timeline timeline_;
    std::unique_ptr<kino_reference::Corrector> corrector_;
    std::vector<EdgeCommand> script_;
    std::mt19937 gen_;
    kino_rrt_star lib_;
    mrs_msgs::ControlManagerDiagnostics control_manager_diag_;

    ros::Publisher pub_start_;
    ros::Publisher pub_initial_reference_;
    ros::Publisher pub_sent_trajectory_;
    ros::Publisher pub_planned_states_;
    mrs_lib::SubscribeHandler<mrs_msgs::UavState> sub_uav_state_;
    mrs_lib::SubscribeHandler<mrs_msgs::ControlManagerDiagnostics> sub_control_manager_diag_;
    ros::ServiceServer ss_start_;
    ros::ServiceServer ss_stop_;
    mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv> sc_trajectory_reference_;
    mrs_lib::ServiceClientHandler<mrs_msgs::String> sc_set_constraints_;
    ros::Timer timer_main_;
};

#endif
