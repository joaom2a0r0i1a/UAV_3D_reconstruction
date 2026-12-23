#ifndef KAEP_H
#define KAEP_H

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>

#include <mrs_msgs/ControlManagerDiagnostics.h>
#include <mrs_msgs/UavState.h>
#include <mrs_msgs/Reference.h>
#include <mrs_msgs/TrajectoryReferenceSrv.h>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/subscribe_handler.h>
#include <mrs_lib/service_client_handler.h>
#include <mrs_lib/transformer.h>
#include <mrs_lib/msg_extractor.h>
#include <mrs_lib/geometry/misc.h>

#include <voxblox/core/tsdf_map.h>
#include <voxblox_ros/esdf_server.h>

#include <cache_nodes/Node.h>
#include <cache_nodes/BestNode.h>

#include <minkindr_conversions/kindr_msg.h>

#include <Eigen/Core>
#include <optional>
#include <rrt_construction/kino_rrt_star_kd.h>
#include "motion_planning/kino_corrector.h"
#include "motion_planning/kino_reference.h"
#include <rrt_construction/kd_tree.h>
#include <gain_evaluation/gain_evaluator.h>

typedef enum {
    STATE_IDLE,
    STATE_INITIALIZE,
    STATE_WAITING_INITIALIZE,
    STATE_PLANNING,
    STATE_MOVING,
    STATE_STOPPED,
} State_t;

const std::string _state_names_[] = {"IDLE", "INITIALIZE", "WAITING", "PLANNING", "MOVING", "REACHED"};

using vec3_t = mrs_lib::geometry::vec_t<3>;

class KAEP {
  public:
    KAEP(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private);

    double getMapDistance(const Eigen::Vector3d& position) const;
    bool isTrajectoryCollisionFree(kino_rrt_star::Trajectory* trajectory) const;
    bool isEdgeCollisionFree(const kino_rrt_star::Trajectory* parent, const Eigen::Vector3d& accel, Eigen::Vector3d& end);
    bool canBrake(const kino_rrt_star::Trajectory* trajectory);
    double knownRoom(const Eigen::Vector3d& position) const;
    void resetTimeline();
    void publishStatus(const std::string& mode);
    void evaluateGains(const std::vector<kino_rrt_star::Trajectory*>& trajectories);
    void GetTransformation();

    void planStep();
    bool rootLost(bool moving_root, bool only_root);
    bool stuck(bool moving_root, int tree_size, const ros::WallTime& growth_start) const;
    std::vector<kino_rrt_star::Trajectory*> expandTreeTrajectory(kino_rrt_star::Trajectory* root_ptr, int accel_iterations);
    void localPlanner();
    void globalPlanner(const std::vector<Eigen::Vector3d>& GlobalFrontiers, kino_rrt_star::Trajectory*& best_global_trajectory);

    void getGlobalFrontiers(std::vector<Eigen::Vector3d>& GlobalFrontiers);
    bool getGlobalGoal(const kino_rrt_star::Trajectory* trajectory);
    void getBestGlobalTrajectory(const std::vector<kino_rrt_star::Trajectory*>& global_goals, kino_rrt_star::Trajectory*& best_global_trajectory);

    void cacheHighGainNodes();
    void cacheNode(kino_rrt_star::Trajectory* trajectory);
    double distance(const std::unique_ptr<mrs_msgs::Reference>& waypoint, const geometry_msgs::Pose& pose);
    void initialize(mrs_msgs::ReferenceStamped initial_reference);
    void rotate();

    bool callbackStart(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
    bool callbackStop(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
    void callbackControlManagerDiag(const mrs_msgs::ControlManagerDiagnostics::ConstPtr msg);
    void callbackUavState(const mrs_msgs::UavState::ConstPtr msg);
    void timerMain(const ros::TimerEvent& event);

    void changeState(const State_t new_state);

    void visualize_node(const Eigen::Vector4d& pos, double size, const std::string& ns);
    void visualize_trajectory(kino_rrt_star::Trajectory* trajectory, const std::string& ns);
    void visualize_best_trajectory(kino_rrt_star::Trajectory* trajectory, const std::string& ns);
    void visualize_frustum(kino_rrt_star::Node* position);
    void visualize_unknown_voxels(kino_rrt_star::Node* position);
    void clear_node();
    void clear_all_voxels();
    void clearMarkers();

  private:
    // Node Handles
    ros::NodeHandle nh_;
    ros::NodeHandle nh_private_;

    // Gain Evaluator Instance
    GainEvaluator segment_evaluator;

    // Voxblox Map Server
    voxblox::EsdfServer voxblox_server_;

    // Shortcut to Maps
    std::shared_ptr<voxblox::EsdfMap> esdf_map_;
    std::shared_ptr<voxblox::TsdfMap> tsdf_map_;

    // Transformer
    std::unique_ptr<mrs_lib::Transformer> transformer_;
    bool set_variables;

    // Transformations
    geometry_msgs::TransformStamped T_C_B_message;
    voxblox::Transformation T_C_B;
    geometry_msgs::TransformStamped T_B_C_message;
    voxblox::Transformation T_B_C;

    // Parameters
    std::string frame_id;
    std::string body_frame_id;
    std::string camera_frame_id;
    std::string ns;
    double best_score_;

    // Bounded Box
    float min_x;
    float max_x;
    float min_y;
    float max_y;
    float min_z;
    float max_z;
    double bounded_radius;

    // UAV parameters
    double max_horizontal_velocity;
    double max_vertical_velocity;
    double max_accel;
    double max_heading_velocity;
    double max_heading_accel;

    // RRT Parameters
    int N_max;
    int N_termination;
    double radius;
    double step_size;
    double tolerance;
    int num_yaw_samples;
    double g_zero;

    // RRT* Parameters
    int N_min_nodes;
    int global_max_accel_iterations;
    bool img_enabled_;
    bool goto_global_planning;

    // Timer Parameters
    double timer_main_rate;

    GainEvaluator::EvalCompute eval_compute;
    Eigen::Vector3d map_origin_;
    Eigen::Vector3i map_dim_;
    std::vector<uint8_t> flat_map_;

    // Camera Parameters
    double horizontal_fov;
    double vertical_fov;
    int resolution_x;
    int resolution_y;
    double min_distance;
    double max_distance;

    // Planner Parameters
    double uav_radius;
    double lambda;
    double lambda2;
    double global_lambda;
    double global_lambda2;
    int max_accel_iterations;
    bool reset_velocity;
    double edge_duration_;
    bool optimistic_edges_ = true;
    int optimistic_iterations_;

    // Recovery
    bool recovery_enabled_ = true;
    double recovery_boxed_deadline_;
    int recovery_min_tree_;
    double recovery_timeout_;

    // Local Planner variables
    std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> best_branch;
    kino_rrt_star::Trajectory* next_best_trajectory = nullptr;
    kino_rrt_star::Trajectory* previous_best_global_trajectory = nullptr;
    kino_rrt_star::Node next_start{Eigen::Vector4d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    kino_reference::Timeline timeline_;
    std::unique_ptr<kino_reference::Corrector> corrector_;
    bool goto_active_ = false;

    // Global Planner variables
    kino_rrt_star::Trajectory* best_global_trajectory = nullptr;
    std::vector<Eigen::Vector3d> GlobalFrontiers;

    // Retreat Along Flown Path
    std::vector<Eigen::Vector4d> executed_path_;
    bool retreating_ = false;
    bool restart_from_rest_ = false;
    std::string plan_scope_ = "local";

    // UAV variables
    bool is_initialized = false;
    double distance_;
    double node_size;
    Eigen::Vector4d pose;
    Eigen::Vector3d velocity;
    mrs_msgs::UavState uav_state;
    mrs_msgs::ControlManagerDiagnostics control_manager_diag;
    std::unique_ptr<mrs_msgs::Reference> current_waypoint_;

    // State variables
    std::atomic<State_t> state_;
    std::atomic<bool> ready_to_plan_ = false;

    // Visualization variables
    int node_id_counter_;
    int trajectory_id_counter_;
    int best_trajectory_id_counter_;
    int collision_id_counter_;
    int iteration_;
    double rotate_ms_ = 0.0;
    ros::WallDuration generation_time_;

    // Instances
    kino_rrt_star KinoRRTStar;
    kd_tree goals_tree;

    // Subscribers
    mrs_lib::SubscribeHandler<mrs_msgs::ControlManagerDiagnostics> sub_control_manager_diag;
    ros::CallbackQueue uav_state_queue_;
    ros::NodeHandle nh_uav_state_;
    mrs_lib::SubscribeHandler<mrs_msgs::UavState> sub_uav_state;

    // Publishers
    ros::Publisher pub_markers;
    ros::Publisher pub_start;
    ros::Publisher pub_reference;
    ros::Publisher pub_node;
    ros::Publisher pub_initial_reference;
    ros::Publisher pub_sent_trajectory;
    ros::Publisher pub_planned_states;
    ros::Publisher pub_frustum;
    ros::Publisher pub_voxels;
    ros::Publisher pub_status;
    std::optional<double> shown_speed_;

    // Service servers
    ros::ServiceServer ss_start;
    ros::ServiceServer ss_stop;

    // Service clients
    mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv> sc_trajectory_reference;
    mrs_lib::ServiceClientHandler<cache_nodes::BestNode> sc_best_node;

    // Timers
    ros::Timer timer_main;
};

#endif  // KAEP_H