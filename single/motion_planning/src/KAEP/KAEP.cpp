#include "motion_planning/KAEP/KAEP.h"
#include "motion_planning/planner_helpers.h"

#include <rrt_construction/kino_model.h>

namespace {

constexpr int kMaxRootRejects = 3000;
constexpr int kBoxedInRejects = 300;
constexpr int kTriesPerEdge = 100;
constexpr int kBoxedInTriesPerEdge = 10;

int maxTries(const kino_rrt_star::Trajectory* parent, int edges) {
    return edges * (parent->rejects_in_a_row < kBoxedInRejects ? kTriesPerEdge : kBoxedInTriesPerEdge);
}

}

KAEP::KAEP(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private)
    : nh_(nh), nh_private_(nh_private), segment_evaluator(nh_private_), voxblox_server_(nh_, nh_private_) {
    /* Parameter loading */
    mrs_lib::ParamLoader param_loader(nh_private_, "KAEP");

    // Namespace
    param_loader.loadParam("uav_namespace", ns);

    // Frames, Coordinates and Dimensions
    param_loader.loadParam("frame_id", frame_id);
    param_loader.loadParam("body/frame_id", body_frame_id);
    param_loader.loadParam("camera/frame_id", camera_frame_id);

    // Bounded Box for Sampling
    if (!loadEnvironmentRegion(nh_private_, "planning_box", min_x, max_x, min_y, max_y, min_z, max_z)) {
        ros::shutdown();
        return;
    }

    // UAV Parameters
    param_loader.loadParam("uav_parameters/max_horizontal_vel", max_horizontal_velocity);
    param_loader.loadParam("uav_parameters/max_vertical_vel", max_vertical_velocity);
    param_loader.loadParam("uav_parameters/max_accel", max_accel);
    param_loader.loadParam("uav_parameters/max_heading_vel", max_heading_velocity);
    param_loader.loadParam("uav_parameters/max_heading_accel", max_heading_accel);

    // RRT Tree
    param_loader.loadParam("local_planning/N_max", N_max);
    param_loader.loadParam("local_planning/N_termination", N_termination);
    param_loader.loadParam("local_planning/N_yaw_samples", num_yaw_samples);
    param_loader.loadParam("local_planning/radius", radius);
    param_loader.loadParam("local_planning/step_size", step_size);
    param_loader.loadParam("local_planning/tolerance", tolerance);
    param_loader.loadParam("local_planning/g_zero", g_zero);

    // RRT* Tree (global Planning)
    param_loader.loadParam("global_planning/N_min_nodes", N_min_nodes);
    param_loader.loadParam("global_planning/global_max_acceleration_iterations", global_max_accel_iterations);
    param_loader.loadParam("global_planning/img_enabled", img_enabled_, true);

    std::string eval_compute_name;
    param_loader.loadParam("evaluation/compute", eval_compute_name, std::string("gpu"));
    eval_compute = GainEvaluator::evalComputeFromString(eval_compute_name);

    // Camera
    param_loader.loadParam("camera/h_fov", horizontal_fov);
    param_loader.loadParam("camera/width", resolution_x);
    param_loader.loadParam("camera/height", resolution_y);
    param_loader.loadParam("camera/min_distance", min_distance);
    param_loader.loadParam("camera/max_distance", max_distance);

    // Planner
    param_loader.loadParam("path/uav_radius", uav_radius);
    param_loader.loadParam("path/lambda", lambda);
    param_loader.loadParam("path/lambda2", lambda2);
    param_loader.loadParam("path/global_lambda", global_lambda);
    param_loader.loadParam("path/global_lambda2", global_lambda2);
    param_loader.loadParam("path/max_acceleration_iterations", max_accel_iterations);
    param_loader.loadParam("path/edge_duration", edge_duration_, kino_rrt_star::kDefaultEdgeDuration);
    std::string kino_model;
    double max_jerk, max_snap;
    param_loader.loadParam("path/kino_model", kino_model);
    param_loader.loadParam("uav_parameters/max_jerk", max_jerk);
    param_loader.loadParam("uav_parameters/max_snap", max_snap);
    KinoRRTStar.setModel(kino_model, max_accel, max_jerk, max_snap);
    if (KinoRRTStar.model().mirrored) {
        corrector_ = std::make_unique<kino_reference::Corrector>(nh_private_, KinoTracking{max_horizontal_velocity, max_accel, max_jerk, max_snap}, ns + "/" + frame_id, "KAEP");
    }
    param_loader.loadParam("path/optimistic_iterations", optimistic_iterations_, 5);
    param_loader.loadParam("path/recovery_enabled", recovery_enabled_, true);
    param_loader.loadParam("path/recovery_boxed_deadline", recovery_boxed_deadline_, 4.0);
    param_loader.loadParam("path/recovery_min_tree", recovery_min_tree_, 10);
    param_loader.loadParam("path/recovery_timeout", recovery_timeout_, 12.0);

    // Timer
    param_loader.loadParam("timer_main/rate", timer_main_rate);

    // Initialize UAV as state IDLE
    state_ = STATE_IDLE;
    iteration_ = 0;
    reset_velocity = false;
    node_size = 0.2;

    // Get vertical FoV and setup camera
    vertical_fov = segment_evaluator.getVerticalFoV(horizontal_fov, resolution_x, resolution_y);
    segment_evaluator.setCameraModelParametersFoV(horizontal_fov, vertical_fov, min_distance, max_distance);

    // Setup Voxblox
    tsdf_map_ = voxblox_server_.getTsdfMapPtr();
    esdf_map_ = voxblox_server_.getEsdfMapPtr();
    segment_evaluator.setTsdfLayer(tsdf_map_->getTsdfLayerPtr());
    segment_evaluator.setEsdfMap(esdf_map_);

    // Setup Tf Transformer
    transformer_ = std::make_unique<mrs_lib::Transformer>("KAEP");
    transformer_->setDefaultFrame(frame_id);
    transformer_->setDefaultPrefix(ns);
    transformer_->retryLookupNewest(true);

    set_variables = false;
    goto_global_planning = false;

    // Setup Collision Avoidance
    voxblox_server_.setTraversabilityRadius(uav_radius);
    voxblox_server_.publishTraversable();

    // Get Sampling Radius
    bounded_radius = sqrt(pow(min_x - max_x, 2.0) + pow(min_y - max_y, 2.0) + pow(min_z - max_z, 2.0));

    /* Publishers */
    pub_markers = nh_private_.advertise<visualization_msgs::Marker>("visualization_marker_out", 500);
    pub_start = nh_private_.advertise<std_msgs::Bool>("simulation_ready", 1);
    pub_reference = nh_private_.advertise<mrs_msgs::Reference>("reference_out", 1);
    pub_node = nh_private_.advertise<cache_nodes::Node>("tree_node_out", 500);
    pub_frustum = nh_private_.advertise<visualization_msgs::Marker>("frustum_out", 10);
    pub_voxels = nh_private_.advertise<visualization_msgs::MarkerArray>("unknown_voxels_out", 10);
    pub_initial_reference = nh_private_.advertise<mrs_msgs::ReferenceStamped>("initial_reference_out", 5);
    pub_sent_trajectory = nh_private_.advertise<mrs_msgs::TrajectoryReference>("sent_trajectory_out", 10);
    pub_planned_states = nh_private_.advertise<mrs_msgs::MpcPredictionFullState>("planned_states_out", 10);
    pub_status = nh_private_.advertise<std_msgs::String>("status_out", 10, true);

    /* Subscribers */
    mrs_lib::SubscribeHandlerOptions shopts;
    shopts.nh                 = nh_private_;
    shopts.node_name          = "KAEP";
    shopts.no_message_timeout = mrs_lib::no_timeout;
    shopts.threadsafe         = true;
    shopts.autostart          = true;
    shopts.queue_size         = 10;
    shopts.transport_hints    = ros::TransportHints().tcpNoDelay();

    sub_control_manager_diag = mrs_lib::SubscribeHandler<mrs_msgs::ControlManagerDiagnostics>(shopts, "control_manager_diag_in", &KAEP::callbackControlManagerDiag, this);
    nh_uav_state_ = nh_private_;
    nh_uav_state_.setCallbackQueue(&uav_state_queue_);
    mrs_lib::SubscribeHandlerOptions shopts_uav_state = shopts;
    shopts_uav_state.nh = nh_uav_state_;
    sub_uav_state = mrs_lib::SubscribeHandler<mrs_msgs::UavState>(shopts_uav_state, "uav_state_in", &KAEP::callbackUavState, this);

    /* Service Servers */
    ss_start = nh_private_.advertiseService("start_in", &KAEP::callbackStart, this);
    ss_stop = nh_private_.advertiseService("stop_in", &KAEP::callbackStop, this);

    /* Service Clients */
    sc_trajectory_reference = mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>(nh_private_, "trajectory_reference_out");
    sc_best_node = mrs_lib::ServiceClientHandler<cache_nodes::BestNode>(nh_private_, "best_node_out");

    /* Timer */
    timer_main = nh_private_.createTimer(ros::Duration(1.0 / timer_main_rate), &KAEP::timerMain, this);

    is_initialized = true;
}

double KAEP::getMapDistance(const Eigen::Vector3d& position) const {
    if (!voxblox_server_.getEsdfMapPtr()) {
        return 0.0;
    }
    double distance = 0.0;
    if (!voxblox_server_.getEsdfMapPtr()->getDistanceAtPosition(position, &distance)) {
        return 0.0;
    }
    return distance;
}

bool KAEP::isTrajectoryCollisionFree(kino_rrt_star::Trajectory* trajectory) const {
    return planner_helpers::isTrajectoryCollisionFree(voxblox_server_, trajectory, uav_radius, optimistic_edges_);
}

bool KAEP::canBrake(kino_rrt_star::Trajectory* trajectory) {
    const Eigen::Vector3d accel = -trajectory->TrajectoryPoints.back()->velocity / edge_duration_;
    const std::vector<Eigen::Vector3d>& positions = KinoRRTStar.edgePositions(trajectory, max_horizontal_velocity, max_vertical_velocity, accel, edge_duration_);
    return planner_helpers::isEdgeCollisionFree(voxblox_server_, trajectory, positions, uav_radius, optimistic_edges_);
}

double KAEP::knownRoom(const Eigen::Vector3d& position) const {
    const auto esdf = voxblox_server_.getEsdfMapPtr();
    double distance = 0.0;
    if (!esdf || !esdf->getDistanceAtPosition(position, &distance) || distance <= uav_radius) {
        return 0.0;
    }
    const double room = distance - uav_radius;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            for (int z = -1; z <= 1; ++z) {
                double unused = 0.0;
                if (!esdf->getDistanceAtPosition(position + room * Eigen::Vector3d(x, y, z).normalized(), &unused)) {
                    return 0.0;
                }
            }
        }
    }
    return room;
}

void KAEP::resetTimeline() {
    timeline_.reset();
    if (corrector_) {
        corrector_->reset();
    }
}

void KAEP::publishStatus(const std::string& mode) {
    planner_helpers::publishStatus(pub_status, "KAEP", plan_scope_, mode, current_waypoint_.get());
}

void KAEP::evaluateGains(const std::vector<kino_rrt_star::Trajectory*>& trajectories) {
    GainEvaluator::GainConfig cfg{};
    cfg.eval_compute = eval_compute;
    cfg.optimize_yaw = true;
    float abs_ms = 0.0f;
    segment_evaluator.evaluateGains(trajectories, flat_map_, cfg, abs_ms);

    std::vector<kino_rrt_star::Trajectory*> unreached;
    for (kino_rrt_star::Trajectory* trajectory : trajectories) {
        KinoRRTStar.steer_trajectory_angular(trajectory->parent, trajectory->target_heading, max_heading_velocity, max_heading_accel, trajectory);
        if (!kino_rrt_star::headingReached(trajectory, trajectory->target_heading)) {
            unreached.push_back(trajectory);
        }
    }
    cfg.optimize_yaw = false;
    segment_evaluator.evaluateGains(unreached, flat_map_, cfg, abs_ms);
}

void KAEP::GetTransformation() {
    // From Body Frame to Camera Frame
    auto Message_C_B = transformer_->getTransform(body_frame_id, camera_frame_id, ros::Time(0));
    if (!Message_C_B) {
        ROS_ERROR_THROTTLE(1.0, "[KAEP]: could not get transform from body frame to the camera frame!");
        return;
    }

    T_C_B_message = Message_C_B.value();
    T_B_C_message = transformer_->inverse(T_C_B_message);

    // Transform into matrix
    tf::transformMsgToKindr(T_C_B_message.transform, &T_C_B);
    tf::transformMsgToKindr(T_B_C_message.transform, &T_B_C);
    segment_evaluator.setCameraExtrinsics(T_C_B);
}

void KAEP::planStep() {
    if (!goto_global_planning) {
        plan_scope_ = "local";
        publishStatus(reset_velocity ? "plan" : "replan");
        localPlanner();
        if (restart_from_rest_) {
            restart_from_rest_ = false;
            next_start = timeline_.holdEnd();
            localPlanner();
        }
    }
    if (goto_global_planning) {
        plan_scope_ = "global";
        publishStatus(reset_velocity ? "plan" : "replan");
        // Clear variables from possible previous iterations
        best_global_trajectory = nullptr;
        GlobalFrontiers.clear();

        // Compute the Global frontier and its path
        ROS_INFO("[KAEP]: Getting Global Frontiers");
        //getGlobalFrontiers(GlobalFrontiers);
        while (GlobalFrontiers.size() == 0 && g_zero != 0.0) {
            getGlobalFrontiers(GlobalFrontiers);
            if (GlobalFrontiers.size() == 0) {
                if (!img_enabled_) {
                    break;
                }
                g_zero = g_zero / 2;
                if (g_zero < 0.5) {
                    g_zero = 0.0;
                }
                ROS_INFO("[KAEP]: Changed g_zero to %f", g_zero);
            }
        }
        if (GlobalFrontiers.size() == 0) {
            changeState(STATE_STOPPED);
            return;
        }
        ROS_INFO("[KAEP]: Planning Trajectory to Global Frontiers");
        const double now = ros::Time::now().toSec();
        const double to_root = timeline_.timeToRoot(now);
        if (std::isfinite(to_root) && to_root < kino_reference::kReplanLeadSec && !timeline_.holdingEnd()) {
            next_start = timeline_.advanceRoot(now, kino_reference::kReplanLeadSec);
            ROS_INFO("[KAEP]: Global tree root moved along the sent reference from %.2f s to %.2f s ahead", to_root, timeline_.timeToRoot(now));
        }
        KinoRRTStar.clearKDTree();
        clearMarkers();
        globalPlanner(GlobalFrontiers, best_global_trajectory);
        if (restart_from_rest_) {
            restart_from_rest_ = false;
            next_start = timeline_.holdEnd();
            KinoRRTStar.clearKDTree();
            clearMarkers();
            globalPlanner(GlobalFrontiers, best_global_trajectory);
        }
        if (retreating_) {
            return;
        }
        next_best_trajectory = best_global_trajectory;
    }
}

void KAEP::localPlanner() {
    best_score_ = 0;
    kino_rrt_star::Trajectory* best_trajectory = nullptr;

    ROS_INFO("[KAEP]: Start Expanding Local");

    std::unique_ptr<kino_rrt_star::Trajectory> Root;
    if (current_waypoint_) {
        std::unique_ptr<kino_rrt_star::Node> root_node;
        if (!reset_velocity) {
            root_node = std::make_unique<kino_rrt_star::Node>(next_start);
        } else {
            root_node = std::make_unique<kino_rrt_star::Node>(next_start.point, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        Root = std::make_unique<kino_rrt_star::Trajectory>(std::move(root_node));
    } else if (best_branch.size() > 1) {
        std::unique_ptr<kino_rrt_star::Node> root_node;
        if (!reset_velocity) {
            root_node = std::make_unique<kino_rrt_star::Node>(best_branch[1]->TrajectoryPoints.back()->point, best_branch[1]->TrajectoryPoints.back()->velocity, best_branch[1]->TrajectoryPoints.back()->acceleration);
        } else {
            root_node = std::make_unique<kino_rrt_star::Node>(best_branch[1]->TrajectoryPoints.back()->point, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        Root = std::make_unique<kino_rrt_star::Trajectory>(std::move(root_node));
    } else {
        std::unique_ptr<kino_rrt_star::Node> root_node;
        if (!reset_velocity) {
            root_node = std::make_unique<kino_rrt_star::Node>(pose, velocity, Eigen::Vector3d::Zero());
        } else {
            root_node = std::make_unique<kino_rrt_star::Node>(pose, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        Root = std::make_unique<kino_rrt_star::Trajectory>(std::move(root_node));
    }

    KinoRRTStar.clearKDTree();
    kino_rrt_star::Trajectory* root_ptr = KinoRRTStar.addKDTreeTrajectory(std::move(Root));

    if (root_ptr->score > best_score_) {
        best_score_ = root_ptr->score;
        best_trajectory = root_ptr;
    }

    clearMarkers();
    visualize_node(root_ptr->TrajectoryPoints.back()->point, 2 * node_size, ns);

    int j = 1;
    collision_id_counter_ = 0;
    int expanded_num_nodes = 0;
    ros::WallTime plan_start_ = ros::WallTime::now();
    const bool moving_root = !reset_velocity && root_ptr->TrajectoryPoints.back()->velocity.norm() > 0.0;

    flat_map_ = segment_evaluator.flattenMap(map_origin_, map_dim_);
    segment_evaluator.cacheMapOnGPU(flat_map_, map_origin_, map_dim_);

    std::vector<kino_rrt_star::Trajectory*> pending;
    auto scorePending = [&](bool cache_nodes) {
        evaluateGains(pending);
        for (kino_rrt_star::Trajectory* trajectory : pending) {
            segment_evaluator.computeCostTwo(trajectory);
            segment_evaluator.computeScore(trajectory, lambda, lambda2);
            if (trajectory->score > best_score_ && canBrake(trajectory)) {
                best_score_ = trajectory->score;
                best_trajectory = trajectory;
            }
            ROS_INFO("[KAEP]: %s: %f", cache_nodes ? "Best Score" : "Best Score BB", trajectory->score);
            if (cache_nodes && trajectory->gain >= 0.5) {
                cacheNode(trajectory);
            }
            visualize_trajectory(trajectory, ns);
        }
        pending.clear();
    };

    while (j < N_max || best_score_ <= g_zero) {
        uav_state_queue_.callAvailable(ros::WallDuration(0.0));
        const bool no_edge = j == 1 && (collision_id_counter_ >= kMaxRootRejects || timeline_.timeToRoot(ros::Time::now().toSec()) <= 0.0);
        if (moving_root && (no_edge || timeline_.stoppedAtEnd(ros::Time::now().toSec(), velocity.norm()))) {
            ROS_WARN("[KAEP]: %s after %.1fs (tree=%d, root speed %.2f m/s, root distance %.2f m); rebuilding the tree from rest", no_edge ? "No edge from the moving root" : "UAV stopped at the sent reference end", (ros::WallTime::now() - plan_start_).toSec(), j, root_ptr->TrajectoryPoints.back()->velocity.norm(), planner_helpers::getMapDistance(voxblox_server_, root_ptr->TrajectoryPoints.back()->point.head<3>()));
            scorePending(true);
            reset_velocity = true;
            restart_from_rest_ = true;
            best_branch.clear();
            publishStatus("rebuild from rest");
            return;
        }

        // Backtrack When Stuck
        const double plan_elapsed = (ros::WallTime::now() - plan_start_).toSec();
        const bool boxed_in  = plan_elapsed > recovery_boxed_deadline_ && j < recovery_min_tree_;
        const bool timed_out = plan_elapsed > recovery_timeout_;
        if (recovery_enabled_ && !moving_root && (boxed_in || timed_out)) {
            if (!executed_path_.empty()) {
                executed_path_.pop_back();
            }
            if (!executed_path_.empty()) {
                retreating_ = true;
                reset_velocity = true;
                double root_distance = -1.0;
                const bool root_known = voxblox_server_.getEsdfMapPtr() && voxblox_server_.getEsdfMapPtr()->getDistanceAtPosition(root_ptr->TrajectoryPoints.back()->point.head<3>(), &root_distance);
                ROS_WARN("[KAEP]: Backtracking (%s after %.1fs, tree=%d) -> executed node %zu; root speed %.2f m/s, root distance %s%.2f m",
                         boxed_in ? "boxed-in" : "timeout", plan_elapsed, j, executed_path_.size(), root_ptr->TrajectoryPoints.back()->velocity.norm(), root_known ? "" : "unknown ", root_distance);
                scorePending(true);
                best_branch.clear();
                publishStatus("backtrack");
                return;
            }
            ROS_INFO("[KAEP]: Backtrack Rotation");
            publishStatus("rotate");
            rotate();
            plan_start_ = ros::WallTime::now();
            collision_id_counter_ = 0;
        }

        // Add previous best branch
        const ros::WallTime branch_t0 = ros::WallTime::now();
        for (size_t i = 2; i < best_branch.size(); ++i) {
            const Eigen::Vector4d& node_position = best_branch[i]->TrajectoryPoints.back()->point;

            kino_rrt_star::Trajectory* nearest_trajectory_best = nullptr;
            KinoRRTStar.findNearestKD(node_position.head(3), nearest_trajectory_best);

            std::unique_ptr<kino_rrt_star::Trajectory> new_trajectory_best_owned;
            KinoRRTStar.repropagate(best_branch[i].get(), nearest_trajectory_best, max_horizontal_velocity, max_vertical_velocity, max_heading_velocity, max_heading_accel, new_trajectory_best_owned);
            kino_rrt_star::Trajectory* new_trajectory_best = new_trajectory_best_owned.get();
            if (!isTrajectoryCollisionFree(new_trajectory_best)) {
                continue;
            }
            visualize_node(new_trajectory_best->TrajectoryPoints.back()->point, node_size, ns);
            pending.push_back(KinoRRTStar.addKDTreeTrajectory(std::move(new_trajectory_best_owned)));

            ++j;
        }
        generation_time_ += ros::WallTime::now() - branch_t0;
        if (!best_branch.empty()) {
            scorePending(false);
        }

        if (j >= N_max && best_score_ > g_zero) {
            break;
        }

        best_branch.clear();

        const ros::WallTime growth_t0 = ros::WallTime::now();
        Eigen::Vector3d rand_point;
        KinoRRTStar.computeSamplingDimensions(bounded_radius, rand_point);
        rand_point += root_ptr->TrajectoryPoints.front()->point.head(3);

        kino_rrt_star::Trajectory* nearest_trajectory = nullptr;
        KinoRRTStar.findNearestKD(rand_point, nearest_trajectory);

        int accel_iteration = 0;
        int accel_tries = 0;
        const int max_tries = maxTries(nearest_trajectory, max_accel_iterations);
        const kino_rrt_star::StopFn stops = planner_helpers::stopsEdge(voxblox_server_, nearest_trajectory, uav_radius, optimistic_edges_);
        while (accel_iteration < max_accel_iterations && accel_tries < max_tries) {
            accel_tries++;
            Eigen::Vector3d accel;
            KinoRRTStar.computeAccelerationSampling(max_accel, accel);

            const std::vector<Eigen::Vector3d>& positions = KinoRRTStar.edgePositions(nearest_trajectory, max_horizontal_velocity, max_vertical_velocity, accel, edge_duration_, stops);
            if (positions.empty()) {
                collision_id_counter_++;
                continue;
            }
            const Eigen::Vector3d& end = positions.back();
            if (end[0] > max_x || end[0] < min_x || end[1] < min_y || end[1] > max_y || end[2] < min_z || end[2] > max_z) {
                collision_id_counter_++;
                break;
            }

            // Collision Check
            if (!planner_helpers::isEdgeCollisionFree(voxblox_server_, nearest_trajectory, positions, uav_radius, optimistic_edges_)) {
                collision_id_counter_++;
                continue;
            }

            std::unique_ptr<kino_rrt_star::Trajectory> new_trajectory = std::make_unique<kino_rrt_star::Trajectory>();
            KinoRRTStar.steer_trajectory_linear(nearest_trajectory, max_horizontal_velocity, max_vertical_velocity, accel, new_trajectory, edge_duration_);

            visualize_node(new_trajectory->TrajectoryPoints.back()->point, node_size, ns);
            ++accel_iteration;
            pending.push_back(KinoRRTStar.addKDTreeTrajectory(std::move(new_trajectory)));
        }
        nearest_trajectory->rejects_in_a_row = accel_iteration > 0 ? 0 : nearest_trajectory->rejects_in_a_row + accel_tries;
        generation_time_ += ros::WallTime::now() - growth_t0;

        if (accel_iteration == 0) {
            continue;
        }

        expanded_num_nodes += accel_iteration;

        if (j > N_termination) {
            ROS_INFO("[KAEP]: Going to Global Planning");
            scorePending(true);
            KinoRRTStar.clearKDTree();
            best_branch.clear();
            clearMarkers();
            best_trajectory = nullptr;
            goto_global_planning = true;
            return;
        }

        ++j;
        if (j >= N_max) {
            scorePending(true);
        }
    }

    ROS_INFO("[KAEP]: Final Best Score: %f", best_score_);
    ROS_INFO("[KAEP]: Node Iterations: %d", j);
    ROS_INFO("[KAEP]: Full Node Iterations: %d", expanded_num_nodes);

    if (best_trajectory) {
        reset_velocity = false;
        next_best_trajectory = best_trajectory;
        KinoRRTStar.copyBranchTo(best_trajectory, best_branch);
        planner_helpers::visualize_kino_tree(pub_markers, frame_id, ns, KinoRRTStar.trajectories());
        visualize_best_trajectory(best_trajectory, ns);
    }

    for (int k = 1; k < (int)best_branch.size(); ++k) {
        if (best_branch[k]->gain > g_zero) {
            next_best_trajectory = best_branch[k].get();
            previous_best_global_trajectory = best_branch[k].get();
            break;
        }
    }
}

void KAEP::globalPlanner(const std::vector<Eigen::Vector3d>& GlobalFrontiers, kino_rrt_star::Trajectory*& best_global_trajectory) {
    if (GlobalFrontiers.size() == 0) {
        ROS_INFO("[KAEP]: Terminate KAEP");

        KinoRRTStar.clearKDTree();
        best_branch.clear();
        clearMarkers();
        changeState(STATE_STOPPED);

        return;
    }

    ROS_INFO("[KAEP]: Start Expanding Global");

    flat_map_ = segment_evaluator.flattenMap(map_origin_, map_dim_);
    segment_evaluator.cacheMapOnGPU(flat_map_, map_origin_, map_dim_);

    std::vector<kino_rrt_star::Trajectory*> all_global_goals;
    std::vector<kino_rrt_star::Trajectory*> goal_candidates;
    auto scoreGoalCandidates = [&]() {
        evaluateGains(goal_candidates);
        for (kino_rrt_star::Trajectory* candidate : goal_candidates) {
            if (candidate->gain >= 0.1 && canBrake(candidate)) {
                segment_evaluator.computeSingleScore(candidate, global_lambda, global_lambda2);
                all_global_goals.push_back(candidate);
            }
        }
        goal_candidates.clear();
    };

    std::unique_ptr<kino_rrt_star::Trajectory> global_root;

    if (current_waypoint_) {
        std::unique_ptr<kino_rrt_star::Node> global_root_node;
        if (!reset_velocity) {
            global_root_node = std::make_unique<kino_rrt_star::Node>(next_start);
        } else {
            global_root_node = std::make_unique<kino_rrt_star::Node>(next_start.point, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        global_root = std::make_unique<kino_rrt_star::Trajectory>(std::move(global_root_node));
    } else {
        std::unique_ptr<kino_rrt_star::Node> global_root_node;
        if (!reset_velocity) {
            global_root_node = std::make_unique<kino_rrt_star::Node>(pose, velocity, Eigen::Vector3d::Zero());
        } else {
            global_root_node = std::make_unique<kino_rrt_star::Node>(pose, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        }
        global_root = std::make_unique<kino_rrt_star::Trajectory>(std::move(global_root_node));
    }

    kino_rrt_star::Trajectory* global_root_ptr = KinoRRTStar.addKDTreeTrajectory(std::move(global_root));

    collision_id_counter_ = 0;
    int m = 0;
    ros::WallTime gplan_start_ = ros::WallTime::now();
    const bool moving_root = !reset_velocity && global_root_ptr->TrajectoryPoints.back()->velocity.norm() > 0.0;
    while (m < N_min_nodes || all_global_goals.size() <= 0) {
        uav_state_queue_.callAvailable(ros::WallDuration(0.0));
        const bool no_edge = m == 0 && (collision_id_counter_ >= kMaxRootRejects || timeline_.timeToRoot(ros::Time::now().toSec()) <= 0.0);
        if (moving_root && (no_edge || timeline_.stoppedAtEnd(ros::Time::now().toSec(), velocity.norm()))) {
            ROS_WARN("[KAEP]: %s after %.1fs (global tree=%d, root speed %.2f m/s, root distance %.2f m); rebuilding the global tree from rest", no_edge ? "No edge from the moving root" : "UAV stopped at the sent reference end", (ros::WallTime::now() - gplan_start_).toSec(), m, global_root_ptr->TrajectoryPoints.back()->velocity.norm(), planner_helpers::getMapDistance(voxblox_server_, global_root_ptr->TrajectoryPoints.back()->point.head<3>()));
            reset_velocity = true;
            restart_from_rest_ = true;
            publishStatus("rebuild from rest");
            return;
        }

        // Backtrack When Stuck
        const double gplan_elapsed = (ros::WallTime::now() - gplan_start_).toSec();
        const bool g_boxed = gplan_elapsed > recovery_boxed_deadline_ && m < recovery_min_tree_;
        const bool g_timed = gplan_elapsed > recovery_timeout_;
        if (recovery_enabled_ && !moving_root && (g_boxed || g_timed)) {
            for (size_t f = 0; f < GlobalFrontiers.size(); ++f) {
                ROS_WARN("[KAEP]: Global frontier %zu/%zu at [%.2f, %.2f, %.2f] unreached after %.1fs", f + 1, GlobalFrontiers.size(), GlobalFrontiers[f][0], GlobalFrontiers[f][1], GlobalFrontiers[f][2], gplan_elapsed);
            }
            if (!executed_path_.empty()) {
                executed_path_.pop_back();
            }
            if (!executed_path_.empty()) {
                retreating_ = true;
                reset_velocity = true;
                ROS_WARN("[KAEP]: Global Backtracking (%s after %.1fs, tree=%d) -> executed node %zu",
                         g_boxed ? "boxed-in" : "timeout", gplan_elapsed, m, executed_path_.size());
                publishStatus("backtrack");
                return;
            }
            ROS_INFO("[KAEP]: Backtrack Rotation");
            publishStatus("rotate");
            rotate();
            gplan_start_ = ros::WallTime::now();
            collision_id_counter_ = 0;
        }
        const ros::WallTime growth_t0 = ros::WallTime::now();
        Eigen::Vector3d global_rand_point;
        KinoRRTStar.computeSamplingDimensions(bounded_radius, global_rand_point);
        global_rand_point += global_root_ptr->TrajectoryPoints.front()->point.head(3);

        kino_rrt_star::Trajectory* global_nearest_trajectory = nullptr;
        KinoRRTStar.findNearestKD(global_rand_point, global_nearest_trajectory);

        int accel_iteration = 0;
        int accel_tries = 0;
        const int max_tries = maxTries(global_nearest_trajectory, global_max_accel_iterations);
        const kino_rrt_star::StopFn stops = planner_helpers::stopsEdge(voxblox_server_, global_nearest_trajectory, uav_radius, optimistic_edges_);
        while (accel_iteration < global_max_accel_iterations && accel_tries < max_tries) {
            accel_tries++;
            Eigen::Vector3d accel;
            KinoRRTStar.computeAccelerationSampling(max_accel, accel);

            const std::vector<Eigen::Vector3d>& positions = KinoRRTStar.edgePositions(global_nearest_trajectory, max_horizontal_velocity, max_vertical_velocity, accel, edge_duration_, stops);
            if (positions.empty()) {
                collision_id_counter_++;
                continue;
            }
            const Eigen::Vector3d& end = positions.back();
            if (end[0] > max_x || end[0] < min_x || end[1] < min_y || end[1] > max_y || end[2] < min_z || end[2] > max_z) {
                collision_id_counter_++;
                break;
            }

            // Collision Check
            if (!planner_helpers::isEdgeCollisionFree(voxblox_server_, global_nearest_trajectory, positions, uav_radius, optimistic_edges_)) {
                collision_id_counter_++;
                continue;
            }

            std::unique_ptr<kino_rrt_star::Trajectory> global_new_trajectory = std::make_unique<kino_rrt_star::Trajectory>();
            KinoRRTStar.steer_trajectory_linear(global_nearest_trajectory, max_horizontal_velocity, max_vertical_velocity, accel, global_new_trajectory, edge_duration_);

            visualize_node(global_new_trajectory->TrajectoryPoints.back()->point, node_size, ns);
            ++accel_iteration;

            segment_evaluator.computeCostTwo(global_new_trajectory.get());

            kino_rrt_star::Trajectory* added_global = KinoRRTStar.addKDTreeTrajectory(std::move(global_new_trajectory));
            visualize_trajectory(added_global, ns);

            if (nearGlobalGoal(GlobalFrontiers, added_global)) {
                goal_candidates.push_back(added_global);
            }
        }
        global_nearest_trajectory->rejects_in_a_row = accel_iteration > 0 ? 0 : global_nearest_trajectory->rejects_in_a_row + accel_tries;
        generation_time_ += ros::WallTime::now() - growth_t0;

        if (accel_iteration == 0) {
            continue;
        }

        ++m;
        if (m >= N_min_nodes) {
            scoreGoalCandidates();
        }
    }

    ROS_INFO("[KAEP]: Global Planner Ends");

    planner_helpers::visualize_kino_tree(pub_markers, frame_id, ns, KinoRRTStar.trajectories());
    getBestGlobalTrajectory(all_global_goals, best_global_trajectory);
    all_global_goals.clear();
}

void KAEP::getGlobalFrontiers(std::vector<Eigen::Vector3d>& GlobalFrontiers) {
    cache_nodes::BestNode srv;
    srv.request.threshold = g_zero;
    GlobalFrontiers.clear();
    if (sc_best_node.call(srv)) {
        double best_global_gain = -1.0;
        Eigen::Vector3d best_global_frontier = Eigen::Vector3d::Zero();
        for (int i = 0; i < srv.response.best_node.size(); ++i) {
            Eigen::Vector3d frontier;
            frontier[0] = srv.response.best_node[i].x;
            frontier[1] = srv.response.best_node[i].y;
            frontier[2] = srv.response.best_node[i].z;
            GlobalFrontiers.push_back(frontier);
        }
    }
}

bool KAEP::nearGlobalGoal(const std::vector<Eigen::Vector3d>& GlobalFrontiers, const kino_rrt_star::Trajectory* trajectory) {
    // Initialize KD Tree
    goals_tree.clearKDTreePoints();
    if (GlobalFrontiers.empty()) {
        return false;
    }
    for (size_t i = 0; i < GlobalFrontiers.size(); ++i) {
        goals_tree.addKDTreePoint(GlobalFrontiers[i]);
    }

    // Find the nearest node in the KD Tree
    Eigen::Vector3d nearest_goal;
    goals_tree.findNearestKDPoint(trajectory->TrajectoryPoints.back()->point.head(3), nearest_goal);
    if (nearest_goal.size() <= 0) {
        goals_tree.clearKDTreePoints();
        return false;
    }

    const bool near = (nearest_goal - trajectory->TrajectoryPoints.back()->point.head(3)).norm() < tolerance;
    goals_tree.clearKDTreePoints();
    return near;
}

void KAEP::getBestGlobalTrajectory(const std::vector<kino_rrt_star::Trajectory*>& global_goals, kino_rrt_star::Trajectory*& best_global_trajectory) {
    if (global_goals.size() == 0) {
        best_global_trajectory = nullptr;
        return;
    }

    best_global_trajectory = global_goals[0];

    // Score Criteria
    for (int i = 0; i < (int)global_goals.size(); ++i) {
        if (best_global_trajectory->score < global_goals[i]->score) {
            best_global_trajectory = global_goals[i];
        }
    }

    ROS_INFO("[KAEP]: Chosen Goal: [%f, %f, %f]", best_global_trajectory->TrajectoryPoints.back()->point[0], best_global_trajectory->TrajectoryPoints.back()->point[1], best_global_trajectory->TrajectoryPoints.back()->point[2]);
    ROS_INFO("[KAEP]: Chosen Goal Gain, Cost & Score: [%f, %f, %f]", best_global_trajectory->gain, best_global_trajectory->cost2, best_global_trajectory->score);

    std::vector<kino_rrt_star::Trajectory*> path;
    for (kino_rrt_star::Trajectory* edge = best_global_trajectory; edge->parent; edge = edge->parent) {
        path.push_back(edge);
    }
    for (auto edge = path.rbegin(); *edge != best_global_trajectory; ++edge) {
        KinoRRTStar.steer_trajectory_angular((*edge)->parent, (*edge)->TrajectoryPoints.back()->point[3], max_heading_velocity, max_heading_accel, *edge);
    }
    evaluateGains({best_global_trajectory});

    visualize_best_trajectory(best_global_trajectory, ns);
}

void KAEP::cacheNode(kino_rrt_star::Trajectory* trajectory) {
    if (!trajectory) {
        return;
    }
    cache_nodes::Node cached_node;
    cached_node.gain = trajectory->gain;
    cached_node.position.x = trajectory->TrajectoryPoints.back()->point[0];
    cached_node.position.y = trajectory->TrajectoryPoints.back()->point[1];
    cached_node.position.z = trajectory->TrajectoryPoints.back()->point[2];
    cached_node.yaw = trajectory->TrajectoryPoints.back()->point[3];
    pub_node.publish(cached_node);
}

double KAEP::distance(const std::unique_ptr<mrs_msgs::Reference>& waypoint, const geometry_msgs::Pose& pose) {
    return mrs_lib::geometry::dist(vec3_t(waypoint->position.x, waypoint->position.y, waypoint->position.z),
                                   vec3_t(pose.position.x, pose.position.y, pose.position.z));
}

void KAEP::initialize(mrs_msgs::ReferenceStamped initial_reference) {
    initial_reference.header.frame_id = "uav1/" + frame_id;
    initial_reference.header.stamp = ros::Time::now();

    ROS_INFO("[KAEP]: Flying 3 meters up");

    initial_reference.reference.position.x = pose[0];
    initial_reference.reference.position.y = pose[1];
    initial_reference.reference.position.z = pose[2] + 3;
    initial_reference.reference.heading = pose[3];
    pub_initial_reference.publish(initial_reference);
    // Max horizontal speed is 1 m/s so we wait 2 second between points
    ros::Duration(3).sleep();

    ROS_INFO("[KAEP]: Rotating 360 degrees");

    for (double i = 0.0; i <= 2.0; i = i + 0.4) {
        initial_reference.reference.position.x = pose[0];
        initial_reference.reference.position.y = pose[1];
        initial_reference.reference.position.z = pose[2] + 3;
        initial_reference.reference.heading = pose[3] + M_PI * i;
        pub_initial_reference.publish(initial_reference);
        // Max yaw rate is 2.0 rad/s so we wait 0.2*M_PI seconds between points
        ros::Duration(0.4 * M_PI).sleep();
    }

    ros::Duration(0.5).sleep();

    ROS_INFO("[KAEP]: Flying 2 meters down");

    initial_reference.reference.position.x = pose[0];
    initial_reference.reference.position.y = pose[1];
    initial_reference.reference.position.z = pose[2] + 1;
    initial_reference.reference.heading = pose[3];
    pub_initial_reference.publish(initial_reference);
    // Max horizontal speed is 1 m/s so we wait 2 second between points
    ros::Duration(2).sleep();
}

void KAEP::rotate() {
    const ros::WallTime rotate_t0 = ros::WallTime::now();
    mrs_msgs::ReferenceStamped initial_reference;
    initial_reference.header.frame_id = "uav1/" + frame_id;
    initial_reference.header.stamp = ros::Time::now();
    resetTimeline();

    // Rotate 360 degrees
    for (double i = 0.0; i <= 2.0; i = i + 0.4) {
        initial_reference.reference.position.x = pose[0];
        initial_reference.reference.position.y = pose[1];
        initial_reference.reference.position.z = pose[2];
        initial_reference.reference.heading = pose[3] + M_PI * i;
        pub_initial_reference.publish(initial_reference);
        // Max yaw rate is 2.0 rad/s so we wait 0.2*M_PI seconds between points
        ros::Duration(0.4 * M_PI).sleep();
    }
    reset_velocity = true;
    rotate_ms_ += (ros::WallTime::now() - rotate_t0).toSec() * 1000.0;
}

bool KAEP::callbackStart(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    if (!is_initialized) {
        res.success = false;
        res.message = "not initialized";
        return true;
    }

    if (!ready_to_plan_) {
        std::stringstream ss;
        ss << "not ready to plan, missing data";

        ROS_ERROR_STREAM_THROTTLE(0.5, "[KAEP]: " << ss.str());

        res.success = false;
        res.message = ss.str();
        return true;
    }

    changeState(STATE_INITIALIZE);

    res.success = true;
    res.message = "starting";
    return true;
}

bool KAEP::callbackStop(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    if (!is_initialized) {
        res.success = false;
        res.message = "not initialized";
        return true;
    }

    if (!ready_to_plan_) {
        std::stringstream ss;
        ss << "not ready to plan, missing data";

        ROS_ERROR_STREAM_THROTTLE(0.5, "[KAEP]: " << ss.str());

        res.success = false;
        res.message = ss.str();
        return true;
    }
    changeState(STATE_STOPPED);

    std::stringstream ss;
    ss << "Stopping by request";

    res.success = true;
    res.message = ss.str();
    return true;
}

void KAEP::callbackControlManagerDiag(const mrs_msgs::ControlManagerDiagnostics::ConstPtr msg) {
    if (!is_initialized) {
        return;
    }
    ROS_INFO_ONCE("[KAEP]: getting ControlManager diagnostics");
    control_manager_diag = *msg;

    // If planner stops, set velocity to zero
    if (!control_manager_diag.tracker_status.have_goal && !reset_velocity) {
        reset_velocity = true;
    }
}

void KAEP::callbackUavState(const mrs_msgs::UavState::ConstPtr msg) {
    if (!is_initialized) {
        return;
    }
    ROS_INFO_ONCE("[KAEP]: getting UavState diagnostics");
    geometry_msgs::Pose uav_pose = msg->pose;
    geometry_msgs::Twist uav_velocity = msg->velocity;
    double yaw = mrs_lib::getYaw(uav_pose);
    pose = {uav_pose.position.x, uav_pose.position.y, uav_pose.position.z, yaw};
    velocity = {uav_velocity.linear.x, uav_velocity.linear.y, uav_velocity.linear.z};
    planner_helpers::publishSpeed(pub_status, velocity, shown_speed_);
}

void KAEP::timerMain(const ros::TimerEvent& event) {
    if (!is_initialized) {
        return;
    }

    /* prerequsities //{ */

    uav_state_queue_.callAvailable(ros::WallDuration(0.0));
    const bool got_control_manager_diag = sub_control_manager_diag.hasMsg() && (ros::Time::now() - sub_control_manager_diag.lastMsgTime()).toSec() < 2.0;
    const bool got_uav_state = sub_uav_state.hasMsg() && (ros::Time::now() - sub_uav_state.lastMsgTime()).toSec() < 2.0;

    if (!got_control_manager_diag || !got_uav_state) {
        ROS_INFO_THROTTLE(1.0, "[KAEP]: waiting for data: ControlManager diag = %s, UavState = %s", got_control_manager_diag ? "TRUE" : "FALSE", got_uav_state ? "TRUE" : "FALSE");
        return;
    } else {
        ready_to_plan_ = true;
    }

    std_msgs::Bool starter;
    starter.data = true;
    pub_start.publish(starter);

    ROS_INFO_ONCE("[KAEP]: main timer spinning");

    if (!set_variables) {
        GetTransformation();
        ROS_INFO("[KAEP]: T_C_B Translation: [%f, %f, %f]", T_C_B_message.transform.translation.x, T_C_B_message.transform.translation.y, T_C_B_message.transform.translation.z);
        ROS_INFO("[KAEP]: T_C_B Rotation: [%f, %f, %f, %f]", T_C_B_message.transform.rotation.x, T_C_B_message.transform.rotation.y, T_C_B_message.transform.rotation.z, T_C_B_message.transform.rotation.w);
        set_variables = true;
    }

    switch (state_) {
        case STATE_IDLE: {
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KAEP]: tracker has goal");
            } else {
                ROS_INFO("[KAEP]: waiting for command");
            }
            break;
        }
        case STATE_WAITING_INITIALIZE: {
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KAEP]: tracker has goal");
            } else {
                ROS_INFO("[KAEP]: waiting for command");
                changeState(STATE_PLANNING);
            }
            break;
        }
        case STATE_INITIALIZE: {
            mrs_msgs::ReferenceStamped initial_reference;
            initialize(initial_reference);
            changeState(STATE_WAITING_INITIALIZE);
            break;
        }
        case STATE_PLANNING: {
            optimistic_edges_ = iteration_ < optimistic_iterations_;
            retreating_ = false;
            {
                const ros::WallTime plan_t0 = ros::WallTime::now();
                rotate_ms_ = 0.0;
                generation_time_ = ros::WallDuration(0.0);
                KinoRRTStar.resetEdgeStats();
                planStep();
                const double step_ms = (ros::WallTime::now() - plan_t0).toSec() * 1000.0;
                const long edge_states = KinoRRTStar.edgeStates();
                ROS_INFO("[KAEP]: Tree generation time %.1f ms", generation_time_.toSec() * 1000.0);
                ROS_INFO("[KAEP]: Replan planning time %.1f ms", step_ms - rotate_ms_);
                ROS_INFO("[KAEP]: Edge generation %.3f us per state (%ld states, %.1f ms)", edge_states > 0 ? KinoRRTStar.edgeTimeUs() / edge_states : 0.0, edge_states, KinoRRTStar.edgeTimeUs() / 1000.0);
            }
            clear_all_voxels();

            if (state_ != STATE_PLANNING) {
                break;
            }

            iteration_ += 1;

            if (!current_waypoint_) {
                current_waypoint_ = std::make_unique<mrs_msgs::Reference>();
            }

            // Retreat to Previous Node
            if (retreating_ && !executed_path_.empty()) {
                const Eigen::Vector4d retreat_point = executed_path_.back();

                current_waypoint_->position.x = retreat_point[0];
                current_waypoint_->position.y = retreat_point[1];
                current_waypoint_->position.z = retreat_point[2];
                current_waypoint_->heading = retreat_point[3];
                next_start.point = retreat_point;

                mrs_msgs::ReferenceStamped retreat_reference;
                retreat_reference.header.frame_id = ns + "/" + frame_id;
                retreat_reference.header.stamp = ros::Time::now();
                retreat_reference.reference = *current_waypoint_;
                resetTimeline();
                pub_reference.publish(retreat_reference.reference);
                pub_initial_reference.publish(retreat_reference);
                goto_active_ = true;

                ros::Duration(1).sleep();

                changeState(STATE_MOVING);
                break;
            }

            const double plan_done = ros::Time::now().toSec();
            const double to_root = timeline_.timeToRoot(plan_done);
            if (std::isfinite(to_root) && to_root <= 0.0 && !timeline_.holdingEnd()) {
                best_branch.clear();
                next_start = timeline_.advanceRoot(plan_done, kino_reference::kReplanLeadSec);
                ROS_WARN("[KAEP]: Plan finished %.2f s before its root; root moved along the sent reference to %.2f s ahead", to_root, timeline_.timeToRoot(plan_done));
                break;
            }

            current_waypoint_->position.x = next_best_trajectory->TrajectoryPoints.back()->point[0];
            current_waypoint_->position.y = next_best_trajectory->TrajectoryPoints.back()->point[1];
            current_waypoint_->position.z = next_best_trajectory->TrajectoryPoints.back()->point[2];
            current_waypoint_->heading = next_best_trajectory->TrajectoryPoints.back()->point[3];

            next_start = *next_best_trajectory->TrajectoryPoints.back();

            visualize_frustum(next_best_trajectory->TrajectoryPoints.back().get());
            visualize_unknown_voxels(next_best_trajectory->TrajectoryPoints.back().get());

            std::vector<Eigen::Vector4d> branch;
            std::vector<kino_rrt_star::Node> committed;
            std::vector<Eigen::Vector4d> segment_ends;
            kino_rrt_star::Trajectory* const target_trajectory = next_best_trajectory;

            while (next_best_trajectory && next_best_trajectory->parent) {
                segment_ends.push_back(next_best_trajectory->TrajectoryPoints.back()->point);
                for (int i = next_best_trajectory->TrajectoryPoints.size() - 1; i >= 0; i--) {
                    branch.push_back(next_best_trajectory->TrajectoryPoints[i]->point);
                    committed.push_back(*next_best_trajectory->TrajectoryPoints[i]);
                }
                next_best_trajectory = next_best_trajectory->parent;
            }

            std::reverse(branch.begin(), branch.end());
            std::reverse(committed.begin(), committed.end());

            // Store Flown Path
            if (executed_path_.empty() && next_best_trajectory) {
                executed_path_.push_back(next_best_trajectory->TrajectoryPoints.back()->point);
            }
            executed_path_.insert(executed_path_.end(), segment_ends.rbegin(), segment_ends.rend());

            // Trim Flown Part of Branch
            for (size_t k = 1; k < best_branch.size(); ++k) {
                if (best_branch[k].get() == target_trajectory) {
                    best_branch.erase(best_branch.begin(), best_branch.begin() + (k - 1));
                    best_branch.front()->parent = nullptr;
                    break;
                }
            }

            std::vector<const kino_rrt_star::Trajectory*> tail;
            const auto committed_end = std::find_if(best_branch.begin(), best_branch.end(), [target_trajectory](const std::unique_ptr<kino_rrt_star::Trajectory>& edge) { return edge.get() == target_trajectory; });
            if (committed_end != best_branch.end()) {
                for (auto edge = committed_end + 1; edge != best_branch.end(); ++edge) {
                    tail.push_back(edge->get());
                }
            }
            const auto esdf = voxblox_server_.getEsdfMapPtr();
            const std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> safe_tail = kino_reference::safeTail(tail, [&esdf](const Eigen::Vector3d& position, double* distance) { return esdf && esdf->getDistanceAtPosition(position, distance); }, uav_radius, optimistic_edges_);
            std::vector<const kino_rrt_star::Trajectory*> sent_tail;
            size_t tail_states = 0;
            for (const auto& edge : safe_tail) {
                sent_tail.push_back(edge.get());
                tail_states += edge->TrajectoryPoints.size();
            }

            const double send_time = ros::Time::now().toSec();
            const kino_reference::Send timed_reference = timeline_.next(send_time, branch, sent_tail);
            const auto room = [this](const Eigen::Vector4d& point) { return knownRoom(point.head<3>()); };
            const kino_rrt_star::TimedReference shifted = corrector_ ? corrector_->shift(timed_reference.reference, send_time, iteration_, room) : timed_reference.reference;
            const mrs_msgs::TrajectoryReference trajectory = kino_reference::makeTrajectory(shifted, send_time, ns + "/" + frame_id, iteration_);
            for (const auto& point : trajectory.points) {
                pub_reference.publish(point);
            }

            if (!kino_reference::send(sc_trajectory_reference, trajectory, pub_sent_trajectory, "KAEP")) {
                changeState(STATE_STOPPED);
                return;
            }
            pub_planned_states.publish(kino_reference::makePlannedStates(timed_reference, committed, ns + "/" + frame_id, iteration_));
            timeline_.sent(timed_reference, control_manager_diag.tracker_status, ros::Time::now());
            goto_global_planning = false;
            kino_reference::logSend(timed_reference, branch.size(), tail_states, "KAEP");

            changeState(STATE_MOVING);
            break;
        }
        case STATE_MOVING: {
            if (goto_active_) {
                if (!control_manager_diag.tracker_status.have_goal) {
                    goto_active_ = false;
                    changeState(STATE_PLANNING);
                }
                break;
            }
            if (!timeline_.loaded(control_manager_diag.tracker_status, ros::Time::now())) {
                break;
            }
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KAEP]: tracker has goal");
                const double now = ros::Time::now().toSec();
                ROS_INFO("[KAEP]: Time to the root: %.2f s", timeline_.timeToRoot(now));
                if (timeline_.due(now, kino_reference::kReplanLeadSec)) {
                    changeState(STATE_PLANNING);
                }
            } else {
                ROS_INFO("[KAEP]: waiting for command");
                changeState(STATE_PLANNING);
            }
            break;
        }
        case STATE_STOPPED: {
            ROS_INFO_ONCE("[KAEP]: Total Iterations: %d", iteration_);
            ROS_INFO("[KAEP]: Closing output file.");
            ROS_INFO("[KAEP]: Shutting down.");
            ros::shutdown();
            return;
        }
        default: {
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KAEP]: tracker has goal");
            } else {
                ROS_INFO("[KAEP]: waiting for command");
            }
            break;
        }
    }
}

void KAEP::changeState(const State_t new_state) {
    const State_t old_state = state_;

    if (old_state == STATE_STOPPED) {
        ROS_WARN("[KAEP]: Planning interrupted, not changing state.");
        return;
    }

    ROS_INFO("[KAEP]: changing state '%s' -> '%s'", _state_names_[old_state].c_str(), _state_names_[new_state].c_str());

    state_ = new_state;

    switch (new_state) {
        case STATE_INITIALIZE:
        case STATE_WAITING_INITIALIZE:
            publishStatus("initialization");
            break;
        case STATE_MOVING:
            publishStatus(retreating_ ? "move (backtrack)" : "move");
            break;
        case STATE_STOPPED:
            publishStatus("stopped");
            break;
        default:
            break;
    }
}

void KAEP::visualize_node(const Eigen::Vector4d& pos, double size, const std::string& ns) {
    visualization_msgs::Marker n;
    n.header.stamp = ros::Time::now();
    n.header.seq = node_id_counter_;
    n.header.frame_id = ns + "/" + frame_id;
    n.id = node_id_counter_;
    n.ns = "nodes";
    n.type = visualization_msgs::Marker::SPHERE;
    n.action = visualization_msgs::Marker::ADD;
    n.pose.position.x = pos[0];
    n.pose.position.y = pos[1];
    n.pose.position.z = pos[2];

    n.pose.orientation.x = 1;
    n.pose.orientation.y = 0;
    n.pose.orientation.z = 0;
    n.pose.orientation.w = 0;

    n.scale.x = size;
    n.scale.y = size;
    n.scale.z = size;

    n.color.r = 0.4;
    n.color.g = 0.7;
    n.color.b = 0.2;
    n.color.a = 1;

    node_id_counter_++;

    n.lifetime = ros::Duration(30.0);
    n.frame_locked = false;
    pub_markers.publish(n);
}

void KAEP::visualize_trajectory(kino_rrt_star::Trajectory* trajectory, const std::string& ns) {
    visualization_msgs::Marker trajectory_marker;
    trajectory_marker.header.stamp = ros::Time::now();
    trajectory_marker.header.frame_id = ns + "/" + frame_id;
    trajectory_marker.id = trajectory_id_counter_;
    trajectory_marker.ns = "trajectory";
    trajectory_marker.type = visualization_msgs::Marker::LINE_STRIP;
    trajectory_marker.action = visualization_msgs::Marker::ADD;

    trajectory_marker.color = planner_helpers::scoreColor(trajectory->score, best_score_);

    trajectory_marker.scale.x = planner_helpers::kTreeEdgeWidth;
    trajectory_marker.scale.y = planner_helpers::kTreeEdgeWidth;
    trajectory_marker.scale.z = planner_helpers::kTreeEdgeWidth;

    if (trajectory->parent) {
        geometry_msgs::Point start;
        start.x = trajectory->parent->TrajectoryPoints.back()->point[0];
        start.y = trajectory->parent->TrajectoryPoints.back()->point[1];
        start.z = trajectory->parent->TrajectoryPoints.back()->point[2];
        trajectory_marker.points.push_back(start);
    }
    for (const auto& node : trajectory->TrajectoryPoints) {
        geometry_msgs::Point p;
        p.x = node->point[0];
        p.y = node->point[1];
        p.z = node->point[2];
        trajectory_marker.points.push_back(p);
    }

    trajectory_marker.lifetime = ros::Duration(30.0);
    trajectory_marker.frame_locked = false;
    pub_markers.publish(trajectory_marker);

    trajectory_id_counter_++;
}

void KAEP::visualize_best_trajectory(kino_rrt_star::Trajectory* trajectory, const std::string& ns) {
    kino_rrt_star::Trajectory* currentTrajectory = trajectory;

    while (currentTrajectory->parent) {
        visualization_msgs::Marker best_trajectory_marker;
        best_trajectory_marker.header.stamp = ros::Time::now();
        best_trajectory_marker.header.seq = best_trajectory_id_counter_;
        best_trajectory_marker.header.frame_id = ns + "/" + frame_id;
        best_trajectory_marker.id = best_trajectory_id_counter_;
        best_trajectory_marker.ns = "best_trajectory";
        best_trajectory_marker.type = visualization_msgs::Marker::LINE_STRIP;
        best_trajectory_marker.action = visualization_msgs::Marker::ADD;

        best_trajectory_marker.color.r = 0.0;
        best_trajectory_marker.color.g = 0.9;
        best_trajectory_marker.color.b = 0.0;
        best_trajectory_marker.color.a = 1.0;

        best_trajectory_marker.scale.x = 0.2;
        best_trajectory_marker.scale.y = 0.2;
        best_trajectory_marker.scale.z = 0.2;

        for (const auto& node : currentTrajectory->TrajectoryPoints) {
            geometry_msgs::Point p;
            p.x = node->point[0];
            p.y = node->point[1];
            p.z = node->point[2];
            best_trajectory_marker.points.push_back(p);
        }

        best_trajectory_marker.lifetime = ros::Duration(100.0);
        best_trajectory_marker.frame_locked = false;
        pub_markers.publish(best_trajectory_marker);

        currentTrajectory = currentTrajectory->parent;
        best_trajectory_id_counter_++;
    }
}

void KAEP::visualize_frustum(kino_rrt_star::Node* position) {
    Eigen::Vector4d trajectory_point_visualize = position->point;

    visualization_msgs::Marker frustum;
    frustum.header.frame_id = ns + "/" + frame_id;
    frustum.header.stamp = ros::Time::now();
    frustum.ns = "camera_frustum";
    frustum.id = 0;
    frustum.type = visualization_msgs::Marker::LINE_LIST;
    frustum.action = visualization_msgs::Marker::ADD;

    // Line width
    frustum.scale.x = 0.02;

    frustum.color.a = 1.0;
    frustum.color.r = 1.0;
    frustum.color.g = 0.0;
    frustum.color.b = 0.0;

    std::vector<geometry_msgs::Point> points;
    segment_evaluator.visualize_frustum(trajectory_point_visualize, points);

    frustum.points = points;
    frustum.lifetime = ros::Duration(10.0);
    pub_frustum.publish(frustum);
}

void KAEP::visualize_unknown_voxels(kino_rrt_star::Node* position) {
    Eigen::Vector4d trajectory_point_visualize = position->point;

    voxblox::Pointcloud voxel_points;
    segment_evaluator.visualizeGain(trajectory_point_visualize, voxel_points);

    visualization_msgs::MarkerArray voxels_marker;
    for (size_t i = 0; i < voxel_points.size(); ++i) {
        visualization_msgs::Marker unknown_voxel;
        unknown_voxel.header.frame_id = ns + "/" + frame_id;
        unknown_voxel.header.stamp = ros::Time::now();
        unknown_voxel.ns = "unknown_voxels";
        unknown_voxel.id = i;
        unknown_voxel.type = visualization_msgs::Marker::CUBE;
        unknown_voxel.action = visualization_msgs::Marker::ADD;

        // Voxel size
        unknown_voxel.scale.x = 0.2;
        unknown_voxel.scale.y = 0.2;
        unknown_voxel.scale.z = 0.2;

        unknown_voxel.color.a = 0.5;
        unknown_voxel.color.r = 0.0;
        unknown_voxel.color.g = 1.0;
        unknown_voxel.color.b = 0.0;

        unknown_voxel.pose.position.x = voxel_points[i].x();
        unknown_voxel.pose.position.y = voxel_points[i].y();
        unknown_voxel.pose.position.z = voxel_points[i].z();
        unknown_voxel.lifetime = ros::Duration(3.0);
        voxels_marker.markers.push_back(unknown_voxel);
    }
    pub_voxels.publish(voxels_marker);
}

void KAEP::clear_node() {
    visualization_msgs::Marker clear_node;
    clear_node.header.stamp = ros::Time::now();
    clear_node.ns = "nodes";
    clear_node.id = node_id_counter_;
    clear_node.action = visualization_msgs::Marker::DELETE;
    node_id_counter_--;
    pub_markers.publish(clear_node);
}

void KAEP::clear_all_voxels() {
    visualization_msgs::Marker clear_voxels;
    clear_voxels.header.stamp = ros::Time::now();
    clear_voxels.ns = "unknown_voxels";
    clear_voxels.action = visualization_msgs::Marker::DELETEALL;
    pub_voxels.publish(clear_voxels);
}

void KAEP::clearMarkers() {
    // Clear nodes
    visualization_msgs::Marker clear_nodes;
    clear_nodes.header.stamp = ros::Time::now();
    clear_nodes.ns = "nodes";
    clear_nodes.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_nodes);

    // Clear trajectory
    visualization_msgs::Marker clear_trajectory;
    clear_trajectory.header.stamp = ros::Time::now();
    clear_trajectory.ns = "trajectory";
    clear_trajectory.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_trajectory);

    // Clear best trajectory
    visualization_msgs::Marker clear_best_trajectory;
    clear_best_trajectory.header.stamp = ros::Time::now();
    clear_best_trajectory.ns = "best_trajectory";
    clear_best_trajectory.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_best_trajectory);

    // Reset marker ID counters
    node_id_counter_ = 0;
    trajectory_id_counter_ = 0;
    best_trajectory_id_counter_ = 0;
}
