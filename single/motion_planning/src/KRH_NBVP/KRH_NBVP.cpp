#include "motion_planning/KRH_NBVP/KRH_NBVP.h"
#include "motion_planning/planner_helpers.h"

KRH_NBVP::KRH_NBVP(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private)
    : nh_(nh), nh_private_(nh_private), segment_evaluator(nh_private_), voxblox_server_(nh_, nh_private_) {
    /* Parameter loading */
    mrs_lib::ParamLoader param_loader(nh_private_, "KRH_NBVP");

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
    param_loader.loadParam("rrt/N_max", N_max);
    param_loader.loadParam("rrt/N_termination", N_termination);
    param_loader.loadParam("rrt/N_yaw_samples", num_yaw_samples);
    param_loader.loadParam("rrt/radius", radius);
    param_loader.loadParam("rrt/step_size", step_size);
    param_loader.loadParam("rrt/tolerance", tolerance);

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
    param_loader.loadParam("path/max_acceleration_iterations", max_accel_iterations);
    param_loader.loadParam("path/edge_duration", edge_duration_, kino_rrt_star::kDefaultEdgeDuration);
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

    // Get vertical FoV and setup camera
    vertical_fov = segment_evaluator.getVerticalFoV(horizontal_fov, resolution_x, resolution_y);
    segment_evaluator.setCameraModelParametersFoV(horizontal_fov, vertical_fov, min_distance, max_distance);

    // Setup Voxblox
    tsdf_map_ = voxblox_server_.getTsdfMapPtr();
    esdf_map_ = voxblox_server_.getEsdfMapPtr();
    segment_evaluator.setTsdfLayer(tsdf_map_->getTsdfLayerPtr());
    segment_evaluator.setEsdfMap(esdf_map_);

    // Setup Tf Transformer
    transformer_ = std::make_unique<mrs_lib::Transformer>("KRH_NBVP");
    transformer_->setDefaultFrame(frame_id);
    transformer_->setDefaultPrefix(ns);
    transformer_->retryLookupNewest(true);

    set_variables = false;

    // Setup Collision Avoidance
    voxblox_server_.setTraversabilityRadius(uav_radius);
    voxblox_server_.publishTraversable();

    // Get Sampling Radius
    bounded_radius = sqrt(pow(min_x - max_x, 2.0) + pow(min_y - max_y, 2.0) + pow(min_z - max_z, 2.0));

    /* Publishers */
    pub_markers = nh_private_.advertise<visualization_msgs::Marker>("visualization_marker_out", 50);
    pub_reference = nh_private_.advertise<mrs_msgs::Reference>("reference_out", 1);
    pub_start = nh_private_.advertise<std_msgs::Bool>("simulation_ready", 1);
    pub_frustum = nh_private_.advertise<visualization_msgs::Marker>("frustum_out", 10);
    pub_voxels = nh_private_.advertise<visualization_msgs::MarkerArray>("unknown_voxels_out", 10);
    pub_initial_reference = nh_private_.advertise<mrs_msgs::ReferenceStamped>("initial_reference_out", 5);
    pub_sent_trajectory = nh_private_.advertise<mrs_msgs::TrajectoryReference>("sent_trajectory_out", 10);
    pub_status = nh_private_.advertise<std_msgs::String>("status_out", 10, true);

    /* Subscribers */
    mrs_lib::SubscribeHandlerOptions shopts;
    shopts.nh                 = nh_private_;
    shopts.node_name          = "KRH_NBVP";
    shopts.no_message_timeout = mrs_lib::no_timeout;
    shopts.threadsafe         = true;
    shopts.autostart          = true;
    shopts.queue_size         = 10;
    shopts.transport_hints    = ros::TransportHints().tcpNoDelay();

    sub_control_manager_diag = mrs_lib::SubscribeHandler<mrs_msgs::ControlManagerDiagnostics>(shopts, "control_manager_diag_in", &KRH_NBVP::callbackControlManagerDiag, this);
    nh_uav_state_ = nh_private_;
    nh_uav_state_.setCallbackQueue(&uav_state_queue_);
    mrs_lib::SubscribeHandlerOptions shopts_uav_state = shopts;
    shopts_uav_state.nh = nh_uav_state_;
    sub_uav_state = mrs_lib::SubscribeHandler<mrs_msgs::UavState>(shopts_uav_state, "uav_state_in", &KRH_NBVP::callbackUavState, this);

    /* Service Servers */
    ss_start = nh_private_.advertiseService("start_in", &KRH_NBVP::callbackStart, this);
    ss_stop = nh_private_.advertiseService("stop_in", &KRH_NBVP::callbackStop, this);

    /* Service Clients */
    sc_trajectory_reference = mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>(nh_private_, "trajectory_reference_out");

    /* Timer */
    timer_main = nh_private_.createTimer(ros::Duration(1.0 / timer_main_rate), &KRH_NBVP::timerMain, this);

    replay_.load(nh_private_, [this] { return replayState(); });

    is_initialized = true;
}

planner_replay::State KRH_NBVP::replayState() const {
    planner_replay::State state;
    state.planner = "KRH_NBVP";
    state.planner_state = state_;
    state.iteration = iteration_;
    state.reset_velocity = reset_velocity;
    state.goto_active = goto_active_;
    state.retreating = retreating_;
    state.restart_from_rest = restart_from_rest_;
    state.has_waypoint = static_cast<bool>(current_waypoint_);
    if (current_waypoint_) {
        state.waypoint = {current_waypoint_->position.x, current_waypoint_->position.y, current_waypoint_->position.z, current_waypoint_->heading};
    }
    state.next_start = next_start;
    state.next_start_velocity = next_start_velocity_;
    state.next_start_heading_rate = next_start_heading_rate_;
    state.pose = pose;
    state.velocity = velocity;
    state.executed_path = executed_path_;
    state.best_branch = planner_replay::copyBranch(best_branch);
    state.timeline = timeline_.state();
    state.camera_translation = T_C_B.getPosition().cast<double>();
    const auto q = T_C_B.getRotation().toImplementation();
    state.camera_rotation_xyzw = Eigen::Vector4d(q.x(), q.y(), q.z(), q.w());
    state.tracker = control_manager_diag.tracker_status;
    return state;
}

void KRH_NBVP::startReplay(const std::string& capture_dir, double time_scale) {
    planner_replay::State state = replay_.startReplay(capture_dir, time_scale);
    state_ = static_cast<State_t>(state.planner_state);
    iteration_ = state.iteration;
    reset_velocity = state.reset_velocity;
    goto_active_ = state.goto_active;
    retreating_ = state.retreating;
    restart_from_rest_ = state.restart_from_rest;
    if (state.has_waypoint) {
        current_waypoint_ = std::make_unique<mrs_msgs::Reference>();
        current_waypoint_->position.x = state.waypoint[0];
        current_waypoint_->position.y = state.waypoint[1];
        current_waypoint_->position.z = state.waypoint[2];
        current_waypoint_->heading = state.waypoint[3];
    }
    next_start = state.next_start;
    next_start_velocity_ = state.next_start_velocity;
    next_start_heading_rate_ = state.next_start_heading_rate;
    pose = state.pose;
    velocity = state.velocity;
    executed_path_ = state.executed_path;
    best_branch = std::move(state.best_branch);
    next_best_trajectory = nullptr;
    timeline_.restore(state.timeline);
    const Eigen::Vector4d& q = state.camera_rotation_xyzw;
    T_C_B = voxblox::Transformation(voxblox::Quaternion(q[3], q[0], q[1], q[2]), state.camera_translation.cast<voxblox::FloatingPoint>());
    T_B_C = T_C_B.inverse();
    segment_evaluator.setCameraExtrinsics(T_C_B);
    set_variables = true;
    control_manager_diag.tracker_status = state.tracker;
}

double KRH_NBVP::getMapDistance(const Eigen::Vector3d& position) const {
    if (!voxblox_server_.getEsdfMapPtr()) {
        return 0.0;
    }
    double distance = 0.0;
    if (!voxblox_server_.getEsdfMapPtr()->getDistanceAtPosition(position, &distance)) {
        return 0.0;
    }
    return distance;
}

bool KRH_NBVP::isTrajectoryCollisionFree(kino_rrt_star::Trajectory* trajectory) const {
    return planner_helpers::isTrajectoryCollisionFree(voxblox_server_, trajectory, uav_radius, optimistic_edges_);
}

void KRH_NBVP::publishStatus(const std::string& mode) {
    planner_helpers::publishStatus(pub_status, "KRH-NBVP", "", mode, current_waypoint_.get());
}

void KRH_NBVP::GetTransformation() {
    // From Body Frame to Camera Frame
    auto Message_C_B = transformer_->getTransform(body_frame_id, camera_frame_id, ros::Time(0));
    if (!Message_C_B) {
        ROS_ERROR_THROTTLE(1.0, "[KRH_NBVP]: could not get transform from body frame to the camera frame!");
        return;
    }

    T_C_B_message = Message_C_B.value();
    T_B_C_message = transformer_->inverse(T_C_B_message);

    // Transform into matrix
    tf::transformMsgToKindr(T_C_B_message.transform, &T_C_B);
    tf::transformMsgToKindr(T_B_C_message.transform, &T_B_C);
    segment_evaluator.setCameraExtrinsics(T_C_B);
}

void KRH_NBVP::planStep() {
    best_score_ = 0.0;
    kino_rrt_star::Trajectory* best_trajectory = nullptr;

    double node_size = 0.2;

    std::unique_ptr<kino_rrt_star::Trajectory> Root;
    if (current_waypoint_) {
        std::unique_ptr<kino_rrt_star::Node> root_node;
        if (!reset_velocity) {
            root_node = std::make_unique<kino_rrt_star::Node>(next_start, next_start_velocity_, Eigen::Vector3d::Zero(), next_start_heading_rate_);
        } else {
            root_node = std::make_unique<kino_rrt_star::Node>(next_start, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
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

    Root->cost = 0.0;
    Root->score = 0.0;

    KinoRRTStar.clearKDTree();
    kino_rrt_star::Trajectory* root_ptr = KinoRRTStar.addKDTreeTrajectory(std::move(Root));

    if (root_ptr->score > best_score_) {
        best_score_ = root_ptr->score;
        best_trajectory = root_ptr;
    }

    clearMarkers();
    visualize_node(root_ptr->TrajectoryPoints.back()->point, 2 * node_size, ns);

    bool isFirstIteration = true;
    int j = 1;
    collision_id_counter_ = 0;
    int expanded_num_nodes = 0;
    double plan_start_ = replay_.wallNow();
    const bool moving_root = !reset_velocity && root_ptr->TrajectoryPoints.back()->velocity.norm() > 0.0;
    while (j < N_max || best_score_ <= 0.0) {
        replay_.poll(uav_state_queue_, pose, velocity);
        const bool no_edge = j == 1 && timeline_.timeToRoot(ros::Time::now().toSec()) <= 0.0;
        if (moving_root && (no_edge || timeline_.stoppedAtEnd(ros::Time::now().toSec(), velocity.norm()))) {
            ROS_WARN("[KRH_NBVP]: %s after %.1fs (tree=%d, root speed %.2f m/s, root distance %.2f m); rebuilding the tree from rest", no_edge ? "No edge from the moving root" : "UAV stopped at the sent reference end", replay_.wallNow() - plan_start_, j, root_ptr->TrajectoryPoints.back()->velocity.norm(), planner_helpers::getMapDistance(voxblox_server_, root_ptr->TrajectoryPoints.back()->point.head<3>()));
            reset_velocity = true;
            restart_from_rest_ = true;
            best_branch.clear();
            publishStatus("rebuild from rest");
            return;
        }

        // Backtrack When Stuck
        const double plan_elapsed = replay_.wallNow() - plan_start_;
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
                ROS_WARN("[KRH_NBVP]: Backtracking (%s after %.1fs, tree=%d) -> executed node %zu; root speed %.2f m/s, root distance %s%.2f m",
                         boxed_in ? "boxed-in" : "timeout", plan_elapsed, j, executed_path_.size(), root_ptr->TrajectoryPoints.back()->velocity.norm(), root_known ? "" : "unknown ", root_distance);
                best_branch.clear();
                publishStatus("backtrack");
                return;
            }
            ROS_INFO("[KRH_NBVP]: Backtrack Rotation");
            publishStatus("rotate");
            rotate();
            plan_start_ = replay_.wallNow();
            collision_id_counter_ = 0;
        }
        for (size_t i = 1; i < best_branch.size(); ++i) {
            if (isFirstIteration) {
                isFirstIteration = false;
                continue;
            }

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

            trajectory_point = new_trajectory_best->TrajectoryPoints.back()->point;

            double result_best = segment_evaluator.computeFixedGainRaycasting(trajectory_point);
            new_trajectory_best->gain = result_best;

            segment_evaluator.computeCostTwo(new_trajectory_best);
            segment_evaluator.computeScore(new_trajectory_best, lambda, lambda2);

            if (new_trajectory_best->score > best_score_) {
                best_score_ = new_trajectory_best->score;
                best_trajectory = new_trajectory_best;
            }

            ROS_INFO("[KRH_NBVP]: Best Score BB: %f", new_trajectory_best->score);

            kino_rrt_star::Trajectory* added_bb = KinoRRTStar.addKDTreeTrajectory(std::move(new_trajectory_best_owned));
            visualize_trajectory(added_bb, ns);

            ++j;
        }

        if (j >= N_max && best_score_ > 0.0) {
            break;
        }

        best_branch.clear();

        Eigen::Vector4d rand_point_yaw;
        Eigen::Vector3d rand_point;
        KinoRRTStar.computeSamplingDimensionsYaw(bounded_radius, rand_point_yaw);
        rand_point = rand_point_yaw.head(3);
        rand_point += root_ptr->TrajectoryPoints.front()->point.head(3);

        kino_rrt_star::Trajectory* nearest_trajectory = nullptr;
        KinoRRTStar.findNearestKD(rand_point, nearest_trajectory);

        int accel_iteration = 0;
        int accel_tries = 0;
        while (accel_iteration < max_accel_iterations && accel_tries < 100 * max_accel_iterations) {
            accel_tries++;
            Eigen::Vector3d accel;
            KinoRRTStar.computeAccelerationSampling(max_accel, accel);

            std::unique_ptr<kino_rrt_star::Trajectory> new_trajectory = std::make_unique<kino_rrt_star::Trajectory>();
            KinoRRTStar.steer_trajectory(nearest_trajectory, max_horizontal_velocity, max_vertical_velocity, rand_point_yaw[3], accel, max_heading_velocity, max_heading_accel, new_trajectory, edge_duration_);

            if (new_trajectory->TrajectoryPoints.back()->point[0] > max_x || new_trajectory->TrajectoryPoints.back()->point[0] < min_x || new_trajectory->TrajectoryPoints.back()->point[1] < min_y || new_trajectory->TrajectoryPoints.back()->point[1] > max_y || new_trajectory->TrajectoryPoints.back()->point[2] < min_z || new_trajectory->TrajectoryPoints.back()->point[2] > max_z) {
                new_trajectory.reset();
                collision_id_counter_++;
                break;
            }

            // Collision Check
            if (!isTrajectoryCollisionFree(new_trajectory.get())) {
                collision_id_counter_++;
                new_trajectory.reset();
                continue;
            }

            visualize_node(new_trajectory->TrajectoryPoints.back()->point, node_size, ns);
            ++accel_iteration;

            trajectory_point = new_trajectory->TrajectoryPoints.back()->point;
            double result = segment_evaluator.computeFixedGainRaycasting(trajectory_point);
            new_trajectory->gain = result;

            segment_evaluator.computeCostTwo(new_trajectory.get());
            segment_evaluator.computeScore(new_trajectory.get(), lambda, lambda2);

            if (new_trajectory->score > best_score_) {
                best_score_ = new_trajectory->score;
                best_trajectory = new_trajectory.get();
            }

            ROS_INFO("[KRH_NBVP]: Best Score: %f", new_trajectory->score);

            kino_rrt_star::Trajectory* added_traj = KinoRRTStar.addKDTreeTrajectory(std::move(new_trajectory));
            visualize_trajectory(added_traj, ns);
        }

        if (accel_iteration == 0) {
            continue;
        }

        expanded_num_nodes += accel_iteration;

        if (j > N_termination) {
            ROS_INFO("[KRH_NBVP]: KRH-NBVP Terminated");
            KinoRRTStar.clearKDTree();
            best_branch.clear();
            clearMarkers();
            best_trajectory = nullptr;
            changeState(STATE_STOPPED);
            break;
        }

        ++j;
    }

    ROS_INFO("[KRH_NBVP]: Final Best Score: %f", best_score_);
    ROS_INFO("[KRH_NBVP]: Node Iterations: %d", j);
    ROS_INFO("[KRH_NBVP]: Full Node Iterations: %d", expanded_num_nodes);

    if (best_trajectory) {
        reset_velocity = false;
        next_best_trajectory = best_trajectory;
        KinoRRTStar.copyBranchTo(best_trajectory, best_branch, next_best_trajectory);
        planner_helpers::visualize_kino_tree(pub_markers, frame_id, ns, KinoRRTStar.trajectories());
        visualize_best_trajectory(best_trajectory, ns);
    }
}

double KRH_NBVP::distance(const std::unique_ptr<mrs_msgs::Reference>& waypoint, const geometry_msgs::Pose& pose) {
    return mrs_lib::geometry::dist(vec3_t(waypoint->position.x, waypoint->position.y, waypoint->position.z),
                                   vec3_t(pose.position.x, pose.position.y, pose.position.z));
}

void KRH_NBVP::initialize(mrs_msgs::ReferenceStamped initial_reference) {
    initial_reference.header.frame_id = ns + "/" + frame_id;
    initial_reference.header.stamp = ros::Time::now();

    ROS_INFO("[KRH_NBVP]: Flying 3 meters up");

    initial_reference.reference.position.x = pose[0];
    initial_reference.reference.position.y = pose[1];
    initial_reference.reference.position.z = pose[2] + 3;
    initial_reference.reference.heading = pose[3];
    pub_initial_reference.publish(initial_reference);
    // Max horizontal speed is 1 m/s so we wait 2 second between points
    ros::Duration(3).sleep();

    ROS_INFO("[KRH_NBVP]: Rotating 360 degrees");

    for (double i = 0.0; i <= 2.0; i = i + 0.4) {
        initial_reference.reference.position.x = pose[0];
        initial_reference.reference.position.y = pose[1];
        initial_reference.reference.position.z = pose[2] + 3;
        initial_reference.reference.heading = pose[3] + M_PI * i;
        pub_initial_reference.publish(initial_reference);
        // Max yaw rate is 0.5 rad/s so we wait 0.4*M_PI seconds between points
        ros::Duration(0.4 * M_PI).sleep();
    }

    ros::Duration(0.5).sleep();

    ROS_INFO("[KRH_NBVP]: Flying 2 meters down");

    initial_reference.reference.position.x = pose[0];
    initial_reference.reference.position.y = pose[1];
    initial_reference.reference.position.z = pose[2] + 1;
    initial_reference.reference.heading = pose[3];
    pub_initial_reference.publish(initial_reference);
    // Max horizontal speed is 1 m/s so we wait 2 second between points
    ros::Duration(2).sleep();
}

void KRH_NBVP::rotate() {
    const double rotate_t0 = replay_.wallNow();
    mrs_msgs::ReferenceStamped initial_reference;
    initial_reference.header.frame_id = ns + "/" + frame_id;
    initial_reference.header.stamp = ros::Time::now();

    // Rotate 360 degrees
    for (double i = 0.0; i <= 2.0; i = i + 0.4) {
        initial_reference.reference.position.x = pose[0];
        initial_reference.reference.position.y = pose[1];
        initial_reference.reference.position.z = pose[2];
        initial_reference.reference.heading = pose[3] + M_PI * i;
        pub_initial_reference.publish(initial_reference);
        // Max yaw rate is 0.5 rad/s so we wait 0.4*M_PI seconds between points
        replay_.sleep(0.4 * M_PI);
    }
    timeline_.reset();
    reset_velocity = true;
    rotate_ms_ += (replay_.wallNow() - rotate_t0) * 1000.0;
}

bool KRH_NBVP::callbackStart(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    if (!is_initialized) {
        res.success = false;
        res.message = "not initialized";
        return true;
    }

    if (!ready_to_plan_) {
        std::stringstream ss;
        ss << "not ready to plan, missing data";

        ROS_ERROR_STREAM_THROTTLE(0.5, "[KRH_NBVP]: " << ss.str());

        res.success = false;
        res.message = ss.str();
        return true;
    }

    changeState(STATE_INITIALIZE);

    res.success = true;
    res.message = "starting";
    return true;
}

bool KRH_NBVP::callbackStop(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    if (!is_initialized) {
        res.success = false;
        res.message = "not initialized";
        return true;
    }

    if (!ready_to_plan_) {
        std::stringstream ss;
        ss << "not ready to plan, missing data";

        ROS_ERROR_STREAM_THROTTLE(0.5, "[KRH_NBVP]: " << ss.str());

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

void KRH_NBVP::callbackControlManagerDiag(const mrs_msgs::ControlManagerDiagnostics::ConstPtr msg) {
    if (!is_initialized) {
        return;
    }
    ROS_INFO_ONCE("[KRH_NBVP]: getting ControlManager diagnostics");
    control_manager_diag = *msg;

    // If planner stops, set velocity to zero
    if (!control_manager_diag.tracker_status.have_goal && !reset_velocity) {
        reset_velocity = true;
    }
}

void KRH_NBVP::callbackUavState(const mrs_msgs::UavState::ConstPtr msg) {
    if (!is_initialized) {
        return;
    }
    ROS_INFO_ONCE("[KRH_NBVP]: getting UavState diagnostics");
    geometry_msgs::Pose uav_pose = msg->pose;
    geometry_msgs::Twist uav_velocity = msg->velocity;
    double yaw = mrs_lib::getYaw(uav_pose);
    pose = {uav_pose.position.x, uav_pose.position.y, uav_pose.position.z, yaw};
    velocity = {uav_velocity.linear.x, uav_velocity.linear.y, uav_velocity.linear.z};
    planner_helpers::publishSpeed(pub_status, velocity, shown_speed_);
}

void KRH_NBVP::timerMain(const ros::TimerEvent& event) {
    if (!is_initialized) {
        return;
    }

    /* prerequsities //{ */

    uav_state_queue_.callAvailable(ros::WallDuration(0.0));
    const bool got_control_manager_diag = replay_.replaying() || (sub_control_manager_diag.hasMsg() && (ros::Time::now() - sub_control_manager_diag.lastMsgTime()).toSec() < 2.0);
    const bool got_uav_state = replay_.replaying() || (sub_uav_state.hasMsg() && (ros::Time::now() - sub_uav_state.lastMsgTime()).toSec() < 2.0);

    if (!got_control_manager_diag || !got_uav_state) {
        ROS_INFO_THROTTLE(1.0, "[KRH_NBVP]: waiting for data: ControlManagerDiag = %s, UavState = %s", got_control_manager_diag ? "TRUE" : "FALSE", got_uav_state ? "TRUE" : "FALSE");
        return;
    } else {
        ready_to_plan_ = true;
    }

    std_msgs::Bool starter;
    starter.data = true;
    pub_start.publish(starter);

    ROS_INFO_ONCE("[KRH_NBVP]: main timer spinning");

    if (!set_variables) {
        GetTransformation();
        ROS_INFO("[KRH_NBVP]: T_C_B Translation: [%f, %f, %f]", T_C_B_message.transform.translation.x, T_C_B_message.transform.translation.y, T_C_B_message.transform.translation.z);
        ROS_INFO("[KRH_NBVP]: T_C_B Rotation: [%f, %f, %f, %f]", T_C_B_message.transform.rotation.x, T_C_B_message.transform.rotation.y, T_C_B_message.transform.rotation.z, T_C_B_message.transform.rotation.w);
        set_variables = true;
    }

    switch (state_) {
        case STATE_IDLE: {
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KRH_NBVP]: tracker has goal");
            } else {
                ROS_INFO("[KRH_NBVP]: waiting for command");
            }
            break;
        }
        case STATE_WAITING_INITIALIZE: {
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KRH_NBVP]: tracker has goal");
            } else {
                ROS_INFO("[KRH_NBVP]: waiting for command");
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
                KinoRRTStar.resetEdgeStats();
                publishStatus(reset_velocity ? "plan" : "replan");
                replay_.beginReplan(voxblox_server_);
                planStep();
                if (restart_from_rest_) {
                    restart_from_rest_ = false;
                    next_start = timeline_.holdEnd().point;
                    planStep();
                }
                replay_.endReplan();
                const double step_ms = (ros::WallTime::now() - plan_t0).toSec() * 1000.0;
                const long edge_states = KinoRRTStar.edgeStates();
                ROS_INFO("[KRH_NBVP]: Replan planning time %.1f ms", step_ms - rotate_ms_);
                ROS_INFO("[KRH_NBVP]: Edge generation %.3f us per state (%ld states, %.1f ms)", edge_states > 0 ? KinoRRTStar.edgeTimeUs() / edge_states : 0.0, edge_states, KinoRRTStar.edgeTimeUs() / 1000.0);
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
                next_start = retreat_point;

                mrs_msgs::ReferenceStamped retreat_reference;
                retreat_reference.header.frame_id = ns + "/" + frame_id;
                retreat_reference.header.stamp = ros::Time::now();
                retreat_reference.reference = *current_waypoint_;
                pub_reference.publish(retreat_reference.reference);
                pub_initial_reference.publish(retreat_reference);
                timeline_.reset();
                goto_active_ = true;

                replay_.sleep(1.0);

                changeState(STATE_MOVING);
                break;
            }

            const double plan_done = ros::Time::now().toSec();
            const double to_root = timeline_.timeToRoot(plan_done);
            if (std::isfinite(to_root) && to_root <= 0.0 && !timeline_.holdingEnd()) {
                best_branch.clear();
                const kino_rrt_star::Node root = timeline_.advanceRoot(plan_done, kino_reference::kReplanLeadSec);
                ROS_WARN("[KRH_NBVP]: Plan finished %.2f s before its root; root moved along the sent reference to %.2f s ahead", to_root, timeline_.timeToRoot(plan_done));
                next_start = root.point;
                next_start_velocity_ = root.velocity;
                next_start_heading_rate_ = root.heading_rate;
                break;
            }

            current_waypoint_->position.x = next_best_trajectory->TrajectoryPoints.back()->point[0];
            current_waypoint_->position.y = next_best_trajectory->TrajectoryPoints.back()->point[1];
            current_waypoint_->position.z = next_best_trajectory->TrajectoryPoints.back()->point[2];
            current_waypoint_->heading = next_best_trajectory->TrajectoryPoints.back()->point[3];

            next_start[0] = current_waypoint_->position.x;
            next_start[1] = current_waypoint_->position.y;
            next_start[2] = current_waypoint_->position.z;
            next_start[3] = current_waypoint_->heading;

            visualize_frustum(next_best_trajectory->TrajectoryPoints.back().get());
            visualize_unknown_voxels(next_best_trajectory->TrajectoryPoints.back().get());

            // Store Flown Path
            const kino_rrt_star::Trajectory* flown_parent = next_best_trajectory->parent;
            if (executed_path_.empty()) {
                executed_path_.push_back(flown_parent ? flown_parent->TrajectoryPoints.front()->point : pose);
            }
            if (flown_parent && flown_parent->parent) {
                executed_path_.push_back(flown_parent->TrajectoryPoints.back()->point);
            }
            executed_path_.push_back(next_best_trajectory->TrajectoryPoints.back()->point);

            std::vector<Eigen::Vector4d> committed;
            std::vector<const kino_rrt_star::Trajectory*> tail;
            const auto committed_end = std::find_if(best_branch.begin(), best_branch.end(), [this](const std::unique_ptr<kino_rrt_star::Trajectory>& edge) { return edge.get() == next_best_trajectory; });
            if (committed_end == best_branch.end()) {
                for (const auto& node : next_best_trajectory->TrajectoryPoints) {
                    committed.push_back(node->point);
                }
            } else {
                for (auto edge = best_branch.begin() + 1; edge != best_branch.end(); ++edge) {
                    if (edge > committed_end) {
                        tail.push_back(edge->get());
                        continue;
                    }
                    for (const auto& node : (*edge)->TrajectoryPoints) {
                        committed.push_back(node->point);
                    }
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
            const kino_reference::Send timed_reference = timeline_.next(send_time, committed, sent_tail);
            const mrs_msgs::TrajectoryReference trajectory = kino_reference::makeTrajectory(timed_reference.reference, send_time, ns + "/" + frame_id, iteration_);
            for (const auto& point : trajectory.points) {
                pub_reference.publish(point);
            }

            if (!replay_.send(trajectory, [&] { return kino_reference::send(sc_trajectory_reference, trajectory, pub_sent_trajectory, "KRH_NBVP"); })) {
                changeState(STATE_STOPPED);
                return;
            }
            timeline_.sent(timed_reference, control_manager_diag.tracker_status, ros::Time::now());
            kino_reference::logSend(timed_reference, committed.size(), tail_states, "KRH_NBVP");
            next_start_velocity_ = next_best_trajectory->TrajectoryPoints.back()->velocity;
            next_start_heading_rate_ = next_best_trajectory->TrajectoryPoints.back()->heading_rate;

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
                ROS_INFO("[KRH_NBVP]: tracker has goal");
                const double now = ros::Time::now().toSec();
                ROS_INFO("[KRH_NBVP]: Time to the root: %.2f s", timeline_.timeToRoot(now));
                if (timeline_.due(now, kino_reference::kReplanLeadSec)) {
                    changeState(STATE_PLANNING);
                }
            } else {
                ROS_INFO("[KRH_NBVP]: waiting for command");
                changeState(STATE_PLANNING);
            }
            break;
        }
        case STATE_STOPPED: {
            ROS_INFO_ONCE("[KRH_NBVP]: Total Iterations: %d", iteration_);
            ROS_INFO("[KRH_NBVP]: Shutting down.");
            ros::shutdown();
            return;
        }
        default: {
            if (control_manager_diag.tracker_status.have_goal) {
                ROS_INFO("[KRH_NBVP]: tracker has goal");
            } else {
                ROS_INFO("[KRH_NBVP]: waiting for command");
            }
            break;
        }
    }
}

void KRH_NBVP::changeState(const State_t new_state) {
    const State_t old_state = state_;

    if (old_state == STATE_STOPPED) {
        ROS_WARN("[KRH_NBVP]: Planning interrupted, not changing state.");
        return;
    }

    ROS_INFO("[KRH_NBVP]: changing state '%s' -> '%s'", _state_names_[old_state].c_str(), _state_names_[new_state].c_str());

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

void KRH_NBVP::visualize_node(const Eigen::Vector4d& pos, double size, const std::string& ns) {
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

void KRH_NBVP::visualize_trajectory(kino_rrt_star::Trajectory* trajectory, const std::string& ns) {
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

void KRH_NBVP::visualize_best_trajectory(kino_rrt_star::Trajectory* trajectory, const std::string& ns) {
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

void KRH_NBVP::visualize_frustum(kino_rrt_star::Node* position) {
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

void KRH_NBVP::visualize_unknown_voxels(kino_rrt_star::Node* position) {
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

void KRH_NBVP::clear_node() {
    visualization_msgs::Marker clear_node;
    clear_node.header.stamp = ros::Time::now();
    clear_node.ns = "nodes";
    clear_node.id = node_id_counter_;
    clear_node.action = visualization_msgs::Marker::DELETE;
    node_id_counter_--;
    pub_markers.publish(clear_node);
}

void KRH_NBVP::clear_all_voxels() {
    visualization_msgs::Marker clear_voxels;
    clear_voxels.header.stamp = ros::Time::now();
    clear_voxels.ns = "unknown_voxels";
    clear_voxels.action = visualization_msgs::Marker::DELETEALL;
    pub_voxels.publish(clear_voxels);
}

void KRH_NBVP::clearMarkers() {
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
