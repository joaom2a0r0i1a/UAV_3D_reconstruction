#include "motion_planning/KinoBench/KinoBench.h"
#include "motion_planning/kino_reference.h"

#include <mrs_lib/attitude_converter.h>
#include <rrt_construction/kino_model.h>

#include <cmath>
#include <fstream>
#include <sstream>

namespace {

constexpr double kClimbTolerance = 0.3;
constexpr int kBoxAttempts = 100;
constexpr double kGotoLoadSec = 0.5;

double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

}

KinoBench::KinoBench(const ros::NodeHandle& nh, const ros::NodeHandle& nh_private) : nh_(nh), nh_private_(nh_private) {
    mrs_lib::ParamLoader param_loader(nh_private_, "KinoBench");
    param_loader.loadParam("uav_namespace", ns_);
    param_loader.loadParam("frame_id", frame_id_);
    param_loader.loadParam("timer_main/rate", timer_main_rate_);
    double max_heading_velocity, max_heading_accel;
    param_loader.loadParam("uav_parameters/max_heading_vel", max_heading_velocity);
    param_loader.loadParam("uav_parameters/max_heading_accel", max_heading_accel);
    param_loader.loadParam("path/kino_model", kino_model_);
    param_loader.loadParam("bench/replan_time_left", replan_time_left_);
    param_loader.loadParam("bench/start/x", start_x_);
    param_loader.loadParam("bench/start/y", start_y_);
    param_loader.loadParam("bench/start/altitude", altitude_);
    param_loader.loadParam("bench/start/heading", start_heading_);
    param_loader.loadParam("bench/box/min_x", box_min_x_);
    param_loader.loadParam("bench/box/max_x", box_max_x_);
    param_loader.loadParam("bench/box/min_y", box_min_y_);
    param_loader.loadParam("bench/box/max_y", box_max_y_);
    param_loader.loadParam("bench/box/min_z", box_min_z_);
    param_loader.loadParam("bench/box/max_z", box_max_z_);
    param_loader.loadParam("bench/random_edges", random_edges_);
    param_loader.loadParam("bench/seed", seed_);
    param_loader.loadParam("bench/plan_delay_min", plan_delay_min_);
    param_loader.loadParam("bench/plan_delay_max", plan_delay_max_);
    param_loader.loadParam("bench/late_every", late_every_);
    param_loader.loadParam("bench/late_plan_delay", late_plan_delay_);
    param_loader.loadParam("bench/replay_file", replay_file_);
    std::vector<std::string> constraints;
    std::vector<double> max_velocity, max_accel, max_jerk, max_snap;
    param_loader.loadParam("bench/constraints", constraints);
    param_loader.loadParam("bench/max_velocity", max_velocity);
    param_loader.loadParam("bench/max_accel", max_accel);
    param_loader.loadParam("bench/max_jerk", max_jerk);
    param_loader.loadParam("bench/max_snap", max_snap);
    if (!param_loader.loadedSuccessfully()) {
        ROS_ERROR("[KinoBench]: could not load all parameters");
        ros::shutdown();
        return;
    }
    for (size_t i = 0; i < constraints.size(); ++i) {
        speeds_.push_back({constraints[i], {max_velocity.at(i), max_velocity.at(i), max_heading_velocity, max_heading_accel, max_accel.at(i), max_jerk.at(i), max_snap.at(i)}});
    }
    if (!replay_file_.empty() && !loadReplay()) {
        ROS_ERROR("[KinoBench]: no references in %s", replay_file_.c_str());
        ros::shutdown();
        return;
    }

    buildScript();

    pub_start_ = nh_private_.advertise<std_msgs::Bool>("simulation_ready", 1);
    pub_initial_reference_ = nh_private_.advertise<mrs_msgs::ReferenceStamped>("initial_reference_out", 5);
    pub_sent_trajectory_ = nh_private_.advertise<mrs_msgs::TrajectoryReference>("sent_trajectory_out", 10);
    pub_planned_states_ = nh_private_.advertise<mrs_msgs::MpcPredictionFullState>("planned_states_out", 10);

    mrs_lib::SubscribeHandlerOptions shopts;
    shopts.nh = nh_private_;
    shopts.node_name = "KinoBench";
    shopts.no_message_timeout = mrs_lib::no_timeout;
    shopts.threadsafe = true;
    shopts.autostart = true;
    shopts.queue_size = 10;
    shopts.transport_hints = ros::TransportHints().tcpNoDelay();
    sub_uav_state_ = mrs_lib::SubscribeHandler<mrs_msgs::UavState>(shopts, "uav_state_in", &KinoBench::callbackUavState, this);
    sub_control_manager_diag_ = mrs_lib::SubscribeHandler<mrs_msgs::ControlManagerDiagnostics>(shopts, "control_manager_diag_in", &KinoBench::callbackControlManagerDiag, this);

    ss_start_ = nh_private_.advertiseService("start_in", &KinoBench::callbackStart, this);
    ss_stop_ = nh_private_.advertiseService("stop_in", &KinoBench::callbackStop, this);
    sc_trajectory_reference_ = mrs_lib::ServiceClientHandler<mrs_msgs::TrajectoryReferenceSrv>(nh_private_, "trajectory_reference_out");
    sc_set_constraints_ = mrs_lib::ServiceClientHandler<mrs_msgs::String>(nh_private_, "set_constraints_out");

    timer_main_ = nh_private_.createTimer(ros::Duration(1.0 / timer_main_rate_), &KinoBench::timerMain, this);
    is_initialized_ = true;
    ROS_INFO("[KinoBench]: %zu edges in the script, seed %d", script_.size(), seed_);
}

bool KinoBench::loadReplay() {
    std::ifstream in(replay_file_);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream fields(line);
        ReplaySend replay;
        kino_rrt_star::TimedReference& reference = replay.send.reference;
        size_t size = 0;
        fields >> replay.offset >> reference.t0 >> replay.send.root_index >> reference.dt >> size;
        Eigen::Vector4d p;
        while (reference.points.size() < size && fields >> p[0] >> p[1] >> p[2] >> p[3]) {
            reference.points.push_back(p);
        }
        if (reference.points.empty() || reference.points.size() != size) {
            return false;
        }
        replay_.push_back(replay);
    }
    if (replay_.empty()) {
        return false;
    }
    const Eigen::Vector4d& start = replay_.front().send.reference.points.front();
    start_x_ = start[0];
    start_y_ = start[1];
    altitude_ = start[2];
    start_heading_ = start[3];
    return true;
}

void KinoBench::replayStep() {
    if (next_replay_ >= replay_.size()) {
        changeState(State::Draining);
        return;
    }
    const double now = ros::Time::now().toSec();
    if (next_replay_ == 0) {
        replay_start_ = now;
    }
    if (now - replay_start_ < replay_[next_replay_].offset) {
        return;
    }
    kino_reference::Send send = replay_[next_replay_].send;
    send.reference.t0 += replay_start_;
    const mrs_msgs::TrajectoryReference trajectory = kino_reference::makeTrajectory(send.reference, now, ns_ + "/" + frame_id_, ++iteration_);
    if (!kino_reference::send(sc_trajectory_reference_, trajectory, pub_sent_trajectory_, "KinoBench")) {
        changeState(State::Stopped);
        return;
    }
    kino_reference::logSend(send, send.root_index, send.reference.points.size() - 1 - send.root_index, "KinoBench");
    ++next_replay_;
}

void KinoBench::buildScript() {
    const double half_pi = M_PI / 2.0;
    for (size_t speed = 0; speed < speeds_.size(); ++speed) {
        auto add = [this, speed](const Eigen::Vector3d& accel_share, double heading_offset) {
            script_.push_back({speed, speeds_[speed].limits.max_acceleration * accel_share, heading_offset, false, false});
        };
        add(Eigen::Vector3d(0, 1, 0), 0.0);
        add(Eigen::Vector3d(0, -1, 0), 0.0);
        add(Eigen::Vector3d(0, 1, 0), half_pi);
        add(Eigen::Vector3d(0.7, -0.7, 0), 0.0);
        add(Eigen::Vector3d(-0.7, -0.7, 0), -half_pi);
        add(Eigen::Vector3d(0, 1, 0.4), M_PI);
        add(Eigen::Vector3d(0, 0, -0.8), 0.0);
        add(Eigen::Vector3d(0, -1, 0.4), half_pi);
        for (int i = 0; i < random_edges_; ++i) {
            script_.push_back({speed, Eigen::Vector3d::Zero(), 0.0, true, false});
        }
        script_.push_back({speed, Eigen::Vector3d::Zero(), 0.0, false, true});
    }
}

bool KinoBench::setSpeed(size_t speed) {
    const Speed& next = speeds_[speed];
    mrs_msgs::String srv;
    srv.request.value = next.constraints;
    if (!sc_set_constraints_.call(srv) || !srv.response.success) {
        ROS_ERROR("[KinoBench]: constraints %s refused: %s", next.constraints.c_str(), srv.response.message.c_str());
        return false;
    }
    lib_.setModel(kino_model_, next.limits.max_acceleration, next.limits.max_jerk, next.limits.max_snap);
    if (lib_.model().shifts_reference) {
        corrector_ = std::make_unique<kino_reference::Corrector>(nh_private_, next.limits, ns_ + "/" + frame_id_, "KinoBench");
    }
    speeds_flown_ = speed + 1;
    ROS_INFO("[KinoBench]: Speed %s start, limits %.1f m/s %.1f m/s^2", next.constraints.c_str(), next.limits.max_horizontal_velocity, next.limits.max_acceleration);
    return true;
}

bool KinoBench::insideBox(const Eigen::Vector4d& p) const {
    return p[0] >= box_min_x_ && p[0] <= box_max_x_ && p[1] >= box_min_y_ && p[1] <= box_max_y_ && p[2] >= box_min_z_ && p[2] <= box_max_z_;
}

bool KinoBench::insideBox(const kino_rrt_star::Trajectory& edge) const {
    for (const auto& node : edge.TrajectoryPoints) {
        if (!insideBox(node->point)) {
            return false;
        }
    }
    return true;
}

std::unique_ptr<kino_rrt_star::Trajectory> KinoBench::brakeEdge(kino_rrt_star::Trajectory* from, const KinoLimits& limits) {
    Eigen::Vector3d brake = kino_rrt_star::brakingAcceleration(from, kino_rrt_star::kDefaultEdgeDuration);
    auto edge = std::make_unique<kino_rrt_star::Trajectory>();
    lib_.steer_trajectory(from, limits.max_horizontal_velocity, limits.max_vertical_velocity, from->TrajectoryPoints.back()->point[3], brake, limits.max_heading_velocity, limits.max_heading_acceleration, edge);
    return edge;
}

std::unique_ptr<kino_rrt_star::Trajectory> KinoBench::steerEdge(kino_rrt_star::Trajectory* root, const EdgeCommand& command) {
    std::uniform_real_distribution<double> heading(-M_PI, M_PI);
    const Eigen::Matrix3d bench_to_world = Eigen::AngleAxisd(start_heading_, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const KinoLimits& limits = speeds_[command.speed].limits;
    if (command.brake_to_stop) {
        return brakeEdge(root, limits);
    }
    for (int attempt = 0; attempt < kBoxAttempts; ++attempt) {
        Eigen::Vector3d accel = bench_to_world * command.accel_bench_frame;
        double target = wrapAngle(start_heading_ + command.heading_offset);
        if (command.random) {
            lib_.computeAccelerationSampling(limits.max_acceleration, accel);
            target = heading(gen_);
        }
        auto edge = std::make_unique<kino_rrt_star::Trajectory>();
        lib_.steer_trajectory(root, limits.max_horizontal_velocity, limits.max_vertical_velocity, target, accel, limits.max_heading_velocity, limits.max_heading_acceleration, edge);
        if (insideBox(*edge) && insideBox(*brakeEdge(edge.get(), limits))) {
            return edge;
        }
        if (!command.random) {
            break;
        }
    }
    ROS_WARN("[KinoBench]: edge %zu leaves the bench box, braking instead", next_command_);
    return brakeEdge(root, limits);
}

void KinoBench::initialize() {
    mrs_msgs::ReferenceStamped reference;
    reference.header.frame_id = ns_ + "/" + frame_id_;
    reference.header.stamp = ros::Time::now();

    ROS_INFO("[KinoBench]: Flying 3 meters up");
    reference.reference.position.x = pose_[0];
    reference.reference.position.y = pose_[1];
    reference.reference.position.z = pose_[2] + 3;
    reference.reference.heading = pose_[3];
    pub_initial_reference_.publish(reference);
    ros::Duration(3).sleep();

    ROS_INFO("[KinoBench]: Rotating 360 degrees");
    for (double i = 0.0; i <= 2.0; i = i + 0.4) {
        reference.reference.heading = pose_[3] + M_PI * i;
        pub_initial_reference_.publish(reference);
        ros::Duration(0.4 * M_PI).sleep();
    }
    ros::Duration(0.5).sleep();

    flyToStart();
}

void KinoBench::flyToStart() {
    mrs_msgs::ReferenceStamped reference;
    reference.header.frame_id = ns_ + "/" + frame_id_;
    reference.header.stamp = ros::Time::now();
    ROS_INFO("[KinoBench]: Flying to the bench start [%.1f, %.1f, %.1f, %.2f]", start_x_, start_y_, altitude_, start_heading_);
    reference.reference.position.x = start_x_;
    reference.reference.position.y = start_y_;
    reference.reference.position.z = altitude_;
    reference.reference.heading = start_heading_;
    pub_initial_reference_.publish(reference);
}

void KinoBench::planStep() {
    if (next_command_ >= script_.size()) {
        changeState(State::Draining);
        return;
    }
    const EdgeCommand& command = script_[next_command_];
    if (command.speed >= speeds_flown_) {
        if (!setSpeed(command.speed)) {
            changeState(State::Stopped);
            return;
        }
        if (last_end_) {
            last_end_.reset();
            timeline_.reset();
            flyToStart();
            ros::Duration(kGotoLoadSec).sleep();
            changeState(State::Climb);
            return;
        }
    }
    srand(static_cast<unsigned>(seed_ + next_command_));
    gen_.seed(static_cast<unsigned>(seed_ + next_command_));
    const bool late = next_command_ % late_every_ == static_cast<size_t>(late_every_ - 1);
    const double plan_delay = late ? late_plan_delay_ : std::uniform_real_distribution<double>(plan_delay_min_, plan_delay_max_)(gen_);

    const kino_rrt_star::Node at_rest(last_end_ ? last_end_->point : Eigen::Vector4d(start_x_, start_y_, altitude_, start_heading_), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    const bool from_rest = !last_end_ || holding_;
    auto root = std::make_unique<kino_rrt_star::Trajectory>(std::make_unique<kino_rrt_star::Node>(from_rest ? at_rest : *last_end_));
    const ros::WallTime plan_t0 = ros::WallTime::now();
    lib_.resetEdgeStats();
    const std::unique_ptr<kino_rrt_star::Trajectory> edge = steerEdge(root.get(), command);
    holding_ = command.brake_to_stop;

    ros::Duration(plan_delay).sleep();
    const long edge_states = lib_.edgeStates();
    ROS_INFO("[KinoBench]: Replan planning time %.1f ms", (ros::WallTime::now() - plan_t0).toSec() * 1000.0);
    ROS_INFO("[KinoBench]: Edge generation %.3f us per state (%ld states, %.1f ms)", edge_states > 0 ? lib_.edgeTimeUs() / edge_states : 0.0, edge_states, lib_.edgeTimeUs() / 1000.0);

    std::vector<Eigen::Vector4d> branch;
    std::vector<kino_rrt_star::Node> committed;
    for (const auto& node : edge->TrajectoryPoints) {
        branch.push_back(node->point);
        committed.push_back(*node);
    }
    const double send_time = ros::Time::now().toSec();
    const kino_reference::Send reference = timeline_.next(send_time, branch);
    const auto room = [this](const Eigen::Vector4d& p) { return std::min({p[0] - box_min_x_, box_max_x_ - p[0], p[1] - box_min_y_, box_max_y_ - p[1], p[2] - box_min_z_, box_max_z_ - p[2]}); };
    ++iteration_;
    const kino_rrt_star::TimedReference shifted = corrector_ ? corrector_->shift(reference.reference, send_time, iteration_, room) : reference.reference;
    const mrs_msgs::TrajectoryReference trajectory = kino_reference::makeTrajectory(shifted, send_time, ns_ + "/" + frame_id_, iteration_);
    if (!kino_reference::send(sc_trajectory_reference_, trajectory, pub_sent_trajectory_, "KinoBench")) {
        changeState(State::Stopped);
        return;
    }
    pub_planned_states_.publish(kino_reference::makePlannedStates(reference, committed, ns_ + "/" + frame_id_, iteration_));
    timeline_.sent(reference, control_manager_diag_.tracker_status, ros::Time::now());
    last_end_ = std::make_unique<kino_rrt_star::Node>(*edge->TrajectoryPoints.back());
    const Eigen::Vector4d& end = last_end_->point;
    ++next_command_;
    ROS_INFO("[KinoBench]: Edge sent %zu/%zu end [%.2f, %.2f, %.2f, %.2f] plan delay %.2f s%s", next_command_, script_.size(), end[0], end[1], end[2], end[3], plan_delay, holding_ ? " held to the end" : "");
    changeState(State::Moving);
}

void KinoBench::changeState(State new_state) {
    if (state_ == State::Stopped) {
        return;
    }
    state_ = new_state;
}

void KinoBench::timerMain(const ros::TimerEvent& event) {
    if (!is_initialized_) {
        return;
    }
    const bool got_diag = sub_control_manager_diag_.hasMsg() && (ros::Time::now() - sub_control_manager_diag_.lastMsgTime()).toSec() < 2.0;
    const bool got_state = sub_uav_state_.hasMsg() && (ros::Time::now() - sub_uav_state_.lastMsgTime()).toSec() < 2.0;
    if (!got_diag || !got_state) {
        ROS_INFO_THROTTLE(1.0, "[KinoBench]: waiting for data: ControlManager diag = %s, UavState = %s", got_diag ? "TRUE" : "FALSE", got_state ? "TRUE" : "FALSE");
        return;
    }
    ready_to_plan_ = true;
    std_msgs::Bool starter;
    starter.data = true;
    pub_start_.publish(starter);

    const bool have_goal = control_manager_diag_.tracker_status.have_goal;
    switch (state_) {
        case State::Idle:
            break;
        case State::Initialize:
            initialize();
            changeState(State::Climb);
            break;
        case State::Climb:
            if (!have_goal && (pose_.head<3>() - Eigen::Vector3d(start_x_, start_y_, altitude_)).norm() < kClimbTolerance) {
                changeState(State::Planning);
            }
            break;
        case State::Planning:
            replay_.empty() ? planStep() : replayStep();
            break;
        case State::Moving: {
            const mrs_msgs::TrackerStatus& status = control_manager_diag_.tracker_status;
            if (!timeline_.loaded(status, ros::Time::now())) {
                break;
            }
            if (!have_goal) {
                changeState(State::Planning);
                break;
            }
            if (holding_) {
                if (!status.tracking_trajectory) {
                    changeState(State::Planning);
                }
                break;
            }
            if (kino_reference::timeLeft(status, kino_rrt_star::kDt) <= replan_time_left_) {
                changeState(State::Planning);
            }
            break;
        }
        case State::Draining:
            if (!have_goal) {
                ROS_INFO("[KinoBench]: Bench done: %zu edges at %zu speeds", next_command_, speeds_flown_);
                changeState(State::Stopped);
            }
            break;
        case State::Stopped:
            ROS_INFO("[KinoBench]: Shutting down.");
            ros::shutdown();
            break;
    }
}

bool KinoBench::callbackStart(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    if (!is_initialized_ || !ready_to_plan_) {
        res.success = false;
        res.message = "not ready to plan, missing data";
        return true;
    }
    changeState(State::Initialize);
    res.success = true;
    res.message = "starting";
    return true;
}

bool KinoBench::callbackStop(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    changeState(State::Stopped);
    res.success = true;
    res.message = "Stopping by request";
    return true;
}

void KinoBench::callbackUavState(const mrs_msgs::UavState::ConstPtr msg) {
    const double yaw = mrs_lib::AttitudeConverter(msg->pose.orientation).getYaw();
    pose_ = Eigen::Vector4d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, yaw);
}

void KinoBench::callbackControlManagerDiag(const mrs_msgs::ControlManagerDiagnostics::ConstPtr msg) {
    control_manager_diag_ = *msg;
}
