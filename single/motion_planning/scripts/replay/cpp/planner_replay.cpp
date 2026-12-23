#include "planner_replay.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>

namespace fs = std::filesystem;

namespace planner_replay {

namespace {

constexpr double kIdlePollSec = 1e-3;
constexpr double kUntapedGrowth = 2e-3;
constexpr unsigned kContinuationSeed = 1000003u;

void writeNode(std::ostream& out, const kino_rrt_star::Node& node) {
    out << node.point.transpose() << " " << node.velocity.transpose() << " " << node.acceleration.transpose() << " " << node.heading_rate;
}

kino_rrt_star::Node readNode(std::istream& in) {
    Eigen::Vector4d point;
    Eigen::Vector3d velocity, acceleration;
    double heading_rate = 0.0;
    in >> point[0] >> point[1] >> point[2] >> point[3] >> velocity[0] >> velocity[1] >> velocity[2] >> acceleration[0] >> acceleration[1] >> acceleration[2] >> heading_rate;
    return kino_rrt_star::Node(point, velocity, acceleration, heading_rate);
}

template <int N>
Eigen::Matrix<double, N, 1> readVector(std::istream& in) {
    Eigen::Matrix<double, N, 1> v;
    for (int i = 0; i < N; ++i) {
        in >> v[i];
    }
    return v;
}

std::string timeStamp() {
    const std::time_t now = std::time(nullptr);
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", std::localtime(&now));
    return buffer;
}

}

std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> copyBranch(const std::vector<std::unique_ptr<kino_rrt_star::Trajectory>>& branch) {
    std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> copy;
    kino_rrt_star::Trajectory* parent = nullptr;
    for (const auto& edge : branch) {
        std::unique_ptr<kino_rrt_star::Trajectory> clone = edge->clone();
        clone->parent = parent;
        clone->children.clear();
        copy.push_back(std::move(clone));
        parent = copy.back().get();
    }
    return copy;
}

void writeState(std::ostream& out, const State& state) {
    out << std::setprecision(17);
    out << "planner " << state.planner << "\n";
    out << "planner_state " << state.planner_state << "\n";
    out << "iteration " << state.iteration << "\n";
    out << "reset_velocity " << state.reset_velocity << "\n";
    out << "goto_global " << state.goto_global << "\n";
    out << "goto_active " << state.goto_active << "\n";
    out << "retreating " << state.retreating << "\n";
    out << "restart_from_rest " << state.restart_from_rest << "\n";
    out << "g_zero " << state.g_zero << "\n";
    out << "waypoint " << state.has_waypoint << " " << state.waypoint.transpose() << "\n";
    out << "next_start " << state.next_start.transpose() << "\n";
    out << "next_start_velocity " << state.next_start_velocity.transpose() << "\n";
    out << "next_start_heading_rate " << state.next_start_heading_rate << "\n";
    out << "pose " << state.pose.transpose() << "\n";
    out << "velocity " << state.velocity.transpose() << "\n";
    for (const Eigen::Vector4d& p : state.executed_path) {
        out << "executed " << p.transpose() << "\n";
    }
    for (const auto& edge : state.best_branch) {
        out << "edge " << edge->cost << " " << edge->gain << " " << edge->score << " " << edge->cost1 << " " << edge->cost2 << " " << edge->target_heading << "\n";
        for (const auto& node : edge->TrajectoryPoints) {
            out << "node ";
            writeNode(out, *node);
            out << "\n";
        }
    }
    const kino_reference::TimelineState& t = state.timeline;
    out << "timeline " << t.sent.t0 << " " << t.sent.dt << " " << t.root_index << " " << t.holding_end << " " << t.sent_length << " " << t.sent_index << " " << t.sent_at << "\n";
    for (const Eigen::Vector4d& p : t.sent.points) {
        out << "timeline_point " << p.transpose() << "\n";
    }
    for (const kino_reference::TailEnd& end : t.tail_ends) {
        out << "tail_end " << end.index << " ";
        writeNode(out, end.node);
        out << "\n";
    }
    out << "camera " << state.camera_translation.transpose() << " " << state.camera_rotation_xyzw.transpose() << "\n";
    out << "tracker " << static_cast<int>(state.tracker.have_goal) << " " << static_cast<int>(state.tracker.tracking_trajectory) << " " << state.tracker.trajectory_length << " " << state.tracker.trajectory_idx << "\n";
}

State readState(std::istream& in) {
    State state;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string key;
        ls >> key;
        if (key == "planner") {
            ls >> state.planner;
        } else if (key == "planner_state") {
            ls >> state.planner_state;
        } else if (key == "iteration") {
            ls >> state.iteration;
        } else if (key == "reset_velocity") {
            ls >> state.reset_velocity;
        } else if (key == "goto_global") {
            ls >> state.goto_global;
        } else if (key == "goto_active") {
            ls >> state.goto_active;
        } else if (key == "retreating") {
            ls >> state.retreating;
        } else if (key == "restart_from_rest") {
            ls >> state.restart_from_rest;
        } else if (key == "g_zero") {
            ls >> state.g_zero;
        } else if (key == "waypoint") {
            ls >> state.has_waypoint;
            state.waypoint = readVector<4>(ls);
        } else if (key == "next_start") {
            state.next_start = readVector<4>(ls);
        } else if (key == "next_start_velocity") {
            state.next_start_velocity = readVector<3>(ls);
        } else if (key == "next_start_heading_rate") {
            ls >> state.next_start_heading_rate;
        } else if (key == "pose") {
            state.pose = readVector<4>(ls);
        } else if (key == "velocity") {
            state.velocity = readVector<3>(ls);
        } else if (key == "executed") {
            state.executed_path.push_back(readVector<4>(ls));
        } else if (key == "edge") {
            auto edge = std::make_unique<kino_rrt_star::Trajectory>();
            ls >> edge->cost >> edge->gain >> edge->score >> edge->cost1 >> edge->cost2 >> edge->target_heading;
            edge->parent = state.best_branch.empty() ? nullptr : state.best_branch.back().get();
            state.best_branch.push_back(std::move(edge));
        } else if (key == "node" && !state.best_branch.empty()) {
            kino_rrt_star::Trajectory& edge = *state.best_branch.back();
            edge.TrajectoryPoints.push_back(std::make_unique<kino_rrt_star::Node>(readNode(ls)));
            edge.target_accel = edge.TrajectoryPoints.front()->acceleration;
        } else if (key == "timeline") {
            kino_reference::TimelineState& t = state.timeline;
            ls >> t.sent.t0 >> t.sent.dt >> t.root_index >> t.holding_end >> t.sent_length >> t.sent_index >> t.sent_at;
        } else if (key == "timeline_point") {
            state.timeline.sent.points.push_back(readVector<4>(ls));
        } else if (key == "tail_end") {
            int index = 0;
            ls >> index;
            state.timeline.tail_ends.push_back({index, readNode(ls)});
        } else if (key == "camera") {
            state.camera_translation = readVector<3>(ls);
            state.camera_rotation_xyzw = readVector<4>(ls);
        } else if (key == "tracker") {
            int have_goal = 0, tracking = 0;
            ls >> have_goal >> tracking >> state.tracker.trajectory_length >> state.tracker.trajectory_idx;
            state.tracker.have_goal = have_goal;
            state.tracker.tracking_trajectory = tracking;
        }
    }
    return state;
}

void writeTape(std::ostream& out, const Tape& tape) {
    out << std::setprecision(17);
    out << "seed " << tape.seed << "\n";
    for (const Poll& p : tape.polls) {
        out << "poll " << p.wall << " " << p.sim << " " << p.pose.transpose() << " " << p.velocity.transpose() << "\n";
    }
    for (const auto& reply : tape.frontiers) {
        out << "frontiers " << reply.size();
        for (const Eigen::Vector3d& f : reply) {
            out << " " << f.transpose();
        }
        out << "\n";
    }
}

Tape readTape(std::istream& in) {
    Tape tape;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string key;
        ls >> key;
        if (key == "seed") {
            ls >> tape.seed;
        } else if (key == "poll") {
            Poll p;
            ls >> p.wall >> p.sim;
            p.pose = readVector<4>(ls);
            p.velocity = readVector<3>(ls);
            tape.polls.push_back(p);
        } else if (key == "frontiers") {
            size_t n = 0;
            ls >> n;
            std::vector<Eigen::Vector3d> reply;
            for (size_t i = 0; i < n; ++i) {
                reply.push_back(readVector<3>(ls));
            }
            tape.frontiers.push_back(reply);
        }
    }
    return tape;
}

int followReference(const kino_rrt_star::TimedReference& reference, double now, Eigen::Vector4d& pose, Eigen::Vector3d& velocity) {
    const std::vector<Eigen::Vector4d>& points = reference.points;
    velocity.setZero();
    if (points.empty()) {
        return 0;
    }
    const int last = static_cast<int>(points.size()) - 1;
    const double s = std::max(0.0, (now - reference.t0) / reference.dt);
    const int i = static_cast<int>(std::min(static_cast<double>(last), std::floor(s)));
    pose = points[i];
    if (i < last) {
        const double frac = s - i;
        const Eigen::Vector4d& next = points[i + 1];
        pose.head<3>() += frac * (next.head<3>() - points[i].head<3>());
        pose[3] += frac * std::atan2(std::sin(next[3] - points[i][3]), std::cos(next[3] - points[i][3]));
        velocity = (next.head<3>() - points[i].head<3>()) / reference.dt;
    }
    return i;
}

void Session::load(ros::NodeHandle& nh_private, const StateFn& state_fn) {
    state_fn_ = state_fn;
    bool capture = false;
    nh_private.param("replay/capture", capture, false);
    if (!capture) {
        return;
    }
    std::string root;
    if (!nh_private.getParam("replay/capture_dir", root)) {
        ROS_ERROR("[planner_replay]: replay/capture is set but replay/capture_dir is missing; capture off");
        return;
    }
    nh_private.param("replay/capture_after", capture_after_, 300.0);
    nh_private.param("replay/ring", ring_, 5);
    nh_private.param("replay/freeze_every", freeze_every_, 60.0);
    capture_dir_ = (fs::path(root) / timeStamp()).string();
    fs::create_directories(fs::path(capture_dir_) / "ring");
    ss_freeze_ = nh_private.advertiseService("replay_freeze", &Session::callbackFreeze, this);
    mode_ = Mode::kCapture;
}

bool Session::replaying() const {
    return mode_ == Mode::kReplay;
}

double Session::wallNow() const {
    return mode_ == Mode::kReplay ? wall_ : ros::WallTime::now().toSec();
}

void Session::setSim(double t) {
    ros::Time::setNow(ros::Time(t));
}

void Session::poll(ros::CallbackQueue& queue, Eigen::Vector4d& pose, Eigen::Vector3d& velocity) {
    if (mode_ != Mode::kReplay) {
        queue.callAvailable(ros::WallDuration(0.0));
    }
    poll(pose, velocity);
}

void Session::poll(Eigen::Vector4d& pose, Eigen::Vector3d& velocity) {
    if (mode_ != Mode::kReplay) {
        if (recording_) {
            tape_.polls.push_back({ros::WallTime::now().toSec() - plan_wall0_, ros::Time::now().toSec() - plan_sim0_, pose, velocity});
        }
        return;
    }
    const std::vector<Poll>& polls = replay_tape_.polls;
    if (poll_cursor_ < polls.size()) {
        const Poll& p = polls[poll_cursor_++];
        wall_ = plan_wall0_ + p.wall * time_scale_;
        setSim(plan_sim0_ + p.sim * time_scale_);
        pose = p.pose;
        velocity = p.velocity;
        return;
    }
    double step = kIdlePollSec;
    if (polls.size() >= 2) {
        step = std::max(kIdlePollSec, polls.back().wall - polls[polls.size() - 2].wall);
    }
    step = std::max(step * time_scale_, kUntapedGrowth * (wall_ - plan_wall0_));
    wall_ += step;
    const double now = ros::Time::now().toSec() + step;
    setSim(now);
    followReference(state_fn_().timeline.sent, now, pose, velocity);
}

void Session::sleep(double seconds) {
    if (mode_ != Mode::kReplay) {
        ros::Duration(seconds).sleep();
        return;
    }
    wall_ += seconds;
    setSim(ros::Time::now().toSec() + seconds);
}

std::vector<Eigen::Vector3d> Session::frontiers(const std::function<std::vector<Eigen::Vector3d>()>& call) {
    if (mode_ != Mode::kReplay) {
        std::vector<Eigen::Vector3d> reply = call();
        if (recording_) {
            tape_.frontiers.push_back(reply);
        }
        return reply;
    }
    const auto& replies = replay_tape_.frontiers;
    if (replies.empty()) {
        return {};
    }
    return replies[std::min(frontier_cursor_++, replies.size() - 1)];
}

bool Session::send(const mrs_msgs::TrajectoryReference& trajectory, const std::function<bool()>& call) {
    if (mode_ != Mode::kReplay) {
        return call();
    }
    sent_.push_back(trajectory);
    return true;
}

void Session::beginReplan(voxblox::EsdfServer& server) {
    poll_cursor_ = 0;
    frontier_cursor_ = 0;
    if (mode_ == Mode::kReplay) {
        if (next_slot_ < slots_.size()) {
            const Slot& slot = slots_[next_slot_];
            server.loadMap((fs::path(slot.dir) / "map.vxblx").string());
            replay_tape_ = slot.tape;
        } else {
            replay_tape_ = Tape();
            replay_tape_.seed = kContinuationSeed * static_cast<unsigned>(next_slot_ + 1);
        }
        ++next_slot_;
        kino_rrt_star::seedSampling(replay_tape_.seed);
        plan_wall0_ = wall_;
        plan_sim0_ = ros::Time::now().toSec();
        return;
    }
    if (mode_ != Mode::kCapture) {
        return;
    }
    const unsigned seed = std::random_device()();
    kino_rrt_star::seedSampling(seed);
    const double sim_now = ros::Time::now().toSec();
    if (!first_replan_sim_) {
        first_replan_sim_ = sim_now;
        next_freeze_sim_ = sim_now + capture_after_ + freeze_every_;
        std::ofstream first((fs::path(capture_dir_) / "first_sim.txt").string());
        first << std::setprecision(17) << sim_now << "\n";
        ROS_INFO("[planner_replay]: capturing into %s after %.0f s, ring %d, freeze every %.0f s", capture_dir_.c_str(), capture_after_, ring_, freeze_every_);
    }
    if (sim_now - *first_replan_sim_ < capture_after_) {
        return;
    }
    slot_dir_ = (fs::path(capture_dir_) / "ring" / std::to_string(replans_ % ring_)).string();
    fs::remove_all(slot_dir_);
    fs::create_directories(slot_dir_);
    {
        std::ofstream out((fs::path(slot_dir_) / "state.txt").string());
        writeState(out, state_fn_());
    }
    server.saveMap((fs::path(slot_dir_) / "map.vxblx").string());
    {
        std::ofstream meta((fs::path(slot_dir_) / "meta.txt").string());
        meta << std::setprecision(17) << "replan " << replans_ << "\nsim " << sim_now << "\n";
    }
    ++replans_;
    tape_ = Tape();
    tape_.seed = seed;
    plan_wall0_ = ros::WallTime::now().toSec();
    plan_sim0_ = sim_now;
    recording_ = true;
}

void Session::endReplan() {
    if (mode_ == Mode::kReplay || !recording_) {
        return;
    }
    {
        std::ofstream out((fs::path(slot_dir_) / "tape.txt").string());
        writeTape(out, tape_);
    }
    recording_ = false;
    if (ros::Time::now().toSec() >= next_freeze_sim_) {
        freeze();
        next_freeze_sim_ = ros::Time::now().toSec() + freeze_every_;
    }
}

bool Session::callbackFreeze(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
    if (mode_ != Mode::kCapture) {
        res.success = false;
        res.message = "not capturing";
        return true;
    }
    freeze();
    res.success = true;
    res.message = "frozen";
    return true;
}

void Session::freeze() {
    std::ostringstream name;
    name << "freeze_" << std::setw(3) << std::setfill('0') << freezes_++ << "_sim" << static_cast<long>(ros::Time::now().toSec());
    const fs::path target = fs::path(capture_dir_) / name.str();
    int slots = 0;
    for (const auto& entry : fs::directory_iterator(fs::path(capture_dir_) / "ring")) {
        if (!fs::exists(entry.path() / "tape.txt")) {
            continue;
        }
        std::ifstream meta((entry.path() / "meta.txt").string());
        std::string key;
        int replan = 0;
        meta >> key >> replan;
        std::ostringstream slot;
        slot << "slot_" << std::setw(6) << std::setfill('0') << replan;
        fs::create_directories(target / slot.str());
        fs::copy(entry.path(), target / slot.str(), fs::copy_options::recursive | fs::copy_options::overwrite_existing);
        ++slots;
    }
    ROS_INFO("[planner_replay]: froze %d replans into %s", slots, target.c_str());
}

State Session::startReplay(const std::string& capture_dir, double time_scale) {
    mode_ = Mode::kReplay;
    time_scale_ = time_scale;
    std::vector<std::string> dirs;
    for (const auto& entry : fs::directory_iterator(capture_dir)) {
        if (entry.path().filename().string().rfind("slot_", 0) == 0) {
            dirs.push_back(entry.path().string());
        }
    }
    std::sort(dirs.begin(), dirs.end());
    for (const std::string& dir : dirs) {
        std::ifstream in((fs::path(dir) / "tape.txt").string());
        slots_.push_back({dir, readTape(in)});
    }
    if (slots_.empty()) {
        return State();
    }
    std::ifstream in((fs::path(slots_.front().dir) / "state.txt").string());
    State state = readState(in);
    std::ifstream meta((fs::path(slots_.front().dir) / "meta.txt").string());
    std::string key;
    double replan = 0.0, sim = 0.0;
    meta >> key >> replan >> key >> sim;
    setSim(sim);
    return state;
}

size_t Session::replansBegun() const {
    return next_slot_;
}

size_t Session::slotCount() const {
    return slots_.size();
}

const std::vector<mrs_msgs::TrajectoryReference>& Session::sentTrajectories() const {
    return sent_;
}

}
