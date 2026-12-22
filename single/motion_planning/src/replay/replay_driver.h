#ifndef REPLAY_DRIVER_H
#define REPLAY_DRIVER_H

#include <ros/ros.h>
#include <boost/make_shared.hpp>
#include <mrs_msgs/ControlManagerDiagnostics.h>
#include <mrs_msgs/TrajectoryReference.h>
#include <mrs_msgs/UavState.h>

#include <Eigen/Core>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

namespace replay_driver {

constexpr int kMaxTicks = 200000;

struct Args {
    std::string capture;
    std::string out;
    double time_scale = 1.0;
    double start_delay = 0.0;
    int extra_replans = 2;
};

class Tracker {
  public:
    void load(double t0, double dt, const std::vector<Eigen::Vector4d>& points) {
        t0_ = t0;
        dt_ = dt;
        points_ = points;
    }

    void state(double now, Eigen::Vector4d& pose, Eigen::Vector3d& velocity, mrs_msgs::TrackerStatus& status) const {
        velocity.setZero();
        status.have_goal = false;
        status.tracking_trajectory = false;
        if (points_.empty()) {
            return;
        }
        const int n = static_cast<int>(points_.size());
        const double s = std::max(0.0, (now - t0_) / dt_);
        const int i = std::min(n - 1, static_cast<int>(std::floor(s)));
        pose = points_[i];
        if (i < n - 1) {
            const double frac = s - i;
            const Eigen::Vector4d& next = points_[i + 1];
            pose.head<3>() += frac * (next.head<3>() - points_[i].head<3>());
            pose[3] += frac * std::atan2(std::sin(next[3] - points_[i][3]), std::cos(next[3] - points_[i][3]));
            velocity = (next.head<3>() - points_[i].head<3>()) / dt_;
        }
        status.have_goal = i < n - 1;
        status.tracking_trajectory = status.have_goal;
        status.trajectory_length = n;
        status.trajectory_idx = i;
    }

  private:
    double t0_ = 0.0;
    double dt_ = 0.1;
    std::vector<Eigen::Vector4d> points_;
};

inline Args parseArgs(int argc, char** argv) {
    Args args;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string key = argv[i];
        const std::string value = argv[i + 1];
        if (key == "--capture") {
            args.capture = value;
        } else if (key == "--out") {
            args.out = value;
        } else if (key == "--scale") {
            args.time_scale = std::stod(value);
        } else if (key == "--delay") {
            args.start_delay = std::stod(value);
        } else if (key == "--extra") {
            args.extra_replans = std::stoi(value);
        }
    }
    return args;
}

inline void writeReference(std::ostream& out, const std::string& tag, double now, double t0, double dt, const std::vector<Eigen::Vector4d>& points) {
    out << std::setprecision(17) << tag << " " << now << " " << t0 << " " << dt << " " << points.size();
    for (const Eigen::Vector4d& p : points) {
        out << " " << p[0] << " " << p[1] << " " << p[2] << " " << p[3];
    }
    out << "\n";
}

inline std::vector<Eigen::Vector4d> referencePoints(const mrs_msgs::TrajectoryReference& trajectory) {
    std::vector<Eigen::Vector4d> points;
    for (const auto& p : trajectory.points) {
        points.emplace_back(p.position.x, p.position.y, p.position.z, p.heading);
    }
    return points;
}

template <class Planner>
int run(int argc, char** argv, const std::string& node_name, int planning_state, int stopped_state) {
    ros::init(argc, argv, node_name, ros::init_options::NoSigintHandler);
    const Args args = parseArgs(argc, argv);
    if (args.capture.empty() || args.out.empty()) {
        std::cerr << "usage: " << argv[0] << " --capture DIR --out FILE [--scale S] [--delay SEC] [--extra N]" << std::endl;
        return 2;
    }
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");
    double rate = 10.0;
    nh_private.param("timer_main/rate", rate, 10.0);

    Planner planner(nh, nh_private);
    planner.startReplay(args.capture, args.time_scale);
    if (planner.replay().slotCount() == 0) {
        std::cerr << "no slots in " << args.capture << std::endl;
        return 2;
    }
    const auto restored = planner.replayState();
    Tracker tracker;
    tracker.load(restored.timeline.sent.t0, restored.timeline.sent.dt, restored.timeline.sent.points);

    std::ofstream out(args.out);
    writeReference(out, "initial", ros::Time::now().toSec(), restored.timeline.sent.t0, restored.timeline.sent.dt, restored.timeline.sent.points);
    ros::Time::setNow(ros::Time(ros::Time::now().toSec() + args.start_delay));
    size_t sends_seen = 0;
    Eigen::Vector4d pose = restored.pose;
    Eigen::Vector3d velocity = restored.velocity;
    for (int tick = 0; tick < kMaxTicks && ros::ok(); ++tick) {
        const double now = ros::Time::now().toSec();
        mrs_msgs::ControlManagerDiagnostics diag;
        tracker.state(now, pose, velocity, diag.tracker_status);
        mrs_msgs::UavState uav_state;
        uav_state.header.stamp = ros::Time(now);
        uav_state.pose.position.x = pose[0];
        uav_state.pose.position.y = pose[1];
        uav_state.pose.position.z = pose[2];
        uav_state.pose.orientation.z = std::sin(pose[3] / 2.0);
        uav_state.pose.orientation.w = std::cos(pose[3] / 2.0);
        uav_state.velocity.linear.x = velocity[0];
        uav_state.velocity.linear.y = velocity[1];
        uav_state.velocity.linear.z = velocity[2];
        planner.callbackUavState(boost::make_shared<const mrs_msgs::UavState>(uav_state));
        planner.callbackControlManagerDiag(boost::make_shared<const mrs_msgs::ControlManagerDiagnostics>(diag));

        planner.timerMain(ros::TimerEvent());

        const auto& sent = planner.replay().sentTrajectories();
        for (; sends_seen < sent.size(); ++sends_seen) {
            const std::vector<Eigen::Vector4d> points = referencePoints(sent[sends_seen]);
            writeReference(out, "send", ros::Time::now().toSec(), sent[sends_seen].header.stamp.toSec(), sent[sends_seen].dt, points);
            tracker.load(sent[sends_seen].header.stamp.toSec(), sent[sends_seen].dt, points);
        }
        if (static_cast<int>(planner.state()) == stopped_state) {
            out << "stopped " << std::setprecision(17) << ros::Time::now().toSec() << "\n";
            break;
        }
        const bool past_slots = planner.replay().replansBegun() >= planner.replay().slotCount() + static_cast<size_t>(args.extra_replans);
        if (past_slots && static_cast<int>(planner.state()) != planning_state) {
            break;
        }
        ros::Time::setNow(ros::Time(ros::Time::now().toSec() + 1.0 / rate));
    }
    out << "end " << std::setprecision(17) << ros::Time::now().toSec() << " replans " << planner.replay().replansBegun() << "\n";
    return 0;
}

}

#endif
