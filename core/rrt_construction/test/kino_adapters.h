#ifndef KINO_ADAPTERS_H
#define KINO_ADAPTERS_H

#include <rrt_construction/kino_rrt_star_kd.h>

#include <cmath>
#include <functional>
#include <memory>
#include <vector>

/// Adapters between the kino_checks cases and the library. This version calls the library and planner behaviour of
/// devel 5555ef4 (KAEP.cpp, KRH_NBVP.cpp), so every case is expected to FAIL on it.
namespace kino_adapters {

using Traj = kino_rrt_star::Trajectory;
using Node = kino_rrt_star::Node;

struct Limits {
    double v_h = 1.0;
    double v_z = 1.0;
    double a_max = 1.0;
    double heading_vel = 2.0;
    double heading_accel = 2.0;
};

/// Returns false when the map holds no distance at the position, else true with the distance in *distance.
using DistanceFn = std::function<bool(const Eigen::Vector3d&, double*)>;

struct TimedReference {
    double t0 = 0.0;
    double dt = 0.1;
    std::vector<Eigen::Vector4d> points;
};

inline std::unique_ptr<Traj> makeRoot(const Eigen::Vector4d& point, const Eigen::Vector3d& velocity, double heading_rate) {
    (void)heading_rate;
    return std::make_unique<Traj>(std::make_unique<Node>(point, velocity, Eigen::Vector3d::Zero()));
}

inline double headingRate(const Node& node) {
    (void)node;
    return 0.0;
}

inline std::unique_ptr<Traj> steerEdgeKAEP(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, double target_heading, const Limits& limits, double duration) {
    (void)duration;
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.v_h, accel, edge);
    edge->TrajectoryPoints.back()->point[3] = target_heading;
    lib.steer_trajectory_angular(parent, target_heading, limits.heading_vel, limits.heading_accel, edge.get());
    edge->TrajectoryPoints.back()->point[3] = target_heading;
    return edge;
}

inline std::unique_ptr<Traj> steerEdgeKRH(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, double target_heading, const Limits& limits, double duration) {
    (void)duration;
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory(parent, limits.v_h, target_heading, accel, limits.heading_vel, limits.heading_accel, edge);
    edge->TrajectoryPoints.back()->point[3] = target_heading;
    return edge;
}

inline std::unique_ptr<Traj> steerEdgeDefaultDuration(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, const Limits& limits) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.v_h, accel, edge);
    return edge;
}

inline bool collisionFree(const Traj* edge, const DistanceFn& distance_at, double uav_radius, bool optimistic) {
    (void)optimistic;
    double distance = 0.0;
    if (!distance_at(edge->TrajectoryPoints.back()->point.head<3>(), &distance)) {
        distance = 0.0;
    }
    return distance >= uav_radius;
}

inline double minTimeBound(const Eigen::Vector3d& displacement, const Limits& limits) {
    return displacement.norm() / std::sqrt(2.0 * limits.v_h * limits.v_h);
}

inline std::unique_ptr<Traj> steerEdgeForCost(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, const Limits& limits) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.v_h, accel, edge);
    return edge;
}

inline std::unique_ptr<Traj> reinsert(kino_rrt_star& lib, const Traj* edge, Traj* new_parent, const Limits& limits) {
    (void)lib;
    (void)limits;
    std::unique_ptr<Traj> copy = edge->clone();
    copy->parent = new_parent;
    return copy;
}

inline TimedReference buildReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& new_branch) {
    TimedReference reference;
    reference.t0 = now;
    reference.dt = sent.dt;
    reference.points = new_branch;
    return reference;
}

}

#endif  // KINO_ADAPTERS_H
