#ifndef KINO_ADAPTERS_H
#define KINO_ADAPTERS_H

#include <rrt_construction/kino_rrt_star_kd.h>

#include <cmath>
#include <functional>
#include <memory>
#include <vector>

/// Adapters between the kino_checks cases and the library: the fixed model (heading law with the carried rate,
/// cylinder speed limit and c1, edge duration, re-propagation, per-state collision, reference builder). No planner
/// forces the last heading of an edge any more.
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

using DistanceFn = kino_rrt_star::DistanceFn;
using TimedReference = kino_rrt_star::TimedReference;

inline std::unique_ptr<Traj> makeRoot(const Eigen::Vector4d& point, const Eigen::Vector3d& velocity, double heading_rate) {
    return std::make_unique<Traj>(std::make_unique<Node>(point, velocity, Eigen::Vector3d::Zero(), heading_rate));
}

inline double headingRate(const Node& node) {
    return node.heading_rate;
}

inline std::unique_ptr<Traj> steerEdgeKAEP(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, double target_heading, const Limits& limits, double duration) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.v_h, accel, edge, limits.v_z, duration);
    lib.steer_trajectory_angular(parent, target_heading, limits.heading_vel, limits.heading_accel, edge.get());
    return edge;
}

inline std::unique_ptr<Traj> steerEdgeKRH(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, double target_heading, const Limits& limits, double duration) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory(parent, limits.v_h, target_heading, accel, limits.heading_vel, limits.heading_accel, edge, limits.v_z, duration);
    return edge;
}

inline std::unique_ptr<Traj> steerEdgeDefaultDuration(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, const Limits& limits) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.v_h, accel, edge);
    return edge;
}

inline bool collisionFree(const Traj* edge, const DistanceFn& distance_at, double uav_radius, bool optimistic) {
    return kino_rrt_star::isTrajectoryCollisionFree(edge, distance_at, uav_radius, optimistic);
}

inline double minTimeBound(const Eigen::Vector3d& displacement, const Limits& limits) {
    return kino_rrt_star::minTimeBound(displacement, limits.v_h, limits.v_z);
}

inline std::unique_ptr<Traj> steerEdgeForCost(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, const Limits& limits) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.v_h, accel, edge, limits.v_z);
    return edge;
}

inline std::unique_ptr<Traj> reinsert(kino_rrt_star& lib, const Traj* edge, Traj* new_parent, const Limits& limits) {
    std::unique_ptr<Traj> moved;
    lib.repropagate(edge, new_parent, limits.v_h, limits.v_z, limits.heading_vel, limits.heading_accel, moved);
    return moved;
}

inline TimedReference buildReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& new_branch) {
    return kino_rrt_star::buildReference(sent, now, new_branch);
}

inline TimedReference spliceReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& new_branch, int splice_index) {
    return kino_rrt_star::buildReference(sent, now, new_branch, splice_index);
}

inline TimedReference resampleReference(const TimedReference& reference, double t) {
    return kino_rrt_star::resampleReference(reference, t);
}

}

#endif  // KINO_ADAPTERS_H
