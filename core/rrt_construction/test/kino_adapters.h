#ifndef KINO_ADAPTERS_H
#define KINO_ADAPTERS_H

#include <rrt_construction/kino_model.h>
#include <rrt_construction/kino_rrt_star_kd.h>

#include <cmath>
#include <functional>
#include <memory>
#include <vector>

namespace kino_adapters {

using Traj = kino_rrt_star::Trajectory;
using Node = kino_rrt_star::Node;

struct Limits {
    double max_horizontal_velocity = 1.0;
    double max_vertical_velocity = 1.0;
    double a_max = 1.0;
    double heading_vel = 2.0;
    double heading_accel = 2.0;
    double max_jerk = 20.0;
    double max_snap = 20.0;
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
    lib.steer_trajectory_linear(parent, limits.max_horizontal_velocity, limits.max_vertical_velocity, accel, edge, duration);
    lib.steer_trajectory_angular(parent, target_heading, limits.heading_vel, limits.heading_accel, edge.get());
    return edge;
}

inline std::unique_ptr<Traj> steerEdgeKRH(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, double target_heading, const Limits& limits, double duration) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory(parent, limits.max_horizontal_velocity, limits.max_vertical_velocity, target_heading, accel, limits.heading_vel, limits.heading_accel, edge, duration);
    return edge;
}

inline std::unique_ptr<Traj> steerEdgeDefaultDuration(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, const Limits& limits) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.max_horizontal_velocity, limits.max_vertical_velocity, accel, edge);
    return edge;
}

inline bool collisionFree(const Traj* edge, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges) {
    return kino_rrt_star::areStatesCollisionFree(edge, distance_at, uav_radius, optimistic_edges);
}

inline double minTimeBound(const Eigen::Vector3d& displacement, const Limits& limits) {
    return kino_rrt_star::minTimeBound(displacement, limits.max_horizontal_velocity, limits.max_vertical_velocity);
}

inline std::unique_ptr<Traj> steerEdgeForCost(kino_rrt_star& lib, Traj* parent, Eigen::Vector3d accel, const Limits& limits) {
    auto edge = std::make_unique<Traj>();
    lib.steer_trajectory_linear(parent, limits.max_horizontal_velocity, limits.max_vertical_velocity, accel, edge);
    return edge;
}

inline std::unique_ptr<Traj> reinsert(kino_rrt_star& lib, const Traj* edge, Traj* new_parent, const Limits& limits) {
    std::unique_ptr<Traj> moved;
    lib.repropagate(edge, new_parent, limits.max_horizontal_velocity, limits.max_vertical_velocity, limits.heading_vel, limits.heading_accel, moved);
    return moved;
}

inline TimedReference buildReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& new_branch) {
    return kino_rrt_star::buildReference(sent, now, new_branch, static_cast<int>(sent.points.size()) - 1);
}

inline TimedReference spliceReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& new_branch, int splice_index) {
    return kino_rrt_star::buildReference(sent, now, new_branch, splice_index);
}

inline TimedReference resampleReference(const TimedReference& reference, double t) {
    return kino_rrt_star::resampleReference(reference, t);
}

}

#endif
