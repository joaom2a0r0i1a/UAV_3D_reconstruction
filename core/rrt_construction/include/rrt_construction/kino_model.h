#ifndef KINO_MODEL_H
#define KINO_MODEL_H

#include <Eigen/Dense>
#include <string>
#include <vector>

#include <rrt_construction/kino_rrt_star_kd.h>

struct KinoLimits {
    double max_horizontal_velocity;
    double max_vertical_velocity;
    double max_heading_velocity;
    double max_heading_acceleration;
    double max_acceleration;
    double max_jerk;
    double max_snap;
};

struct KinoModel {
    using Node = kino_rrt_star::Node;

    std::string name;
    /// Velocity over the limit, in seconds of full acceleration.
    double velocity_overshoot;
    /// Acceleration carried through joins and roots, within the jerk and snap limits.
    bool continuous_acceleration;
    /// The sent reference is shifted by KinoMirror until the UAV flies the planned one.
    bool mirrored;

    void (*translate)(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits, const Eigen::Vector3d& start_velocity);
    void (*rotate)(Node& state, double target_heading, const KinoLimits& limits, double time_left);

    static const std::vector<KinoModel>& all();

    /// Throws std::invalid_argument on a name that is not registered.
    static const KinoModel& fromName(const std::string& name);
};

#endif
