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
};

struct KinoModel {
    using Node = kino_rrt_star::Node;

    std::string name;
    double velocity_overshoot;
    double max_jerk;
    bool continuous_acceleration;

    void (*translate)(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits);
    void (*rotate)(Node& state, double target_heading, const KinoLimits& limits);

    static const std::vector<KinoModel>& all();

    /// Throws std::invalid_argument on a name that is not registered.
    static const KinoModel& fromName(const std::string& name);
};

#endif
