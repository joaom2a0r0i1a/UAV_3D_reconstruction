#include "rrt_construction/kino_model.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

using Node = kino_rrt_star::Node;

constexpr double kDt = kino_rrt_star::kDt;
constexpr int kMaxStopSteps = 1000;
constexpr double kNoLimit = std::numeric_limits<double>::infinity();
constexpr double kTrackerJerk = 20.0;
constexpr double kTrackerSnap = 20.0;
constexpr double kReleaseMargin = 0.02;

double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

double stoppableRate(double distance, double max_accel) {
    const double rate_step = max_accel * kDt;
    for (int m = 0;; ++m) {
        const double rate = (distance / kDt + rate_step * kDt * m * (m + 1) / 2.0) / (m + 1);
        if (rate < (m + 1) * rate_step || m >= kMaxStopSteps) {
            return rate;
        }
    }
}

double approachRate(double error, double rate, double max_rate, double max_accel) {
    const double desired = std::copysign(std::min(max_rate, stoppableRate(std::abs(error), max_accel)), error);
    rate = std::clamp(desired, rate - max_accel * kDt, rate + max_accel * kDt);
    return std::clamp(rate, -max_rate, max_rate);
}

void clipVelocity(Eigen::Vector3d& velocity, Eigen::Vector3d& accel, double max_horizontal_velocity, double max_vertical_velocity) {
    if (velocity.head(2).norm() > max_horizontal_velocity) {
        velocity.head(2) = velocity.head(2).normalized() * max_horizontal_velocity;
        accel[0] = 0;
        accel[1] = 0;
    }
    if (velocity[2] > max_vertical_velocity) {
        velocity[2] = max_vertical_velocity;
        accel[2] = 0;
    } else if (velocity[2] < -max_vertical_velocity) {
        velocity[2] = -max_vertical_velocity;
        accel[2] = 0;
    }
}

void translateBasic(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits) {
    clipVelocity(state.velocity, accel, limits.max_horizontal_velocity, limits.max_vertical_velocity);
    state.point.head<3>() = state.point.head<3>() + state.velocity * kDt + 0.5 * accel * kDt * kDt;
    state.velocity += accel * kDt;
    state.acceleration = accel;
}

void rotateBasic(Node& state, double target_heading, const KinoLimits& limits) {
    state.heading_rate = approachRate(wrapAngle(target_heading - state.point[3]), state.heading_rate, limits.max_heading_velocity, limits.max_heading_acceleration);
    state.point[3] = wrapAngle(state.point[3] + state.heading_rate * kDt);
}

void rampAcceleration(Node& state, const Eigen::Vector3d& target) {
    const Eigen::Vector3d before = state.acceleration;
    for (int axis = 0; axis < 3; ++axis) {
        state.jerk[axis] = approachRate(target[axis] - before[axis], state.jerk[axis], kTrackerJerk, kTrackerSnap);
    }
    state.acceleration = before + state.jerk * kDt;
    state.point.head<3>() += state.velocity * kDt + (2.0 * before + state.acceleration) * kDt * kDt / 6.0;
    state.velocity += 0.5 * (before + state.acceleration) * kDt;
}

double velocityGainedWhileReleasing(double acceleration, double jerk) {
    const double side = std::copysign(1.0, acceleration + jerk * std::abs(jerk) / (2.0 * kTrackerSnap));
    const double a0 = side * acceleration;
    const double j0 = side * jerk;
    const double peak = std::sqrt(std::max(0.0, kTrackerSnap * a0 + 0.5 * j0 * j0));
    const double t1 = (j0 + peak) / kTrackerSnap;
    return side * (a0 * t1 + 0.5 * j0 * t1 * t1 - kTrackerSnap * t1 * t1 * t1 / 6.0 + peak * peak * peak / (6.0 * kTrackerSnap * kTrackerSnap));
}

Eigen::Vector3d releasedVelocity(const Node& state) {
    Eigen::Vector3d velocity = state.velocity;
    for (int axis = 0; axis < 3; ++axis) {
        velocity[axis] += velocityGainedWhileReleasing(state.acceleration[axis], state.jerk[axis]);
    }
    return velocity;
}

void translateSmooth(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits) {
    Node ahead = state;
    rampAcceleration(ahead, accel);
    const Eigen::Vector3d released = releasedVelocity(ahead);
    Eigen::Vector3d target = accel;
    if (released.head<2>().norm() > limits.max_horizontal_velocity - kReleaseMargin) {
        target.head<2>().setZero();
    }
    if (std::abs(released.z()) > limits.max_vertical_velocity - kReleaseMargin) {
        target.z() = 0.0;
    }
    rampAcceleration(state, target);
}

}

const std::vector<KinoModel>& KinoModel::all() {
    static const std::vector<KinoModel> models = {
        {"basic", 0.1, kNoLimit, false, translateBasic, rotateBasic},
        {"smooth", 0.0, kTrackerJerk, true, translateSmooth, rotateBasic},
    };
    return models;
}

const KinoModel& KinoModel::fromName(const std::string& name) {
    for (const KinoModel& model : all()) {
        if (model.name == name) {
            return model;
        }
    }
    throw std::invalid_argument("unknown kino_model '" + name + "'");
}
