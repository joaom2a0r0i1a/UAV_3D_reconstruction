#include "rrt_construction/kino_model.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {

using Node = kino_rrt_star::Node;

constexpr double kDt = kino_rrt_star::kDt;
constexpr int kMaxStopSteps = 1000;
constexpr double kReleaseEffort = 0.98;
constexpr double kPushEffort = 0.93;
constexpr double kCruiseShare = 0.95;
constexpr double kSwiftRamp = 0.2;
constexpr double kTiltResponse = 3.0;
constexpr double kTurnJerk = 7.0;
constexpr double kHeadingEffort = 0.85;
constexpr double kStretch = 1.1;
constexpr int kMaxStretches = 30;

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

void translateBasic(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits, const Eigen::Vector3d&) {
    clipVelocity(state.velocity, accel, limits.max_horizontal_velocity, limits.max_vertical_velocity);
    state.point.head<3>() = state.point.head<3>() + state.velocity * kDt + 0.5 * accel * kDt * kDt;
    state.velocity += accel * kDt;
    state.acceleration = accel;
}

void rotateBasic(Node& state, double target_heading, const KinoLimits& limits, double) {
    state.heading_rate = approachRate(wrapAngle(target_heading - state.point[3]), state.heading_rate, limits.max_heading_velocity, limits.max_heading_acceleration);
    state.point[3] = wrapAngle(state.point[3] + state.heading_rate * kDt);
}

double minJerkTurnTime(double error, const KinoLimits& limits) {
    const double turn = std::abs(error);
    return std::max({1.875 * turn / limits.max_heading_velocity, std::sqrt(5.7735 * turn / limits.max_heading_acceleration), std::cbrt(60.0 * turn / kTurnJerk)});
}

void rotateGentle(Node& state, double target_heading, const KinoLimits& limits, double time_left) {
    const double error = wrapAngle(target_heading - state.point[3]);
    const double rate = state.heading_rate;
    const double accel = state.heading_acceleration;
    double duration = std::max(time_left, minJerkTurnTime(error, limits));
    double turned = 0.0;
    double new_rate = rate;
    double new_accel = accel;
    for (int i = 0; i < kMaxStretches; ++i, duration *= kStretch) {
        const double t = duration;
        const double c3 = (20.0 * error - 12.0 * rate * t - 3.0 * accel * t * t) / (2.0 * t * t * t);
        const double c4 = (-30.0 * error + 16.0 * rate * t + 3.0 * accel * t * t) / (2.0 * t * t * t * t);
        const double c5 = (12.0 * error - 6.0 * rate * t - accel * t * t) / (2.0 * t * t * t * t * t);
        turned = kDt * (rate + kDt * (accel / 2.0 + kDt * (c3 + kDt * (c4 + kDt * c5))));
        new_rate = rate + kDt * (accel + kDt * (3.0 * c3 + kDt * (4.0 * c4 + kDt * 5.0 * c5)));
        new_accel = accel + kDt * (6.0 * c3 + kDt * (12.0 * c4 + kDt * 20.0 * c5));
        if (std::abs(new_rate) <= limits.max_heading_velocity && std::abs(new_accel) <= kHeadingEffort * limits.max_heading_acceleration) {
            break;
        }
    }
    if (std::abs(new_accel) > limits.max_heading_acceleration) {
        new_accel = std::copysign(limits.max_heading_acceleration, new_accel);
        new_rate = std::clamp(rate + 0.5 * (accel + new_accel) * kDt, -limits.max_heading_velocity, limits.max_heading_velocity);
        turned = 0.5 * (rate + new_rate) * kDt;
    }
    state.point[3] = wrapAngle(state.point[3] + turned);
    state.heading_rate = new_rate;
    state.heading_acceleration = new_accel;
}

void moveBetween(Node& state, const Eigen::Vector3d& acceleration_before) {
    state.point.head<3>() += state.velocity * kDt + (2.0 * acceleration_before + state.acceleration) * kDt * kDt / 6.0;
    state.velocity += 0.5 * (acceleration_before + state.acceleration) * kDt;
}

Eigen::Vector3d withinVelocity(Eigen::Vector3d accel, const Eigen::Vector3d& released, const KinoLimits& limits) {
    if (released.head<2>().norm() > kReleaseEffort * limits.max_horizontal_velocity) {
        accel.head<2>().setZero();
    }
    if (std::abs(released.z()) > kReleaseEffort * limits.max_vertical_velocity) {
        accel.z() = 0.0;
    }
    return accel;
}

void rampAcceleration(Node& state, const Eigen::Vector3d& target, const KinoLimits& limits) {
    const Eigen::Vector3d before = state.acceleration;
    for (int axis = 0; axis < 3; ++axis) {
        state.jerk[axis] = approachRate(target[axis] - before[axis], state.jerk[axis], limits.max_jerk, limits.max_snap);
    }
    state.acceleration = before + state.jerk * kDt;
    moveBetween(state, before);
}

double velocityGainedWhileReleasing(double acceleration, double jerk, double max_snap) {
    const double side = std::copysign(1.0, acceleration + jerk * std::abs(jerk) / (2.0 * max_snap));
    const double a0 = side * acceleration;
    const double j0 = side * jerk;
    const double peak = std::sqrt(std::max(0.0, max_snap * a0 + 0.5 * j0 * j0));
    const double t1 = (j0 + peak) / max_snap;
    return side * (a0 * t1 + 0.5 * j0 * t1 * t1 - max_snap * t1 * t1 * t1 / 6.0 + peak * peak * peak / (6.0 * max_snap * max_snap));
}

Eigen::Vector3d releasedVelocity(const Node& state, double max_snap) {
    Eigen::Vector3d velocity = state.velocity;
    for (int axis = 0; axis < 3; ++axis) {
        velocity[axis] += velocityGainedWhileReleasing(state.acceleration[axis], state.jerk[axis], max_snap);
    }
    return velocity;
}

void translateSmooth(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits, const Eigen::Vector3d&) {
    Node ahead = state;
    rampAcceleration(ahead, accel, limits);
    rampAcceleration(state, withinVelocity(accel, releasedVelocity(ahead, limits.max_snap), limits), limits);
}

double shareWithin(double limit, double without, double with) {
    return with <= limit ? 1.0 : std::clamp((limit - without) / (with - without), 0.0, 1.0);
}

Eigen::Vector3d pushedAlongMotion(Eigen::Vector3d accel, const Eigen::Vector3d& start_velocity, double max_acceleration) {
    if (accel.head<2>().dot(start_velocity.head<2>()) >= 0.0) {
        accel.head<2>() = kPushEffort * max_acceleration * accel.head<2>().normalized();
    }
    return accel;
}

void translateSprint(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits, const Eigen::Vector3d& start_velocity) {
    const double horizontal_limit = kCruiseShare * limits.max_horizontal_velocity;
    const double vertical_limit = kCruiseShare * limits.max_vertical_velocity;
    Eigen::Vector3d target = pushedAlongMotion(accel, start_velocity, limits.max_acceleration);
    Node pushed = state;
    rampAcceleration(pushed, target, limits);
    const Eigen::Vector3d with = releasedVelocity(pushed, limits.max_snap);
    if (with.head<2>().norm() <= horizontal_limit && std::abs(with.z()) <= vertical_limit) {
        state = pushed;
        return;
    }
    const Eigen::Vector3d without = releasedVelocity(state, limits.max_snap);
    target.head<2>() *= shareWithin(horizontal_limit, without.head<2>().norm(), with.head<2>().norm());
    target.z() *= shareWithin(vertical_limit, std::abs(without.z()), std::abs(with.z()));
    rampAcceleration(state, target, limits);
}

void translateSwift(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits, const Eigen::Vector3d& start_velocity) {
    KinoLimits soft = limits;
    soft.max_jerk *= kSwiftRamp;
    soft.max_snap *= kSwiftRamp;
    translateSprint(state, accel, soft, start_velocity);
}

void tiltToward(Node& state, const Eigen::Vector3d& target) {
    const double decay = std::exp(-kTiltResponse * kDt);
    const Eigen::Vector3d before = state.acceleration;
    const Eigen::Vector3d error = before - target;
    const Eigen::Vector3d slope = state.jerk + kTiltResponse * error;
    state.acceleration = target + (error + slope * kDt) * decay;
    state.jerk = (slope - kTiltResponse * (error + slope * kDt)) * decay;
    moveBetween(state, before);
}

Eigen::Vector3d levelledVelocity(const Node& state) {
    return state.velocity + (state.jerk + 2.0 * kTiltResponse * state.acceleration) / (kTiltResponse * kTiltResponse);
}

void translateFull(Node& state, Eigen::Vector3d& accel, const KinoLimits& limits, const Eigen::Vector3d&) {
    Node ahead = state;
    tiltToward(ahead, accel);
    tiltToward(state, withinVelocity(accel, levelledVelocity(ahead), limits));
}

}

const std::vector<KinoModel>& KinoModel::all() {
    static const std::vector<KinoModel> models = {
        {"basic", 0.1, false, false, translateBasic, rotateBasic},
        {"smooth", 0.0, true, false, translateSmooth, rotateBasic},
        {"gentle", 0.0, true, false, translateSmooth, rotateGentle},
        {"full", 0.0, true, false, translateFull, rotateGentle},
        {"mirror", 0.0, true, true, translateFull, rotateGentle},
        {"sprint", 0.04, true, true, translateSprint, rotateGentle},
        {"swift", 0.04, true, true, translateSwift, rotateGentle},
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
