#include "rrt_construction/kino_mirror.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace {

constexpr double kStep = 0.01;
constexpr double kHorizonStep = 0.2;
constexpr int kPasses = 20;
constexpr double kPassGain = 1.0;
constexpr double kShiftSec = 1.0;
constexpr double kMaxHeadingShift = 0.8;
constexpr double kDeviationFadeSec = 0.8;

constexpr double kHeadingVelocity = 2.0;
constexpr double kHeadingAcceleration = 2.0;
constexpr double kHeadingJerk = 10.0;
constexpr double kHeadingSnap = 10.0;

// external(mrs_uav_trackers): Q of mpc_tracker.yaml.
const Eigen::Vector4d kTrackerCost(5000.0, 0.0, 150.0, 150.0);
constexpr double kTrackerInputCost = 1e-3;

// external(mrs_uav_controllers): Q, S, p1 and p2 of the MpcController, and its position prediction without the acceleration term.
struct ControllerModel {
    Eigen::Vector3d cost;
    Eigen::Vector3d last_cost;
    double kept_acceleration;
};
const ControllerModel kHorizontalController{{500.0, 100.0, 100.0}, {1000.0, 300.0, 300.0}, 0.0};
const ControllerModel kVerticalController{{100.0, 10.0, 10.0}, {100.0, 10.0, 10.0}, 0.5};
constexpr int kControllerHorizon = 26;
constexpr double kControllerInputCost = 1e-9;

// external(mrs_uav_state_estimators): lat_rtk.yaml and alt_rtk.yaml.
struct EstimatorModel {
    Eigen::Vector3d process_noise;
    double position_noise;
    double velocity_noise;
};
const EstimatorModel kHorizontalEstimator{{0.1, 1.0, 1.0}, 0.001, 10.0};
const EstimatorModel kVerticalEstimator{{1.0, 1.0, 1.0}, 0.1, 0.1};
constexpr double kEstimatorInput = 10.0;
constexpr int kEstimatorSettleSteps = 4000;

struct Prediction {
    Eigen::MatrixXd free;
    Eigen::MatrixXd forced;
};

template <class TransitionFn>
Prediction predict(const TransitionFn& transition, const std::function<Eigen::VectorXd(double)>& input, int states, int horizon) {
    Prediction out{Eigen::MatrixXd(states * horizon, states), Eigen::MatrixXd(states * horizon, horizon)};
    Eigen::MatrixXd phi = Eigen::MatrixXd::Identity(states, states);
    Eigen::MatrixXd gamma = Eigen::MatrixXd::Zero(states, horizon);
    for (int k = 0; k < horizon; ++k) {
        const double dt = k == 0 ? kStep : kHorizonStep;
        const Eigen::MatrixXd a = transition(dt);
        phi = (a * phi).eval();
        gamma = (a * gamma).eval();
        gamma.col(k) += input(dt);
        out.free.middleRows(states * k, states) = phi;
        out.forced.middleRows(states * k, states) = gamma;
    }
    return out;
}

Eigen::MatrixXd optimalInputs(const Prediction& prediction, const Eigen::VectorXd& cost, double input_cost) {
    const Eigen::MatrixXd weighted = prediction.forced.transpose() * cost.asDiagonal();
    const Eigen::MatrixXd hessian = weighted * prediction.forced + input_cost * Eigen::MatrixXd::Identity(prediction.forced.cols(), prediction.forced.cols());
    return hessian.ldlt().solve(weighted);
}

Eigen::Matrix4d trackerTransition(double dt) {
    Eigen::Matrix4d a = Eigen::Matrix4d::Identity();
    a(0, 1) = a(1, 2) = a(2, 3) = dt;
    a(0, 2) = a(1, 3) = 0.5 * dt * dt;
    return a;
}

Eigen::RowVectorXd controllerGains(const ControllerModel& model, Eigen::RowVector3d* state_gain) {
    const Prediction prediction = predict(
        [&model](double dt) {
            Eigen::Matrix3d a = Eigen::Matrix3d::Identity();
            a(0, 1) = a(1, 2) = dt;
            a(2, 2) = model.kept_acceleration;
            return a;
        },
        [&model](double) { return Eigen::VectorXd(Eigen::Vector3d(0.0, 0.0, 1.0 - model.kept_acceleration)); }, 3, kControllerHorizon);
    Eigen::VectorXd cost = model.cost.replicate(kControllerHorizon, 1);
    cost.tail<3>() = model.last_cost;
    const Eigen::RowVectorXd first = optimalInputs(prediction, cost, kControllerInputCost).row(0);
    *state_gain = first * prediction.free;
    return first;
}

struct Estimator {
    Eigen::Matrix3d transition;
    Eigen::Vector3d position_gain;
    Eigen::Vector3d velocity_gain;
};

Estimator settledEstimator(const EstimatorModel& model) {
    Estimator out;
    out.transition << 1.0, kStep, 0.5 * kStep * kStep, 0.0, 1.0, kStep, 0.0, 0.0, 1.0 - kEstimatorInput * kStep;
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();
    for (int i = 0; i < kEstimatorSettleSteps; ++i) {
        covariance = (out.transition * covariance * out.transition.transpose()).eval();
        covariance.diagonal() += kStep * model.process_noise;
        out.position_gain = covariance.col(0) / (covariance(0, 0) + model.position_noise);
        covariance -= (out.position_gain * covariance.row(0)).eval();
        out.velocity_gain = covariance.col(1) / (covariance(1, 1) + model.velocity_noise);
        covariance -= (out.velocity_gain * covariance.row(1)).eval();
    }
    return out;
}

Eigen::Vector4d pointAt(const kino_rrt_star::TimedReference& reference, double t) {
    const double f = std::clamp((t - reference.t0) / reference.dt, 0.0, static_cast<double>(reference.points.size() - 1));
    const size_t lower = static_cast<size_t>(f);
    const size_t upper = std::min(lower + 1, reference.points.size() - 1);
    return (1.0 - (f - lower)) * reference.points[lower] + (f - lower) * reference.points[upper];
}

Eigen::Vector3d withinTube(const Eigen::Vector3d& point, const kino_rrt_star::TimedReference& path, const std::vector<double>& room) {
    Eigen::Vector3d inside = point;
    double least_excess = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.points.size(); ++i) {
        const size_t next = std::min(i + 1, path.points.size() - 1);
        const Eigen::Vector3d start = path.points[i].head<3>();
        const Eigen::Vector3d segment = path.points[next].head<3>() - start;
        const double length_squared = segment.squaredNorm();
        const double along = length_squared > 0.0 ? std::clamp((point - start).dot(segment) / length_squared, 0.0, 1.0) : 0.0;
        const Eigen::Vector3d nearest = start + along * segment;
        const double distance = (point - nearest).norm();
        const double free = std::min(room[i], room[next]);
        if (distance <= free) {
            return point;
        }
        if (distance - free < least_excess) {
            least_excess = distance - free;
            inside = nearest + (point - nearest) * (free / distance);
        }
    }
    return inside;
}

}

KinoMirror::KinoMirror(const KinoAirframe& horizontal, const KinoAirframe& vertical, const KinoHeading& heading, const KinoTracking& tracking) : heading_(heading) {
    max_velocity_ << Eigen::Array3d::Constant(tracking.max_velocity), kHeadingVelocity;
    max_acceleration_ << Eigen::Array3d::Constant(tracking.max_acceleration), kHeadingAcceleration;
    max_jerk_ << Eigen::Array3d::Constant(tracking.max_jerk), kHeadingJerk;
    max_snap_ << Eigen::Array3d::Constant(tracking.max_snap), kHeadingSnap;
    max_shift_ << Eigen::Array3d::Constant(kShiftSec * tracking.max_velocity), kMaxHeadingShift;

    const Prediction tracker = predict(trackerTransition, [](double dt) { return Eigen::VectorXd(Eigen::Vector4d(0.0, 0.0, 0.0, dt)); }, 4, kHorizon);
    const Eigen::MatrixXd inputs = optimalInputs(tracker, kTrackerCost.replicate(kHorizon, 1), kTrackerInputCost);
    tracker_state_gain_ = -inputs.row(0) * tracker.free;
    Eigen::MatrixXd planned_by_reference(4 * kHorizon, kHorizon);
    for (int k = 0; k < kHorizon; ++k) {
        tracker_reference_gain_[k] = inputs(0, 4 * k);
        planned_by_reference.col(k) = tracker.forced * inputs.col(4 * k);
    }
    const Eigen::MatrixXd planned_by_state = tracker.free - tracker.forced * inputs * tracker.free;

    for (int axis = 0; axis < 3; ++axis) {
        const KinoAirframe& airframe = axis < 2 ? horizontal : vertical;
        Loop& loop = loops_[axis];
        Eigen::RowVector3d state_gain;
        const Eigen::RowVectorXd gains = controllerGains(axis < 2 ? kHorizontalController : kVerticalController, &state_gain);
        loop.command_gain = Eigen::RowVector4d(gains[0], 0.0, 0.0, 0.0);
        loop.reference_gain.setZero();
        for (int k = 1; k < kControllerHorizon; ++k) {
            loop.command_gain += gains.segment<3>(3 * k) * planned_by_state.middleRows<3>(4 * k);
            loop.reference_gain += (gains.segment<3>(3 * k) * planned_by_reference.middleRows<3>(4 * k)).transpose();
        }

        const Estimator estimator = settledEstimator(axis < 2 ? kHorizontalEstimator : kVerticalEstimator);
        Eigen::Matrix<double, 1, 6> feedback;
        feedback << Eigen::RowVector3d::Zero(), -state_gain;
        const double followed = kStep / airframe.lag;
        loop.transition.setZero();
        loop.transition.topLeftCorner<2, 3>() << 1.0, kStep, 0.5 * kStep * kStep, 0.0, 1.0 - airframe.drag * kStep, kStep;
        loop.transition(2, 2) = 1.0 - followed;
        loop.transition.row(2) += followed * airframe.thrust_gain * feedback;
        loop.transition.bottomRightCorner<3, 3>() = estimator.transition;
        loop.transition.row(5) += kEstimatorInput * kStep * feedback;
        loop.input.setZero();
        loop.input(2, 0) = followed * airframe.thrust_gain;
        loop.input(2, 1) = kStep * airframe.jerk_gain;
        loop.input(5, 0) = kEstimatorInput * kStep;
        auto correct = [&loop](const Eigen::Vector3d& gain, int measured) {
            loop.transition.bottomRows<3>() -= (gain * loop.transition.row(3 + measured)).eval();
            loop.transition.block<3, 1>(3, measured) += gain;
            loop.input.bottomRows<3>() -= (gain * loop.input.row(3 + measured)).eval();
        };
        correct(estimator.position_gain, 0);
        correct(estimator.velocity_gain, 1);
    }
}

void KinoMirror::reset() {
    sent_.points.clear();
}

KinoMirror::State KinoMirror::atRest(const Eigen::Vector4d& point) const {
    State state;
    state.command.setZero();
    state.command.col(0) = point;
    for (int axis = 0; axis < 3; ++axis) {
        state.flown[axis] << point[axis], 0.0, 0.0, point[axis], 0.0, 0.0;
    }
    state.heading = Eigen::Vector3d(point[3], 0.0, 0.0);
    return state;
}

void KinoMirror::step(State& state, const TimedReference& reference, double t) const {
    Eigen::Matrix<double, kHorizon, 4> ahead;
    for (int k = 0; k < kHorizon; ++k) {
        ahead.row(k) = pointAt(reference, t + kStep + k * kHorizonStep).transpose();
    }
    Eigen::Matrix4d& x = state.command;
    for (int axis = 0; axis < 3; ++axis) {
        const Loop& loop = loops_[axis];
        const double asked = loop.command_gain.dot(x.row(axis)) + loop.reference_gain.dot(ahead.col(axis));
        state.flown[axis] = (loop.transition * state.flown[axis] + loop.input * Eigen::Vector2d(asked, x(axis, 3))).eval();
    }
    Eigen::Vector3d& y = state.heading;
    const double wanted = heading_.acceleration_gain * x(3, 2) + heading_.velocity_gain * (x(3, 1) - y[1]) + heading_.position_gain * (x(3, 0) - y[0]);
    y[2] += (wanted - y[2]) * std::min(1.0, kStep / heading_.lag);
    y[1] += (y[2] - heading_.drag * y[1]) * kStep;
    y[0] += y[1] * kStep;

    Eigen::Array4d snap = (x * tracker_state_gain_.transpose() + ahead.transpose() * tracker_reference_gain_).array();
    const Eigen::Array4d jerk = (x.col(3).array() + snap * kStep).max(-max_jerk_).min(max_jerk_);
    snap = ((jerk - x.col(3).array()) / kStep).max(-max_snap_).min(max_snap_);
    x = (x * trackerTransition(kStep).transpose()).eval();
    x.col(3).array() += snap * kStep;
    x.col(2) = x.col(2).array().max(-max_acceleration_).min(max_acceleration_).matrix();
    x.col(1) = x.col(1).array().max(-max_velocity_).min(max_velocity_).matrix();
}

KinoMirror::TimedReference KinoMirror::shift(const TimedReference& planned, double now, const Measured* measured, const std::vector<double>& room) {
    if (sent_.points.empty()) {
        state_ = atRest(pointAt(planned, now));
        state_time_ = now;
    }
    for (; state_time_ + kStep <= now; state_time_ += kStep) {
        step(state_, sent_, state_time_);
    }
    if (measured) {
        const double commanded_heading = state_.command(3, 0);
        state_.command = measured->command * trackerTransition(state_time_ - measured->commanded_at).transpose();
        state_.command(3, 0) += 2.0 * M_PI * std::round((commanded_heading - state_.command(3, 0)) / (2.0 * M_PI));
    }

    TimedReference target = planned;
    const double turns = 2.0 * M_PI * std::round((state_.command(3, 0) - pointAt(planned, now)[3]) / (2.0 * M_PI));
    for (Eigen::Vector4d& p : target.points) {
        p[3] += turns;
    }
    const int size = static_cast<int>(target.points.size());
    TimedReference shifted = target;
    if (!sent_.points.empty()) {
        const double sent_end = sent_.t0 + (static_cast<int>(sent_.points.size()) - 1) * sent_.dt;
        for (int i = 0; i < size; ++i) {
            const double due = target.t0 + i * target.dt;
            if (due <= sent_end) {
                shifted.points[i] += pointAt(sent_, due) - pointAt(target_, due);
            }
        }
    }

    Eigen::Vector4d deviation = Eigen::Vector4d::Zero();
    Eigen::Vector4d deviation_rate = Eigen::Vector4d::Zero();
    if (measured) {
        deviation = measured->position + measured->velocity * (state_time_ - measured->flown_at) - state_.position();
        deviation[3] -= 2.0 * M_PI * std::round(deviation[3] / (2.0 * M_PI));
        deviation_rate = measured->velocity - state_.velocity() + deviation / kDeviationFadeSec;
    }

    for (int pass = 0; pass < kPasses; ++pass) {
        const TimedReference reference = shifted;
        State state = state_;
        double t = state_time_;
        for (int i = 0; i < size; ++i) {
            const double due = target.t0 + i * target.dt;
            if (due <= now) {
                continue;
            }
            for (; t + 0.5 * kStep < due; t += kStep) {
                step(state, reference, t);
            }
            const double ahead = due - now;
            const Eigen::Vector4d flown = state.position() + (deviation + deviation_rate * ahead) * std::exp(-ahead / kDeviationFadeSec);
            const Eigen::Array4d shift = (shifted.points[i] - target.points[i] + kPassGain * (target.points[i] - flown)).array();
            shifted.points[i] = target.points[i] + shift.max(-max_shift_).min(max_shift_).matrix();
            shifted.points[i].head<3>() = withinTube(shifted.points[i].head<3>(), target, room);
        }
    }
    target_ = target;
    sent_ = shifted;
    for (Eigen::Vector4d& p : shifted.points) {
        p[3] -= turns;
    }
    return shifted;
}
