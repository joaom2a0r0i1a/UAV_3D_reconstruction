#ifndef KINO_MIRROR_H
#define KINO_MIRROR_H

#include <Eigen/Dense>
#include <vector>

#include <rrt_construction/kino_rrt_star_kd.h>

/// Force behind the acceleration the controller asks for, fitted on recorded flights.
struct KinoAirframe {
    double lag;
    double drag;
    double jerk_gain;
    double thrust_gain;
};

/// Flown against commanded heading, fitted on recorded flights.
struct KinoHeading {
    double acceleration_gain;
    double velocity_gain;
    double position_gain;
    double drag;
    double lag;
};

/// Limits of the MRS constraint group the tracker flies with.
struct KinoTracking {
    double max_velocity;
    double max_acceleration;
    double max_jerk;
    double max_snap;
};

/// Copy of the MRS tracker, controller and state estimator with the UAV: shifts a reference until the copied UAV flies the planned one.
class KinoMirror {
  public:
    using TimedReference = kino_rrt_star::TimedReference;

    /// x, y, z, heading as flown, and the tracker's command (columns: position to jerk), each with its time.
    struct Measured {
        Eigen::Vector4d position;
        Eigen::Vector4d velocity;
        double flown_at = 0.0;
        Eigen::Matrix4d command;
        double commanded_at = 0.0;
    };

    KinoMirror(const KinoAirframe& horizontal, const KinoAirframe& vertical, const KinoHeading& heading, const KinoTracking& tracking);

    void reset();
    /// room: free metres around each planned point; the shifted reference stays in that tube around the planned path.
    TimedReference shift(const TimedReference& planned, double now, const Measured* measured, const std::vector<double>& room);

  private:
    static constexpr int kHorizon = 40;
    using Horizon = Eigen::Matrix<double, kHorizon, 1>;
    using LoopState = Eigen::Matrix<double, 6, 1>;

    struct Loop {
        Eigen::RowVector4d command_gain;
        Horizon reference_gain;
        Eigen::Matrix<double, 6, 6> transition;
        Eigen::Matrix<double, 6, 2> input;
    };

    struct State {
        Eigen::Matrix4d command;
        LoopState flown[3];
        Eigen::Vector3d heading;

        Eigen::Vector4d position() const { return {flown[0][0], flown[1][0], flown[2][0], heading[0]}; }
        Eigen::Vector4d velocity() const { return {flown[0][1], flown[1][1], flown[2][1], heading[1]}; }
    };

    State atRest(const Eigen::Vector4d& point) const;
    void step(State& state, const TimedReference& reference, double t) const;

    Loop loops_[3];
    KinoHeading heading_;
    Eigen::Array4d max_velocity_;
    Eigen::Array4d max_acceleration_;
    Eigen::Array4d max_jerk_;
    Eigen::Array4d max_snap_;
    Eigen::Array4d max_shift_;
    Eigen::RowVector4d tracker_state_gain_;
    Horizon tracker_reference_gain_;
    State state_;
    double state_time_ = 0.0;
    TimedReference target_;
    TimedReference sent_;
};

#endif
