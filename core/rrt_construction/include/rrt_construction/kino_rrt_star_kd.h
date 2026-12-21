#ifndef KINO_RRT_STAR_H
#define KINO_RRT_STAR_H

#include <Eigen/Dense>
#include <chrono>
#include <functional>
#include <random>
#include <algorithm>
#include <vector>
#include <memory>

#include <rrt_construction/libs/nanoflann.hpp>

class kino_rrt_star {
  public:
    /// State spacing of every edge [s].
    static constexpr double kDt = 0.1;
    /// Edge duration when a caller gives none [s] (the RA-L code's 2 s horizon).
    static constexpr double kDefaultEdgeDuration = 2.0;
    /// An edge reaches its target heading when its last heading is this close [rad] (max heading rate x kDt).
    static constexpr double kHeadingTolerance = 0.2;

    struct Node {
        Eigen::Vector4d point;
        Eigen::Vector3d velocity;
        Eigen::Vector3d acceleration;
        double heading_rate;
        Node(const Eigen::Vector4d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a, double heading_rate = 0.0);
    };

    struct Trajectory {
        std::vector<std::unique_ptr<Node>> TrajectoryPoints;
        Trajectory* parent;
        std::vector<Trajectory*> children;
        double cost;
        double gain;
        double score;

        double cost1;
        double cost2;

        /// The sampled acceleration and the target heading the edge was steered with, for repropagate.
        Eigen::Vector3d control = Eigen::Vector3d::Zero();
        double target_heading = 0.0;

        Trajectory();
        Trajectory(std::unique_ptr<Node> Node);

        void addNode(std::unique_ptr<Node> node) {
            TrajectoryPoints.push_back(std::move(node));
        }

        std::unique_ptr<Trajectory> clone() const;

        void clear() {
            parent = nullptr;
            children.clear();
            TrajectoryPoints.clear();
            cost = 0.0;
            gain = 0.0;
            score = 0.0;

            cost1 = 0.0;
            cost2 = 0.0;
        }
    };

    struct KDTree_data {
        std::vector<Eigen::Vector3d> points;
        std::vector<std::unique_ptr<Trajectory>> data;

        void clear();

        inline Trajectory* addTrajectory(std::unique_ptr<Trajectory> newTrajectory, Trajectory* parentTrajectory) {
            if (parentTrajectory) {
                newTrajectory->parent = parentTrajectory;
                parentTrajectory->children.push_back(newTrajectory.get());
            }
            points.push_back(newTrajectory->TrajectoryPoints.back()->point.head(3));
            data.push_back(std::move(newTrajectory));
            return data.back().get();
        }

        inline void addTrajectories(std::vector<std::unique_ptr<Trajectory>>& newTrajectories) {
            for (size_t i = 0; i < newTrajectories.size(); ++i) {
                Trajectory* parentTrajectory = newTrajectories[i]->parent;
                if (parentTrajectory) {
                    parentTrajectory->children.push_back(newTrajectories[i].get());
                }
                points.push_back(newTrajectories[i]->TrajectoryPoints.back()->point.head(3));
                data.push_back(std::move(newTrajectories[i]));
            }
        }

        inline size_t kdtree_get_point_count() const {
            return points.size();
        }

        inline double kdtree_get_pt(const size_t idx, int dim) const {
            if (dim == 0) {
                return points[idx].x();
            } else if (dim == 1) {
                return points[idx].y();
            } else {
                return points[idx].z();
            }
        }

        template <class BBOX>
        bool kdtree_get_bbox(BBOX&) const {
            return false;
        }
    };

    typedef nanoflann::KDTreeSingleIndexDynamicAdaptor<nanoflann::L2_Simple_Adaptor<double, KDTree_data>, KDTree_data, 3> Tree;

    kino_rrt_star();

    Trajectory* addKDTreeTrajectory(std::unique_ptr<Trajectory> newTrajectory);

    void clearKDTree();

    void initializeKDTreeWithTrajectories(std::vector<std::unique_ptr<Trajectory>>& Trajectories);

    void computeSamplingDimensions(double radius, Eigen::Vector3d& result);

    void computeSamplingDimensionsYaw(double radius, Eigen::Vector4d& result);

    void computeAccelerationSampling(double a_max, Eigen::Vector3d& result);

    void findNearestKD(const Eigen::Vector3d& point, Trajectory*& nearestTrajectory);

    /// Returns false when the map holds no distance at the position, else true with the distance in *distance.
    using DistanceFn = std::function<bool(const Eigen::Vector3d&, double*)>;

    /// A trajectory as sent to the tracker: point i is planned for t0 + i * dt.
    struct TimedReference {
        double t0 = 0.0;
        double dt = kDt;
        std::vector<Eigen::Vector4d> points;
    };

    /// Steers one edge of round(duration / kDt) states from the last state of fromTrajectory with a constant
    /// acceleration and a heading moving toward target_heading. Speed is limited as a cylinder: the horizontal norm to
    /// max_velocity and the vertical speed to max_vertical_velocity (max_velocity when negative). The heading rate
    /// starts at the parent's, stays within max_heading_velocity, changes by at most max_heading_acceleration * kDt per
    /// state and stops on the target without overshoot. cost1 = |v_max(chord) - mean speed| (RA-L Eq. 4), with
    /// v_max(chord) = |chord| / minTimeBound(chord).
    void steer_trajectory(Trajectory* fromTrajectory, double max_velocity, double target_heading, Eigen::Vector3d& accel, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory, double max_vertical_velocity = -1.0, double duration = kDefaultEdgeDuration);

    /// steer_trajectory without the heading: each state faces its direction of motion.
    void steer_trajectory_linear(Trajectory* fromTrajectory, double max_velocity, Eigen::Vector3d& accel, std::unique_ptr<Trajectory>& newTrajectory, double max_vertical_velocity = -1.0, double duration = kDefaultEdgeDuration);

    /// Re-times the headings of toChangeTrajectory toward target_heading from the last state of fromTrajectory, with
    /// the heading law of steer_trajectory.
    void steer_trajectory_angular(Trajectory* fromTrajectory, double target_heading, double max_heading_velocity, double max_heading_acceleration, Trajectory* toChangeTrajectory);

    /// True when the last heading of the trajectory is within kHeadingTolerance of target_heading.
    static bool headingReached(const Trajectory* trajectory, double target_heading);

    /// Shortest time to cover the displacement under the cylinder speed limit: max(|d_xy| / v_h, |d_z| / v_z).
    static double minTimeBound(const Eigen::Vector3d& displacement, double max_velocity, double max_vertical_velocity);

    /// Steers trajectory's control and target heading again, for as many states, from the last state of newParent.
    void repropagate(const Trajectory* trajectory, Trajectory* newParent, double max_velocity, double max_vertical_velocity, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory);

    /// True when every state is at least uav_radius from the map. An edge whose start (its parent's last state) is
    /// already closer may leave that band: its states inside it pass while their distance does not decrease, up to
    /// the first state outside it. A state with no distance in the map passes when optimistic and fails otherwise.
    static bool isTrajectoryCollisionFree(const Trajectory* trajectory, const DistanceFn& distance_at, double uav_radius, bool optimistic);

    /// The next reference: the points of sent still unflown at now (from the sample at or just before now) up to its
    /// point spliceIndex (the root of newBranch; the last point when negative), then newBranch, stamped with the
    /// planned time of its first point; points of sent after spliceIndex (a tentative tail) are dropped. When now is
    /// past the splice point, that point then newBranch, stamped now. Headings are unwrapped along the result.
    static TimedReference buildReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& newBranch, int spliceIndex = -1);

    /// The same timeline sampled at t, t + dt, ... by linear interpolation, holding the first point before its start
    /// and ending on its last point, stamped t. MRS restarts its clock at the first point of a trajectory stamped less
    /// than dt in the past, so a reference sent at t must start with the planned state at t.
    static TimedReference resampleReference(const TimedReference& reference, double t);

    void copyBranchTo(Trajectory* trajectory, std::vector<std::unique_ptr<Trajectory>>& fullTrajectory, Trajectory*& nextBestTrajectory);

    void copyBranchTo(Trajectory* trajectory, std::vector<std::unique_ptr<Trajectory>>& fullTrajectory);

    /// Edge generation statistics since the last reset: wall time spent in the steer functions and the states they created.
    void resetEdgeStats();
    double edgeTimeUs() const;
    long edgeStates() const;

  private:
    void addEdgeStats(std::chrono::steady_clock::time_point start, size_t states);

    std::unique_ptr<Tree> kdtree_;
    KDTree_data tree_data_;
    double edge_time_us_ = 0.0;
    long edge_states_ = 0;
};

#endif  // KINO_RRT_STAR_H
