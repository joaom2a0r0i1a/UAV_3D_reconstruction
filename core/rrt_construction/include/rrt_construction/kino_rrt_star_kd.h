#ifndef KINO_RRT_STAR_H
#define KINO_RRT_STAR_H

#include <Eigen/Dense>
#include <chrono>
#include <functional>
#include <limits>
#include <random>
#include <algorithm>
#include <string>
#include <vector>
#include <memory>

#include <rrt_construction/libs/nanoflann.hpp>

struct KinoModel;

class kino_rrt_star {
  public:
    static constexpr double kDt = 0.1;
    static constexpr double kDefaultEdgeDuration = 2.0;
    static constexpr double kHeadingTolerance = 0.2;

    struct Node {
        Eigen::Vector4d point;
        Eigen::Vector3d velocity;
        Eigen::Vector3d acceleration;
        double heading_rate;
        Eigen::Vector3d jerk = Eigen::Vector3d::Zero();
        double heading_acceleration = 0.0;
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

        double target_heading = 0.0;
        Eigen::Vector3d target_accel = Eigen::Vector3d::Zero();
        int rejects_in_a_row = 0;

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

    void setModel(const std::string& name, double max_acceleration, double max_jerk, double max_snap);
    const KinoModel& model() const { return *model_; }

    Trajectory* addKDTreeTrajectory(std::unique_ptr<Trajectory> newTrajectory);

    void clearKDTree();

    const std::vector<std::unique_ptr<Trajectory>>& trajectories() const { return tree_data_.data; }

    void initializeKDTreeWithTrajectories(std::vector<std::unique_ptr<Trajectory>>& Trajectories);

    void computeSamplingDimensions(double radius, Eigen::Vector3d& result);

    void computeSamplingDimensionsYaw(double radius, Eigen::Vector4d& result);

    void computeAccelerationSampling(double a_max, Eigen::Vector3d& result);

    void findNearestKD(const Eigen::Vector3d& point, Trajectory*& nearestTrajectory);

    /// False when the map holds no distance at the position.
    using DistanceFn = std::function<bool(const Eigen::Vector3d&, double*)>;

    struct TimedReference {
        double t0 = 0.0;
        double dt = kDt;
        std::vector<Eigen::Vector4d> points;
    };

    void steer_trajectory(Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, double target_heading, Eigen::Vector3d& accel, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory, double duration = kDefaultEdgeDuration);

    void steer_trajectory_linear(Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, Eigen::Vector3d& accel, std::unique_ptr<Trajectory>& newTrajectory, double duration = kDefaultEdgeDuration);

    void steer_trajectory_angular(Trajectory* fromTrajectory, double target_heading, double max_heading_velocity, double max_heading_acceleration, Trajectory* toChangeTrajectory);

    /// True at a position that already rules the edge out.
    using StopFn = std::function<bool(const Eigen::Vector3d&)>;

    /// The positions of steer_trajectory_linear's edge, without building it; empty when one of them stops it.
    const std::vector<Eigen::Vector3d>& edgePositions(const Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, Eigen::Vector3d accel, double duration = kDefaultEdgeDuration, const StopFn& stops = nullptr);

    static double wrapAngle(double angle);

    static bool headingReached(const Trajectory* trajectory, double target_heading);

    static double minTimeBound(const Eigen::Vector3d& displacement, double max_horizontal_velocity, double max_vertical_velocity);

    void repropagate(const Trajectory* trajectory, Trajectory* newParent, double max_horizontal_velocity, double max_vertical_velocity, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory);

    static bool areStatesCollisionFree(const Trajectory* trajectory, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges);

    static bool arePositionsCollisionFree(const Trajectory* parent, const std::vector<Eigen::Vector3d>& positions, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges);

    /// Stops an edge at the first position arePositionsCollisionFree refuses; an edge that escapes a wall is never stopped.
    static StopFn stopsEdge(const Trajectory* parent, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges);

    static TimedReference buildReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& newBranch, int spliceIndex);

    static TimedReference resampleReference(const TimedReference& reference, double t);

    /// Attitude of a multirotor whose thrust gives the acceleration and whose body x axis points along the heading.
    static Eigen::Quaterniond attitudeFrom(const Eigen::Vector3d& acceleration, double heading);

    void copyBranchTo(Trajectory* trajectory, std::vector<std::unique_ptr<Trajectory>>& fullTrajectory, Trajectory*& nextBestTrajectory);

    void copyBranchTo(Trajectory* trajectory, std::vector<std::unique_ptr<Trajectory>>& fullTrajectory);

    void resetEdgeStats();
    double edgeTimeUs() const;
    long edgeStates() const;

  private:
    void addEdgeStats(std::chrono::steady_clock::time_point start, size_t states);

    std::unique_ptr<Tree> kdtree_;
    KDTree_data tree_data_;
    const KinoModel* model_;
    double max_acceleration_ = std::numeric_limits<double>::infinity();
    double max_jerk_ = std::numeric_limits<double>::infinity();
    double max_snap_ = std::numeric_limits<double>::infinity();
    double edge_time_us_ = 0.0;
    long edge_states_ = 0;
    std::vector<Eigen::Vector3d> edge_positions_;
};

#endif
