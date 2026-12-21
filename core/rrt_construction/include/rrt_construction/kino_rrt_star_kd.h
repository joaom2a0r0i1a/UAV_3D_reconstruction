#ifndef KINO_RRT_STAR_H
#define KINO_RRT_STAR_H

#include <Eigen/Dense>
#include <chrono>
#include <random>
#include <algorithm>
#include <vector>
#include <memory>

#include <rrt_construction/libs/nanoflann.hpp>

class kino_rrt_star {
  public:
    struct Node {
        Eigen::Vector4d point;
        Eigen::Vector3d velocity;
        Eigen::Vector3d acceleration;
        Node(const Eigen::Vector4d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a);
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

    void steer_trajectory(Trajectory* fromTrajectory, double max_velocity, double target_heading, Eigen::Vector3d& accel, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory);

    void steer_trajectory_linear(Trajectory* fromTrajectory, double max_velocity, Eigen::Vector3d& accel, std::unique_ptr<Trajectory>& newTrajectory);

    void steer_trajectory_angular(Trajectory* fromTrajectory, double target_heading, double max_heading_velocity, double max_heading_acceleration, Trajectory* toChangeTrajectory);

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
