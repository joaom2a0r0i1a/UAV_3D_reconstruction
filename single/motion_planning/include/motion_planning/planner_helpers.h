#ifndef PLANNER_HELPERS_H
#define PLANNER_HELPERS_H

// Helpers shared by AEP and RH_NBVP

#include <vector>
#include <memory>
#include <optional>
#include <string>
#include <cstdint>
#include <functional>
#include <Eigen/Core>
#include <ros/publisher.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/ColorRGBA.h>
#include <voxblox_ros/esdf_server.h>
#include <rrt_construction/rrt_star_kd.h>
#include <rrt_construction/kino_rrt_star_kd.h>
#include <gain_evaluation/gain_evaluator.h>
#include <mrs_msgs/Reference.h>
#include <geometry_msgs/Pose.h>

namespace planner_helpers {

// ESDF clearance at a position
double getMapDistance(const voxblox::EsdfServer& server, const Eigen::Vector3d& position);

// True iff every node on the path clears uav_radius.
bool isPathCollisionFree(const voxblox::EsdfServer& server, const std::vector<rrt_star::Node*>& path, double uav_radius);

// Edge clearance check
bool isEdgeCollisionFree(const voxblox::EsdfServer& server, const Eigen::Vector3d& from, const Eigen::Vector3d& to,
                         double uav_radius, double resolution, bool optimistic_edges);

bool isTrajectoryCollisionFree(const voxblox::EsdfServer& server, const kino_rrt_star::Trajectory* trajectory,
                               double uav_radius, bool optimistic_edges);
bool isEdgeCollisionFree(const voxblox::EsdfServer& server, const kino_rrt_star::Trajectory* parent, const std::vector<Eigen::Vector3d>& positions,
                         double uav_radius, bool optimistic_edges);

kino_rrt_star::StopFn stopsEdge(const voxblox::EsdfServer& server, const kino_rrt_star::Trajectory* parent, double uav_radius, bool optimistic_edges);

// Distance between a Reference waypoint and a Pose.
double distance(const std::unique_ptr<mrs_msgs::Reference>& waypoint, const geometry_msgs::Pose& pose);

// All non-root nodes of the tree.
std::vector<rrt_star::Node*> collectTreeNodes(rrt_star& tree);

// True iff p is inside the axis-aligned bounded box.
bool inBoundingBox(const Eigen::Vector4d& p, float min_x, float max_x, float min_y, float max_y, float min_z, float max_z);

// Log each non-root node's gain / score-contribution / score.
void logTreeNodes(rrt_star& tree, double lambda);

rrt_star::Node* addNodeRRTStar(rrt_star& tree, GainEvaluator& seg, std::unique_ptr<rrt_star::Node> node,
                               double radius, int& rewires);

void logTreeStats(rrt_star::Node* root, const std::vector<rrt_star::Node*>& nodes, int rewires,
                  rrt_star::Node* best_node);

/*                RVIZ MARKERS               */
void visualize_tree(ros::Publisher& pub_markers, const std::string& frame_id, const std::string& ns,
                    const std::vector<rrt_star::Node*>& nodes);
void visualize_path(ros::Publisher& pub_markers, const std::string& frame_id, const std::string& ns,
                    rrt_star::Node* node, int& path_id_counter);
void clear_all_voxels(ros::Publisher& pub_voxels);
void clearMarkers(ros::Publisher& pub_markers, int& node_id_counter, int& edge_id_counter, int& path_id_counter);

constexpr double kTreeNodeSize = 0.2;
constexpr double kTreeColorScale = 0.8;
constexpr double kTreeEdgeWidth = 0.1;

std_msgs::ColorRGBA scoreColor(double score, double max_score);
void visualize_kino_tree(ros::Publisher& pub_markers, const std::string& frame_id, const std::string& ns,
                         const std::vector<std::unique_ptr<kino_rrt_star::Trajectory>>& edges);
void publishStatus(ros::Publisher& pub_status, const std::string& planner, const std::string& scope,
                   const std::string& mode, const mrs_msgs::Reference* target);
void publishSpeed(ros::Publisher& pub_status, const Eigen::Vector3d& velocity, std::optional<double>& shown);

/*               GAIN BENCHMARK              */

// Per-cycle timing accumulators
struct BenchAccum {
    double ms_gall_gpu = 0, ms_abs_gpu = 0, ms_abs_cpu = 0, ms_gall_cpu = 0;
    double kernel_gall_gpu = 0, kernel_abs_gpu = 0;
    int nodes = 0;
};

// Batch check suite
void benchmarkBatchCheck(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                         bool optimize_yaw, bool marginal_split, const char* phase);

// Accuracy suite
void benchmarkAccuracy(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                       const std::vector<uint8_t>& flat_map, bool optimize_yaw, int replan_count, const char* phase);

// Timing suite
void benchmarkTiming(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                     const std::vector<uint8_t>& flat_map, BenchAccum& acc,
                     bool optimize_yaw, bool marginal_split, int replan_count, const char* phase);

void benchmarkFusedVsSplit(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                           bool optimize_yaw, bool marginal_split, int replan_count, const char* phase);

void benchmarkRescoreCheck(GainEvaluator& seg, const std::vector<rrt_star::Node*>& tree,
                           const std::function<void(const std::vector<rrt_star::Node*>&)>& evaluate,
                           double lambda, rrt_star::Node* best_node, rrt_star::Node* no_best,
                           const std::string& suite);

// Run the named suites
void runBenchSuite(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                   const std::vector<uint8_t>& flat_map, BenchAccum& acc, const std::string& suite,
                   bool optimize_yaw, bool marginal_split, int replan_count, const char* phase);

// Timing summary
void logBenchSummary(const BenchAccum& acc);

}

#endif  // PLANNER_HELPERS_H
