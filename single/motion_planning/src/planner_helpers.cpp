#include "motion_planning/planner_helpers.h"

#include <ros/ros.h>
#include <mrs_lib/geometry/misc.h>
#include <Eigen/Geometry>
#include <geometry_msgs/Point.h>
#include <std_msgs/ColorRGBA.h>
#include <std_msgs/String.h>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <unordered_map>
#include <cstdlib>

namespace planner_helpers {

using vec3_t = mrs_lib::geometry::vec_t<3>;

double getMapDistance(const voxblox::EsdfServer& server, const Eigen::Vector3d& position) {
    if (!server.getEsdfMapPtr()) {
        return 0.0;
    }
    double distance = 0.0;
    if (!server.getEsdfMapPtr()->getDistanceAtPosition(position, &distance)) {
        return 0.0;
    }
    return distance;
}

bool isPathCollisionFree(const voxblox::EsdfServer& server, const std::vector<rrt_star::Node*>& path, double uav_radius) {
    for (rrt_star::Node* node : path) {
        if (getMapDistance(server, node->point.head(3)) < uav_radius) {
            return false;
        }
    }
    return true;
}

bool isEdgeCollisionFree(const voxblox::EsdfServer& server, const Eigen::Vector3d& from, const Eigen::Vector3d& to,
                         double uav_radius, double resolution, bool optimistic_edges) {
    const Eigen::Vector3d d = to - from;
    const int n = std::max(1, static_cast<int>(std::ceil(d.norm() / resolution)));
    for (int i = 0; i <= n; ++i) {
        const Eigen::Vector3d p = from + d * (static_cast<double>(i) / n);
        if (optimistic_edges) {
            const auto esdf = server.getEsdfMapPtr();
            double dist = 0.0;
            if (esdf && esdf->getDistanceAtPosition(p, &dist) && dist < uav_radius) {
                return false;
            }
        } else if (getMapDistance(server, p) < uav_radius) {
            return false;
        }
    }
    return true;
}

kino_rrt_star::DistanceFn distanceIn(const voxblox::EsdfServer& server) {
    return [esdf = server.getEsdfMapPtr()](const Eigen::Vector3d& position, double* distance) {
        return esdf && esdf->getDistanceAtPosition(position, distance);
    };
}

bool isTrajectoryCollisionFree(const voxblox::EsdfServer& server, const kino_rrt_star::Trajectory* trajectory,
                               double uav_radius, bool optimistic_edges) {
    const kino_rrt_star::DistanceFn distance_at = distanceIn(server);
    double end_distance = 0.0;
    return distance_at(trajectory->TrajectoryPoints.back()->point.head<3>(), &end_distance) &&
           kino_rrt_star::areStatesCollisionFree(trajectory, distance_at, uav_radius, optimistic_edges);
}

bool isEdgeCollisionFree(const voxblox::EsdfServer& server, const kino_rrt_star::Trajectory* parent, const std::vector<Eigen::Vector3d>& positions,
                         double uav_radius, bool optimistic_edges) {
    const kino_rrt_star::DistanceFn distance_at = distanceIn(server);
    double end_distance = 0.0;
    return distance_at(positions.back(), &end_distance) &&
           kino_rrt_star::arePositionsCollisionFree(parent, positions, distance_at, uav_radius, optimistic_edges);
}

kino_rrt_star::StopFn stopsEdge(const voxblox::EsdfServer& server, const kino_rrt_star::Trajectory* parent, double uav_radius, bool optimistic_edges) {
    return kino_rrt_star::stopsEdge(parent, distanceIn(server), uav_radius, optimistic_edges);
}

double distance(const std::unique_ptr<mrs_msgs::Reference>& waypoint, const geometry_msgs::Pose& pose) {
    return mrs_lib::geometry::dist(vec3_t(waypoint->position.x, waypoint->position.y, waypoint->position.z),
                                   vec3_t(pose.position.x, pose.position.y, pose.position.z));
}

std::vector<rrt_star::Node*> collectTreeNodes(rrt_star& tree) {
    std::vector<rrt_star::Node*> nodes;
    const auto& all = tree.getNodes();
    nodes.reserve(all.size());
    for (const auto& up : all) {
        if (up->parent) {
            nodes.push_back(up.get());
        }
    }
    return nodes;
}

bool inBoundingBox(const Eigen::Vector4d& p, float min_x, float max_x, float min_y, float max_y, float min_z, float max_z) {
    return p[0] >= min_x && p[0] <= max_x &&
           p[1] >= min_y && p[1] <= max_y &&
           p[2] >= min_z && p[2] <= max_z;
}

void logTreeNodes(rrt_star& tree, double lambda) {
    for (const auto& up : tree.getNodes()) {
        if (up->parent) {
            ROS_INFO("[Node] gain=%.3f score_contribution=%.3f score=%.3f",
                     up->gain, up->gain * exp(-lambda * up->cost), up->score);
        }
    }
}

rrt_star::Node* addNodeRRTStar(rrt_star& tree, GainEvaluator& seg, std::unique_ptr<rrt_star::Node> node,
                               double radius, int& rewires) {
    rrt_star::Node* steer_parent = node->parent;
    std::vector<rrt_star::Node*> nearby;
    tree.findNearbyKD(node.get(), radius, nearby);
    tree.chooseParent(node.get(), nearby);
    if (!node->parent) {
        node->parent = steer_parent;
        seg.computeCost(node.get());
    }
    node->off_steer = node->parent != steer_parent;
    rrt_star::Node* added = tree.addKDTreeNode(std::move(node));
    rewires += tree.rewire(added, nearby, radius);
    return added;
}

void logTreeStats(rrt_star::Node* root, const std::vector<rrt_star::Node*>& nodes, int rewires,
                  rrt_star::Node* best_node) {
    double ratio_sum = 0.0;
    int ratio_count = 0;
    for (rrt_star::Node* nd : nodes) {
        const double straight = (nd->point.head<3>() - root->point.head<3>()).norm();
        if (straight > 0.0) {
            ratio_sum += nd->cost / straight;
            ++ratio_count;
        }
    }
    int best_depth = 0;
    bool branch_rewired = false;
    for (rrt_star::Node* a = best_node; a && a->parent; a = a->parent) {
        ++best_depth;
        branch_rewired = branch_rewired || a->off_steer;
    }
    ROS_INFO("[tree_stats] nodes=%zu rewires=%d cost_ratio_mean=%.4f best_cost=%.3f best_depth=%d branch_rewired=%d",
             nodes.size(), rewires, ratio_count > 0 ? ratio_sum / ratio_count : 0.0,
             best_node ? best_node->cost : 0.0, best_depth, branch_rewired ? 1 : 0);
}

void visualize_tree(ros::Publisher& pub_markers, const std::string& frame_id, const std::string& ns,
                    const std::vector<rrt_star::Node*>& nodes) {
    visualization_msgs::Marker edges;
    edges.header.stamp = ros::Time::now();
    edges.header.frame_id = ns + "/" + frame_id;
    edges.ns = "tree_branches";
    edges.id = 0;
    edges.type = visualization_msgs::Marker::LINE_LIST;
    edges.action = visualization_msgs::Marker::ADD;
    edges.pose.orientation.w = 1.0;
    edges.scale.x = 0.06;
    edges.color.r = 1.0;
    edges.color.g = 0.3;
    edges.color.b = 0.7;
    edges.color.a = 1.0;
    edges.lifetime = ros::Duration(30.0);

    visualization_msgs::Marker pts;
    pts.header = edges.header;
    pts.ns = "nodes";
    pts.id = 0;
    pts.type = visualization_msgs::Marker::SPHERE_LIST;
    pts.action = visualization_msgs::Marker::ADD;
    pts.pose.orientation.w = 1.0;
    pts.scale.x = pts.scale.y = pts.scale.z = 0.2;
    pts.color.r = 0.4;
    pts.color.g = 0.7;
    pts.color.b = 0.2;
    pts.color.a = 1.0;
    pts.lifetime = ros::Duration(30.0);

    for (rrt_star::Node* node : nodes) {
        geometry_msgs::Point p;
        p.x = node->point[0];
        p.y = node->point[1];
        p.z = node->point[2];
        pts.points.push_back(p);
        if (node->parent) {
            geometry_msgs::Point pp;
            pp.x = node->parent->point[0];
            pp.y = node->parent->point[1];
            pp.z = node->parent->point[2];
            edges.points.push_back(pp);
            edges.points.push_back(p);
        }
    }

    if (!nodes.empty()) {
        rrt_star::Node* root = nodes[0];
        while (root->parent) {
            root = root->parent;
        }
        geometry_msgs::Point rp;
        rp.x = root->point[0];
        rp.y = root->point[1];
        rp.z = root->point[2];
        pts.points.push_back(rp);
    }
    pub_markers.publish(edges);
    pub_markers.publish(pts);
}

void visualize_path(ros::Publisher& pub_markers, const std::string& frame_id, const std::string& ns,
                    rrt_star::Node* node, int& path_id_counter) {
    rrt_star::Node* current = node;

    while (current->parent) {
        visualization_msgs::Marker p;
        p.header.stamp = ros::Time::now();
        p.header.seq = path_id_counter;
        p.header.frame_id = ns + "/" + frame_id;
        p.id = path_id_counter;
        p.ns = "path";
        p.type = visualization_msgs::Marker::ARROW;
        p.action = visualization_msgs::Marker::ADD;
        p.pose.position.x = current->parent->point[0];
        p.pose.position.y = current->parent->point[1];
        p.pose.position.z = current->parent->point[2];

        Eigen::Quaternion<double> q;
        Eigen::Vector3d init(1.0, 0.0, 0.0);
        Eigen::Vector3d dir(current->point[0] - current->parent->point[0],
                            current->point[1] - current->parent->point[1],
                            current->point[2] - current->parent->point[2]);
        q.setFromTwoVectors(init, dir);
        q.normalize();
        p.pose.orientation.x = q.x();
        p.pose.orientation.y = q.y();
        p.pose.orientation.z = q.z();
        p.pose.orientation.w = q.w();

        p.scale.x = dir.norm();
        p.scale.y = 0.07;
        p.scale.z = 0.07;

        p.color.r = 0.7;
        p.color.g = 0.7;
        p.color.b = 0.3;
        p.color.a = 1.0;

        p.lifetime = ros::Duration(100.0);
        p.frame_locked = false;
        pub_markers.publish(p);

        current = current->parent;
        path_id_counter++;
    }
}

void clear_all_voxels(ros::Publisher& pub_voxels) {
    visualization_msgs::Marker clear_voxels;
    clear_voxels.header.stamp = ros::Time::now();
    clear_voxels.ns = "unknown_voxels";
    clear_voxels.action = visualization_msgs::Marker::DELETEALL;
    pub_voxels.publish(clear_voxels);
}

void clearMarkers(ros::Publisher& pub_markers, int& node_id_counter, int& edge_id_counter, int& path_id_counter) {
    visualization_msgs::Marker clear_nodes;
    clear_nodes.header.stamp = ros::Time::now();
    clear_nodes.ns = "nodes";
    clear_nodes.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_nodes);

    visualization_msgs::Marker clear_edges;
    clear_edges.header.stamp = ros::Time::now();
    clear_edges.ns = "tree_branches";
    clear_edges.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_edges);

    visualization_msgs::Marker clear_path;
    clear_path.header.stamp = ros::Time::now();
    clear_path.ns = "path";
    clear_path.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_path);

    node_id_counter = 0;
    edge_id_counter = 0;
    path_id_counter = 0;
}

void visualize_kino_tree(ros::Publisher& pub_markers, const std::string& frame_id, const std::string& ns,
                         const std::vector<std::unique_ptr<kino_rrt_star::Trajectory>>& edges) {
    visualization_msgs::Marker tree;
    tree.header.stamp = ros::Time::now();
    tree.header.frame_id = ns + "/" + frame_id;
    tree.ns = "tree_score";
    tree.id = 0;
    tree.type = visualization_msgs::Marker::LINE_LIST;
    tree.action = visualization_msgs::Marker::ADD;
    tree.pose.orientation.w = 1.0;
    tree.scale.x = kTreeEdgeWidth;
    tree.lifetime = ros::Duration(100.0);

    visualization_msgs::Marker nodes;
    nodes.header = tree.header;
    nodes.ns = "tree_nodes";
    nodes.id = 0;
    nodes.type = visualization_msgs::Marker::SPHERE_LIST;
    nodes.action = visualization_msgs::Marker::ADD;
    nodes.pose.orientation.w = 1.0;
    nodes.scale.x = nodes.scale.y = nodes.scale.z = kTreeNodeSize;
    nodes.color.r = 0.4;
    nodes.color.g = 0.7;
    nodes.color.b = 0.2;
    nodes.color.a = 1.0;
    nodes.lifetime = tree.lifetime;

    visualization_msgs::Marker root = nodes;
    root.ns = "tree_root";
    root.type = visualization_msgs::Marker::SPHERE;
    root.scale.x = root.scale.y = root.scale.z = 2 * kTreeNodeSize;

    double max_score = 0.0;
    for (const auto& edge : edges) {
        if (edge->parent) {
            max_score = std::max(max_score, edge->score);
        }
    }

    for (const auto& edge : edges) {
        if (edge->TrajectoryPoints.empty()) {
            continue;
        }
        geometry_msgs::Point end;
        end.x = edge->TrajectoryPoints.back()->point[0];
        end.y = edge->TrajectoryPoints.back()->point[1];
        end.z = edge->TrajectoryPoints.back()->point[2];
        if (!edge->parent) {
            root.pose.position = end;
            continue;
        }
        nodes.points.push_back(end);
        const std_msgs::ColorRGBA color = scoreColor(edge->score, max_score);
        const Eigen::Vector4d* previous = &edge->parent->TrajectoryPoints.back()->point;
        for (const auto& node : edge->TrajectoryPoints) {
            geometry_msgs::Point from;
            from.x = (*previous)[0];
            from.y = (*previous)[1];
            from.z = (*previous)[2];
            geometry_msgs::Point to;
            to.x = node->point[0];
            to.y = node->point[1];
            to.z = node->point[2];
            tree.points.push_back(from);
            tree.points.push_back(to);
            tree.colors.push_back(color);
            tree.colors.push_back(color);
            previous = &node->point;
        }
    }

    visualization_msgs::Marker clear_growth;
    clear_growth.header = tree.header;
    clear_growth.action = visualization_msgs::Marker::DELETEALL;
    pub_markers.publish(clear_growth);
    pub_markers.publish(tree);
    pub_markers.publish(nodes);
    pub_markers.publish(root);
}

std_msgs::ColorRGBA scoreColor(double score, double max_score) {
    std_msgs::ColorRGBA color;
    color.a = 1.0;
    if (max_score <= 0.0) {
        color.r = 0.3 * kTreeColorScale;
        color.g = 0.3 * kTreeColorScale;
        color.b = kTreeColorScale;
        return color;
    }
    const double share = std::clamp(score / max_score, 0.0, 1.0);
    color.r = kTreeColorScale * std::min((0.5 - share) * 2.0 + 1.0, 1.0);
    color.g = kTreeColorScale * std::min((share - 0.5) * 2.0 + 1.0, 1.0);
    color.b = 0.0;
    return color;
}

void publishStatus(ros::Publisher& pub_status, const std::string& planner, const std::string& scope,
                   const std::string& mode, const mrs_msgs::Reference* target) {
    std_msgs::String status;
    status.data = "-id planner -p " + planner + (scope.empty() ? "" : " " + scope) + ": " + mode;
    pub_status.publish(status);
    if (target) {
        std::ostringstream text;
        text << std::fixed << std::setprecision(1) << "-id planner_target -p target (" << target->position.x << ", " << target->position.y << ", " << target->position.z << ")";
        status.data = text.str();
        pub_status.publish(status);
    }
}

void publishSpeed(ros::Publisher& pub_status, const Eigen::Vector3d& velocity, std::optional<double>& shown) {
    const double speed = std::round(velocity.norm() * 100.0) / 100.0;
    if (shown == speed) {
        return;
    }
    shown = speed;
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << "-id planner_speed -p speed " << speed << " m/s";
    std_msgs::String status;
    status.data = text.str();
    pub_status.publish(status);
}

// Nodes shallow first plus root
namespace {
struct DepthContext {
    std::vector<rrt_star::Node*> depth_nodes;
    rrt_star::Node* root = nullptr;
};
DepthContext makeDepthContext(const std::vector<rrt_star::Node*>& nodes) {
    DepthContext c;
    c.depth_nodes = nodes;
    rrt_star::sortByDepth(c.depth_nodes);
    c.root = c.depth_nodes.empty() ? nullptr : c.depth_nodes.front();
    while (c.root && c.root->parent) {
        c.root = c.root->parent;
    }
    return c;
}
void clearObserved(const DepthContext& c) {
    if (c.root) {
        c.root->observed_unknown_voxels.clear();
    }
    for (rrt_star::Node* nd : c.depth_nodes) {
        nd->observed_unknown_voxels.clear();
    }
}
}

// [batch_check] Batched pool against reference
void benchmarkBatchCheck(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                         bool optimize_yaw, bool marginal_split, const char* phase) {
    if (nodes.empty()) {
        return;
    }
    const size_t n = nodes.size();
    std::vector<double> sg(n), sy(n);
    for (size_t i = 0; i < n; ++i) {
        sg[i] = nodes[i]->gain;
        sy[i] = nodes[i]->point[3];
    }
    long ref_flips = 0;
    auto d = seg.checkMarginalBatchedAgainstReference(nodes, optimize_yaw, marginal_split, ref_flips);
    ROS_INFO("[bench_batch_check] phase=%s nodes=%zu max|dGain|=%.3e yaw_flips=%ld max|dYaw|=%.4f",
             phase, n, d.first, ref_flips, d.second);
    for (size_t i = 0; i < n; ++i) {
        nodes[i]->gain = sg[i];
        nodes[i]->point[3] = sy[i];
    }
}

// [accuracy] Per-node gain values
void benchmarkAccuracy(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                       const std::vector<uint8_t>& flat_map, bool optimize_yaw, int replan_count, const char* phase) {
    if (nodes.empty()) {
        return;
    }
    const size_t n = nodes.size();

    std::vector<double> saved_gain(n), saved_yaw(n);
    for (size_t i = 0; i < n; ++i) {
        saved_gain[i] = nodes[i]->gain;
        saved_yaw[i] = nodes[i]->point[3];
    }

    auto eval = [&](bool marginal, GainEvaluator::EvalCompute compute) {
        const bool marginal_split = false;
        const bool also_track_absolute = false;
        GainEvaluator::GainConfig cfg{marginal, optimize_yaw, compute, marginal_split, also_track_absolute};
        float m0 = 0.0f, m1 = 0.0f;
        seg.evaluateGains(nodes, flat_map, cfg, m0, m1);
    };

    // GPU G_all First
    float k = 0.0f;
    const bool marginal_split = false;
    seg.computeMarginalGainsBatched(nodes, optimize_yaw, marginal_split, k);
    std::vector<double> g_gall_gpu(n);
    for (size_t i = 0; i < n; ++i) {
        g_gall_gpu[i] = nodes[i]->gain;
        nodes[i]->gain = saved_gain[i];
        nodes[i]->point[3] = saved_yaw[i];
    }

    // GPU absolute.
    eval(false, GainEvaluator::EvalCompute::kGpu);
    std::vector<double> g_abs_gpu(n);
    for (size_t i = 0; i < n; ++i) {
        g_abs_gpu[i] = nodes[i]->gain;
        nodes[i]->gain = saved_gain[i];
        nodes[i]->point[3] = saved_yaw[i];
    }

    // GPU single-parent
    const bool one_parent_only = true;
    seg.computeMarginalGains(nodes, optimize_yaw, one_parent_only);
    std::vector<double> g_g1p_gpu(n);
    for (size_t i = 0; i < n; ++i) {
        g_g1p_gpu[i] = nodes[i]->gain;
        nodes[i]->gain = saved_gain[i];
        nodes[i]->point[3] = saved_yaw[i];
    }

    // CPU Values
    eval(false, GainEvaluator::EvalCompute::kCpu);
    std::vector<double> g_abs_cpu(n);
    for (size_t i = 0; i < n; ++i) {
        g_abs_cpu[i] = nodes[i]->gain;
    }

    DepthContext dc = makeDepthContext(nodes);
    std::unordered_map<rrt_star::Node*, double> g1p_of, gall_of;
    const bool commit_observed = true;
    const bool gall_one_parent_only = false;
    clearObserved(dc);
    for (rrt_star::Node* nd : dc.depth_nodes) {
        g1p_of[nd] = seg.computeMarginalGainCPU_AllAncestors(flat_map, nd, optimize_yaw ? NAN : nd->point[3], one_parent_only, commit_observed).first;
    }
    clearObserved(dc);
    for (rrt_star::Node* nd : dc.depth_nodes) {
        gall_of[nd] = seg.computeMarginalGainCPU_AllAncestors(flat_map, nd, optimize_yaw ? NAN : nd->point[3], gall_one_parent_only, commit_observed).first;
    }
    std::vector<double> g_g1p_cpu(n), g_gall_cpu(n);
    for (size_t i = 0; i < n; ++i) {
        g_g1p_cpu[i] = g1p_of[nodes[i]];
        g_gall_cpu[i] = gall_of[nodes[i]];
    }

    // Per-node CSV
    const char* csv_path = std::getenv("RH_NBVP_ACCURACY_CSV");
    std::ofstream csv;
    if (csv_path) {
        // Header on a new or empty file
        std::ifstream probe(csv_path);
        const bool is_new = !probe || probe.peek() == std::ifstream::traits_type::eof();
        probe.close();
        csv.open(csv_path, std::ios::app);
        if (is_new && csv.is_open()) {
            csv << "replan,depth,abs_cpu,abs_gpu,p1_cpu,p1_gpu,all_cpu,all_gpu\n";
        }
    }
    for (size_t i = 0; i < n; ++i) {
        rrt_star::Node* nd = nodes[i];
        int depth = 0;
        for (rrt_star::Node* a = nd->parent; a != nullptr; a = a->parent) {
            ++depth;
        }
        if (csv.is_open()) {
            csv << replan_count << ',' << depth << ',' << g_abs_cpu[i] << ',' << g_abs_gpu[i] << ','
                << g_g1p_cpu[i] << ',' << g_g1p_gpu[i] << ',' << g_gall_cpu[i] << ',' << g_gall_gpu[i] << '\n';
        } else {
            ROS_INFO("[accuracy][%s] abs c/g=%7.3f/%7.3f | p1 c/g=%7.3f/%7.3f | all c/g=%7.3f/%7.3f",
                     phase, g_abs_cpu[i], g_abs_gpu[i], g_g1p_cpu[i], g_g1p_gpu[i], g_gall_cpu[i], g_gall_gpu[i]);
        }
    }

    // Restore Production Gain and Yaw
    for (size_t i = 0; i < n; ++i) {
        nodes[i]->gain = saved_gain[i];
        nodes[i]->point[3] = saved_yaw[i];
    }
}

// [timing] Absolute and G_all cost
void benchmarkTiming(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                     const std::vector<uint8_t>& flat_map, BenchAccum& acc,
                     bool optimize_yaw, bool marginal_split, int replan_count, const char* phase) {
    if (nodes.empty()) {
        return;
    }
    const size_t n = nodes.size();
    (void)replan_count;

    std::vector<double> saved_gain(n), saved_yaw(n);
    for (size_t i = 0; i < n; ++i) {
        saved_gain[i] = nodes[i]->gain;
        saved_yaw[i] = nodes[i]->point[3];
    }

    float last_marg_ms = 0.0f, last_abs_ms = 0.0f;
    auto time_eval = [&](bool marginal, GainEvaluator::EvalCompute compute, bool split) {
        const bool also_track_absolute = false;
        GainEvaluator::GainConfig cfg{marginal, optimize_yaw, compute, split, also_track_absolute};
        auto t0 = std::chrono::high_resolution_clock::now();
        seg.evaluateGains(nodes, flat_map, cfg, last_marg_ms, last_abs_ms);
        return std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - t0).count();
    };

    // GPU Timing
    double t_gall_gpu = time_eval(true,  GainEvaluator::EvalCompute::kGpu, marginal_split);
    double k_gall     = last_marg_ms;
    double t_abs_gpu  = time_eval(false, GainEvaluator::EvalCompute::kGpu, false);
    double k_abs      = last_abs_ms;

    // CPU absolute (own-view).
    double t_abs_cpu = time_eval(false, GainEvaluator::EvalCompute::kCpu, false);

    // CPU G_all
    for (size_t i = 0; i < n; ++i) {
        nodes[i]->gain = saved_gain[i];
    }
    DepthContext dc = makeDepthContext(nodes);
    clearObserved(dc);
    const bool one_parent_only = false;
    const bool commit_observed = true;
    auto t0_gall = std::chrono::high_resolution_clock::now();
    for (rrt_star::Node* nd : dc.depth_nodes) {
        seg.computeMarginalGainCPU_AllAncestors(flat_map, nd, optimize_yaw ? NAN : nd->point[3], one_parent_only, commit_observed);
    }
    double t_gall_cpu = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - t0_gall).count();

    acc.ms_gall_gpu += t_gall_gpu;
    acc.kernel_gall_gpu += k_gall;
    acc.ms_abs_gpu += t_abs_gpu;
    acc.kernel_abs_gpu += k_abs;
    acc.ms_abs_cpu += t_abs_cpu;
    acc.ms_gall_cpu += t_gall_cpu;
    acc.nodes += (int)n;

    ROS_INFO("[timing_marg] nodes=%zu total_ms=%.3f gain_computation_ms=%.3f cpu_to_gpu_transfer_ms=%.3f",
             n, t_gall_gpu, k_gall, t_gall_gpu - k_gall);
    ROS_INFO("[timing_abs] nodes=%zu total_ms=%.3f gain_computation_ms=%.3f cpu_to_gpu_transfer_ms=%.3f",
             n, t_abs_gpu, k_abs, t_abs_gpu - k_abs);
    ROS_INFO("[timing_cpu] nodes=%zu cpu_absolute_ms=%.3f cpu_gain_all_ms=%.3f", n, t_abs_cpu, t_gall_cpu);

    // Restore Production Gain and Yaw
    for (size_t i = 0; i < n; ++i) {
        nodes[i]->gain = saved_gain[i];
        nodes[i]->point[3] = saved_yaw[i];
    }
}

void benchmarkFusedVsSplit(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                           bool optimize_yaw, bool marginal_split, int replan_count, const char* phase) {
    if (nodes.empty()) {
        return;
    }
    const size_t n = nodes.size();
    std::vector<double> saved_gain(n), saved_yaw(n);
    for (size_t i = 0; i < n; ++i) {
        saved_gain[i] = nodes[i]->gain;
        saved_yaw[i] = nodes[i]->point[3];
    }

    struct MethodRun {
        std::vector<double> gain, yaw;
        double wall_ms = 0.0;
        float kernel_ms = 0.0f;
    };
    auto run = [&](bool split) {
        MethodRun r;
        for (size_t i = 0; i < n; ++i) {
            nodes[i]->gain = saved_gain[i];
            nodes[i]->point[3] = saved_yaw[i];
        }
        auto t0 = std::chrono::high_resolution_clock::now();
        seg.computeMarginalGainsBatched(nodes, optimize_yaw, split, r.kernel_ms);
        r.wall_ms = std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - t0).count();
        r.gain.resize(n);
        r.yaw.resize(n);
        for (size_t i = 0; i < n; ++i) {
            r.gain[i] = nodes[i]->gain;
            r.yaw[i] = nodes[i]->point[3];
        }
        return r;
    };

    const bool fused_first = replan_count % 2 == 0;
    MethodRun first = run(!fused_first);
    MethodRun second = run(fused_first);
    const MethodRun& fused = fused_first ? first : second;
    const MethodRun& split = fused_first ? second : first;

    double max_dgain = 0.0, max_dgain_same_yaw = 0.0;
    long yaw_flips = 0;
    for (size_t i = 0; i < n; ++i) {
        const double dgain = std::abs(fused.gain[i] - split.gain[i]);
        max_dgain = std::max(max_dgain, dgain);
        if (std::fabs(std::remainder(fused.yaw[i] - split.yaw[i], 2.0 * M_PI)) > 1e-4) {
            ++yaw_flips;
        } else {
            max_dgain_same_yaw = std::max(max_dgain_same_yaw, dgain);
        }
    }
    ROS_INFO("[bench_fused_split] replan=%d phase=%s nodes=%zu fused_ms=%.3f split_ms=%.3f fused_kernel_ms=%.3f "
             "split_kernel_ms=%.3f max|dGain|=%.3e max|dGain|_same_yaw=%.3e yaw_flips=%ld first=%s",
             replan_count, phase, n, fused.wall_ms, split.wall_ms, fused.kernel_ms, split.kernel_ms,
             max_dgain, max_dgain_same_yaw, yaw_flips, fused_first ? "fused" : "split");

    const bool depth_pool_from_production_method = (fused_first == marginal_split);
    if (!depth_pool_from_production_method) {
        run(marginal_split);
    }
    for (size_t i = 0; i < n; ++i) {
        nodes[i]->gain = saved_gain[i];
        nodes[i]->point[3] = saved_yaw[i];
    }
}

void benchmarkRescoreCheck(GainEvaluator& seg, const std::vector<rrt_star::Node*>& tree,
                           const std::function<void(const std::vector<rrt_star::Node*>&)>& evaluate,
                           double lambda, rrt_star::Node* best_node, rrt_star::Node* no_best,
                           const std::string& suite) {
    if (tree.empty() || suite.find("rescore_check") == std::string::npos) {
        return;
    }
    std::vector<rrt_star::Node*> nodes = tree;
    rrt_star::sortByDepth(nodes);
    const size_t n = nodes.size();
    std::vector<rrt_star::Node> saved;
    saved.reserve(n);
    for (rrt_star::Node* nd : nodes) {
        saved.emplace_back(nd->point);
        saved.back().gain = nd->gain;
        saved.back().absolute_gain = nd->absolute_gain;
        saved.back().absolute_yaw = nd->absolute_yaw;
        saved.back().score = nd->score;
        saved.back().cum_gain = nd->cum_gain;
    }

    evaluate(nodes);
    double max_dgain = 0.0;
    long yaw_flips = 0;
    long rewired_scored = 0;
    rrt_star::Node* fresh_best = no_best;
    double fresh_best_score = 0.0;
    for (size_t i = 0; i < n; ++i) {
        rrt_star::Node* nd = nodes[i];
        seg.computeScore(nd, lambda);
        if (nd->score > fresh_best_score) {
            fresh_best_score = nd->score;
            fresh_best = nd;
        }
        max_dgain = std::max(max_dgain, std::abs(nd->gain - saved[i].gain));
        if (std::fabs(std::remainder(nd->point[3] - saved[i].point[3], 2.0 * M_PI)) > 1e-4) {
            ++yaw_flips;
        }
        if (nd->off_steer) {
            ++rewired_scored;
        }
    }
    ROS_INFO("[rescore_check] nodes=%zu max|dGain|=%.3e yaw_flips=%ld best_same=%d rewired_scored=%ld",
             n, max_dgain, yaw_flips, fresh_best == best_node ? 1 : 0, rewired_scored);

    for (size_t i = 0; i < n; ++i) {
        nodes[i]->point[3] = saved[i].point[3];
        nodes[i]->gain = saved[i].gain;
        nodes[i]->absolute_gain = saved[i].absolute_gain;
        nodes[i]->absolute_yaw = saved[i].absolute_yaw;
        nodes[i]->score = saved[i].score;
        nodes[i]->cum_gain = saved[i].cum_gain;
    }
}

// Run the named suites
void runBenchSuite(GainEvaluator& seg, const std::vector<rrt_star::Node*>& nodes,
                   const std::vector<uint8_t>& flat_map, BenchAccum& acc, const std::string& suite,
                   bool optimize_yaw, bool marginal_split, int replan_count, const char* phase) {
    if (nodes.empty()) {
        return;
    }
    if (suite.find("batch_check") != std::string::npos) {
        benchmarkBatchCheck(seg, nodes, optimize_yaw, marginal_split, phase);
    }
    if (suite.find("accuracy") != std::string::npos) {
        benchmarkAccuracy(seg, nodes, flat_map, optimize_yaw, replan_count, phase);
    }
    if (suite.find("timing") != std::string::npos) {
        benchmarkTiming(seg, nodes, flat_map, acc, optimize_yaw, marginal_split, replan_count, phase);
    }
    if (suite.find("fused_vs_split") != std::string::npos) {
        benchmarkFusedVsSplit(seg, nodes, optimize_yaw, marginal_split, replan_count, phase);
    }
}

void logBenchSummary(const BenchAccum& a) {
    if (a.nodes <= 0) {
        return;
    }
    double bn = (double)a.nodes;
    ROS_INFO(
        "\n=== GAIN TIMING (%d nodes) ===\n"
        "GPU G_all : %9.3f ms | %7.4f ms/node total (kernel %9.3f ms | transfer %9.3f ms)\n"
        "GPU abs   : %9.3f ms | %7.4f ms/node total (kernel %9.3f ms | transfer %9.3f ms)\n"
        "CPU G_all : %9.3f ms | %7.4f ms/node\n"
        "CPU abs   : %9.3f ms | %7.4f ms/node\n"
        "==================================================",
        a.nodes,
        a.ms_gall_gpu, a.ms_gall_gpu / bn, a.kernel_gall_gpu, a.ms_gall_gpu - a.kernel_gall_gpu,
        a.ms_abs_gpu, a.ms_abs_gpu / bn, a.kernel_abs_gpu, a.ms_abs_gpu - a.kernel_abs_gpu,
        a.ms_gall_cpu, a.ms_gall_cpu / bn,
        a.ms_abs_cpu, a.ms_abs_cpu / bn);
}

}
