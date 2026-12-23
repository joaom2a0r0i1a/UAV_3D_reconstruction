#include <ros/ros.h>

#include <algorithm>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include "gain_evaluation/gain_evaluator.h"
#include "gain_evaluation/gpu_raycast_launch.h"

void GainEvaluator::throwOnGpuError(const char* stage, size_t needed_bytes) const {
    char cuda_message[256];
    if (!wrapper_take_cuda_error(cuda_message, sizeof(cuda_message))) {
        return;
    }
    std::string what = std::string("[GPU] ") + stage + " failed at voxel " + std::to_string(voxel_size_) + " m";
    if (needed_bytes > 0) {
        what += ", needs " + std::to_string(needed_bytes >> 20) + " MB";
    }
    what += ": " + std::string(cuda_message);
    ROS_FATAL("%s", what.c_str());
    throw std::runtime_error(what);
}

GpuMap GainEvaluator::gpuMap() const {
    return GpuMap{d_map_,
                  cached_dim_.x(), cached_dim_.y(), cached_dim_.z(),
                  (float)cached_origin_.x(), (float)cached_origin_.y(), (float)cached_origin_.z()};
}

GpuSensor GainEvaluator::gpuSensor() const {
    return GpuSensor{voxel_size_, r_max_, fov_y_rad_, fov_p_rad_,
                     (float)(camera_pitch_ * M_PI / 180.0)};
}

void GainEvaluator::cacheMapOnGPU(const std::vector<uint8_t>& flat_map, const Eigen::Vector3d& origin, const Eigen::Vector3i& dim) {
    size_t new_size = flat_map.size() * sizeof(uint8_t);
    if (new_size == 0) {
        return;
    }

    if (d_map_ == nullptr || new_size > cached_map_byte_size_) {
        if (d_map_) {
            wrapper_cuda_free(d_map_);
        }
        wrapper_cuda_malloc(&d_map_, new_size);
        throwOnGpuError("map allocation", new_size);
        cached_map_byte_size_ = new_size;
    }

    wrapper_cuda_memcpy(d_map_, flat_map.data(), new_size);
    throwOnGpuError("map upload", new_size);

    cached_origin_ = origin;
    cached_dim_ = dim;
}

std::vector<float> GainEvaluator::parentCamRows(float yaw) const {
    const float pitch = (float)(camera_pitch_ * M_PI / 180.0);
    float cos_y = cosf(yaw), sin_y = sinf(yaw);
    float cos_p = cosf(pitch), sin_p = sinf(pitch);
    return { sin_y,          -cos_y,          0.0f,
             -sin_p * cos_y, -sin_p * sin_y, -cos_p,
              cos_p * cos_y,  cos_p * sin_y, -sin_p };
}

void GainEvaluator::ensureDepthPool(int n_slots) {
    pool_per_ = depthImagePixels();
    wrapper_depth_pool_ensure(&d_depth_pool_, &pool_capacity_, n_slots, pool_per_);
    throwOnGpuError("depth pool", (size_t)n_slots * pool_per_ * sizeof(float));
}

std::vector<std::pair<double, double>> GainEvaluator::computeGainBatchGPU(const std::vector<double>& pos_x, const std::vector<double>& pos_y, const std::vector<double>& pos_z, const std::vector<float>* fixed_yaws, float* kernel_ms) {
    if (d_map_ == nullptr) {
        ROS_ERROR_THROTTLE(1.0, "[GPU] Map not cached! Call cacheMapOnGPU() first.");
        return {};
    }

    int num_candidates = pos_x.size();
    if (num_candidates == 0) {
        return {};
    }

    std::vector<float> x_f(num_candidates);
    std::vector<float> y_f(num_candidates);
    std::vector<float> z_f(num_candidates);

    for (int i = 0; i < num_candidates; ++i) {
        x_f[i] = static_cast<float>(pos_x[i]);
        y_f[i] = static_cast<float>(pos_y[i]);
        z_f[i] = static_cast<float>(pos_z[i]);
    }

    std::vector<float> results_gain(num_candidates);
    std::vector<float> results_yaw(num_candidates);

    GpuCandidates cands = {x_f.data(), y_f.data(), z_f.data(), num_candidates};
    GpuResult out = {results_gain.data(), results_yaw.data(), nullptr};
    if (fixed_yaws) {
        launch_absolute_gain_batch_fixed(gpuMap(), cands, out, gpuSensor(), fixed_yaws->data(), kernel_ms);
    } else {
        launch_absolute_gain_batch(gpuMap(), cands, out, gpuSensor(), kernel_ms);
    }
    throwOnGpuError("absolute gain batch", 0);

    std::vector<std::pair<double, double>> results;
    results.reserve(num_candidates);
    for (int i = 0; i < num_candidates; ++i) {
        results.push_back({(double)results_gain[i], (double)results_yaw[i]});
    }
    return results;
}

void GainEvaluator::computeMarginalGains(const std::vector<rrt_star::Node*>& nodes, bool optimize_yaw, bool one_parent_only) {
    const int per = depthImagePixels();

    std::unordered_set<rrt_star::Node*> render_set;
    std::map<int, std::vector<rrt_star::Node*>> levels;
    for (rrt_star::Node* nd : nodes) {
        for (rrt_star::Node* a = nd; a && a->parent; a = a->parent) {
            if (render_set.insert(a).second) {
                int depth = 0;
                for (rrt_star::Node* p = a->parent; p; p = p->parent) {
                    ++depth;
                }
                levels[depth].push_back(a);
            }
        }
    }

    std::unordered_map<rrt_star::Node*, std::pair<double, double>> gain_yaw_before_render;
    for (const auto& level : levels) {
        for (rrt_star::Node* a : level.second) {
            gain_yaw_before_render[a] = {a->gain, a->point[3]};
        }
    }

    for (const auto& level : levels) {
        for (rrt_star::Node* nd : level.second) {
            std::vector<float> anc_pos, anc_yaw, anc_R, anc_depth;
            for (rrt_star::Node* a = nd->parent; a != nullptr; a = a->parent) {
                anc_pos.push_back((float)a->point.x());
                anc_pos.push_back((float)a->point.y());
                anc_pos.push_back((float)a->point.z());
                anc_yaw.push_back((float)a->point[3]);
                std::vector<float> R = parentCamRows((float)a->point[3]);
                anc_R.insert(anc_R.end(), R.begin(), R.end());
                if (!a->depth_buffer.empty()) {
                    anc_depth.insert(anc_depth.end(), a->depth_buffer.begin(), a->depth_buffer.end());
                } else {
                    anc_depth.insert(anc_depth.end(), (size_t)per, -1.0f);
                }
                if (one_parent_only) {
                    break;
                }
            }

            std::vector<float> out_depth((size_t)per, (float)r_max_);
            float g = 0.0f, y = 0.0f;
            GpuVec3      cand      = {(float)nd->point.x(), (float)nd->point.y(), (float)nd->point.z()};
            GpuAncestors ancestors = {(int)(anc_pos.size() / 3), anc_pos.data(), anc_yaw.data(), anc_R.data(), anc_depth.data()};
            GpuResult    out       = {&g, &y, out_depth.data()};
            if (optimize_yaw) {
                launch_marginal_gain(gpuMap(), cand, ancestors, out, gpuSensor());
            } else {
                launch_marginal_gain_fixed(gpuMap(), cand, ancestors, out, gpuSensor(), (float)nd->point[3]);
            }
            throwOnGpuError("single-node marginal gain", 0);

            nd->gain = g;
            if (optimize_yaw) {
                nd->point[3] = y;
            }
            nd->depth_buffer = std::move(out_depth);
        }
    }

    std::unordered_set<rrt_star::Node*> inputs(nodes.begin(), nodes.end());
    for (const auto& kv : gain_yaw_before_render) {
        if (!inputs.count(kv.first)) {
            kv.first->gain = kv.second.first;
            kv.first->point[3] = kv.second.second;
        }
    }
}

struct AncestorView {
    double reach;
    double tan_x, tan_y;
    double norm_x, norm_y;
    double max_centre_distance;
};

static AncestorView ancestorView(const GpuSensor& sensor) {
    AncestorView v;
    v.reach = sensor.gain_range;
    v.tan_x = std::tan(0.5 * sensor.fov_y);
    v.tan_y = std::tan(0.5 * sensor.fov_p);
    v.norm_x = 1.0 / std::sqrt(1.0 + v.tan_x * v.tan_x);
    v.norm_y = 1.0 / std::sqrt(1.0 + v.tan_y * v.tan_y);
    v.max_centre_distance = v.reach + v.reach * std::sqrt(1.0 + v.tan_x * v.tan_x + v.tan_y * v.tan_y);
    return v;
}

static bool ancestorViewMisses(const AncestorView& v, const std::vector<float>& R,
                               const Eigen::Vector3d& ancestor, const Eigen::Vector3d& candidate) {
    const Eigen::Vector3d d = candidate - ancestor;
    if (d.norm() > v.max_centre_distance) {
        return true;
    }
    const double qx = R[0] * d.x() + R[1] * d.y() + R[2] * d.z();
    const double qy = R[3] * d.x() + R[4] * d.y() + R[5] * d.z();
    const double qz = R[6] * d.x() + R[7] * d.y() + R[8] * d.z();
    const double sphere_radius = v.reach;
    return qz < kParentNearPlane - sphere_radius || qz > v.reach + sphere_radius ||
           (qx - v.tan_x * qz) * v.norm_x > sphere_radius || (-qx - v.tan_x * qz) * v.norm_x > sphere_radius ||
           (qy - v.tan_y * qz) * v.norm_y > sphere_radius || (-qy - v.tan_y * qz) * v.norm_y > sphere_radius;
}

void GainEvaluator::computeMarginalGainsBatched(const std::vector<rrt_star::Node*>& nodes,
                                                bool optimize_yaw, bool marginal_split, float& kernel_ms,
                                                bool ancestor_cull) {
    kernel_ms = 0.0f;
    if (nodes.empty()) {
        return;
    }
    const bool cull = marginal_split && ancestor_cull;
    const AncestorView view = ancestorView(gpuSensor());

    std::map<int, std::vector<size_t>> levels;
    int max_slot = 0;
    for (size_t i = 0; i < nodes.size(); ++i) {
        int depth = 0;
        for (rrt_star::Node* a = nodes[i]->parent; a != nullptr; a = a->parent) {
            ++depth;
        }
        levels[depth].push_back(i);
        max_slot = std::max(max_slot, nodes[i]->depth_slot);
        for (rrt_star::Node* a = nodes[i]->parent; a != nullptr; a = a->parent) {
            max_slot = std::max(max_slot, a->depth_slot);
        }
    }
    ensureDepthPool(max_slot + 1);

    for (const auto& level : levels) {
        const std::vector<size_t>& idxs = level.second;
        const size_t n = idxs.size();

        std::vector<float> cand_x_f(n), cand_y_f(n), cand_z_f(n), fixed_yaws(n);
        std::vector<int>   anc_offsets(1, 0), depth_idx, out_slot(n);
        std::vector<float> anc_pos, anc_yaw, anc_R;
        for (size_t li = 0; li < n; ++li) {
            rrt_star::Node* nd = nodes[idxs[li]];
            cand_x_f[li] = (float)nd->point.x();
            cand_y_f[li] = (float)nd->point.y();
            cand_z_f[li] = (float)nd->point.z();
            fixed_yaws[li] = (float)nd->point[3];
            out_slot[li]   = nd->depth_slot;
            for (rrt_star::Node* a = nd->parent; a != nullptr; a = a->parent) {
                std::vector<float> R_flat = parentCamRows((float)a->point[3]);
                if (cull && ancestorViewMisses(view, R_flat, a->point.head<3>(), nd->point.head<3>())) {
                    continue;
                }
                anc_pos.push_back((float)a->point.x());
                anc_pos.push_back((float)a->point.y());
                anc_pos.push_back((float)a->point.z());
                anc_yaw.push_back((float)a->point[3]);
                anc_R.insert(anc_R.end(), R_flat.begin(), R_flat.end());
                depth_idx.push_back(a->depth_slot);
            }
            anc_offsets.push_back((int)(anc_pos.size() / 3));
        }

        int nc = (int)n;
        int total = anc_offsets[nc];
        std::vector<float> gains(nc, 0.0f), yaws(nc, 0.0f);
        GpuCandidates cands = {cand_x_f.data(), cand_y_f.data(), cand_z_f.data(), nc};
        GpuAncestorBatch anc = {nc, anc_offsets.data(), total,
                                anc_pos.data(), anc_yaw.data(), anc_R.data(), depth_idx.data()};
        GpuResult out = {gains.data(), yaws.data(), nullptr};

        float ms = 0.0f;
        const float* fy = optimize_yaw ? nullptr : fixed_yaws.data();
        if (marginal_split) {
            launch_marginal_gain_batch_split(gpuMap(), cands, anc, out, gpuSensor(), &ms, fy, d_depth_pool_, out_slot.data(),
                                             &marginal_scratch_);
        } else {
            launch_marginal_gain_batch_fused(gpuMap(), cands, anc, out, gpuSensor(), &ms, fy, d_depth_pool_, out_slot.data());
        }
        throwOnGpuError(marginal_split ? "ancestor-parallel marginal batch" : "fused marginal batch", 0);
        kernel_ms += ms;

        for (size_t li = 0; li < n; ++li) {
            rrt_star::Node* node = nodes[idxs[li]];
            node->gain = gains[li];
            if (optimize_yaw) {
                node->point[3] = yaws[li];
            }
            node->depth_in_pool = true;
        }
    }
}

GainEvaluator::EvalCompute GainEvaluator::evalComputeFromString(const std::string& name) {
    return name == "gpu" ? EvalCompute::kGpu : EvalCompute::kCpu;
}

void GainEvaluator::fillUnsetAbsoluteGains(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map,
                                           EvalCompute eval_compute) {
    std::vector<rrt_star::Node*> todo;
    todo.reserve(nodes.size());
    for (rrt_star::Node* n : nodes) {
        if (n->absolute_gain < 0.0) {
            todo.push_back(n);
        }
    }
    if (todo.empty()) {
        return;
    }

    if (eval_compute == EvalCompute::kGpu) {
        std::vector<double> x(todo.size()), y(todo.size()), z(todo.size());
        for (size_t i = 0; i < todo.size(); ++i) {
            x[i] = todo[i]->point.x();
            y[i] = todo[i]->point.y();
            z[i] = todo[i]->point.z();
        }
        auto res = computeGainBatchGPU(x, y, z);
        for (size_t i = 0; i < todo.size(); ++i) {
            todo[i]->absolute_gain = res[i].first;
            todo[i]->absolute_yaw = res[i].second;
        }
    } else {
        for (size_t i = 0; i < todo.size(); ++i) {
            Eigen::Vector4d p = todo[i]->point;
            auto r = computeGainCPU_FlatMap(flat_map, p);
            todo[i]->absolute_gain = r.first;
            todo[i]->absolute_yaw = r.second;
        }
    }
}

void GainEvaluator::evaluateGains(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map,
                                  const GainConfig& cfg, float& marg_kernel_ms, float& abs_kernel_ms) {
    if (nodes.empty()) {
        return;
    }
    const bool gpu = (cfg.eval_compute == EvalCompute::kGpu);

    if (cfg.marginal_gain && gpu) {
        computeMarginalGainsBatched(nodes, cfg.optimize_yaw, cfg.marginal_split, marg_kernel_ms);
        if (cfg.also_track_absolute) {
            fillUnsetAbsoluteGains(nodes, flat_map, cfg.eval_compute);
        }
    } else if (!cfg.marginal_gain && gpu) {
        std::vector<double> x(nodes.size()), y(nodes.size()), z(nodes.size());
        std::vector<float> fixed_yaws(nodes.size());
        for (size_t i = 0; i < nodes.size(); ++i) {
            x[i] = nodes[i]->point.x();
            y[i] = nodes[i]->point.y();
            z[i] = nodes[i]->point.z();
            fixed_yaws[i] = (float)nodes[i]->point[3];
        }
        abs_kernel_ms = 0.0f;
        auto res = computeGainBatchGPU(x, y, z, cfg.optimize_yaw ? nullptr : &fixed_yaws, &abs_kernel_ms);
        for (size_t i = 0; i < nodes.size(); ++i) {
            nodes[i]->gain = res[i].first;
            if (cfg.optimize_yaw) {
                nodes[i]->point[3] = res[i].second;
            }
            if (cfg.also_track_absolute) {
                nodes[i]->absolute_gain = res[i].first;
                nodes[i]->absolute_yaw = res[i].second;
            }
        }
    } else if (cfg.marginal_gain && !gpu) {
        std::vector<rrt_star::Node*> ordered(nodes);
        rrt_star::sortByDepth(ordered);
        const bool one_parent_only = false;
        const bool commit_observed = true;
        for (rrt_star::Node* nd : ordered) {
            auto r = computeMarginalGainCPU_AllAncestors(flat_map, nd, cfg.optimize_yaw ? NAN : nd->point[3],
                                                         one_parent_only, commit_observed);
            nd->gain = r.first;
            if (cfg.optimize_yaw) {
                nd->point[3] = r.second;
            }
        }
        if (cfg.also_track_absolute) {
            fillUnsetAbsoluteGains(nodes, flat_map, cfg.eval_compute);
        }
    } else {
        for (rrt_star::Node* nd : nodes) {
            auto r = computeGainCPU_FlatMap(flat_map, nd->point, cfg.optimize_yaw ? NAN : nd->point[3]);
            nd->gain = r.first;
            if (cfg.optimize_yaw) {
                nd->point[3] = r.second;
            }
            if (cfg.also_track_absolute) {
                nd->absolute_gain = r.first;
                nd->absolute_yaw = r.second;
            }
        }
    }
}

void GainEvaluator::evaluateGains(const std::vector<kino_rrt_star::Trajectory*>& trajectories, const std::vector<uint8_t>& flat_map,
                                  const GainConfig& cfg, float& abs_kernel_ms) {
    std::vector<std::pair<double, double>> results;
    if (cfg.eval_compute == EvalCompute::kGpu) {
        std::vector<double> x, y, z;
        std::vector<float> fixed_yaws;
        for (const kino_rrt_star::Trajectory* trajectory : trajectories) {
            const Eigen::Vector4d& end = trajectory->TrajectoryPoints.back()->point;
            x.push_back(end.x());
            y.push_back(end.y());
            z.push_back(end.z());
            fixed_yaws.push_back((float)end[3]);
        }
        results = computeGainBatchGPU(x, y, z, cfg.optimize_yaw ? nullptr : &fixed_yaws, &abs_kernel_ms);
    } else {
        for (const kino_rrt_star::Trajectory* trajectory : trajectories) {
            const Eigen::Vector4d& end = trajectory->TrajectoryPoints.back()->point;
            results.push_back(computeGainCPU_FlatMap(flat_map, end, cfg.optimize_yaw ? NAN : end[3]));
        }
    }
    for (size_t i = 0; i < results.size(); ++i) {
        trajectories[i]->gain = results[i].first;
        if (cfg.optimize_yaw) {
            trajectories[i]->target_heading = results[i].second;
        }
    }
}

std::pair<double, double> GainEvaluator::checkMarginalBatchedAgainstReference(const std::vector<rrt_star::Node*>& nodes, bool optimize_yaw, bool marginal_split, long& yaw_flips) {
    float ms = 0.0f;
    computeMarginalGainsBatched(nodes, optimize_yaw, marginal_split, ms);
    std::vector<double> pool_gain(nodes.size()), pool_yaw(nodes.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
        pool_gain[i] = nodes[i]->gain;
        pool_yaw[i] = nodes[i]->point[3];
    }

    const bool one_parent_only = false;
    computeMarginalGains(nodes, optimize_yaw, one_parent_only);
    double max_diff = 0.0, max_dyaw = 0.0;
    yaw_flips = 0;
    for (size_t i = 0; i < nodes.size(); ++i) {
        max_diff = std::max(max_diff, std::abs(nodes[i]->gain - pool_gain[i]));
        if (!optimize_yaw) {
            continue;
        }
        double dyaw = std::fabs(std::remainder(nodes[i]->point[3] - pool_yaw[i], 2.0 * M_PI));
        max_dyaw = std::max(max_dyaw, dyaw);
        if (dyaw > 1e-4) {
            ++yaw_flips;
        }
    }
    return {max_diff, max_dyaw};
}
