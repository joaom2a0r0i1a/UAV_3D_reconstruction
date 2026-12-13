#include <algorithm>
#include <atomic>
#include <map>
#include <thread>
#include <unordered_map>

#include "gain_evaluation/gain_evaluator.h"
#include "gain_evaluation/gpu_raycast_launch.h"

static constexpr int kPackBitsPerAxis = 21;
static constexpr int kPackAxisMask = (1 << kPackBitsPerAxis) - 1;

inline uint64_t GainEvaluator::pack_index(int x, int y, int z) {
    return ((uint64_t)(x & kPackAxisMask) << (2 * kPackBitsPerAxis)) |
           ((uint64_t)(y & kPackAxisMask) << kPackBitsPerAxis) |
           ((uint64_t)(z & kPackAxisMask));
}

static int cpu_window_start_bin(double yaw, float fov_y_rad, float dtheta_rad, int theta_bins) {
    int start = (int)std::floor(((float)yaw - 0.5f * fov_y_rad + (float)M_PI) / dtheta_rad + 0.5f);
    return ((start % theta_bins) + theta_bins) % theta_bins;
}

GainEvaluator::ScanParams GainEvaluator::scanParams() const {
    ScanParams s;
    angular_resolution(r_max_, voxel_size_, s.theta_bins, s.dtheta, s.dphi);
    float camera_pitch = (float)(camera_pitch_ * M_PI / 180.0);
    float phi_center = ((float)M_PI * 0.5f) + camera_pitch;
    s.phi_start = phi_center - (fov_p_rad_ * 0.5f);
    return s;
}

std::pair<double, double> GainEvaluator::pickYawWindow(const std::vector<float>& yaw_gains, float dtheta_rad,
                                                       int theta_bins, double fixed_yaw,
                                                       int* out_best_idx, int* out_sectors) const {
    int sectors = angular_bins(fov_y_rad_, dtheta_rad);
    if (sectors < 1) {
        sectors = 1;
    }
    if (out_sectors) {
        *out_sectors = sectors;
    }

    float max_gain = 0.0f;
    int best_idx = 0;
    if (!std::isnan(fixed_yaw)) {
        best_idx = cpu_window_start_bin(fixed_yaw, fov_y_rad_, dtheta_rad, theta_bins);
        max_gain = yaw_window_gain(yaw_gains.data(), theta_bins, sectors, best_idx);
        if (out_best_idx) {
            *out_best_idx = best_idx;
        }
        return std::make_pair((double)max_gain, fixed_yaw);
    }

    best_idx = lowest_tied_yaw_start(yaw_gains.data(), theta_bins, sectors);
    max_gain = yaw_window_gain(yaw_gains.data(), theta_bins, sectors, best_idx);
    if (out_best_idx) {
        *out_best_idx = best_idx;
    }
    float center_angle = (-(float)M_PI + (best_idx * dtheta_rad)) + (fov_y_rad_ * 0.5f);
    if (center_angle > (float)M_PI) {
        center_angle -= (2.0f * (float)M_PI);
    }
    return std::make_pair((double)max_gain, (double)center_angle);
}

std::pair<double, double> GainEvaluator::computeGainCPU_FlatMap(const std::vector<uint8_t>& flat_map, const Eigen::Vector4d& pose, double fixed_yaw) {
    ScanParams sp = scanParams();
    float dtheta_rad = sp.dtheta, dphi_rad = sp.dphi, phi_start = sp.phi_start;
    int theta_bins = sp.theta_bins;

    std::vector<float> yaw_gains(theta_bins, 0.0f);

    for (int t_idx = 0; t_idx < theta_bins; ++t_idx) {
        float theta = -(float)M_PI + (t_idx * dtheta_rad);

        for (int _r = 0, _nr = angular_bins(fov_p_rad_, dphi_rad); _r < _nr; ++_r) {
            float phi = phi_start + _r * dphi_rad;
            float sin_phi = sinf(phi);
            float dir_x = cosf(theta) * sin_phi;
            float dir_y = sinf(theta) * sin_phi;
            float dir_z = cosf(phi);

            float start_x = pose.x();
            float start_y = pose.y();
            float start_z = pose.z();

            float gx = (start_x - (float)cached_origin_.x()) / voxel_size_;
            float gy = (start_y - (float)cached_origin_.y()) / voxel_size_;
            float gz = (start_z - (float)cached_origin_.z()) / voxel_size_;

            int ix = std::floor(gx);
            int iy = std::floor(gy);
            int iz = std::floor(gz);

            int stepX = (dir_x > 0) ? 1 : ((dir_x < 0) ? -1 : 0);
            int stepY = (dir_y > 0) ? 1 : ((dir_y < 0) ? -1 : 0);
            int stepZ = (dir_z > 0) ? 1 : ((dir_z < 0) ? -1 : 0);

            float tDeltaX = (fabsf(dir_x) > 1e-9f) ? fabsf(1.0f / dir_x) : 1e30f;
            float tDeltaY = (fabsf(dir_y) > 1e-9f) ? fabsf(1.0f / dir_y) : 1e30f;
            float tDeltaZ = (fabsf(dir_z) > 1e-9f) ? fabsf(1.0f / dir_z) : 1e30f;

            float tMaxX, tMaxY, tMaxZ;

            if (stepX > 0) {
                tMaxX = (ix + 1.0f - gx) * tDeltaX;
            } else {
                tMaxX = (gx - ix) * tDeltaX;
            }

            if (stepY > 0) {
                tMaxY = (iy + 1.0f - gy) * tDeltaY;
            } else {
                tMaxY = (gy - iy) * tDeltaY;
            }

            if (stepZ > 0) {
                tMaxZ = (iz + 1.0f - gz) * tDeltaZ;
            } else {
                tMaxZ = (gz - iz) * tDeltaZ;
            }

            float ray_gain = 0.0f;
            float t = 0.0f;
            float max_t = r_max_ / voxel_size_;

            while (t < max_t) {
                if (ix >= 0 && ix < cached_dim_.x() &&
                    iy >= 0 && iy < cached_dim_.y() &&
                    iz >= 0 && iz < cached_dim_.z()) {
                    size_t idx = voxel_flat_index(ix, iy, iz, cached_dim_.x(), cached_dim_.y());
                    uint8_t val = flat_map[idx];

                    if (val == kOccupied) {
                        break;
                    } else if (val == kUnknown) {
                        float t_exit = fminf(fminf(tMaxX, fminf(tMaxY, tMaxZ)), max_t);
                        if (t_exit > t) {
                            float dr = (t_exit - t) * voxel_size_;
                            float r = t * voxel_size_;
                            ray_gain += ray_segment_gain(r, dr, dtheta_rad, sin_phi, dphi_rad);
                        }
                    }
                }

                if (tMaxX < tMaxY && tMaxX < tMaxZ) {
                    ix += stepX;
                    t = tMaxX;
                    tMaxX += tDeltaX;
                } else if (tMaxY < tMaxZ) {
                    iy += stepY;
                    t = tMaxY;
                    tMaxY += tDeltaY;
                } else {
                    iz += stepZ;
                    t = tMaxZ;
                    tMaxZ += tDeltaZ;
                }
            }

            if (ray_gain > 0) {
                yaw_gains[t_idx] += ray_gain;
            }
        }
    }

    return pickYawWindow(yaw_gains, dtheta_rad, theta_bins, fixed_yaw);
}

std::pair<double, double> GainEvaluator::computeMarginalGainCPU_AllAncestors(const std::vector<uint8_t>& flat_map, rrt_star::Node* candidate_node, double fixed_yaw, bool one_parent_only, bool commit_observed) {

    std::unordered_set<uint64_t> ancestor_union;
    for (rrt_star::Node* a = candidate_node->parent; a != nullptr; a = a->parent) {
        for (const auto& kv : a->observed_unknown_voxels) {
            ancestor_union.insert(kv.first);
        }
        if (one_parent_only) {
            break;
        }
    }

    float ox = cached_origin_.x();
    float oy = cached_origin_.y();
    float oz = cached_origin_.z();
    int dim_x = cached_dim_.x();
    int dim_y = cached_dim_.y();
    int dim_z = cached_dim_.z();

    ScanParams sp = scanParams();
    float dtheta_rad = sp.dtheta, dphi_rad = sp.dphi, phi_start = sp.phi_start;
    int theta_bins = sp.theta_bins;

    std::vector<float> yaw_gains(theta_bins, 0.0f);
    std::vector<std::vector<uint64_t>> seen_keys_per_bin;
    if (commit_observed) {
        seen_keys_per_bin.resize(theta_bins);
    }

    for (int t_idx = 0; t_idx < theta_bins; ++t_idx) {
        float theta = -M_PI + (t_idx * dtheta_rad);
        for (int _r = 0, _nr = angular_bins(fov_p_rad_, dphi_rad); _r < _nr; ++_r) {
            float phi = phi_start + _r * dphi_rad;
            float sin_phi = sin(phi);
            float dir_x = cos(theta) * sin_phi;
            float dir_y = sin(theta) * sin_phi;
            float dir_z = cos(phi);

            float gx = (candidate_node->point.x() - ox) / voxel_size_;
            float gy = (candidate_node->point.y() - oy) / voxel_size_;
            float gz = (candidate_node->point.z() - oz) / voxel_size_;

            int ix = std::floor(gx);
            int iy = std::floor(gy);
            int iz = std::floor(gz);

            int stepX = (dir_x > 0) ? 1 : ((dir_x < 0) ? -1 : 0);
            int stepY = (dir_y > 0) ? 1 : ((dir_y < 0) ? -1 : 0);
            int stepZ = (dir_z > 0) ? 1 : ((dir_z < 0) ? -1 : 0);
            float tDeltaX = (dir_x != 0.0f) ? std::abs(1.0f / dir_x) : 1e30f;
            float tDeltaY = (dir_y != 0.0f) ? std::abs(1.0f / dir_y) : 1e30f;
            float tDeltaZ = (dir_z != 0.0f) ? std::abs(1.0f / dir_z) : 1e30f;
            float tMaxX = (stepX > 0) ? (ix + 1.0f - gx) * tDeltaX : (gx - ix) * tDeltaX;
            float tMaxY = (stepY > 0) ? (iy + 1.0f - gy) * tDeltaY : (gy - iy) * tDeltaY;
            float tMaxZ = (stepZ > 0) ? (iz + 1.0f - gz) * tDeltaZ : (gz - iz) * tDeltaZ;

            float ray_gain = 0.0f;
            float t = 0.0f;
            float max_t = r_max_ / voxel_size_;
            while (t < max_t) {
                if (ix >= 0 && ix < dim_x && iy >= 0 && iy < dim_y && iz >= 0 && iz < dim_z) {
                    size_t flat_idx = voxel_flat_index(ix, iy, iz, dim_x, dim_y);
                    uint8_t global_val = flat_map[flat_idx];
                    if (global_val == kOccupied) {
                        break;
                    } else if (global_val == kUnknown) {
                        uint64_t key = pack_index(ix, iy, iz);
                        if (commit_observed) {
                            seen_keys_per_bin[t_idx].push_back(key);
                        }
                        bool ancestor_saw_it = (ancestor_union.find(key) != ancestor_union.end());
                        if (!ancestor_saw_it) {
                            float t_exit = std::min({tMaxX, tMaxY, tMaxZ});
                            if (t_exit > max_t) {
                                t_exit = max_t;
                            }
                            float dt = t_exit - t;
                            float dr = dt * voxel_size_;
                            float r = t * voxel_size_;
                            ray_gain += ray_segment_gain(r, dr, dtheta_rad, sin_phi, dphi_rad);
                        }
                    }
                }
                if (tMaxX < tMaxY && tMaxX < tMaxZ) {
                    ix += stepX;
                    t = tMaxX;
                    tMaxX += tDeltaX;
                } else if (tMaxY < tMaxZ) {
                    iy += stepY;
                    t = tMaxY;
                    tMaxY += tDeltaY;
                } else {
                    iz += stepZ;
                    t = tMaxZ;
                    tMaxZ += tDeltaZ;
                }
            }
            if (ray_gain > 0) {
                yaw_gains[t_idx] += ray_gain;
            }
        }
    }

    int sectors = 0, best_idx = 0;
    std::pair<double, double> win = pickYawWindow(yaw_gains, dtheta_rad, theta_bins, fixed_yaw, &best_idx, &sectors);
    double max_gain = win.first;
    if (commit_observed) {
        candidate_node->observed_unknown_voxels.clear();
        for (int k = 0; k < sectors; ++k) {
            int idx = (best_idx + k) % theta_bins;
            for (uint64_t key : seen_keys_per_bin[idx]) {
                candidate_node->observed_unknown_voxels[key] = 1;
            }
        }
    }
    return win;
}

void GainEvaluator::computeMarginalGainsCPU_DFS(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map, bool optimize_yaw) {
    std::unordered_map<rrt_star::Node*, std::vector<rrt_star::Node*>> children;
    for (rrt_star::Node* nd : nodes) {
        children[nd];
    }
    std::vector<rrt_star::Node*> starts;
    for (rrt_star::Node* nd : nodes) {
        auto it = children.find(nd->parent);
        if (it == children.end()) {
            starts.push_back(nd);
        } else {
            it->second.push_back(nd);
        }
    }

    std::vector<uint32_t> count(flat_map.size(), 0);

    float ox = cached_origin_.x();
    float oy = cached_origin_.y();
    float oz = cached_origin_.z();
    int dim_x = cached_dim_.x();
    int dim_y = cached_dim_.y();
    int dim_z = cached_dim_.z();

    ScanParams sp = scanParams();
    float dtheta_rad = sp.dtheta, dphi_rad = sp.dphi, phi_start = sp.phi_start;
    int theta_bins = sp.theta_bins;

    struct Frame {
        rrt_star::Node* node;
        size_t next_child;
        std::vector<size_t> seen;
    };
    std::vector<Frame> stack;

    for (rrt_star::Node* start : starts) {
        rrt_star::Node* entering = start;
        while (entering != nullptr || !stack.empty()) {
            if (entering == nullptr) {
                Frame& top = stack.back();
                const std::vector<rrt_star::Node*>& kids = children[top.node];
                if (top.next_child < kids.size()) {
                    entering = kids[top.next_child++];
                } else {
                    for (size_t idx : top.seen) {
                        --count[idx];
                    }
                    stack.pop_back();
                }
                continue;
            }

            std::vector<float> yaw_gains(theta_bins, 0.0f);
            std::vector<std::vector<size_t>> seen_per_bin(theta_bins);

            for (int t_idx = 0; t_idx < theta_bins; ++t_idx) {
                float theta = -M_PI + (t_idx * dtheta_rad);
                for (int _r = 0, _nr = angular_bins(fov_p_rad_, dphi_rad); _r < _nr; ++_r) {
                    float phi = phi_start + _r * dphi_rad;
                    float sin_phi = sin(phi);
                    float dir_x = cos(theta) * sin_phi;
                    float dir_y = sin(theta) * sin_phi;
                    float dir_z = cos(phi);

                    float gx = (entering->point.x() - ox) / voxel_size_;
                    float gy = (entering->point.y() - oy) / voxel_size_;
                    float gz = (entering->point.z() - oz) / voxel_size_;

                    int ix = std::floor(gx);
                    int iy = std::floor(gy);
                    int iz = std::floor(gz);

                    int stepX = (dir_x > 0) ? 1 : ((dir_x < 0) ? -1 : 0);
                    int stepY = (dir_y > 0) ? 1 : ((dir_y < 0) ? -1 : 0);
                    int stepZ = (dir_z > 0) ? 1 : ((dir_z < 0) ? -1 : 0);
                    float tDeltaX = (dir_x != 0.0f) ? std::abs(1.0f / dir_x) : 1e30f;
                    float tDeltaY = (dir_y != 0.0f) ? std::abs(1.0f / dir_y) : 1e30f;
                    float tDeltaZ = (dir_z != 0.0f) ? std::abs(1.0f / dir_z) : 1e30f;
                    float tMaxX = (stepX > 0) ? (ix + 1.0f - gx) * tDeltaX : (gx - ix) * tDeltaX;
                    float tMaxY = (stepY > 0) ? (iy + 1.0f - gy) * tDeltaY : (gy - iy) * tDeltaY;
                    float tMaxZ = (stepZ > 0) ? (iz + 1.0f - gz) * tDeltaZ : (gz - iz) * tDeltaZ;

                    float ray_gain = 0.0f;
                    float t = 0.0f;
                    float max_t = r_max_ / voxel_size_;
                    while (t < max_t) {
                        if (ix >= 0 && ix < dim_x && iy >= 0 && iy < dim_y && iz >= 0 && iz < dim_z) {
                            size_t flat_idx = voxel_flat_index(ix, iy, iz, dim_x, dim_y);
                            uint8_t global_val = flat_map[flat_idx];
                            if (global_val == kOccupied) {
                                break;
                            } else if (global_val == kUnknown) {
                                seen_per_bin[t_idx].push_back(flat_idx);
                                if (count[flat_idx] == 0) {
                                    float t_exit = std::min({tMaxX, tMaxY, tMaxZ});
                                    if (t_exit > max_t) {
                                        t_exit = max_t;
                                    }
                                    float dt = t_exit - t;
                                    float dr = dt * voxel_size_;
                                    float r = t * voxel_size_;
                                    ray_gain += ray_segment_gain(r, dr, dtheta_rad, sin_phi, dphi_rad);
                                }
                            }
                        }
                        if (tMaxX < tMaxY && tMaxX < tMaxZ) {
                            ix += stepX;
                            t = tMaxX;
                            tMaxX += tDeltaX;
                        } else if (tMaxY < tMaxZ) {
                            iy += stepY;
                            t = tMaxY;
                            tMaxY += tDeltaY;
                        } else {
                            iz += stepZ;
                            t = tMaxZ;
                            tMaxZ += tDeltaZ;
                        }
                    }
                    if (ray_gain > 0) {
                        yaw_gains[t_idx] += ray_gain;
                    }
                }
            }

            int sectors = 0, best_idx = 0;
            std::pair<double, double> win = pickYawWindow(yaw_gains, dtheta_rad, theta_bins,
                                                          optimize_yaw ? NAN : entering->point[3], &best_idx, &sectors);
            entering->gain = win.first;
            if (optimize_yaw) {
                entering->point[3] = win.second;
            }

            std::vector<size_t> seen;
            for (int k = 0; k < sectors; ++k) {
                const std::vector<size_t>& bin = seen_per_bin[(best_idx + k) % theta_bins];
                seen.insert(seen.end(), bin.begin(), bin.end());
            }
            std::sort(seen.begin(), seen.end());
            seen.erase(std::unique(seen.begin(), seen.end()), seen.end());
            for (size_t idx : seen) {
                ++count[idx];
            }
            stack.push_back({entering, 0, std::move(seen)});
            entering = nullptr;
        }
    }
}

void GainEvaluator::computeMarginalGainsCPU_Threaded(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map, bool optimize_yaw, int threads) {
    std::map<int, std::vector<rrt_star::Node*>> levels;
    for (rrt_star::Node* nd : nodes) {
        int depth = 0;
        for (rrt_star::Node* a = nd->parent; a != nullptr; a = a->parent) {
            ++depth;
        }
        levels[depth].push_back(nd);
    }

    const bool one_parent_only = false;
    const bool commit_observed = true;
    for (const auto& level : levels) {
        const std::vector<rrt_star::Node*>& lv = level.second;
        std::atomic<size_t> next{0};
        int workers = std::min<int>(threads, (int)lv.size());
        std::vector<std::thread> pool;
        for (int w = 0; w < workers; ++w) {
            pool.emplace_back([&]() {
                for (size_t i = next++; i < lv.size(); i = next++) {
                    rrt_star::Node* nd = lv[i];
                    auto r = computeMarginalGainCPU_AllAncestors(flat_map, nd, optimize_yaw ? NAN : nd->point[3],
                                                                 one_parent_only, commit_observed);
                    nd->gain = r.first;
                    if (optimize_yaw) {
                        nd->point[3] = r.second;
                    }
                }
            });
        }
        for (std::thread& th : pool) {
            th.join();
        }
    }
}

std::vector<float> GainEvaluator::computeDepthBufferCPU(const Eigen::Vector4d& pose, const std::vector<uint8_t>& flat_map, const std::vector<float>& parent_R) {
    float dr = voxel_size_;
    float r_max = r_max_;
    ParentCameraConfig cam = derive_camera_config(r_max_, voxel_size_, fov_y_rad_, fov_p_rad_);

    std::vector<float> cpu_buffer(cam.p_width * cam.p_height);

    float r0x = parent_R[0], r0y = parent_R[1], r0z = parent_R[2];
    float r1x = parent_R[3], r1y = parent_R[4], r1z = parent_R[5];
    float r2x = parent_R[6], r2y = parent_R[7], r2z = parent_R[8];

    float ox = (float)cached_origin_.x();
    float oy = (float)cached_origin_.y();
    float oz = (float)cached_origin_.z();
    int dim_x = cached_dim_.x();
    int dim_y = cached_dim_.y();
    int dim_z = cached_dim_.z();

    float pos_x = (float)pose[0];
    float pos_y = (float)pose[1];
    float pos_z = (float)pose[2];

    for (int v = 0; v < cam.p_height; ++v) {
        for (int u = 0; u < cam.p_width; ++u) {
            int global_ray_idx = v * cam.p_width + u;

            float x_cam = (u - cam.cx) / cam.fx;
            float y_cam = (v - cam.cy) / cam.fy;
            float z_cam = 1.0f;

            float dir_x = x_cam * r0x + y_cam * r1x + z_cam * r2x;
            float dir_y = x_cam * r0y + y_cam * r1y + z_cam * r2y;
            float dir_z = x_cam * r0z + y_cam * r1z + z_cam * r2z;

            float norm = sqrtf(dir_x * dir_x + dir_y * dir_y + dir_z * dir_z);
            float inv_norm = 1.0f / norm;
            dir_x *= inv_norm;
            dir_y *= inv_norm;
            dir_z *= inv_norm;

            float t = 0.0f;
            float final_depth = r_max;
            float max_t_vox = r_max / dr;

            float gx = (pos_x - ox) / dr;
            float gy = (pos_y - oy) / dr;
            float gz = (pos_z - oz) / dr;

            int ix = floor(gx);
            int iy = floor(gy);
            int iz = floor(gz);

            int stepX = (dir_x > 0.0f) ? 1 : ((dir_x < 0.0f) ? -1 : 0);
            int stepY = (dir_y > 0.0f) ? 1 : ((dir_y < 0.0f) ? -1 : 0);
            int stepZ = (dir_z > 0.0f) ? 1 : ((dir_z < 0.0f) ? -1 : 0);

            float tDeltaX = (fabsf(dir_x) > 1e-9f) ? fabsf(1.0f / dir_x) : 1e30f;
            float tDeltaY = (fabsf(dir_y) > 1e-9f) ? fabsf(1.0f / dir_y) : 1e30f;
            float tDeltaZ = (fabsf(dir_z) > 1e-9f) ? fabsf(1.0f / dir_z) : 1e30f;

            float tMaxX = (stepX > 0) ? (ix + 1.0f - gx) * tDeltaX : (gx - ix) * tDeltaX;
            float tMaxY = (stepY > 0) ? (iy + 1.0f - gy) * tDeltaY : (gy - iy) * tDeltaY;
            float tMaxZ = (stepZ > 0) ? (iz + 1.0f - gz) * tDeltaZ : (gz - iz) * tDeltaZ;

            while (t < max_t_vox) {
                if (ix >= 0 && ix < dim_x && iy >= 0 && iy < dim_y && iz >= 0 && iz < dim_z) {
                    size_t flat_idx = voxel_flat_index(ix, iy, iz, dim_x, dim_y);

                    uint8_t val = flat_map[flat_idx];

                    if (val == kOccupied) {
                        final_depth = t * dr;
                        break;
                    }
                }

                if (tMaxX < tMaxY && tMaxX < tMaxZ) {
                    ix += stepX;
                    t = tMaxX;
                    tMaxX += tDeltaX;
                } else if (tMaxY < tMaxZ) {
                    iy += stepY;
                    t = tMaxY;
                    tMaxY += tDeltaY;
                } else {
                    iz += stepZ;
                    t = tMaxZ;
                    tMaxZ += tDeltaZ;
                }
            }

            float dist_sq = x_cam * x_cam + y_cam * y_cam + 1.0f;
            float cos_theta = 1.0f / sqrtf(dist_sq);

            cpu_buffer[global_ray_idx] = final_depth * cos_theta;
        }
    }

    return cpu_buffer;
}
