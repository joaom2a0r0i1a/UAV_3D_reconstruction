#include <ros/ros.h>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <random>
#include <algorithm>
#include <chrono>
#include <string>
#include <thread>

#include "gain_evaluation/gpu_raycast_launch.h"
#include "gain_evaluation/gain_evaluator.h"

struct Batch {
    int32_t dx, dy, dz;
    float   ox, oy, oz;
    float   voxel, r_max, fov_y, fov_p, pitch;
    int32_t p_width, p_height;
    int32_t num_candidates, total_ancestors, num_nodes;
    std::vector<uint8_t> map;
    std::vector<float> cx, cy, cz;
    std::vector<int32_t> offsets;
    std::vector<float> apos, ayaw, aR;
    std::vector<float> adepth;
    std::vector<int32_t> depth_idx;
    size_t per() const {
        return (size_t)p_width * p_height;
    }
};

static void synthesize(Batch& b, int nc, int max_depth, int D) {
    b.voxel = 0.2f;
    b.r_max = 5.0f;
    b.fov_y = 1.51844f;
    b.fov_p = 1.0123f;
    b.pitch = 0.1745f;
    b.dx = b.dy = b.dz = D;
    b.ox = b.oy = b.oz = 0.0f;
    b.p_width  = (int)ceil((2.0f * b.r_max * tanf(b.fov_y * 0.5f)) / b.voxel);
    b.p_height = (int)ceil((2.0f * b.r_max * tanf(b.fov_p * 0.5f)) / b.voxel);
    size_t per = b.per();

    std::mt19937 rng(12345);
    size_t ncells = (size_t)D * D * D;
    b.map.assign(ncells, kUnknown);
    std::uniform_int_distribution<size_t> cell(0, ncells - 1);
    for (size_t i = 0; i < ncells / 40; ++i) {
        b.map[cell(rng)] = kOccupied;
    }

    const float c = D * b.voxel * 0.5f;
    std::uniform_real_distribution<float> jitter(-D * b.voxel * 0.2f, D * b.voxel * 0.2f);
    b.cx.resize(nc);
    b.cy.resize(nc);
    b.cz.resize(nc);
    for (int i = 0; i < nc; ++i) {
        b.cx[i] = c + jitter(rng);
        b.cy[i] = c + jitter(rng);
        b.cz[i] = c + jitter(rng);
    }

    b.offsets.assign(nc + 1, 0);
    std::uniform_int_distribution<int> depthd(1, max_depth);
    for (int i = 0; i < nc; ++i) {
        b.offsets[i + 1] = b.offsets[i] + depthd(rng);
    }
    int total = b.offsets[nc];
    b.num_candidates = nc;
    b.total_ancestors = total;

    const size_t POOL_BUDGET = (size_t)5 * 1024 * 1024 * 1024;
    int pool_cap = (int)std::min<size_t>((size_t)nc, POOL_BUDGET / (per * sizeof(float)));
    b.num_nodes = std::max(1, pool_cap);
    b.adepth.resize((size_t)b.num_nodes * per);
    std::uniform_real_distribution<float> depthv(b.r_max * 0.3f, b.r_max * 0.9f);
    for (size_t j = 0; j < b.adepth.size(); ++j) {
        b.adepth[j] = depthv(rng);
    }

    b.apos.resize(3 * total);
    b.ayaw.resize(total);
    b.aR.resize(9 * total);
    b.depth_idx.resize(total);
    std::uniform_real_distribution<float> yawd(-M_PI, M_PI);
    std::uniform_real_distribution<float> near(-0.5f, 0.5f);
    std::uniform_int_distribution<int> poold(0, b.num_nodes - 1);
    for (int ci = 0; ci < nc; ++ci) {
        for (int k = b.offsets[ci]; k < b.offsets[ci + 1]; ++k) {
            b.apos[3 * k + 0] = b.cx[ci] + near(rng);
            b.apos[3 * k + 1] = b.cy[ci] + near(rng);
            b.apos[3 * k + 2] = b.cz[ci] + near(rng);
            b.ayaw[k] = yawd(rng);
            b.aR[9 * k + 0] = 1;
            b.aR[9 * k + 1] = 0;
            b.aR[9 * k + 2] = 0;
            b.aR[9 * k + 3] = 0;
            b.aR[9 * k + 4] = 1;
            b.aR[9 * k + 5] = 0;
            b.aR[9 * k + 6] = 0;
            b.aR[9 * k + 7] = 0;
            b.aR[9 * k + 8] = 1;
            b.depth_idx[k] = poold(rng);
        }
    }
}

static GpuAncestorBatch ancestor_batch(const Batch& b, int N, int total_N) {
    return GpuAncestorBatch{N, b.offsets.data(), total_N, b.apos.data(), b.ayaw.data(),
                            b.aR.data(), b.depth_idx.data()};
}

static float* make_pool(const Batch& b, int N, std::vector<int>& out_slot) {
    int per_i = (int)b.per();
    float* d_pool = nullptr;
    int cap = 0;
    wrapper_depth_pool_ensure(&d_pool, &cap, b.num_nodes + N, per_i);
    wrapper_cuda_memcpy(d_pool, b.adepth.data(), (size_t)b.num_nodes * per_i * sizeof(float));
    out_slot.resize(N);
    for (int c = 0; c < N; ++c) {
        out_slot[c] = b.num_nodes + c;
    }
    return d_pool;
}

static int iters_for(int N) {
    if (N <= 4096) {
        return 20;
    }
    if (N <= 65536) {
        return 8;
    }
    return 3;
}

static void run_and_report(uint8_t* d_map, const Batch& b, int N, int iters) {
    N = std::min(N, b.num_candidates);
    int total_N = b.offsets[N];
    GpuMap map = {d_map, b.dx, b.dy, b.dz, b.ox, b.oy, b.oz};
    GpuSensor cfg = {b.voxel, b.r_max, b.fov_y, b.fov_p, b.pitch};
    GpuCandidates cands = {(float*)b.cx.data(), (float*)b.cy.data(), (float*)b.cz.data(), N};
    GpuAncestorBatch anc = ancestor_batch(b, N, total_N);

    std::vector<float> gF(N), yF(N), gS(N), yS(N);
    GpuResult oF = {gF.data(), yF.data(), nullptr};
    GpuResult oS = {gS.data(), yS.data(), nullptr};
    std::vector<int> out_slot;
    float* d_pool = make_pool(b, N, out_slot);
    GpuMarginalScratch scratch = {};

    float ms = 0.0f;
    double sF = 0, sS = 0;
    launch_marginal_gain_batch_fused(map, cands, anc, oF, cfg, &ms, nullptr, d_pool, out_slot.data());
    launch_marginal_gain_batch_split(map, cands, anc, oS, cfg, &ms, nullptr, d_pool, out_slot.data(), &scratch);
    for (int it = 0; it < iters; ++it) {
        launch_marginal_gain_batch_fused(map, cands, anc, oF, cfg, &ms, nullptr, d_pool, out_slot.data());
        sF += ms;
    }
    for (int it = 0; it < iters; ++it) {
        launch_marginal_gain_batch_split(map, cands, anc, oS, cfg, &ms, nullptr, d_pool, out_slot.data(), &scratch);
        sS += ms;
    }
    double f = sF / iters, s = sS / iters;

    double d = 0;
    for (int i = 0; i < N; ++i) {
        d = std::max(d, fabs((double)gF[i] - gS[i]));
    }
    printf("%7d | %9d | %10.4f | %10.4f | %-6s | %.2e\n",
           N, total_N, f, s, f <= s ? "fused" : "split", d);
    wrapper_depth_pool_free(d_pool);
    wrapper_marginal_scratch_free(&scratch);
}

static void verify_against_reference(uint8_t* d_map, const Batch& b, int N) {
    N = std::min(N, b.num_candidates);
    size_t per = b.per();
    GpuMap map = {d_map, b.dx, b.dy, b.dz, b.ox, b.oy, b.oz};
    GpuSensor cfg = {b.voxel, b.r_max, b.fov_y, b.fov_p, b.pitch};

    int total_N = b.offsets[N];
    GpuCandidates cands = {(float*)b.cx.data(), (float*)b.cy.data(), (float*)b.cz.data(), N};
    GpuAncestorBatch anc = ancestor_batch(b, N, total_N);
    std::vector<float> gF(N), yF(N), gS(N), yS(N);
    GpuResult oF = {gF.data(), yF.data(), nullptr};
    GpuResult oS = {gS.data(), yS.data(), nullptr};
    std::vector<int> out_slot;
    float* d_pool = make_pool(b, N, out_slot);
    GpuMarginalScratch scratch = {};
    float ms = 0.0f;
    launch_marginal_gain_batch_fused(map, cands, anc, oF, cfg, &ms, nullptr, d_pool, out_slot.data());
    launch_marginal_gain_batch_split(map, cands, anc, oS, cfg, &ms, nullptr, d_pool, out_slot.data(), &scratch);
    wrapper_depth_pool_free(d_pool);
    wrapper_marginal_scratch_free(&scratch);

    double mF = 0, mS = 0, mFixed = 0, mSingle = 0;
    int nSingle = 0;
    printf("\n  cand | anc |  single  |  fused   |  split\n");
    printf("-------+-----+----------+----------+----------\n");
    for (int c = 0; c < N; ++c) {
        int base = b.offsets[c], cnt = b.offsets[c + 1] - base;
        std::vector<float> pos(3 * cnt), yaw(cnt), R(9 * cnt), dep((size_t)cnt * per);
        for (int k = 0; k < cnt; ++k) {
            pos[3 * k + 0] = b.apos[3 * (base + k) + 0];
            pos[3 * k + 1] = b.apos[3 * (base + k) + 1];
            pos[3 * k + 2] = b.apos[3 * (base + k) + 2];
            yaw[k] = b.ayaw[base + k];
            for (int j = 0; j < 9; ++j) {
                R[9 * k + j] = b.aR[9 * (base + k) + j];
            }
            size_t src = (size_t)b.depth_idx[base + k] * per;
            for (size_t j = 0; j < per; ++j) {
                dep[(size_t)k * per + j] = b.adepth[src + j];
            }
        }
        GpuVec3 cand = {b.cx[c], b.cy[c], b.cz[c]};
        GpuAncestors ga = {cnt, pos.data(), yaw.data(), R.data(), dep.data()};
        float g4 = 0, y4 = 0;
        GpuResult o4 = {&g4, &y4, nullptr};
        launch_marginal_gain(map, cand, ga, o4, cfg);
        mF = std::max(mF, fabs((double)gF[c] - g4));
        mS = std::max(mS, fabs((double)gS[c] - g4));

        float gfx = 0, yfx = 0;
        GpuResult ofx = {&gfx, &yfx, nullptr};
        launch_marginal_gain_fixed(map, cand, ga, ofx, cfg, y4);
        mFixed = std::max(mFixed, fabs((double)gfx - g4));

        if (cnt == 1) {
            mSingle = std::max(mSingle, std::max(fabs((double)gF[c] - g4), fabs((double)gS[c] - g4)));
            ++nSingle;
        }
        if (c < 12) {
            printf("%6d | %3d | %8.3f | %8.3f | %8.3f\n", c, cnt, g4, gF[c], gS[c]);
        }
    }
    printf("\nmax|batched - single| : fused=%.2e  split=%.2e   (expect ~1e-5, atomic order)\n", mF, mS);
    printf("single-parent (count=1): %d candidates,  max|batched - single| = %.2e\n", nSingle, mSingle);
    printf("fixed-yaw launcher parity: max|fixed(opt yaw) - optimize| = %.2e   (expect ~0, same window)\n", mFixed);
}

static void check_snap_to_grid() {
    const float voxels[] = {0.1f, 0.2f, 0.25f};
    const float coords[] = {-17.13f, -12.07f, 0.0f, 0.05f, 3.3f, 14.5f};
    float worst = 0.0f;
    for (float vs : voxels) {
        for (float c : coords) {
            float s = snapToVoxelGrid(c, vs);
            worst = std::max(worst, std::fabs(s - std::nearbyint(s / vs) * vs));
        }
    }
    printf("snap-to-grid: max|origin - k*voxel| = %.2e (limit 1e-9)\n", worst);
}

static void run_cpucheck(int N) {
    ros::NodeHandle nh("~");
    GainEvaluator ev(nh);

    const int   dim = 60;
    const float vs  = 0.2f;
    voxblox::Layer<voxblox::TsdfVoxel> layer(vs, 16u);
    ev.setTsdfLayer(&layer);

    Eigen::Vector3d origin(-6.0, -6.0, -1.0);
    Eigen::Vector3i dims(dim, dim, dim);
    std::vector<uint8_t> flat((size_t)dim * dim * dim, kUnknown);
    for (int z = 0; z < dim; ++z) {
        for (int y = 0; y < dim; ++y) {
            for (int x = 0; x < dim; ++x) {
                size_t i = (size_t)z * dim * dim + (size_t)y * dim + x;
                uint32_t h = ((uint32_t)x * 73856093u) ^ ((uint32_t)y * 19349663u) ^ ((uint32_t)z * 83492791u);
                h &= 0x7fffffffu;
                uint8_t v = kUnknown;
                if (h % 7 == 0) {
                    v = kOccupied;
                } else if (h % 3 == 0) {
                    v = kFree;
                }
                flat[i] = v;
                if (v == kUnknown) {
                    continue;
                }
                voxblox::Point p((float)(origin.x() + (x + 0.5) * vs),
                                 (float)(origin.y() + (y + 0.5) * vs),
                                 (float)(origin.z() + (z + 0.5) * vs));
                auto block = layer.allocateBlockPtrByCoordinates(p);
                voxblox::TsdfVoxel* voxel = block->getVoxelPtrByCoordinates(p);
                voxel->weight   = 1.0f;
                voxel->distance = (v == kOccupied) ? 0.0f : (2.0f * vs);
            }
        }
    }
    ev.cacheMapOnGPU(flat, origin, dims);

    double m_cpu_o = 0, m_cpu_f = 0, m_leg_o = 0, m_leg_f = 0;
    printf("cpucheck: N=%d poses, grid=%d^3, voxel=0.2\n", N, dim);
    printf("  pose | gpu_opt  cpuFlat  legRayc |  gpu_fix  cpuFlat  legFixd\n");
    for (int p = 0; p < N; ++p) {
        double x = -4.0 + std::fmod(p * 1.3, 8.0);
        double y = -4.0 + std::fmod(p * 0.9, 8.0);
        double z =  0.0 + std::fmod(p * 0.5, 4.0);
        double fyaw = -M_PI + std::fmod(p * 0.6, 2.0 * M_PI);
        Eigen::Vector4d pose(x, y, z, fyaw);
        std::vector<double> X{x}, Y{y}, Z{z};

        double gpu_o = ev.computeGainBatchGPU(X, Y, Z, nullptr, nullptr)[0].first;
        double cpu_o = ev.computeGainCPU_FlatMap(flat, pose, NAN).first;
        double leg_o = ev.computeGainRaycasting(pose, true).first;
        m_cpu_o = std::max(m_cpu_o, std::fabs(cpu_o - gpu_o));
        m_leg_o = std::max(m_leg_o, std::fabs(leg_o - gpu_o));

        std::vector<float> fy{(float)fyaw};
        double gpu_f = ev.computeGainBatchGPU(X, Y, Z, &fy, nullptr)[0].first;
        double cpu_f = ev.computeGainCPU_FlatMap(flat, pose, fyaw).first;
        double leg_f = ev.computeFixedGainRaycasting(pose);
        m_cpu_f = std::max(m_cpu_f, std::fabs(cpu_f - gpu_f));
        m_leg_f = std::max(m_leg_f, std::fabs(leg_f - gpu_f));

        if (p < 12) {
            printf("  %4d | %7.4f  %7.4f  %7.4f | %7.4f  %7.4f  %7.4f\n",
                   p, gpu_o, cpu_o, leg_o, gpu_f, cpu_f, leg_f);
        }
    }
    printf("\ncpucheck max|x - gpu|:\n");
    printf("  optimize:  cpuFlat=%.3e   legRaycast=%.3e\n", m_cpu_o, m_leg_o);
    printf("  fixed:     cpuFlat=%.3e   legFixed=%.3e\n",   m_cpu_f, m_leg_f);
}

static void run_refcheck(float vs) {
    ros::NodeHandle nh("~");
    GainEvaluator ev(nh);

    const float box_m = 12.0f;
    const float cell_m = 0.2f;
    const int   dim = (int)lroundf(box_m / vs);
    auto cell_of = [&](int voxel) { return (uint32_t)((voxel + 0.5f) * vs / cell_m); };
    voxblox::Layer<voxblox::TsdfVoxel> layer(vs, 16u);
    ev.setTsdfLayer(&layer);
    Eigen::Vector3d origin(-6.0, -6.0, -8.0);
    Eigen::Vector3i dims(dim, dim, dim);
    std::vector<uint8_t> flat((size_t)dim * dim * dim, kUnknown);
    for (int z = 0; z < dim; ++z) {
        for (int y = 0; y < dim; ++y) {
            for (int x = 0; x < dim; ++x) {
                size_t i = (size_t)z * dim * dim + (size_t)y * dim + x;
                uint32_t h = (cell_of(x) * 73856093u) ^ (cell_of(y) * 19349663u) ^ (cell_of(z) * 83492791u);
                if ((h & 0x7fffffffu) % 7 == 0) {
                    flat[i] = kOccupied;
                } else if ((h & 0x7fffffffu) % 3 == 0) {
                    flat[i] = kFree;
                }
            }
        }
    }
    ev.cacheMapOnGPU(flat, origin, dims);

    std::vector<std::unique_ptr<rrt_star::Node>> storage;
    auto mk = [&](double x, double y, double z, double yaw, rrt_star::Node* parent) -> rrt_star::Node* {
        auto n = std::make_unique<rrt_star::Node>(Eigen::Vector4d(x, y, z, yaw));
        n->parent = parent;
        n->depth_slot = (int)storage.size();
        rrt_star::Node* p = n.get();
        storage.push_back(std::move(n));
        return p;
    };
    rrt_star::Node* root = mk(0.0, 0.0, 1.0, 0.0, nullptr);
    std::vector<rrt_star::Node*> frontier{root};
    int counter = 0;
    for (int lvl = 0; lvl < 4; ++lvl) {
        std::vector<rrt_star::Node*> next;
        for (rrt_star::Node* par : frontier) {
            for (int b = 0; b < 2; ++b) {
                ++counter;
                double ang = counter * 1.1;
                double x = std::max(-4.5, std::min(4.5, par->point.x() + 0.6 * std::cos(ang)));
                double y = std::max(-4.5, std::min(4.5, par->point.y() + 0.6 * std::sin(ang)));
                double z = std::max(0.2,  std::min(3.5, par->point.z() + 0.3 * std::sin(ang * 0.5)));
                double yaw = -M_PI + std::fmod(counter * 0.7, 2.0 * M_PI);
                next.push_back(mk(x, y, z, yaw, par));
            }
        }
        frontier = next;
    }
    std::vector<rrt_star::Node*> nodes;
    for (auto& up : storage) {
        if (up->parent) {
            nodes.push_back(up.get());
        }
    }

    long flips = 0;
    const bool optimize_yaw = true;
    const bool marginal_split = true;
    const bool fused_marginal_split = false;
    const bool fixed_optimize_yaw = false;
    double d_fused = ev.checkMarginalBatchedAgainstReference(nodes, optimize_yaw, fused_marginal_split, flips).first;
    double d_split = ev.checkMarginalBatchedAgainstReference(nodes, optimize_yaw, marginal_split, flips).first;
    double d_fixed = ev.checkMarginalBatchedAgainstReference(nodes, fixed_optimize_yaw, fused_marginal_split, flips).first;
    double sum_gain = 0.0;
    for (rrt_star::Node* nd : nodes) {
        sum_gain += nd->gain;
    }
    float gain_range = 5.0f;
    nh.param("camera_intrinsics/max_distance", gain_range, gain_range);
    printf("refcheck: voxel=%.3f theta_bins=%d %zu tree nodes sum_gain=%.4f | batched-vs-reference max|dGain|:  fused=%.3e  split=%.3e  fixed=%.3e\n",
           vs, theta_bins_for(gain_range, vs), nodes.size(), sum_gain, d_fused, d_split, d_fixed);
    printf("          (expect ~1e-5 atomic-order floor; large => reference/fold bug)\n");
}

static std::vector<uint8_t> hashed_map(int dim) {
    std::vector<uint8_t> flat((size_t)dim * dim * dim, kUnknown);
    for (int z = 0; z < dim; ++z) {
        for (int y = 0; y < dim; ++y) {
            for (int x = 0; x < dim; ++x) {
                size_t i = (size_t)z * dim * dim + (size_t)y * dim + x;
                uint32_t h = ((uint32_t)x * 73856093u) ^ ((uint32_t)y * 19349663u) ^ ((uint32_t)z * 83492791u);
                if ((h & 0x7fffffffu) % 7 == 0) {
                    flat[i] = kOccupied;
                } else if ((h & 0x7fffffffu) % 3 == 0) {
                    flat[i] = kFree;
                }
            }
        }
    }
    return flat;
}

constexpr double kGpuAtomicOrderFloor = 1e-5;

static int run_trajcheck(bool shift) {
    ros::NodeHandle nh("~");
    GainEvaluator ev(nh);
    const int   dim = 60;
    const float vs  = 0.2f;
    const int   poses = 64;
    voxblox::Layer<voxblox::TsdfVoxel> layer(vs, 16u);
    ev.setTsdfLayer(&layer);
    const std::vector<uint8_t> flat = hashed_map(dim);
    ev.cacheMapOnGPU(flat, Eigen::Vector3d(-6.0, -6.0, -1.0), Eigen::Vector3i(dim, dim, dim));

    bool pass = true;
    for (const char* compute : {"gpu", "cpu"}) {
        for (bool optimize_yaw : {true, false}) {
            const GainEvaluator::GainConfig cfg{false, optimize_yaw, GainEvaluator::evalComputeFromString(compute), false, false};
            std::vector<std::unique_ptr<rrt_star::Node>> nodes;
            std::vector<std::unique_ptr<kino_rrt_star::Trajectory>> trajectories;
            std::vector<rrt_star::Node*> node_ptrs;
            std::vector<kino_rrt_star::Trajectory*> trajectory_ptrs;
            for (int p = 0; p < poses; ++p) {
                Eigen::Vector4d pose(-4.0 + std::fmod(p * 1.3, 8.0), -4.0 + std::fmod(p * 0.9, 8.0), std::fmod(p * 0.5, 4.0), -M_PI + std::fmod(p * 0.6, 2.0 * M_PI));
                nodes.push_back(std::make_unique<rrt_star::Node>(pose));
                pose[0] += shift ? vs : 0.0;
                trajectories.push_back(std::make_unique<kino_rrt_star::Trajectory>(std::make_unique<kino_rrt_star::Node>(pose, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero())));
                node_ptrs.push_back(nodes.back().get());
                trajectory_ptrs.push_back(trajectories.back().get());
            }
            float marg_ms = 0.0f, node_ms = 0.0f, trajectory_ms = 0.0f;
            ev.evaluateGains(node_ptrs, flat, cfg, marg_ms, node_ms);
            ev.evaluateGains(trajectory_ptrs, flat, cfg, trajectory_ms);
            std::vector<double> node_gains;
            for (const rrt_star::Node* node : node_ptrs) {
                node_gains.push_back(node->gain);
            }
            ev.evaluateGains(node_ptrs, flat, cfg, marg_ms, node_ms);
            double max_gain = 0.0, max_yaw = 0.0, sum_gain = 0.0, max_repeat = 0.0;
            for (int p = 0; p < poses; ++p) {
                max_gain = std::max(max_gain, std::fabs(trajectories[p]->gain - node_gains[p]));
                max_repeat = std::max(max_repeat, std::fabs(nodes[p]->gain - node_gains[p]));
                max_yaw = std::max(max_yaw, optimize_yaw ? std::fabs(trajectories[p]->target_heading - nodes[p]->point[3]) : 0.0);
                sum_gain += nodes[p]->gain;
            }
            const double limit = cfg.eval_compute == GainEvaluator::EvalCompute::kGpu ? kGpuAtomicOrderFloor : 0.0;
            const bool same = max_gain <= limit && max_yaw == 0.0 && sum_gain > 0.0;
            pass = pass && same;
            printf("trajcheck %s %s yaw: %d poses, node gain sum %.3f, max|dgain|=%.3e (limit %.0e) max|dyaw|=%.3e, node overload repeated max|dgain|=%.3e %s\n", compute, optimize_yaw ? "best" : "fixed", poses, sum_gain, max_gain, limit, max_yaw, max_repeat, same ? "PASS" : "FAIL");
        }
    }
    printf("trajcheck: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

static void run_batchcheck() {
    ros::NodeHandle nh("~");
    GainEvaluator ev(nh);
    const int   dim = 60;
    const float vs  = 0.2f;
    voxblox::Layer<voxblox::TsdfVoxel> layer(vs, 16u);
    ev.setTsdfLayer(&layer);
    Eigen::Vector3d origin(-6.0, -6.0, -1.0);
    Eigen::Vector3i dims(dim, dim, dim);
    const std::vector<uint8_t> flat = hashed_map(dim);
    ev.cacheMapOnGPU(flat, origin, dims);

    std::vector<std::unique_ptr<rrt_star::Node>> storage;
    auto mk = [&](double x, double y, double z, double yaw, rrt_star::Node* parent) -> rrt_star::Node* {
        auto n = std::make_unique<rrt_star::Node>(Eigen::Vector4d(x, y, z, yaw));
        n->parent = parent;
        n->depth_slot = (int)storage.size();
        rrt_star::Node* p = n.get();
        storage.push_back(std::move(n));
        return p;
    };
    rrt_star::Node* root = mk(0.0, 0.0, 1.0, 0.0, nullptr);
    std::vector<rrt_star::Node*> frontier{root};
    int counter = 0;
    for (int lvl = 0; lvl < 5; ++lvl) {
        std::vector<rrt_star::Node*> next;
        for (rrt_star::Node* par : frontier) {
            for (int b = 0; b < 2; ++b) {
                ++counter;
                double ang = counter * 1.1;
                double x = std::max(-4.5, std::min(4.5, par->point.x() + 0.6 * std::cos(ang)));
                double y = std::max(-4.5, std::min(4.5, par->point.y() + 0.6 * std::sin(ang)));
                double z = std::max(0.2,  std::min(3.5, par->point.z() + 0.3 * std::sin(ang * 0.5)));
                double yaw = -M_PI + std::fmod(counter * 0.7, 2.0 * M_PI);
                next.push_back(mk(x, y, z, yaw, par));
            }
        }
        frontier = next;
    }
    std::vector<rrt_star::Node*> nodes;
    for (auto& up : storage) {
        if (up->parent) {
            nodes.push_back(up.get());
        }
    }

    std::map<int, std::vector<rrt_star::Node*>> levels;
    for (rrt_star::Node* nd : nodes) {
        int d = 0;
        for (rrt_star::Node* a = nd->parent; a; a = a->parent) {
            ++d;
        }
        levels[d].push_back(nd);
    }

    float ms = 0.0f;
    const bool optimize_yaw = true;
    const bool marginal_split = false;
    const bool one_parent_only = false;
    for (auto& kv : levels) {
        ev.computeMarginalGainsBatched(kv.second, optimize_yaw, marginal_split, ms);
    }
    std::unordered_map<rrt_star::Node*, double> incr;
    for (rrt_star::Node* nd : nodes) {
        incr[nd] = nd->gain;
    }

    ev.computeMarginalGains(nodes, optimize_yaw, one_parent_only);
    double maxd = 0.0;
    int worst = -1;
    for (size_t i = 0; i < nodes.size(); ++i) {
        double d = std::fabs(incr[nodes[i]] - nodes[i]->gain);
        if (d > maxd) {
            maxd = d;
            worst = (int)i;
        }
    }
    printf("batchcheck: %zu nodes across %zu per-level batches (out-of-set ancestors read from pool)\n", nodes.size(), levels.size());
    printf("  incremental-pool vs fresh-reference  max|dGain| = %.3e  (worst node %d: pool=%.5f ref=%.5f)\n",
           maxd, worst, worst >= 0 ? incr[nodes[worst]] : 0.0, worst >= 0 ? nodes[worst]->gain : 0.0);
    printf("  ~1e-5 => pool handles out-of-set ancestors correctly;  large => the aliasing/staleness bug is live.\n");
}

struct BaselineTree {
    std::vector<uint8_t> map;
    Eigen::Vector3d origin;
    Eigen::Vector3i dims;
    std::vector<Eigen::Vector4d> poses;
    std::vector<int> parent;
    std::vector<std::unique_ptr<rrt_star::Node>> storage;
    std::vector<rrt_star::Node*> nodes;
};

static constexpr double kStateSpacing = 0.1;
static constexpr double kMaxYawStep = 0.2;
static constexpr int kStatesPerEdge = 20;
static constexpr int kStepTries = 1000;

static bool load_ib2x(const std::string& path, BaselineTree& t) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        return false;
    }
    char magic[4];
    int32_t h[4];
    double o[3];
    int32_t nn = 0, ne = 0;
    int64_t mapb = 0;
    bool ok = fread(magic, 1, 4, f) == 4 && memcmp(magic, "IB2X", 4) == 0 &&
              fread(h, 4, 4, f) == 4 && fread(o, 8, 3, f) == 3 &&
              fread(&nn, 4, 1, f) == 1 && fread(&ne, 4, 1, f) == 1 && fread(&mapb, 8, 1, f) == 1;
    for (int i = 0; ok && i < nn; ++i) {
        double p[4];
        int32_t par = -1;
        ok = fread(p, 8, 4, f) == 4 && fread(&par, 4, 1, f) == 1;
        t.poses.emplace_back(p[0], p[1], p[2], p[3]);
        t.parent.push_back(par);
    }
    ok = ok && fseek(f, 4L * ne, SEEK_CUR) == 0;
    if (ok) {
        t.map.resize(mapb);
        ok = fread(t.map.data(), 1, mapb, f) == (size_t)mapb;
        t.dims = Eigen::Vector3i(h[1], h[2], h[3]);
        t.origin = Eigen::Vector3d(o[0], o[1], o[2]);
    }
    fclose(f);
    return ok;
}

static void link_tree(BaselineTree& t) {
    std::vector<std::unique_ptr<rrt_star::Node>> fresh;
    for (const Eigen::Vector4d& p : t.poses) {
        fresh.push_back(std::make_unique<rrt_star::Node>(p));
    }
    for (size_t i = 0; i < fresh.size(); ++i) {
        fresh[i]->depth_slot = (int)i;
        if (t.parent[i] >= 0) {
            fresh[i]->parent = fresh[t.parent[i]].get();
            fresh[t.parent[i]]->children.push_back(fresh[i].get());
            t.nodes.push_back(fresh[i].get());
        }
    }
    for (std::unique_ptr<rrt_star::Node>& n : fresh) {
        t.storage.push_back(std::move(n));
    }
}

static bool cell_is_free(const BaselineTree& t, float voxel, const Eigen::Vector3d& p) {
    Eigen::Vector3d g = (p - t.origin) / voxel;
    int ix = (int)std::floor(g.x()), iy = (int)std::floor(g.y()), iz = (int)std::floor(g.z());
    if (ix < 0 || iy < 0 || iz < 0 || ix >= t.dims.x() || iy >= t.dims.y() || iz >= t.dims.z()) {
        return false;
    }
    size_t idx = (size_t)iz * t.dims.x() * t.dims.y() + (size_t)iy * t.dims.x() + ix;
    return t.map[idx] != kOccupied;
}

static Eigen::Vector3d random_unit(std::mt19937& rng) {
    std::normal_distribution<double> nd(0.0, 1.0);
    return Eigen::Vector3d(nd(rng), nd(rng), nd(rng)).normalized();
}

static bool walk_step(const BaselineTree& t, float voxel, std::mt19937& rng, Eigen::Vector3d& dir,
                      const Eigen::Vector4d& from, Eigen::Vector4d& to) {
    std::uniform_real_distribution<double> dyaw(-kMaxYawStep, kMaxYawStep);
    for (int tries = 0; tries < kStepTries; ++tries) {
        Eigen::Vector3d d = (tries == 0) ? dir : random_unit(rng);
        Eigen::Vector3d p = from.head<3>() + kStateSpacing * d;
        if (cell_is_free(t, voxel, p)) {
            dir = d;
            to = Eigen::Vector4d(p.x(), p.y(), p.z(), from[3] + dyaw(rng));
            return true;
        }
    }
    return false;
}

static int root_index(const BaselineTree& t) {
    return (int)(std::find(t.parent.begin(), t.parent.end(), -1) - t.parent.begin());
}

static void synth_chain(BaselineTree& t, float voxel, int depth, std::mt19937& rng) {
    Eigen::Vector4d root = t.poses[root_index(t)];
    t.poses = {root};
    t.parent = {-1};
    Eigen::Vector3d dir = random_unit(rng);
    Eigen::Vector4d next;
    for (int k = 1; k <= depth && walk_step(t, voxel, rng, dir, t.poses.back(), next); ++k) {
        t.poses.push_back(next);
        t.parent.push_back(k - 1);
    }
}

static void synth_segments(BaselineTree& t, float voxel, int n, std::mt19937& rng) {
    Eigen::Vector4d root = t.poses[root_index(t)];
    t.poses = {root};
    t.parent = {-1};
    std::vector<int> ends{0};
    while ((int)t.poses.size() - 1 < n) {
        int at = ends[std::uniform_int_distribution<size_t>(0, ends.size() - 1)(rng)];
        Eigen::Vector3d dir = random_unit(rng);
        Eigen::Vector4d next;
        for (int s = 0; s < kStatesPerEdge && (int)t.poses.size() - 1 < n &&
                        walk_step(t, voxel, rng, dir, t.poses[at], next); ++s) {
            t.poses.push_back(next);
            t.parent.push_back(at);
            at = (int)t.poses.size() - 1;
        }
        ends.push_back(at);
    }
}

static void synth_comb(BaselineTree& t, float voxel, int ancestors, int width, std::mt19937& rng) {
    synth_chain(t, voxel, ancestors - 1, rng);
    const int end = (int)t.poses.size() - 1;
    Eigen::Vector4d next;
    for (int c = 0; c < width; ++c) {
        Eigen::Vector3d dir = random_unit(rng);
        if (walk_step(t, voxel, rng, dir, t.poses[end], next)) {
            t.poses.push_back(next);
            t.parent.push_back(end);
        }
    }
}

static void refcheck_tree(BaselineTree& t) {
    const int dim = 60;
    t.origin = Eigen::Vector3d(-6.0, -6.0, -1.0);
    t.dims = Eigen::Vector3i(dim, dim, dim);
    t.map.assign((size_t)dim * dim * dim, kUnknown);
    for (int z = 0; z < dim; ++z) {
        for (int y = 0; y < dim; ++y) {
            for (int x = 0; x < dim; ++x) {
                size_t i = (size_t)z * dim * dim + (size_t)y * dim + x;
                uint32_t h = ((uint32_t)x * 73856093u) ^ ((uint32_t)y * 19349663u) ^ ((uint32_t)z * 83492791u);
                if ((h & 0x7fffffffu) % 7 == 0) {
                    t.map[i] = kOccupied;
                } else if ((h & 0x7fffffffu) % 3 == 0) {
                    t.map[i] = kFree;
                }
            }
        }
    }
    t.poses = {Eigen::Vector4d(0.0, 0.0, 1.0, 0.0)};
    t.parent = {-1};
    std::vector<int> frontier{0};
    int counter = 0;
    for (int lvl = 0; lvl < 4; ++lvl) {
        std::vector<int> next;
        for (int par : frontier) {
            for (int b = 0; b < 2; ++b) {
                ++counter;
                double ang = counter * 1.1;
                const Eigen::Vector4d& pp = t.poses[par];
                double x = std::max(-4.5, std::min(4.5, pp.x() + 0.6 * std::cos(ang)));
                double y = std::max(-4.5, std::min(4.5, pp.y() + 0.6 * std::sin(ang)));
                double z = std::max(0.2,  std::min(3.5, pp.z() + 0.3 * std::sin(ang * 0.5)));
                double yaw = -M_PI + std::fmod(counter * 0.7, 2.0 * M_PI);
                t.poses.emplace_back(x, y, z, yaw);
                t.parent.push_back(par);
                next.push_back((int)t.poses.size() - 1);
            }
        }
        frontier = next;
    }
}

struct LevelTime {
    int    ancestors;
    int    width;
    double wall_ms;
    float  kernel_ms;
};

static double median_of(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return 0.5 * (v[(v.size() - 1) / 2] + v[v.size() / 2]);
}

static int run_baselines(int argc, char** argv) {
    if (argc < 4) {
        fprintf(stderr, "usage: gpu_tester --baselines <capture|chain:D:map|segments:N:map|comb:A:W:map|refcheck> <voxel> "
                        "[--methods hash,threaded,dfs,gpu,gpusplit,gpugsp] [--reps r] [--threads t] [--fixed-yaw] "
                        "[--reference all|gsp] [--seed s] [--no-cull] [--records] [--per-level]\n");
        return 2;
    }
    const std::string spec = argv[2];
    const float voxel = (float)atof(argv[3]);
    std::vector<std::string> methods{"hash", "threaded", "dfs", "gpu"};
    int reps = 0;
    int threads = (int)std::thread::hardware_concurrency();
    bool optimize_yaw = true;
    bool one_parent_only = false;
    unsigned seed = 1;
    bool ancestor_cull = true;
    bool records = false;
    bool per_level_timing = false;
    for (int i = 4; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--methods" && i + 1 < argc) {
            methods.clear();
            std::string list = argv[++i];
            for (size_t s = 0, e; s <= list.size(); s = e + 1) {
                e = list.find(',', s);
                if (e == std::string::npos) {
                    e = list.size();
                }
                methods.push_back(list.substr(s, e - s));
            }
        } else if (a == "--reps" && i + 1 < argc) {
            reps = atoi(argv[++i]);
        } else if (a == "--threads" && i + 1 < argc) {
            threads = atoi(argv[++i]);
        } else if (a == "--fixed-yaw") {
            optimize_yaw = false;
        } else if (a == "--reference" && i + 1 < argc) {
            one_parent_only = std::string(argv[++i]) == "gsp";
        } else if (a == "--seed" && i + 1 < argc) {
            seed = (unsigned)atoi(argv[++i]);
        } else if (a == "--no-cull") {
            ancestor_cull = false;
        } else if (a == "--records") {
            records = true;
        } else if (a == "--per-level") {
            per_level_timing = true;
        } else {
            fprintf(stderr, "unknown option %s\n", a.c_str());
            return 2;
        }
    }

    BaselineTree t;
    std::mt19937 rng(seed);
    if (spec == "refcheck") {
        refcheck_tree(t);
    } else if (spec.rfind("chain:", 0) == 0 || spec.rfind("segments:", 0) == 0 || spec.rfind("comb:", 0) == 0) {
        const bool comb = spec.rfind("comb:", 0) == 0;
        size_t c1 = spec.find(':'), c2 = spec.find(':', c1 + 1);
        size_t map_at = comb ? spec.find(':', c2 + 1) : c2;
        int size = atoi(spec.substr(c1 + 1, c2 - c1 - 1).c_str());
        int width = comb ? atoi(spec.substr(c2 + 1, map_at - c2 - 1).c_str()) : 0;
        if (!load_ib2x(spec.substr(map_at + 1), t)) {
            fprintf(stderr, "cannot read capture %s\n", spec.substr(map_at + 1).c_str());
            return 2;
        }
        if (comb) {
            synth_comb(t, voxel, size, width, rng);
        } else if (spec[0] == 'c') {
            synth_chain(t, voxel, size, rng);
        } else {
            synth_segments(t, voxel, size, rng);
        }
    } else if (!load_ib2x(spec, t)) {
        fprintf(stderr, "cannot read capture %s\n", spec.c_str());
        return 2;
    }
    link_tree(t);

    ros::NodeHandle nh("~");
    GainEvaluator ev(nh);
    voxblox::Layer<voxblox::TsdfVoxel> layer(voxel, 16u);
    ev.setTsdfLayer(&layer);
    auto up0 = std::chrono::steady_clock::now();
    ev.cacheMapOnGPU(t.map, t.origin, t.dims);
    double upload_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - up0).count();

    std::map<int, std::vector<rrt_star::Node*>> per_level;
    int max_depth = 0;
    double sum_depth = 0.0;
    for (rrt_star::Node* nd : t.nodes) {
        int d = 0;
        for (rrt_star::Node* a = nd->parent; a; a = a->parent) {
            ++d;
        }
        per_level[d].push_back(nd);
        max_depth = std::max(max_depth, d);
        sum_depth += d;
    }
    const size_t n = t.nodes.size();
    const double mean_depth = n ? sum_depth / n : 0.0;
    printf("TREE spec=%s voxel=%.2f nodes=%zu levels=%zu max_depth=%d mean_depth=%.2f optimize_yaw=%d reference=%s seed=%u cull=%d\n",
           spec.c_str(), voxel, n, per_level.size(), max_depth, mean_depth, (int)optimize_yaw,
           one_parent_only ? "gsp" : "all", seed, (int)ancestor_cull);
    printf("UPLOAD map_bytes=%zu upload_ms=%.3f\n", t.map.size(), upload_ms);

    std::vector<double> yaw0(n);
    for (size_t i = 0; i < n; ++i) {
        yaw0[i] = t.nodes[i]->point[3];
    }

    const bool commit_observed = true;
    const bool fused_marginal_split = false;
    const bool ancestor_parallel_split = true;
    const bool gsp_one_parent_only = true;
    std::map<std::string, std::vector<double>> gain_of, yaw_of;
    for (const std::string& m : methods) {
        bool is_hash = (m == "hash" || m == "threaded");
        bool is_gpu = (m == "gpu" || m == "gpusplit" || m == "gpugsp");
        int r = reps > 0 ? reps : (is_hash ? 1 : (is_gpu ? 5 : 3));
        std::vector<double> walls, kernels;
        for (int rep = is_gpu ? 0 : 1; rep <= r; ++rep) {
            for (size_t i = 0; i < n; ++i) {
                t.nodes[i]->point[3] = yaw0[i];
                t.nodes[i]->gain = 0.0;
            }
            float kernel_ms = 0.0f;
            std::vector<LevelTime> level_times;
            auto w0 = std::chrono::steady_clock::now();
            if (m == "hash") {
                std::vector<rrt_star::Node*> ordered(t.nodes);
                rrt_star::sortByDepth(ordered);
                for (rrt_star::Node* nd : ordered) {
                    auto res = ev.computeMarginalGainCPU_AllAncestors(t.map, nd, optimize_yaw ? NAN : nd->point[3],
                                                                      one_parent_only, commit_observed);
                    nd->gain = res.first;
                    if (optimize_yaw) {
                        nd->point[3] = res.second;
                    }
                }
            } else if (m == "threaded") {
                ev.computeMarginalGainsCPU_Threaded(t.nodes, t.map, optimize_yaw, threads);
            } else if (m == "dfs") {
                ev.computeMarginalGainsCPU_DFS(t.nodes, t.map, optimize_yaw);
            } else if ((m == "gpu" || m == "gpusplit") && per_level_timing) {
                const bool split = (m == "gpusplit") ? ancestor_parallel_split : fused_marginal_split;
                for (const auto& lv : per_level) {
                    float level_kernel_ms = 0.0f;
                    auto l0 = std::chrono::steady_clock::now();
                    ev.computeMarginalGainsBatched(lv.second, optimize_yaw, split, level_kernel_ms, ancestor_cull);
                    double level_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - l0).count();
                    kernel_ms += level_kernel_ms;
                    level_times.push_back({lv.first, (int)lv.second.size(), level_ms, level_kernel_ms});
                }
            } else if (m == "gpu") {
                ev.computeMarginalGainsBatched(t.nodes, optimize_yaw, fused_marginal_split, kernel_ms);
            } else if (m == "gpusplit") {
                ev.computeMarginalGainsBatched(t.nodes, optimize_yaw, ancestor_parallel_split, kernel_ms, ancestor_cull);
            } else if (m == "gpugsp") {
                ev.computeMarginalGains(t.nodes, optimize_yaw, gsp_one_parent_only);
            } else {
                fprintf(stderr, "unknown method %s\n", m.c_str());
                return 2;
            }
            double wall = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
            if (rep > 0) {
                walls.push_back(wall);
                kernels.push_back(kernel_ms);
            }
            if (rep > 0 && is_gpu) {
                printf("RUN %s %d %.3f %.3f\n", m.c_str(), rep, wall, kernel_ms);
                for (const LevelTime& level : level_times) {
                    printf("LEVEL %s %d %d %d %.3f %.3f\n", m.c_str(), rep, level.ancestors, level.width,
                           level.wall_ms, level.kernel_ms);
                }
            }
            if (rep > 0 && records) {
                for (size_t i = 0; i < n; ++i) {
                    printf("NODE %s %d %zu %.9g %.9g\n", m.c_str(), rep, i, t.nodes[i]->gain, t.nodes[i]->point[3]);
                }
            }
        }
        printf("BASELINE method=%s nodes=%zu levels=%zu max_depth=%d mean_depth=%.2f threads=%d reps=%d wall_ms=%.3f kernel_ms=%.3f\n",
               m.c_str(), n, per_level.size(), max_depth, mean_depth, m == "threaded" ? threads : 1, r,
               median_of(walls), median_of(kernels));
        fflush(stdout);
        for (rrt_star::Node* nd : t.nodes) {
            gain_of[m].push_back(nd->gain);
            yaw_of[m].push_back(nd->point[3]);
        }
    }

    bool all_pass = true;
    if (gain_of.count("hash")) {
        for (const std::string& m : {std::string("dfs"), std::string("threaded")}) {
            if (!gain_of.count(m)) {
                continue;
            }
            double maxd = 0.0;
            long yawdiff = 0;
            for (size_t i = 0; i < n; ++i) {
                maxd = std::max(maxd, std::fabs(gain_of[m][i] - gain_of["hash"][i]));
                if (std::fabs(std::remainder(yaw_of[m][i] - yaw_of["hash"][i], 2.0 * M_PI)) > 1e-9) {
                    ++yawdiff;
                }
            }
            bool pass = maxd <= 1e-9 && yawdiff == 0;
            all_pass = all_pass && pass;
            printf("EXACT pair=%s-vs-hash maxdgain=%.3e yawdiff=%ld %s\n", m.c_str(), maxd, yawdiff, pass ? "PASS" : "FAIL");
        }
    }
    return all_pass ? 0 : 1;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "gpu_arch_bench");
    if (argc >= 2 && strcmp(argv[1], "--batchcheck") == 0) {
        run_batchcheck();
        return 0;
    }

    if (argc >= 2 && strcmp(argv[1], "--trajcheck") == 0) {
        return run_trajcheck(argc > 2 && strcmp(argv[2], "--shift") == 0);
    }

    if (argc >= 2 && strcmp(argv[1], "--baselines") == 0) {
        return run_baselines(argc, argv);
    }

    if (argc >= 2 && strcmp(argv[1], "--refcheck") == 0) {
        run_refcheck(argc >= 3 ? (float)atof(argv[2]) : 0.2f);
        return 0;
    }

    if (argc >= 2 && strcmp(argv[1], "--cpucheck") == 0) {
        int N = (argc > 2) ? atoi(argv[2]) : 64;
        run_cpucheck(N);
        return 0;
    }

    if (argc >= 2 && strcmp(argv[1], "--verify") == 0) {
        int N = (argc > 2) ? atoi(argv[2]) : 64;
        Batch b;
        synthesize(b, std::max(N, 64), 8, 200);
        uint8_t* d_map = nullptr;
        wrapper_cuda_malloc(&d_map, b.map.size() * sizeof(uint8_t));
        wrapper_cuda_memcpy(d_map, b.map.data(), b.map.size() * sizeof(uint8_t));
        printf("verify: N=%d candidates (pooled synthetic), per=%zu\n", N, b.per());
        verify_against_reference(d_map, b, N);
        wrapper_cuda_free(d_map);
        check_snap_to_grid();
        return 0;
    }

    if (argc >= 2 && strncmp(argv[1], "--", 2) == 0) {
        fprintf(stderr, "usage: gpu_tester [nc [max_depth [grid]]] | --verify [N] | --cpucheck [N] | --refcheck [voxel] | --batchcheck | --trajcheck [--shift] | --baselines <tree> <voxel> [...]\n");
        return 2;
    }

    int nc = (argc > 1) ? atoi(argv[1]) : 500000;
    int md = (argc > 2) ? atoi(argv[2]) : 8;
    int D  = (argc > 3) ? atoi(argv[3]) : 200;
    Batch b;
    synthesize(b, nc, md, D);
    double pool_gb = (double)b.num_nodes * b.per() * sizeof(float) / 1e9;
    printf("synthetic(pooled): nc=%d total_anc=%d pool=%d buffers (%.2f GB)%s grid=%d^3 per=%zu\n",
           nc, b.total_ancestors, b.num_nodes, pool_gb,
           b.num_nodes < nc ? " [CAPPED by VRAM -> depth reads more L2-optimistic than a real tree this size]" : "",
           D, b.per());

    uint8_t* d_map = nullptr;
    wrapper_cuda_malloc(&d_map, b.map.size() * sizeof(uint8_t));
    wrapper_cuda_memcpy(d_map, b.map.data(), b.map.size() * sizeof(uint8_t));

    printf("\n      N |  anc(<=N) |   fused ms |   split ms | best   | dparity\n");
    printf("--------+-----------+------------+------------+--------+---------\n");
    for (int N = 16;; N *= 2) {
        run_and_report(d_map, b, std::min(N, nc), iters_for(N));
        if (N >= nc) {
            break;
        }
    }

    wrapper_cuda_free(d_map);
    return 0;
}
