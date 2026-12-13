#include <cuda_runtime.h>
#include <device_launch_parameters.h>
#include <math_constants.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include <gain_evaluation/gpu_raycast_math.cuh>
#include <gain_evaluation/gpu_raycast_launch.h>

constexpr int kStoredIntervalsOverflow = 255;

static const size_t kStoredIntervalBudgetBytes = (size_t)512 << 20;
static const size_t kMergeStateBudgetBytes     = (size_t)256 << 20;
static const int    kRayBlocksPerSm            = 4;
static const int    kRenderThreadsPerBlock     = 128;

static void* scratch_at_least(GpuScratchBuffer* buffer, size_t bytes) {
    if (bytes <= buffer->bytes) return buffer->ptr;
    cudaFree(buffer->ptr);
    buffer->ptr = nullptr;
    buffer->bytes = 0;
    cudaError_t err = cudaMalloc(&buffer->ptr, bytes);
    if (err != cudaSuccess) {
        printf("CUDA ancestor-parallel scratch error: %s, needs %zu bytes\n", cudaGetErrorString(err), bytes);
        return nullptr;
    }
    buffer->bytes = bytes;
    return buffer->ptr;
}

static void* pinned_at_least(GpuScratchBuffer* buffer, size_t bytes) {
    if (bytes <= buffer->bytes) return buffer->ptr;
    cudaFreeHost(buffer->ptr);
    buffer->ptr = nullptr;
    buffer->bytes = 0;
    cudaError_t err = cudaMallocHost(&buffer->ptr, bytes);
    if (err != cudaSuccess) {
        printf("CUDA ancestor-parallel staging error: %s, needs %zu bytes\n", cudaGetErrorString(err), bytes);
        return nullptr;
    }
    buffer->bytes = bytes;
    return buffer->ptr;
}

static int max_ancestor_count(const int* offsets, int begin, int end) {
    int most = 0;
    for (int c = begin; c < end; ++c) most = max(most, offsets[c + 1] - offsets[c]);
    return most;
}

static KernelParams make_kernel_params(float voxel_size, float gain_range,
                                       float fov_y, float fov_p, float pitch) {
    KernelParams params;
    params.voxel_size_m     = voxel_size;
    params.gain_range_m     = gain_range;
    params.fov_y_rad        = fov_y;
    params.fov_p_rad        = fov_p;
    params.camera_pitch_rad = pitch;

    angular_resolution(gain_range, voxel_size, params.theta_bins, params.dtheta_rad, params.dphi_rad);

    float phi_center = (CUDART_PI_F * 0.5f) + params.camera_pitch_rad;
    params.phi_start_rad = phi_center - (params.fov_p_rad * 0.5f);
    params.phi_end_rad   = phi_center + (params.fov_p_rad * 0.5f);

    params.rows_in_fov     = angular_bins(params.fov_p_rad, params.dphi_rad);
    params.yaw_window_bins = angular_bins(params.fov_y_rad, params.dtheta_rad);
    return params;
}

__device__ inline void pick_yaw_window(const float* s_yaw_gains, const KernelParams& params,
                                       const float* fixed_yaw, int candidate,
                                       float* out_gain, float* out_center) {
    if (optimizes_yaw(fixed_yaw)) {
        int best = lowest_tied_yaw_start(s_yaw_gains, params.theta_bins, params.yaw_window_bins);
        float mg = yaw_window_gain(s_yaw_gains, params.theta_bins, params.yaw_window_bins, best);
        *out_center = gpuray::yaw_window_center_angle(best, params.dtheta_rad, params.fov_y_rad);
        *out_gain   = mg;
    } else {
        float c = fixed_yaw[candidate];
        *out_center = c;
        *out_gain   = gpuray::window_gain_at_yaw(s_yaw_gains, params.theta_bins, params.yaw_window_bins,
                                               params.dtheta_rad, params.fov_y_rad, c);
    }
}

__global__ void evaluate_gain_kernel(MapContext m, const float3* __restrict__ positions,
                                     float* __restrict__ results_gain,
                                     float* __restrict__ results_yaw,
                                     KernelParams params,
                                     const float* __restrict__ fixed_yaw = nullptr) {
    extern __shared__ float s_yaw_gains[];
    int candidate = blockIdx.x;
    int ray_id = threadIdx.x;
    for (int bin = ray_id; bin < params.theta_bins; bin += blockDim.x) s_yaw_gains[bin] = 0.0f;
    __syncthreads();

    int rows_in_fov = params.rows_in_fov;
    int rays_per_candidate = params.theta_bins * rows_in_fov;

    for (int idx = threadIdx.x; idx < rays_per_candidate; idx += blockDim.x) {
        int theta_idx = idx % params.theta_bins;
        int phi_idx   = idx / params.theta_bins;
        float theta = -CUDART_PI_F + theta_idx * params.dtheta_rad;
        float phi   = params.phi_start_rad + phi_idx * params.dphi_rad;
        float sin_phi = sinf(phi);
        float3 dir = gpuray::spherical_ray_dir(theta, phi);

        float depth;
        MarchRay ray = {positions[candidate], dir, sin_phi};
        float ray_gain = march_gain_basic(m, ray, params, &depth);
        if (ray_gain > 0.0f) atomicAdd(&s_yaw_gains[theta_idx], ray_gain);
    }
    __syncthreads();

    if (ray_id == 0) {
        float max_gain, center;
        pick_yaw_window(s_yaw_gains, params, fixed_yaw, candidate, &max_gain, &center);
        results_gain[candidate] = max_gain;
        results_yaw[candidate]  = center;
    }
}

__global__ void evaluate_marginal_gain_single_node(MapContext m, const float3* __restrict__ positions,
                                                   AncestorSet ancestors, GainResults out,
                                                   KernelParams params) {
    extern __shared__ float s_yaw_gains[];
    int candidate = blockIdx.x;
    int ray_id = threadIdx.x;
    for (int bin = ray_id; bin < params.theta_bins; bin += blockDim.x) s_yaw_gains[bin] = 0.0f;
    __syncthreads();

    int rows_in_fov    = params.rows_in_fov;
    int rays_per_candidate = params.theta_bins * rows_in_fov;

    for (int idx = threadIdx.x; idx < rays_per_candidate; idx += blockDim.x) {
        int theta_idx = idx % params.theta_bins;
        int phi_idx   = idx / params.theta_bins;
        float theta = -CUDART_PI_F + theta_idx * params.dtheta_rad;
        float phi   = params.phi_start_rad + phi_idx * params.dphi_rad;
        float sin_phi = sinf(phi);
        float3 ray_dir = gpuray::spherical_ray_dir(theta, phi);
        float3 cam_pos = positions[candidate];

        float2 seen_m[kMaxSeenIntervals];
        int seen_count = 0;
        Ray ray = {cam_pos, ray_dir};
        IntervalSink seen_out = {nullptr, 0, 0, seen_m, &seen_count};
        compute_multi_segment_seen_intervals(ancestors, ray, params, seen_out);

        float2 seen_vox[kMaxSeenIntervals];
        metres_to_voxels(seen_m, seen_count, params.voxel_size_m, seen_vox);

        float final_depth;
        MarchRay mray = {cam_pos, ray_dir, sin_phi};
        SeenSet seen = {seen_vox, seen_count};
        float ray_gain = march_marginal_gain_traverse(m, mray, seen, params, &final_depth);

        out.depth_scratch[candidate * rays_per_candidate + idx] = final_depth;
        if (ray_gain > 0.0f) atomicAdd(&s_yaw_gains[theta_idx], ray_gain);
    }
    __syncthreads();

    __shared__ float s_best_yaw;
    if (ray_id == 0) {
        float max_gain, center;
        pick_yaw_window(s_yaw_gains, params, out.fixed_yaw, candidate, &max_gain, &center);
        out.gain[candidate] = max_gain;
        out.yaw[candidate]  = center;
        s_best_yaw = center;
    }
    __syncthreads();

    int buffer_rays = ancestors.cam.p_width * ancestors.cam.p_height;
    CameraPose pose = {positions[candidate], s_best_yaw};
    generate_depth_buffer(m, ancestors.cam, pose, params, out.depth + candidate * buffer_rays);
}

__global__ void evaluate_marginal_gain_batch_fused(MapContext m, const float3* __restrict__ positions,
                                                   AncestorBatchDev ab, GainResults out,
                                                   KernelParams params,
                                                   const int* __restrict__ out_slot) {
    extern __shared__ float s_yaw_gains[];
    int candidate = blockIdx.x;
    int ray_id = threadIdx.x;
    for (int bin = ray_id; bin < params.theta_bins; bin += blockDim.x) s_yaw_gains[bin] = 0.0f;
    __syncthreads();

    AncestorSet ancestors = ancestors_for(ab, candidate);

    int rows_in_fov    = params.rows_in_fov;
    int rays_per_candidate = params.theta_bins * rows_in_fov;

    for (int idx = threadIdx.x; idx < rays_per_candidate; idx += blockDim.x) {
        int theta_idx = idx % params.theta_bins;
        int phi_idx   = idx / params.theta_bins;
        float theta = -CUDART_PI_F + theta_idx * params.dtheta_rad;
        float phi   = params.phi_start_rad + phi_idx * params.dphi_rad;
        float sin_phi = sinf(phi);
        float3 ray_dir = gpuray::spherical_ray_dir(theta, phi);
        float3 cam_pos = positions[candidate];

        float2 seen_m[kMaxSeenIntervals];
        int seen_count = 0;
        Ray ray = {cam_pos, ray_dir};
        IntervalSink seen_out = {nullptr, 0, 0, seen_m, &seen_count};
        compute_multi_segment_seen_intervals(ancestors, ray, params, seen_out);

        float2 seen_vox[kMaxSeenIntervals];
        metres_to_voxels(seen_m, seen_count, params.voxel_size_m, seen_vox);

        float final_depth;
        MarchRay mray = {cam_pos, ray_dir, sin_phi};
        SeenSet seen = {seen_vox, seen_count};
        float ray_gain = march_marginal_gain_traverse(m, mray, seen, params, &final_depth);
        if (ray_gain > 0.0f) atomicAdd(&s_yaw_gains[theta_idx], ray_gain);
    }
    __syncthreads();

    __shared__ float s_best_yaw;
    if (ray_id == 0) {
        float max_gain, center;
        pick_yaw_window(s_yaw_gains, params, out.fixed_yaw, candidate, &max_gain, &center);
        out.gain[candidate] = max_gain;
        out.yaw[candidate]  = center;
        s_best_yaw = center;
    }
    __syncthreads();

    int buffer_rays = ab.cam.p_width * ab.cam.p_height;
    CameraPose pose = {positions[candidate], s_best_yaw};
    int wslot = out_slot ? out_slot[candidate] : candidate;
    generate_depth_buffer(m, ab.cam, pose, params, out.depth + (size_t)wslot * buffer_rays);
}

struct AncestorChunk {
    int cand_base;
    int anc_base;
    int anc_chunk;
};

struct StoredIntervals {
    float2*        intervals;
    unsigned char* counts;
    float2*        merged;
    int*           merged_counts;
};

__device__ inline int rays_per_candidate(const KernelParams& params) {
    return params.theta_bins * params.rows_in_fov;
}

__device__ inline size_t chunk_pair(const AncestorChunk& chunk, int local, int ancestor) {
    return (size_t)local * chunk.anc_chunk + (ancestor - chunk.anc_base);
}

__device__ inline size_t stored_interval_slot(size_t pair, int rays, int idx) {
    return pair * kStoredIntervalsPerPair * rays + idx;
}

__device__ inline float fov_phi(const KernelParams& params, int idx) {
    return params.phi_start_rad + (idx / params.theta_bins) * params.dphi_rad;
}

__device__ inline float3 fov_ray_dir(const KernelParams& params, int idx) {
    float theta = -CUDART_PI_F + (idx % params.theta_bins) * params.dtheta_rad;
    return gpuray::spherical_ray_dir(theta, fov_phi(params, idx));
}

__global__ void fill_ray_dirs(KernelParams params, float4* __restrict__ ray_dirs) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= rays_per_candidate(params)) return;
    float3 dir = fov_ray_dir(params, idx);
    ray_dirs[idx] = make_float4(dir.x, dir.y, dir.z, sinf(fov_phi(params, idx)));
}

__global__ void __launch_bounds__(kMaxThreadsPerBlock, 2)
collect_ancestor_intervals(const float3* __restrict__ positions, AncestorBatchDev ab,
                           AncestorChunk chunk, KernelParams params, StoredIntervals stored,
                           const float4* __restrict__ ray_dirs, bool stage_parent_depth) {
    int local = blockIdx.y;
    int candidate = chunk.cand_base + local;
    AncestorSet ancestors = ancestors_for(ab, candidate);
    int a = chunk.anc_base + blockIdx.x;
    if (a >= ancestors.num) return;
    ParentFrame parent = ancestor_frame(ancestors, a);
    extern __shared__ float s_parent_depth[];
    if (stage_parent_depth) {
        int pixels = parent.cam.p_width * parent.cam.p_height;
        for (int i = threadIdx.x; i < pixels; i += blockDim.x) s_parent_depth[i] = parent.depth[i];
        __syncthreads();
        parent.depth = s_parent_depth;
    }
    int rays = rays_per_candidate(params);
    size_t pair = chunk_pair(chunk, local, a);
    float3 cam_pos = positions[candidate];

    for (int idx = threadIdx.x; idx < rays; idx += blockDim.x) {
        float4 rd = ray_dirs[idx];
        Ray ray = {cam_pos, make_float3(rd.x, rd.y, rd.z)};
        RayProjection rp = project_ray_into_parent(parent, ray, params.gain_range_m);
        IntervalSink sink = {stored.intervals + stored_interval_slot(pair, rays, idx), (size_t)rays, 0, nullptr, nullptr};
        if (rp.valid) walk_seen_intervals(parent, rp, params, sink);
        stored.counts[pair * rays + idx] =
            (unsigned char)(sink.n <= kStoredIntervalsPerPair ? sink.n : kStoredIntervalsOverflow);
    }
}

__global__ void __launch_bounds__(kMaxThreadsPerBlock, 2)
merge_intervals_and_march(MapContext m, const float3* __restrict__ positions, AncestorBatchDev ab,
                          AncestorChunk chunk, KernelParams params, StoredIntervals stored,
                          float* __restrict__ ray_gains, const float4* __restrict__ ray_dirs) {
    int local = blockIdx.y;
    int candidate = chunk.cand_base + local;
    AncestorSet ancestors = ancestors_for(ab, candidate);
    if (chunk.anc_base > 0 && ancestors.num <= chunk.anc_base) return;
    int a_end = min(ancestors.num, chunk.anc_base + chunk.anc_chunk);
    bool last = ancestors.num <= chunk.anc_base + chunk.anc_chunk;
    int rays = rays_per_candidate(params);
    int per_block = (rays + gridDim.x - 1) / gridDim.x;
    int r0 = blockIdx.x * per_block;
    int r1 = min(rays, r0 + per_block);
    float3 cam_pos = positions[candidate];

    for (int idx = r0 + threadIdx.x; idx < r1; idx += blockDim.x) {
        float4 rd = ray_dirs[idx];
        float3 ray_dir = make_float3(rd.x, rd.y, rd.z);

        float2 seen_m[kMaxSeenIntervals];
        int seen_count = 0;
        size_t merged_base = (size_t)local * kMaxSeenIntervals * rays + idx;
        if (chunk.anc_base > 0) {
            seen_count = stored.merged_counts[(size_t)local * rays + idx];
            for (int i = 0; i < seen_count; ++i) seen_m[i] = stored.merged[merged_base + (size_t)i * rays];
        }
        for (int a = chunk.anc_base; a < a_end; ++a) {
            size_t pair = chunk_pair(chunk, local, a);
            int n = stored.counts[pair * rays + idx];
            if (n == kStoredIntervalsOverflow) {
                ParentFrame parent = ancestor_frame(ancestors, a);
                Ray ray = {cam_pos, ray_dir};
                RayProjection rp = project_ray_into_parent(parent, ray, params.gain_range_m);
                IntervalSink sink = {nullptr, 0, 0, seen_m, &seen_count};
                if (rp.valid) walk_seen_intervals(parent, rp, params, sink);
            } else {
                const float2* src = stored.intervals + stored_interval_slot(pair, rays, idx);
                for (int j = 0; j < n; ++j) {
                    if (seen_count < kMaxSeenIntervals) {
                        float2 s = src[(size_t)j * rays];
                        gpuray::insert_and_merge_interval(seen_m, &seen_count, kMaxSeenIntervals, s.x, s.y);
                    }
                }
            }
        }
        if (!last) {
            stored.merged_counts[(size_t)local * rays + idx] = seen_count;
            for (int i = 0; i < seen_count; ++i) stored.merged[merged_base + (size_t)i * rays] = seen_m[i];
            continue;
        }

        float2 seen_vox[kMaxSeenIntervals];
        metres_to_voxels(seen_m, seen_count, params.voxel_size_m, seen_vox);

        float final_depth;
        MarchRay mray = {cam_pos, ray_dir, rd.w};
        SeenSet seen = {seen_vox, seen_count};
        ray_gains[(size_t)candidate * rays + idx] = march_marginal_gain_traverse(m, mray, seen, params, &final_depth);
    }
}

__global__ void pick_split_yaw(GainResults out, KernelParams params, const float* __restrict__ ray_gains) {
    extern __shared__ float s_yaw_gains[];
    int candidate = blockIdx.x;
    int ray_id = threadIdx.x;
    for (int bin = ray_id; bin < params.theta_bins; bin += blockDim.x) s_yaw_gains[bin] = 0.0f;
    __syncthreads();

    int rays = rays_per_candidate(params);
    for (int idx = threadIdx.x; idx < rays; idx += blockDim.x) {
        float ray_gain = ray_gains[(size_t)candidate * rays + idx];
        if (ray_gain > 0.0f) atomicAdd(&s_yaw_gains[idx % params.theta_bins], ray_gain);
    }
    __syncthreads();

    if (threadIdx.x == 0) {
        float max_gain, center;
        pick_yaw_window(s_yaw_gains, params, out.fixed_yaw, candidate, &max_gain, &center);
        out.gain[candidate] = max_gain;
        out.yaw[candidate]  = center;
    }
}

__global__ void render_split_depth(MapContext m, const float3* __restrict__ positions, AncestorBatchDev ab,
                                   GainResults out, KernelParams params, const int* __restrict__ out_slot) {
    int candidate = blockIdx.x;
    const gpuray::ParentCameraConfig& cam = ab.cam;
    int buffer_rays = cam.p_width * cam.p_height;
    int idx = blockIdx.y * blockDim.x + threadIdx.x;
    if (idx >= buffer_rays) return;

    CameraTrig t = camera_trig(out.yaw[candidate], params.camera_pitch_rad);
    out.depth[(size_t)out_slot[candidate] * buffer_rays + idx] = depth_buffer_pixel(m, cam, positions[candidate], t, params, idx);
}

static KernelParams params_of(const GpuSensor& cfg) {
    return make_kernel_params(cfg.voxel_size, cfg.gain_range, cfg.fov_y, cfg.fov_p, cfg.pitch);
}
static size_t yaw_bin_bytes(const void* kernel, const KernelParams& params) {
    size_t bytes = (size_t)params.theta_bins * sizeof(float);
    cudaError_t err = cudaFuncSetAttribute(kernel, cudaFuncAttributeMaxDynamicSharedMemorySize, (int)bytes);
    if (err != cudaSuccess) printf("CUDA yaw bin shared memory error: %s\n", cudaGetErrorString(err));
    return bytes;
}

static MapContext context_of(const GpuMap& map) {
    return MapContext{map.d_map, make_int3(map.dx, map.dy, map.dz),
                      make_float3(map.ox, map.oy, map.oz)};
}

static float3* upload_candidates(const GpuCandidates& cands) {
    float3* d_positions;
    cudaMalloc(&d_positions, cands.count * sizeof(float3));
    float3* h_positions = new float3[cands.count];
    for (int i = 0; i < cands.count; ++i) {
        h_positions[i] = make_float3(cands.x[i], cands.y[i], cands.z[i]);
    }
    cudaMemcpy(d_positions, h_positions, cands.count * sizeof(float3), cudaMemcpyHostToDevice);
    delete[] h_positions;
    return d_positions;
}

extern "C" void launch_absolute_gain_batch(GpuMap map, GpuCandidates cands,
                                           GpuResult out, GpuSensor cfg, float* kernel_ms) {
    KernelParams params = params_of(cfg);
    size_t res_size = cands.count * sizeof(float);

    float3* d_positions = upload_candidates(cands);
    float* d_results_gain;
    float* d_results_yaw;
    cudaMalloc(&d_results_gain, res_size);
    cudaMalloc(&d_results_yaw, res_size);

    MapContext m = context_of(map);

    cudaEvent_t t0, t1;
    cudaEventCreate(&t0);
    cudaEventCreate(&t1);
    int total_rays = params.theta_bins * params.rows_in_fov;
    size_t yaw_bytes = yaw_bin_bytes((const void*)evaluate_gain_kernel, params);
    cudaEventRecord(t0);
    evaluate_gain_kernel<<<cands.count, min(total_rays, kMaxThreadsPerBlock), yaw_bytes>>>(
        m, d_positions, d_results_gain, d_results_yaw, params);
    cudaEventRecord(t1);
    cudaEventSynchronize(t1);
    if (kernel_ms) cudaEventElapsedTime(kernel_ms, t0, t1);
    cudaEventDestroy(t0);
    cudaEventDestroy(t1);

    cudaMemcpy(out.gain, d_results_gain, res_size, cudaMemcpyDeviceToHost);
    cudaMemcpy(out.yaw, d_results_yaw, res_size, cudaMemcpyDeviceToHost);

    cudaFree(d_positions);
    cudaFree(d_results_gain);
    cudaFree(d_results_yaw);
}

extern "C" void launch_absolute_gain_batch_fixed(GpuMap map, GpuCandidates cands,
                                                 GpuResult out, GpuSensor cfg,
                                                 const float* fixed_yaws, float* kernel_ms) {
    KernelParams params = params_of(cfg);
    size_t res_size = cands.count * sizeof(float);

    float3* d_positions = upload_candidates(cands);
    float *d_results_gain, *d_results_yaw, *d_fixed_yaw;
    cudaMalloc(&d_results_gain, res_size);
    cudaMalloc(&d_results_yaw, res_size);
    cudaMalloc(&d_fixed_yaw, res_size);
    cudaMemcpy(d_fixed_yaw, fixed_yaws, res_size, cudaMemcpyHostToDevice);

    MapContext m = context_of(map);
    int total_rays = params.theta_bins * params.rows_in_fov;
    cudaEvent_t t0, t1;
    cudaEventCreate(&t0);
    cudaEventCreate(&t1);
    size_t yaw_bytes = yaw_bin_bytes((const void*)evaluate_gain_kernel, params);
    cudaEventRecord(t0);
    evaluate_gain_kernel<<<cands.count, min(total_rays, kMaxThreadsPerBlock), yaw_bytes>>>(
        m, d_positions, d_results_gain, d_results_yaw, params, d_fixed_yaw);
    cudaEventRecord(t1);
    cudaEventSynchronize(t1);
    if (kernel_ms) cudaEventElapsedTime(kernel_ms, t0, t1);
    cudaEventDestroy(t0);
    cudaEventDestroy(t1);

    cudaMemcpy(out.gain, d_results_gain, res_size, cudaMemcpyDeviceToHost);
    cudaMemcpy(out.yaw, d_results_yaw, res_size, cudaMemcpyDeviceToHost);

    cudaFree(d_positions);
    cudaFree(d_results_gain);
    cudaFree(d_results_yaw);
    cudaFree(d_fixed_yaw);
}

static int setup_multi_ancestor_marginal(
    const GpuMap& map, GpuVec3 cand, const GpuAncestors& ancestors_in,
    const KernelParams& params, const gpuray::ParentCameraConfig& cam,
    MapContext* m, float3** d_cand_pos, AncestorSet* ancestors, GainResults* out) {
    int n = ancestors_in.count;
    int rows_in_fov = params.rows_in_fov;
    int rays_per_candidate = params.theta_bins * rows_in_fov;
    size_t buffer_size_all = (size_t)rays_per_candidate * sizeof(float);
    size_t buffer_size = (size_t)cam.p_width * cam.p_height * sizeof(float);
    size_t per = (size_t)cam.p_width * cam.p_height;

    float* d_res_gain;
    float* d_res_yaw;
    float* d_depth_buffer_all;
    float* d_depth_buffer;
    cudaMalloc(d_cand_pos, sizeof(float3));
    cudaMalloc(&d_res_gain, sizeof(float));
    cudaMalloc(&d_res_yaw, sizeof(float));
    cudaMalloc(&d_depth_buffer_all, buffer_size_all);
    cudaMalloc(&d_depth_buffer, buffer_size);

    float3* d_parent_pos;
    float3* d_parent_R;
    float*  d_parent_yaw;
    float*  d_parent_depth;
    cudaMalloc(&d_parent_pos,   n * sizeof(float3));
    cudaMalloc(&d_parent_R,     n * 3 * sizeof(float3));
    cudaMalloc(&d_parent_yaw,   n * sizeof(float));
    cudaMalloc(&d_parent_depth, n * per * sizeof(float));

    float3 h_pos = make_float3(cand.x, cand.y, cand.z);
    cudaMemcpy(*d_cand_pos, &h_pos, sizeof(float3), cudaMemcpyHostToDevice);
    cudaMemcpy(d_parent_pos, ancestors_in.pos, n * 3 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_parent_R,   ancestors_in.R,   n * 9 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_parent_yaw, ancestors_in.yaw, n * sizeof(float),     cudaMemcpyHostToDevice);
    if (ancestors_in.depth != nullptr) {
        cudaMemcpy(d_parent_depth, ancestors_in.depth, n * per * sizeof(float), cudaMemcpyHostToDevice);
    } else {
        cudaMemset(d_parent_depth, 0, n * per * sizeof(float));
    }

    *m = context_of(map);
    *ancestors = AncestorSet{d_parent_pos, d_parent_yaw, d_parent_depth, d_parent_R, n, cam};
    *out = GainResults{d_res_gain, d_res_yaw, d_depth_buffer_all, d_depth_buffer};
    return rays_per_candidate;
}

static void teardown_multi_ancestor_marginal(
    float3* d_cand_pos, const AncestorSet& ancestors, const GainResults& out,
    const gpuray::ParentCameraConfig& cam, GpuResult result) {
    size_t buffer_size = (size_t)cam.p_width * cam.p_height * sizeof(float);
    cudaMemcpy(result.gain, out.gain, sizeof(float), cudaMemcpyDeviceToHost);
    cudaMemcpy(result.yaw, out.yaw, sizeof(float), cudaMemcpyDeviceToHost);
    if (result.depths != nullptr) {
        cudaMemcpy(result.depths, out.depth, buffer_size, cudaMemcpyDeviceToHost);
    }
    cudaFree(d_cand_pos);
    cudaFree(out.gain);
    cudaFree(out.yaw);
    cudaFree(out.depth_scratch);
    cudaFree(out.depth);
    cudaFree(const_cast<float3*>(ancestors.positions));
    cudaFree(const_cast<float3*>(ancestors.R_rows));
    cudaFree(const_cast<float*>(ancestors.yaws));
    cudaFree(const_cast<float*>(ancestors.depth));
}

extern "C" void launch_marginal_gain(GpuMap map, GpuVec3 cand, GpuAncestors ancestors_in,
                                     GpuResult out, GpuSensor cfg) {
    KernelParams params = params_of(cfg);
    gpuray::ParentCameraConfig cam = derive_camera_config(cfg.gain_range, cfg.voxel_size, params.fov_y_rad, params.fov_p_rad);

    MapContext m;
    float3* d_cand_pos;
    AncestorSet ancestors;
    GainResults res;
    int rays = setup_multi_ancestor_marginal(map, cand, ancestors_in, params, cam,
                                             &m, &d_cand_pos, &ancestors, &res);

    size_t yaw_bytes = yaw_bin_bytes((const void*)evaluate_marginal_gain_single_node, params);
    evaluate_marginal_gain_single_node<<<1, min(rays, kMaxThreadsPerBlock), yaw_bytes>>>(
        m, d_cand_pos, ancestors, res, params);
    cudaDeviceSynchronize();

    teardown_multi_ancestor_marginal(d_cand_pos, ancestors, res, cam, out);
}

extern "C" void launch_marginal_gain_fixed(GpuMap map, GpuVec3 cand, GpuAncestors ancestors_in,
                                           GpuResult out, GpuSensor cfg, float fixed_yaw) {
    KernelParams params = params_of(cfg);
    gpuray::ParentCameraConfig cam = derive_camera_config(cfg.gain_range, cfg.voxel_size, params.fov_y_rad, params.fov_p_rad);

    MapContext m;
    float3* d_cand_pos;
    AncestorSet ancestors;
    GainResults res;
    int rays = setup_multi_ancestor_marginal(map, cand, ancestors_in, params, cam,
                                             &m, &d_cand_pos, &ancestors, &res);

    float* d_fixed_yaw;
    cudaMalloc(&d_fixed_yaw, sizeof(float));
    cudaMemcpy(d_fixed_yaw, &fixed_yaw, sizeof(float), cudaMemcpyHostToDevice);
    res.fixed_yaw = d_fixed_yaw;

    size_t yaw_bytes = yaw_bin_bytes((const void*)evaluate_marginal_gain_single_node, params);
    evaluate_marginal_gain_single_node<<<1, min(rays, kMaxThreadsPerBlock), yaw_bytes>>>(
        m, d_cand_pos, ancestors, res, params);
    cudaDeviceSynchronize();

    cudaFree(d_fixed_yaw);
    teardown_multi_ancestor_marginal(d_cand_pos, ancestors, res, cam, out);
}

static AncestorBatchDev setup_batch(const GpuMap& map, const GpuCandidates& cands,
                                    const GpuAncestorBatch& anc, const KernelParams& params,
                                    const gpuray::ParentCameraConfig& cam,
                                    MapContext* m, BatchDeviceMem* mem, GainResults* out,
                                    const float* fixed_yaws, float* d_pool, const int* out_slot_host) {
    int nc = cands.count;
    int total = anc.total;
    size_t per = (size_t)cam.p_width * cam.p_height;
    int rays = params.theta_bins * params.rows_in_fov;

    float3* h_cand = new float3[nc];
    for (int i = 0; i < nc; ++i) h_cand[i] = make_float3(cands.x[i], cands.y[i], cands.z[i]);
    cudaMalloc(&mem->d_cand, nc * sizeof(float3));
    cudaMemcpy(mem->d_cand, h_cand, nc * sizeof(float3), cudaMemcpyHostToDevice);
    delete[] h_cand;

    cudaMalloc(&mem->d_off, (nc + 1) * sizeof(int));
    cudaMalloc(&mem->d_pos, total * sizeof(float3));
    cudaMalloc(&mem->d_yaw, total * sizeof(float));
    cudaMalloc(&mem->d_R,   total * 3 * sizeof(float3));
    cudaMalloc(&mem->d_depth_idx, total * sizeof(int));
    cudaMalloc(&mem->d_out_slot, nc * sizeof(int));
    cudaMemcpy(mem->d_off,       anc.offsets,   (nc + 1) * sizeof(int),            cudaMemcpyHostToDevice);
    cudaMemcpy(mem->d_pos,       anc.pos,       (size_t)total * 3 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(mem->d_yaw,       anc.yaw,       total * sizeof(float),             cudaMemcpyHostToDevice);
    cudaMemcpy(mem->d_R,         anc.R,         (size_t)total * 9 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(mem->d_depth_idx, anc.depth_idx, total * sizeof(int),               cudaMemcpyHostToDevice);
    cudaMemcpy(mem->d_out_slot,  out_slot_host, nc * sizeof(int),                  cudaMemcpyHostToDevice);

    cudaMalloc(&mem->d_gain,    nc * sizeof(float));
    cudaMalloc(&mem->d_yaw_out, nc * sizeof(float));

    if (fixed_yaws) {
        cudaMalloc(&mem->d_fixed_yaw, nc * sizeof(float));
        cudaMemcpy(mem->d_fixed_yaw, fixed_yaws, nc * sizeof(float), cudaMemcpyHostToDevice);
    } else {
        mem->d_fixed_yaw = nullptr;
    }

    mem->rays = rays;
    mem->nc = nc;

    *m = context_of(map);
    *out = GainResults{mem->d_gain, mem->d_yaw_out, nullptr, d_pool};
    out->fixed_yaw = mem->d_fixed_yaw;
    AncestorBatchDev ab = {mem->d_off, mem->d_pos, mem->d_yaw, d_pool,
                           mem->d_R, (int)per, cam, mem->d_depth_idx};
    return ab;
}

static void teardown_batch(const BatchDeviceMem& mem, GpuResult out) {
    cudaMemcpy(out.gain, mem.d_gain,    mem.nc * sizeof(float), cudaMemcpyDeviceToHost);
    cudaMemcpy(out.yaw,  mem.d_yaw_out, mem.nc * sizeof(float), cudaMemcpyDeviceToHost);
    cudaFree(mem.d_cand);
    cudaFree(mem.d_off);
    cudaFree(mem.d_pos);
    cudaFree(mem.d_yaw);
    cudaFree(mem.d_R);
    cudaFree(mem.d_depth_idx);
    cudaFree(mem.d_out_slot);
    cudaFree(mem.d_gain);
    cudaFree(mem.d_yaw_out);
    if (mem.d_fixed_yaw) cudaFree(mem.d_fixed_yaw);
}

extern "C" void launch_marginal_gain_batch_fused(GpuMap map, GpuCandidates cands,
                                                 GpuAncestorBatch anc, GpuResult out,
                                                 GpuSensor cfg, float* kernel_ms,
                                                 const float* fixed_yaws,
                                                 float* d_pool, const int* out_slot) {
    KernelParams params = params_of(cfg);
    gpuray::ParentCameraConfig cam = derive_camera_config(cfg.gain_range, cfg.voxel_size, params.fov_y_rad, params.fov_p_rad);

    MapContext m;
    BatchDeviceMem mem;
    GainResults res;
    AncestorBatchDev ab = setup_batch(map, cands, anc, params, cam, &m, &mem, &res, fixed_yaws, d_pool, out_slot);

    cudaEvent_t t0, t1;
    cudaEventCreate(&t0);
    cudaEventCreate(&t1);
    size_t yaw_bytes = yaw_bin_bytes((const void*)evaluate_marginal_gain_batch_fused, params);
    cudaEventRecord(t0);
    evaluate_marginal_gain_batch_fused<<<mem.nc, min(mem.rays, kMaxThreadsPerBlock), yaw_bytes>>>(
        m, mem.d_cand, ab, res, params, mem.d_out_slot);
    cudaEventRecord(t1);
    cudaEventSynchronize(t1);
    if (kernel_ms) cudaEventElapsedTime(kernel_ms, t0, t1);
    cudaEventDestroy(t0);
    cudaEventDestroy(t1);

    cudaError_t err = cudaPeekAtLastError();
    if (err != cudaSuccess) printf("CUDA fused batch error: %s\n", cudaGetErrorString(err));

    teardown_batch(mem, out);
}

struct SplitBatchLayout {
    size_t cand, off, pos, yaw, R, depth_idx, out_slot, fixed_yaw, inputs, gain, yaw_out, words;
};

static SplitBatchLayout split_batch_layout(int nc, int total, bool fixed) {
    SplitBatchLayout l;
    size_t w = 0;
    l.cand = w;      w += 3 * (size_t)nc;
    l.off = w;       w += (size_t)nc + 1;
    l.pos = w;       w += 3 * (size_t)total;
    l.yaw = w;       w += total;
    l.R = w;         w += 9 * (size_t)total;
    l.depth_idx = w; w += total;
    l.out_slot = w;  w += nc;
    l.fixed_yaw = w; w += fixed ? nc : 0;
    l.inputs = w;
    l.gain = w;      w += nc;
    l.yaw_out = w;   w += nc;
    l.words = w;
    return l;
}

static AncestorBatchDev setup_split_batch(const GpuMap& map, const GpuCandidates& cands,
                                          const GpuAncestorBatch& anc, const KernelParams& params,
                                          const gpuray::ParentCameraConfig& cam,
                                          MapContext* m, BatchDeviceMem* mem, GainResults* out,
                                          const float* fixed_yaws, float* d_pool, const int* out_slot_host,
                                          GpuMarginalScratch* scratch, SplitBatchLayout* layout) {
    int nc = cands.count;
    int total = anc.total;
    size_t per = (size_t)cam.p_width * cam.p_height;
    SplitBatchLayout l = split_batch_layout(nc, total, fixed_yaws != nullptr);
    float* h = static_cast<float*>(pinned_at_least(&scratch->host_batch, l.words * sizeof(float)));
    float* d = static_cast<float*>(scratch_at_least(&scratch->batch, l.words * sizeof(float)));
    *layout = l;
    if (!h || !d) return AncestorBatchDev{};

    for (int i = 0; i < nc; ++i) {
        h[l.cand + 3 * i]     = cands.x[i];
        h[l.cand + 3 * i + 1] = cands.y[i];
        h[l.cand + 3 * i + 2] = cands.z[i];
    }
    memcpy(h + l.off,       anc.offsets,   (nc + 1) * sizeof(int));
    memcpy(h + l.pos,       anc.pos,       (size_t)total * 3 * sizeof(float));
    memcpy(h + l.yaw,       anc.yaw,       total * sizeof(float));
    memcpy(h + l.R,         anc.R,         (size_t)total * 9 * sizeof(float));
    memcpy(h + l.depth_idx, anc.depth_idx, total * sizeof(int));
    memcpy(h + l.out_slot,  out_slot_host, nc * sizeof(int));
    if (fixed_yaws) memcpy(h + l.fixed_yaw, fixed_yaws, nc * sizeof(float));
    cudaMemcpy(d, h, l.inputs * sizeof(float), cudaMemcpyHostToDevice);

    mem->d_cand      = reinterpret_cast<float3*>(d + l.cand);
    mem->d_off       = reinterpret_cast<int*>(d + l.off);
    mem->d_pos       = reinterpret_cast<float3*>(d + l.pos);
    mem->d_yaw       = d + l.yaw;
    mem->d_R         = reinterpret_cast<float3*>(d + l.R);
    mem->d_depth_idx = reinterpret_cast<int*>(d + l.depth_idx);
    mem->d_out_slot  = reinterpret_cast<int*>(d + l.out_slot);
    mem->d_fixed_yaw = fixed_yaws ? d + l.fixed_yaw : nullptr;
    mem->d_gain      = d + l.gain;
    mem->d_yaw_out   = d + l.yaw_out;
    mem->rays = params.theta_bins * params.rows_in_fov;
    mem->nc = nc;

    *m = context_of(map);
    *out = GainResults{mem->d_gain, mem->d_yaw_out, nullptr, d_pool};
    out->fixed_yaw = mem->d_fixed_yaw;
    AncestorBatchDev ab = {mem->d_off, mem->d_pos, mem->d_yaw, d_pool,
                           mem->d_R, (int)per, cam, mem->d_depth_idx};
    return ab;
}

static void teardown_split_batch(const BatchDeviceMem& mem, const SplitBatchLayout& l,
                                 const GpuMarginalScratch* scratch, GpuResult out) {
    float* h = static_cast<float*>(scratch->host_batch.ptr);
    cudaMemcpy(h + l.gain, mem.d_gain, 2 * (size_t)mem.nc * sizeof(float), cudaMemcpyDeviceToHost);
    memcpy(out.gain, h + l.gain,    mem.nc * sizeof(float));
    memcpy(out.yaw,  h + l.yaw_out, mem.nc * sizeof(float));
}

extern "C" void launch_marginal_gain_batch_split(GpuMap map, GpuCandidates cands,
                                                 GpuAncestorBatch anc, GpuResult out,
                                                 GpuSensor cfg, float* kernel_ms,
                                                 const float* fixed_yaws,
                                                 float* d_pool, const int* out_slot,
                                                 GpuMarginalScratch* scratch) {
    KernelParams params = params_of(cfg);
    gpuray::ParentCameraConfig cam = derive_camera_config(cfg.gain_range, cfg.voxel_size, params.fov_y_rad, params.fov_p_rad);

    MapContext m;
    BatchDeviceMem mem;
    GainResults res;
    SplitBatchLayout layout;
    AncestorBatchDev ab = setup_split_batch(map, cands, anc, params, cam, &m, &mem, &res, fixed_yaws, d_pool, out_slot,
                                            scratch, &layout);
    if (!scratch->host_batch.ptr || !scratch->batch.ptr) return;

    int nc = mem.nc;
    int rays = mem.rays;
    int max_num = max_ancestor_count(anc.offsets, 0, nc);

    size_t pair_bytes  = (size_t)rays * (kStoredIntervalsPerPair * sizeof(float2) + sizeof(unsigned char));
    size_t state_bytes = (size_t)rays * (kMaxSeenIntervals * sizeof(float2) + sizeof(int));
    int max_pairs = (int)max((size_t)1, kStoredIntervalBudgetBytes / pair_bytes);
    int anc_chunk, cand_chunk;
    if (max_num <= max_pairs) {
        anc_chunk  = max(max_num, 1);
        cand_chunk = min(nc, max(1, max_pairs / anc_chunk));
    } else {
        cand_chunk = min(nc, max(1, (int)(kMergeStateBudgetBytes / state_bytes)));
        anc_chunk  = max(1, max_pairs / cand_chunk);
    }
    bool chunked_ancestors = anc_chunk < max_num;

    size_t pairs = (size_t)cand_chunk * anc_chunk;
    StoredIntervals stored;
    stored.intervals = static_cast<float2*>(
        scratch_at_least(&scratch->intervals, pairs * kStoredIntervalsPerPair * rays * sizeof(float2)));
    stored.counts = static_cast<unsigned char*>(
        scratch_at_least(&scratch->counts, pairs * rays * sizeof(unsigned char)));
    stored.merged = nullptr;
    stored.merged_counts = nullptr;
    if (chunked_ancestors) {
        stored.merged = static_cast<float2*>(
            scratch_at_least(&scratch->merged, (size_t)cand_chunk * kMaxSeenIntervals * rays * sizeof(float2)));
        stored.merged_counts = static_cast<int*>(
            scratch_at_least(&scratch->merged_counts, (size_t)cand_chunk * rays * sizeof(int)));
    }
    float* d_ray_gains = static_cast<float*>(
        scratch_at_least(&scratch->ray_gains, (size_t)nc * rays * sizeof(float)));
    float4* d_ray_dirs = static_cast<float4*>(scratch_at_least(&scratch->ray_dirs, (size_t)rays * sizeof(float4)));
    bool merge_buffers_ready = !chunked_ancestors || (stored.merged && stored.merged_counts);
    if (!stored.intervals || !stored.counts || !merge_buffers_ready || !d_ray_gains || !d_ray_dirs) return;

    int sms = 1;
    cudaError_t query_err = cudaDeviceGetAttribute(&sms, cudaDevAttrMultiProcessorCount, 0);
    if (query_err != cudaSuccess) printf("CUDA ancestor-parallel device query error: %s\n", cudaGetErrorString(query_err));
    int threads = min(rays, kMaxThreadsPerBlock);
    int max_ray_blocks = (rays + threads - 1) / threads;
    size_t parent_depth_bytes = (size_t)cam.p_width * cam.p_height * sizeof(float);
    int shared_optin_bytes = 0;
    query_err = cudaDeviceGetAttribute(&shared_optin_bytes, cudaDevAttrMaxSharedMemoryPerBlockOptin, 0);
    if (query_err != cudaSuccess) printf("CUDA ancestor-parallel device query error: %s\n", cudaGetErrorString(query_err));
    bool stage_parent_depth = parent_depth_bytes <= (size_t)shared_optin_bytes;
    size_t collect_shared_bytes = stage_parent_depth ? parent_depth_bytes : 0;
    cudaError_t attr_err = cudaFuncSetAttribute(collect_ancestor_intervals, cudaFuncAttributeMaxDynamicSharedMemorySize,
                                                (int)collect_shared_bytes);
    if (attr_err != cudaSuccess) printf("CUDA ancestor-parallel attribute error: %s\n", cudaGetErrorString(attr_err));
    size_t yaw_bytes = yaw_bin_bytes((const void*)pick_split_yaw, params);

    cudaEvent_t t0, t1;
    cudaEventCreate(&t0);
    cudaEventCreate(&t1);
    cudaEventRecord(t0);
    fill_ray_dirs<<<max_ray_blocks, threads>>>(params, d_ray_dirs);
    for (int c0 = 0; c0 < nc; c0 += cand_chunk) {
        int cc = min(cand_chunk, nc - c0);
        int chunk_max = max_ancestor_count(anc.offsets, c0, c0 + cc);
        int ray_blocks = min(max_ray_blocks, max(1, (kRayBlocksPerSm * sms + cc - 1) / cc));
        for (int a0 = 0; a0 < max(chunk_max, 1); a0 += anc_chunk) {
            int ac = min(anc_chunk, chunk_max - a0);
            AncestorChunk chunk = {c0, a0, anc_chunk};
            if (ac > 0) {
                collect_ancestor_intervals<<<dim3(ac, cc), threads, collect_shared_bytes>>>(
                    mem.d_cand, ab, chunk, params, stored, d_ray_dirs, stage_parent_depth);
            }
            merge_intervals_and_march<<<dim3(ray_blocks, cc), threads>>>(m, mem.d_cand, ab, chunk, params, stored,
                                                                         d_ray_gains, d_ray_dirs);
        }
    }
    pick_split_yaw<<<nc, threads, yaw_bytes>>>(res, params, d_ray_gains);
    int buffer_rays = cam.p_width * cam.p_height;
    dim3 render_grid(nc, (buffer_rays + kRenderThreadsPerBlock - 1) / kRenderThreadsPerBlock);
    render_split_depth<<<render_grid, kRenderThreadsPerBlock>>>(m, mem.d_cand, ab, res, params, mem.d_out_slot);
    cudaEventRecord(t1);
    cudaEventSynchronize(t1);
    if (kernel_ms) cudaEventElapsedTime(kernel_ms, t0, t1);
    cudaEventDestroy(t0);
    cudaEventDestroy(t1);

    cudaError_t err = cudaPeekAtLastError();
    if (err != cudaSuccess) printf("CUDA ancestor-parallel batch error: %s\n", cudaGetErrorString(err));

    teardown_split_batch(mem, layout, scratch, out);
}

__global__ void fill_float_kernel(float* p, size_t n, float v) {
    size_t i = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) p[i] = v;
}

extern "C" void wrapper_depth_pool_ensure(float** d_pool, int* capacity, int need, int per) {
    if (need <= *capacity) return;
    int newcap = need;
    if (newcap < *capacity * 2) newcap = *capacity * 2;
    if (newcap < 64) newcap = 64;
    float* np;
    size_t newn = (size_t)newcap * per;
    cudaMalloc(&np, newn * sizeof(float));
    int threads = 256;
    size_t blocks = (newn + threads - 1) / threads;
    fill_float_kernel<<<blocks, threads>>>(np, newn, -1.0f);
    if (*d_pool) {
        cudaMemcpy(np, *d_pool, (size_t)(*capacity) * per * sizeof(float), cudaMemcpyDeviceToDevice);
        cudaFree(*d_pool);
    }
    cudaDeviceSynchronize();
    *d_pool = np;
    *capacity = newcap;
}

extern "C" void wrapper_depth_pool_free(float* d_pool) {
    if (d_pool) cudaFree(d_pool);
}

extern "C" void wrapper_marginal_scratch_free(GpuMarginalScratch* scratch) {
    GpuScratchBuffer* buffers[] = {&scratch->intervals, &scratch->counts, &scratch->merged,
                                   &scratch->merged_counts, &scratch->ray_gains, &scratch->batch,
                                   &scratch->ray_dirs};
    for (GpuScratchBuffer* buffer : buffers) {
        cudaFree(buffer->ptr);
        buffer->ptr = nullptr;
        buffer->bytes = 0;
    }
    cudaFreeHost(scratch->host_batch.ptr);
    scratch->host_batch.ptr = nullptr;
    scratch->host_batch.bytes = 0;
}

extern "C" int wrapper_take_cuda_error(char* message, size_t message_size) {
    cudaError_t err = cudaGetLastError();
    if (err == cudaSuccess) return 0;
    size_t free_bytes = 0, total_bytes = 0;
    cudaMemGetInfo(&free_bytes, &total_bytes);
    snprintf(message, message_size, "%s (GPU memory free %zu MB of %zu MB)", cudaGetErrorString(err), free_bytes >> 20,
             total_bytes >> 20);
    return 1;
}

extern "C" void wrapper_cuda_malloc(uint8_t** dev_ptr, size_t size) {
    cudaMalloc((void**)dev_ptr, size);
}

extern "C" void wrapper_cuda_free(void* dev_ptr) {
    if (dev_ptr) cudaFree(dev_ptr);
}

extern "C" void wrapper_cuda_memcpy(void* dev_ptr, const void* host_ptr, size_t size) {
    cudaMemcpy(dev_ptr, host_ptr, size, cudaMemcpyHostToDevice);
}
