#ifndef GPU_RAYCAST_LAUNCH_H
#define GPU_RAYCAST_LAUNCH_H

#include <math.h>
#include <stdint.h>
#include <stddef.h>

#define V_FREE     0
#define V_OCCUPIED 1
#define V_UNKNOWN  2

#define THETA_BINS_MAX 640

static const int   kAnchorBins   = 180;
static const float kAnchorRange  = 5.0f;
static const float kAnchorVoxel  = 0.2f;
static const float kGainCubicDiv = 6.0f;

static inline int theta_bins_for(float gain_range, float voxel_size) {
    int bins = (int)floorf(kAnchorBins * (gain_range / kAnchorRange) * (kAnchorVoxel / voxel_size) + 1e-3f);
    if (bins < 1) bins = 1;
    if (bins > THETA_BINS_MAX) bins = THETA_BINS_MAX;
    return bins;
}

static inline int angular_bins(float span, float step) {
    int n = (int)(span / step + 1e-3f);
    return n > 0 ? n : 1;
}

#ifdef __CUDACC__
#define GAIN_HOST_DEVICE __host__ __device__
#else
#define GAIN_HOST_DEVICE
#endif

#define YAW_TIE_REL 1e-5

static inline GAIN_HOST_DEVICE float yaw_window_gain(const float* bins, int theta_bins, int window_bins, int start) {
    float gain = 0.0f;
    for (int k = 0; k < window_bins; ++k) gain += bins[(start + k) % theta_bins];
    return gain;
}

static inline GAIN_HOST_DEVICE int lowest_tied_yaw_start(const float* bins, int theta_bins, int window_bins) {
    double window = 0.0;
    for (int k = 0; k < window_bins; ++k) window += bins[k % theta_bins];
    double first = window;
    double best = window;
    for (int i = 1; i < theta_bins; ++i) {
        window += (double)bins[(i + window_bins - 1) % theta_bins] - (double)bins[i - 1];
        best = fmax(best, window);
    }
    double tied = best - YAW_TIE_REL * best;
    window = first;
    for (int i = 0; i < theta_bins; ++i) {
        if (i > 0) window += (double)bins[(i + window_bins - 1) % theta_bins] - (double)bins[i - 1];
        if (window >= tied) return i;
    }
    return 0;
}

typedef struct {
    int   p_width, p_height;
    float fx, fy, cx, cy;
} ParentCameraConfig;

static inline ParentCameraConfig derive_camera_config(float gain_range, float voxel_size, float fov_y_rad, float fov_p_rad) {
    ParentCameraConfig cam;
    cam.p_width  = ceil((2.0f * gain_range * tanf(fov_y_rad * 0.5f)) / voxel_size);
    cam.p_height = ceil((2.0f * gain_range * tanf(fov_p_rad * 0.5f)) / voxel_size);
    cam.fx = (cam.p_width  / 2.0f) / tanf(fov_y_rad * 0.5f);
    cam.fy = (cam.p_height / 2.0f) / tanf(fov_p_rad * 0.5f);
    cam.cx = cam.p_width  / 2.0f;
    cam.cy = cam.p_height / 2.0f;
    return cam;
}

typedef struct {
    float x, y, z;
} GpuVec3;

typedef struct {
    uint8_t* d_map;
    int      dx, dy, dz;  ///< Grid dimensions (voxels)
    float    ox, oy, oz;  ///< World position of voxel (0,0,0)
} GpuMap;

typedef struct {
    float voxel_size;  ///< Voxel edge length (m)
    float gain_range;  ///< Maximum ray range (m)
    float fov_y;       ///< Horizontal field of view (rad)
    float fov_p;       ///< Vertical field of view (rad)
    float pitch;       ///< Camera pitch (rad)
} GpuSensor;

typedef struct {
    float* x;
    float* y;
    float* z;
    int    count;
} GpuCandidates;

typedef struct {
    float* gain;
    float* yaw;
    float* depths;
} GpuResult;

/// Ancestor chain of one candidate (count = 1 for single parent)
typedef struct {
    int    count;
    float* pos;    ///< [3*count] x,y,z per ancestor
    float* yaw;    ///< [count] yaw per ancestor
    float* R;      ///< [9*count] row-major rotation per ancestor
    float* depth;  ///< [count*p_width*p_height] depth buffers, or null
} GpuAncestors;

/// Ancestor chains of a batch: candidate c owns ancestors [offsets[c], offsets[c+1]),
/// whose depth buffers live in the persistent depth pool
typedef struct {
    int          num_candidates;
    const int*   offsets;         ///< [num_candidates+1] prefix sum of per-candidate ancestor counts
    int          total;
    const float* pos;             ///< [3*total] x,y,z per ancestor
    const float* yaw;             ///< [total] yaw per ancestor
    const float* R;               ///< [9*total] row-major rotation per ancestor
    const int*   depth_idx;       ///< [total] depth pool slot per ancestor
} GpuAncestorBatch;

typedef struct {
    void*  ptr;
    size_t bytes;
} GpuScratchBuffer;

typedef struct {
    GpuScratchBuffer intervals, counts, merged, merged_counts, ray_gains;
} GpuMarginalScratch;

#ifdef __cplusplus
extern "C" {
#endif

void launch_absolute_gain_batch(GpuMap map, GpuCandidates cands, GpuResult out, GpuSensor cfg, float* kernel_ms);

void launch_marginal_gain(GpuMap map, GpuVec3 cand, GpuAncestors ancestors,
                          GpuResult out, GpuSensor cfg);

void launch_marginal_gain_batch_fused(GpuMap map, GpuCandidates cands,
                                      GpuAncestorBatch anc, GpuResult out,
                                      GpuSensor cfg, float* kernel_ms,
                                      const float* fixed_yaws,
                                      float* d_pool, const int* out_slot);
void launch_marginal_gain_batch_split(GpuMap map, GpuCandidates cands,
                                      GpuAncestorBatch anc, GpuResult out,
                                      GpuSensor cfg, float* kernel_ms,
                                      const float* fixed_yaws,
                                      float* d_pool, const int* out_slot,
                                      GpuMarginalScratch* scratch);

void launch_absolute_gain_batch_fixed(GpuMap map, GpuCandidates cands, GpuResult out,
                                      GpuSensor cfg, const float* fixed_yaws, float* kernel_ms);
void launch_marginal_gain_fixed(GpuMap map, GpuVec3 cand, GpuAncestors ancestors,
                                GpuResult out, GpuSensor cfg, float fixed_yaw);

void wrapper_depth_pool_ensure(float** d_pool, int* capacity, int need, int per);
void wrapper_depth_pool_free(float* d_pool);
void wrapper_marginal_scratch_free(GpuMarginalScratch* scratch);
void wrapper_depth_slot_to_host(const float* d_pool, int slot, int per, float* host_out);

void wrapper_cuda_malloc(uint8_t** dev_ptr, size_t size);
void wrapper_cuda_free(void* dev_ptr);
void wrapper_cuda_memcpy(void* dev_ptr, const void* host_ptr, size_t size);

#ifdef __cplusplus
}
#endif

#endif  // GPU_RAYCAST_LAUNCH_H
