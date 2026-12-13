#ifndef GPU_RAYCAST_LAUNCH_H
#define GPU_RAYCAST_LAUNCH_H

#include <math.h>
#include <stdint.h>
#include <stddef.h>

#include <gain_evaluation/gain_host_device.h>

static const int   kAnchorBins   = 180;
static const float kAnchorRange  = 5.0f;
static const float kAnchorVoxel  = 0.2f;

static inline int theta_bins_for(float gain_range, float voxel_size) {
    int bins = (int)floorf(kAnchorBins * (gain_range / kAnchorRange) * (kAnchorVoxel / voxel_size) + 1e-3f);
    if (bins < 1) bins = 1;
    return bins;
}

static inline void angular_resolution(float gain_range, float voxel_size, int& theta_bins, float& dtheta_rad, float& dphi_rad) {
    int bins = theta_bins_for(gain_range, voxel_size);

    theta_bins = bins;
    dtheta_rad = 2.0f * (float)M_PI / bins;
    dphi_rad = 2.0f * (float)M_PI / bins;
}

static inline int angular_bins(float span, float step) {
    int n = (int)(span / step + 1e-3f);
    return n > 0 ? n : 1;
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
    GpuScratchBuffer intervals, counts, merged, merged_counts, ray_gains, batch, host_batch, ray_dirs;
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

/// Consumes the last CUDA error. On one, writes it with the free and total GPU memory into message and returns 1; else 0.
int wrapper_take_cuda_error(char* message, size_t message_size);
void wrapper_cuda_malloc(uint8_t** dev_ptr, size_t size);
void wrapper_cuda_free(void* dev_ptr);
void wrapper_cuda_memcpy(void* dev_ptr, const void* host_ptr, size_t size);

#ifdef __cplusplus
}
#endif

#endif
