#ifndef GAIN_HOST_DEVICE_H
#define GAIN_HOST_DEVICE_H

#include <math.h>
#include <stdint.h>

#ifdef __CUDACC__
#define GAIN_HOST_DEVICE __host__ __device__
#else
#define GAIN_HOST_DEVICE
#endif

constexpr double kYawTieRel = 1e-5;

enum VoxelStatus : uint8_t {kFree = 0, kOccupied = 1, kUnknown = 2};

constexpr double kParentNearPlane = 0.1;
constexpr float kGainCubicDiv = 6.0f;

static inline GAIN_HOST_DEVICE size_t voxel_flat_index(int ix, int iy, int iz, int dim_x, int dim_y) {
    return (size_t)iz * ((size_t)dim_x * dim_y) + (size_t)iy * dim_x + ix;
}

static inline GAIN_HOST_DEVICE float ray_segment_gain(float r, float dr, float dtheta_rad, float sin_phi, float dphi_rad) {
    float term1 = 2.0f * r * r * dr;
    float term2 = (dr * dr * dr) / kGainCubicDiv;
    return (term1 + term2) * dtheta_rad * sin_phi * sinf(dphi_rad * 0.5f);
}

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
    double tied = best - kYawTieRel * best;
    window = first;
    for (int i = 0; i < theta_bins; ++i) {
        if (i > 0) window += (double)bins[(i + window_bins - 1) % theta_bins] - (double)bins[i - 1];
        if (window >= tied) return i;
    }
    return 0;
}

#endif
