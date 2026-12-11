#ifndef GAIN_HOST_DEVICE_H
#define GAIN_HOST_DEVICE_H

#include <math.h>

#ifdef __CUDACC__
#define GAIN_HOST_DEVICE __host__ __device__
#else
#define GAIN_HOST_DEVICE
#endif

#define YAW_TIE_REL 1e-5

constexpr double kParentNearPlane = 0.1;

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

#endif  // GAIN_HOST_DEVICE_H
