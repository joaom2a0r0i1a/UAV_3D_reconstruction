#ifndef GAIN_EVALUATOR_H_
#define GAIN_EVALUATOR_H_

#include <Eigen/Dense>
#include <voxblox/core/tsdf_map.h>
#include <voxblox/core/esdf_map.h>
#include <voxblox/utils/camera_model.h>

#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Point.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <rrt_construction/rrt_star_kd.h>
#include <rrt_construction/kino_rrt_star_kd.h>
#include <gain_evaluation/gpu_raycast_launch.h>

#include <ros/ros.h>
#include <ros/package.h>
#include <string>

#include <unordered_set>
#include <unordered_map>
#include <cmath>

bool loadEnvironmentRegion(const ros::NodeHandle& nh, const std::string& region,
                           float& min_x, float& max_x, float& min_y, float& max_y, float& min_z, float& max_z);

inline float snapToVoxelGrid(float coord, float voxel_size) {
    return std::floor(coord * (1.0f / voxel_size)) * voxel_size;
}

class GainEvaluator {
  public:
    GainEvaluator(const ros::NodeHandle& nh_private);

    ~GainEvaluator();

    double getVerticalFoV(double horizontal_fov, int resolution_x, int resolution_y);

    void setCameraModelParametersFoV(double horizontal_fov, double vertical_fov,
                                     double min_distance, double max_distance);

    void setCameraModelParametersFocalLength(const Eigen::Vector2d& resolution,
                                             double focal_length,
                                             double min_distance,
                                             double max_distance);

    void setCameraExtrinsics(const voxblox::Transformation& T_C_B);

    void setWorldOffset(const Eigen::Vector3d& offset);

    void setTsdfLayer(voxblox::Layer<voxblox::TsdfVoxel>* tsdf_layer);

    void setEsdfMap(voxblox::EsdfMap::Ptr esdf_map);

    void setObjective(const std::string& objective) {
        objective_ = objective;
    }

    voxblox::CameraModel& getCameraModel();
    const voxblox::CameraModel& getCameraModel() const;

    VoxelStatus getVoxelStatus(const Eigen::Vector3d& position) const;

    void getVoxelCenter(Eigen::Vector3d* center, const Eigen::Vector3d& point);

    double getVoxelSize() const {
        return voxel_size_;
    }

    int depthImagePixels() const {
        int w = (int)std::ceil((2.0f * r_max_ * tanf(fov_y_rad_ * 0.5f)) / voxel_size_);
        int h = (int)std::ceil((2.0f * r_max_ * tanf(fov_p_rad_ * 0.5f)) / voxel_size_);
        return w * h;
    }

    std::vector<uint8_t> flattenMap(Eigen::Vector3d& origin_out, Eigen::Vector3i& dim_out);

    void cacheMapOnGPU(const std::vector<uint8_t>& flat_map, const Eigen::Vector3d& origin, const Eigen::Vector3i& dim);

    sensor_msgs::PointCloud2 visualizeGpuMap(const std::vector<uint8_t>& map, const Eigen::Vector3d& origin, const Eigen::Vector3i& dim);

    void visualize_frustum(const Eigen::Vector4d& pose, std::vector<geometry_msgs::Point>& points);

    void visualizeGain(const Eigen::Vector4d& pose, voxblox::Pointcloud& voxels);

    std::pair<double, double> computeGainCPU_FlatMap(const std::vector<uint8_t>& flat_map, const Eigen::Vector4d& pose, double fixed_yaw = NAN);

    double computeFixedGainRaycasting(const Eigen::Vector4d& pose, Eigen::Vector3d offset = Eigen::Vector3d::Zero());

    std::pair<double, double> computeGainRaycasting(const Eigen::Vector4d& pose, bool optimize_yaw, const Eigen::Vector3d& offset = Eigen::Vector3d::Zero());

    std::pair<double, double> computeGainRaycastingFromSampledYaw(Eigen::Vector4d& position, bool optimize_yaw);

    std::pair<double, double> computeMarginalGainCPU_AllAncestors(const std::vector<uint8_t>& flat_map, rrt_star::Node* candidate_node, double fixed_yaw = NAN, bool one_parent_only = false, bool commit_observed = false);

    /// Precondition: nodes are all non-root nodes of one tree.
    void computeMarginalGainsCPU_DFS(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map, bool optimize_yaw);

    void computeMarginalGainsCPU_Threaded(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map, bool optimize_yaw, int threads);

    std::vector<float> computeDepthBufferCPU(const Eigen::Vector4d& pose, const std::vector<uint8_t>& flat_map, const std::vector<float>& parent_R);

    std::vector<float> parentCamRows(float yaw) const;

    void ensureDepthPool(int n_slots);
    void throwOnGpuError(const char* stage, size_t needed_bytes) const;

    std::vector<std::pair<double, double>> computeGainBatchGPU(const std::vector<double>& pos_x, const std::vector<double>& pos_y, const std::vector<double>& pos_z, const std::vector<float>* fixed_yaws = nullptr, float* kernel_ms = nullptr);

    void computeMarginalGains(const std::vector<rrt_star::Node*>& nodes, bool optimize_yaw, bool one_parent_only = false);

    void computeMarginalGainsBatched(const std::vector<rrt_star::Node*>& nodes, bool optimize_yaw,
                                     bool marginal_split, float& kernel_ms, bool ancestor_cull = true);

    enum class EvalCompute { kGpu, kCpu };

    static EvalCompute evalComputeFromString(const std::string& name);

    void fillUnsetAbsoluteGains(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map,
                                EvalCompute eval_compute);

    struct GainConfig {
        bool        marginal_gain;
        bool        optimize_yaw;
        EvalCompute eval_compute;
        bool        marginal_split;
        bool        also_track_absolute;
    };

    void evaluateGains(const std::vector<rrt_star::Node*>& nodes, const std::vector<uint8_t>& flat_map,
                       const GainConfig& cfg, float& marg_kernel_ms, float& abs_kernel_ms);

    /// Absolute gain at each trajectory's end state: fills gain and, with optimize_yaw, target_heading.
    void evaluateGains(const std::vector<kino_rrt_star::Trajectory*>& trajectories, const std::vector<uint8_t>& flat_map,
                       const GainConfig& cfg, float& abs_kernel_ms);

    std::pair<double, double> checkMarginalBatchedAgainstReference(const std::vector<rrt_star::Node*>& nodes, bool optimize_yaw, bool marginal_split, long& yaw_flips);

    void computeCost(rrt_star::Node* new_node);

    void computeScore(rrt_star::Node* new_node, double lambda);

    void computeCostTwo(kino_rrt_star::Trajectory* new_trajectory);

    void computeScore(kino_rrt_star::Trajectory* new_trajectory, double lambda1, double lambda2);

    void computeSingleScore(kino_rrt_star::Trajectory* new_trajectory, double lambda1, double lambda2);

  private:
    inline uint64_t pack_index(int x, int y, int z);

    GpuMap gpuMap() const;
    GpuSensor gpuSensor() const;

    struct ScanParams {
        float dtheta, dphi, phi_start;
        int theta_bins;
    };
    ScanParams scanParams() const;

    std::pair<double, double> pickYawWindow(const std::vector<float>& yaw_gains, float dtheta_rad,
                                            int theta_bins, double fixed_yaw,
                                            int* out_best_idx = nullptr, int* out_sectors = nullptr) const;

    std::string objective_ = "expdecay";

    voxblox::Layer<voxblox::TsdfVoxel>* tsdf_layer_;
    voxblox::EsdfMap::Ptr esdf_map_;
    voxblox::CameraModel cam_model_;

    float min_x_, min_y_, min_z_, max_x_, max_y_, max_z_;

    float unshifted_min_x_, unshifted_min_y_, unshifted_min_z_, unshifted_max_x_, unshifted_max_y_, unshifted_max_z_;

    float fov_y_rad_, fov_p_rad_;
    float r_max_;
    float camera_pitch_;

    int yaw_samples_;

    float voxel_size_ = 0.2f;
    float voxel_size_inv_;
    int voxels_per_side_;
    float voxels_per_side_inv_;

    uint8_t* d_map_ = nullptr;
    Eigen::Vector3i cached_dim_;
    Eigen::Vector3d cached_origin_;
    size_t cached_map_byte_size_ = 0;

    float* d_depth_pool_ = nullptr;
    int pool_capacity_ = 0;
    GpuMarginalScratch marginal_scratch_ = {};
    int pool_per_ = 0;
};

#endif
