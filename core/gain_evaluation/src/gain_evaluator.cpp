#include <ros/ros.h>
#include <voxblox/integrator/integrator_utils.h>

#include <map>
#include <unordered_map>
#include <algorithm>
#include <atomic>
#include <thread>

#include "gain_evaluation/gain_evaluator.h"
#include "gain_evaluation/gpu_raycast_launch.h"
#include <yaml-cpp/yaml.h>

bool loadEnvironmentRegion(const ros::NodeHandle& nh, const std::string& region,
                           float& min_x, float& max_x, float& min_y, float& max_y, float& min_z, float& max_z) {
    std::string environment;
    if (!nh.getParam("environment", environment)) {
        ROS_ERROR("[environment] parameter 'environment' is not set");
        return false;
    }
    const std::string path = ros::package::getPath("uav_gazebo_environments") + "/config/" + environment + ".yaml";
    try {
        const YAML::Node box = YAML::LoadFile(path)[region];
        min_x = box["min_x"].as<float>();
        max_x = box["max_x"].as<float>();
        min_y = box["min_y"].as<float>();
        max_y = box["max_y"].as<float>();
        min_z = box["min_z"].as<float>();
        max_z = box["max_z"].as<float>();
    } catch (const YAML::Exception& e) {
        ROS_ERROR("[environment] cannot read %s from %s: %s", region.c_str(), path.c_str(), e.what());
        return false;
    }
    return true;
}

GainEvaluator::GainEvaluator(const ros::NodeHandle& nh_private) {
    if (nh_private.hasParam("environment")) {
        if (!loadEnvironmentRegion(nh_private, "gain_box", min_x_, max_x_, min_y_, max_y_, min_z_, max_z_)) {
            ros::shutdown();
            return;
        }
    } else {
        nh_private.param("gain_evaluation/min_x", min_x_, -17.0f);
        nh_private.param("gain_evaluation/max_x", max_x_, 17.0f);
        nh_private.param("gain_evaluation/min_y", min_y_, -12.0f);
        nh_private.param("gain_evaluation/max_y", max_y_, 7.0f);
        nh_private.param("gain_evaluation/min_z", min_z_, 0.0f);
        nh_private.param("gain_evaluation/max_z", max_z_, 14.5f);
    }

    nh_private.param("camera_intrinsics/h_fov", fov_y_rad_, 1.51844f);
    nh_private.param("camera_intrinsics/v_fov", fov_p_rad_, 1.01229f);
    nh_private.param("camera_intrinsics/max_distance", r_max_, 5.0f);
    nh_private.param("camera_intrinsics/yaw_samples", yaw_samples_, 15);
    nh_private.param("camera_intrinsics/pitch", camera_pitch_, 10.0f);

    unshifted_min_x_ = min_x_;
    unshifted_max_x_ = max_x_;
    unshifted_min_y_ = min_y_;
    unshifted_max_y_ = max_y_;
    unshifted_min_z_ = min_z_;
    unshifted_max_z_ = max_z_;
}

void GainEvaluator::setWorldOffset(const Eigen::Vector3d& offset) {
    min_x_ = unshifted_min_x_ + (float)offset.x();
    max_x_ = unshifted_max_x_ + (float)offset.x();
    min_y_ = unshifted_min_y_ + (float)offset.y();
    max_y_ = unshifted_max_y_ + (float)offset.y();
    min_z_ = unshifted_min_z_ + (float)offset.z();
    max_z_ = unshifted_max_z_ + (float)offset.z();
}

GainEvaluator::~GainEvaluator() {
    if (d_map_) {
        wrapper_cuda_free(d_map_);
        d_map_ = nullptr;
    }
    if (d_depth_pool_) {
        wrapper_depth_pool_free(d_depth_pool_);
        d_depth_pool_ = nullptr;
    }
    wrapper_marginal_scratch_free(&marginal_scratch_);
}

static constexpr int kPackBitsPerAxis = 21;
static constexpr int kPackAxisMask = (1 << kPackBitsPerAxis) - 1;
static constexpr double kMinObservedWeight = 1e-6;

inline uint64_t GainEvaluator::pack_index(int x, int y, int z) {
    return ((uint64_t)(x & kPackAxisMask) << (2 * kPackBitsPerAxis)) |
           ((uint64_t)(y & kPackAxisMask) << kPackBitsPerAxis) |
           ((uint64_t)(z & kPackAxisMask));
}

static inline int voxel_flat_index(int ix, int iy, int iz, int dim_x, int dim_y) {
    return iz * (dim_x * dim_y) + iy * dim_x + ix;
}

static inline float ray_segment_gain(float r, float dr, float dtheta_rad, float sin_phi, float dphi_rad) {
    float term1 = 2.0f * r * r * dr;
    float term2 = (dr * dr * dr) / kGainCubicDiv;
    return (term1 + term2) * dtheta_rad * sin_phi * sinf(dphi_rad * 0.5f);
}

static int cpu_window_start_bin(double yaw, float fov_y_rad, float dtheta_rad, int theta_bins) {
    int start = (int)std::floor(((float)yaw - 0.5f * fov_y_rad + (float)M_PI) / dtheta_rad + 0.5f);
    return ((start % theta_bins) + theta_bins) % theta_bins;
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

void GainEvaluator::angularResolution(float& dtheta_rad, float& dphi_rad, int& theta_bins) const {
    int bins = theta_bins_for(r_max_, voxel_size_);

    theta_bins = bins;
    dtheta_rad = 2.0f * (float)M_PI / bins;
    dphi_rad = 2.0f * (float)M_PI / bins;
}

GainEvaluator::ScanParams GainEvaluator::scanParams() const {
    ScanParams s;
    angularResolution(s.dtheta, s.dphi, s.theta_bins);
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

double GainEvaluator::getVerticalFoV(double horizontal_fov, int resolution_x, int resolution_y) {
    double aspect_ratio = (double)resolution_x / (double)resolution_y;
    double vertical_fov = 2.0 * std::atan(std::tan(horizontal_fov / 2.0) / aspect_ratio);
    return vertical_fov;
}

void GainEvaluator::setCameraModelParametersFoV(double horizontal_fov, double vertical_fov,
                                                double min_distance, double max_distance) {
    cam_model_.setIntrinsicsFromFoV(horizontal_fov, vertical_fov, min_distance, max_distance);
}

void GainEvaluator::setCameraModelParametersFocalLength(
    const Eigen::Vector2d& resolution, double focal_length, double min_distance,
    double max_distance) {
    cam_model_.setIntrinsicsFromFocalLength(
        resolution.cast<float>(), focal_length, min_distance, max_distance);
}

void GainEvaluator::setCameraExtrinsics(const voxblox::Transformation& T_C_B) {
    cam_model_.setExtrinsics(T_C_B);
}

void GainEvaluator::setTsdfLayer(voxblox::Layer<voxblox::TsdfVoxel>* tsdf_layer) {
    tsdf_layer_ = tsdf_layer;
    voxel_size_ = tsdf_layer_->voxel_size();
    voxel_size_inv_ = 1.0 / voxel_size_;
    voxels_per_side_ = tsdf_layer_->voxels_per_side();
    voxels_per_side_inv_ = 1.0 / voxels_per_side_;
}

void GainEvaluator::setEsdfMap(voxblox::EsdfMap::Ptr esdf_map) {
    esdf_map_ = esdf_map;
}

voxblox::CameraModel& GainEvaluator::getCameraModel() {
    return cam_model_;
}

const voxblox::CameraModel& GainEvaluator::getCameraModel() const {
    return cam_model_;
}

VoxelStatus GainEvaluator::getVoxelStatus(const Eigen::Vector3d& position) const {
    voxblox::TsdfVoxel* voxel = tsdf_layer_->getVoxelPtrByCoordinates(position.cast<voxblox::FloatingPoint>());
    if (voxel == nullptr) {
        return VoxelStatus::kUnknown;
    }
    if (voxel->weight < kMinObservedWeight) {
        return VoxelStatus::kUnknown;
    }
    if (voxel->distance > voxel_size_) {
        return VoxelStatus::kFree;
    }
    return VoxelStatus::kOccupied;
}

void GainEvaluator::getVoxelCenter(Eigen::Vector3d* center, const Eigen::Vector3d& point) {
    voxblox::BlockIndex block_id = esdf_map_->getEsdfLayerPtr()->computeBlockIndexFromCoordinates(point.cast<voxblox::FloatingPoint>());
    *center = voxblox::getOriginPointFromGridIndex(block_id, voxel_size_).cast<double>();
    voxblox::VoxelIndex voxel_id = voxblox::getGridIndexFromPoint<voxblox::VoxelIndex>((point - *center).cast<voxblox::FloatingPoint>(),
                                                                                       1.0 / voxel_size_);
    *center += voxblox::getCenterPointFromGridIndex(voxel_id, voxel_size_).cast<double>();
}

std::vector<uint8_t> GainEvaluator::flattenMap(Eigen::Vector3d& origin_out, Eigen::Vector3i& dim_out) {
    double ox = snapToVoxelGrid(min_x_, voxel_size_);
    double oy = snapToVoxelGrid(min_y_, voxel_size_);
    double oz = snapToVoxelGrid(min_z_, voxel_size_);

    int dx = std::ceil((max_x_ - ox) * voxel_size_inv_);
    int dy = std::ceil((max_y_ - oy) * voxel_size_inv_);
    int dz = std::ceil((max_z_ - oz) * voxel_size_inv_);

    if (dx <= 0 || dy <= 0 || dz <= 0) {
        ROS_WARN("Map bounds invalid or zero! Check min/max params.");
        return std::vector<uint8_t>();
    }

    origin_out = Eigen::Vector3d(ox, oy, oz);
    dim_out = Eigen::Vector3i(dx, dy, dz);

    std::vector<uint8_t> grid(dx * dy * dz, V_UNKNOWN);

    voxblox::BlockIndexList blocks;
    tsdf_layer_->getAllAllocatedBlocks(&blocks);

    for (const auto& index : blocks) {
        const auto& block = tsdf_layer_->getBlockByIndex(index);

        voxblox::Point block_origin = block.origin();
        float b_size = block.block_size();

        if (block_origin.x() > max_x_ || block_origin.x() + b_size < min_x_ ||
            block_origin.y() > max_y_ || block_origin.y() + b_size < min_y_ ||
            block_origin.z() > max_z_ || block_origin.z() + b_size < min_z_) {
            continue;
        }

        for (size_t i = 0; i < block.num_voxels(); ++i) {
            const auto& voxel = block.getVoxelByLinearIndex(i);

            if (voxel.weight < kMinObservedWeight) {
                continue;
            }

            voxblox::Point p = block.computeCoordinatesFromLinearIndex(i);

            int gx = std::floor((p.x() - ox) * voxel_size_inv_);
            int gy = std::floor((p.y() - oy) * voxel_size_inv_);
            int gz = std::floor((p.z() - oz) * voxel_size_inv_);

            if (gx >= 0 && gx < dx && gy >= 0 && gy < dy && gz >= 0 && gz < dz) {
                int flat_idx = voxel_flat_index(gx, gy, gz, dx, dy);

                if (voxel.distance <= voxel_size_) {
                    grid[flat_idx] = V_OCCUPIED;
                } else {
                    grid[flat_idx] = V_FREE;
                }
            }
        }
    }

    return grid;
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
        cached_map_byte_size_ = new_size;
    }

    wrapper_cuda_memcpy(d_map_, flat_map.data(), new_size);

    cached_origin_ = origin;
    cached_dim_ = dim;
}

sensor_msgs::PointCloud2 GainEvaluator::visualizeGpuMap(const std::vector<uint8_t>& map, const Eigen::Vector3d& origin, const Eigen::Vector3i& dim) {
    pcl::PointCloud<pcl::PointXYZRGB> cloud;

    int total_voxels = dim.x() * dim.y() * dim.z();

    if (map.size() != total_voxels) {
        ROS_ERROR_THROTTLE(1.0, "GPU Map Size Mismatch! Expected %d, Got %lu", total_voxels, map.size());
        return sensor_msgs::PointCloud2();
    }

    for (int z = 0; z < dim.z(); ++z) {
        for (int y = 0; y < dim.y(); ++y) {
            for (int x = 0; x < dim.x(); ++x) {
                int idx = voxel_flat_index(x, y, z, dim.x(), dim.y());
                uint8_t val = map[idx];

                if (val != V_OCCUPIED) {
                    continue;
                }

                pcl::PointXYZRGB p;
                p.x = origin.x() + (x * voxel_size_) + (voxel_size_ * 0.5);
                p.y = origin.y() + (y * voxel_size_) + (voxel_size_ * 0.5);
                p.z = origin.z() + (z * voxel_size_) + (voxel_size_ * 0.5);

                p.r = 255;
                p.g = 0;
                p.b = 0;
                cloud.push_back(p);
            }
        }
    }

    sensor_msgs::PointCloud2 msg;
    if (!cloud.empty()) {
        pcl::toROSMsg(cloud, msg);
        msg.header.frame_id = "uav1/world_origin";
        msg.header.stamp = ros::Time::now();
    }

    return msg;
}

void GainEvaluator::visualize_frustum(const Eigen::Vector4d& pose, std::vector<geometry_msgs::Point>& points) {
    cam_model_.setBodyPose(voxblox::Transformation(
        Eigen::Quaterniond(Eigen::AngleAxisd(pose[3], Eigen::Vector3d::UnitZ())).cast<float>(),
        pose.head<3>().cast<float>()));

    voxblox::Pointcloud lines;
    cam_model_.getBoundingLines(&lines);
    geometry_msgs::Point p1;

    for (size_t i = 0; i < lines.size(); ++i) {
        p1.x = lines[i].x();
        p1.y = lines[i].y();
        p1.z = lines[i].z();
        points.push_back(p1);
    }
}

void GainEvaluator::visualizeGain(const Eigen::Vector4d& pose, voxblox::Pointcloud& voxels) {
    CHECK_NOTNULL(tsdf_layer_);

    cam_model_.setBodyPose(voxblox::Transformation(
        Eigen::Quaterniond(Eigen::AngleAxisd(pose[3], Eigen::Vector3d::UnitZ())).cast<float>(),
        pose.head<3>().cast<float>()));

    voxblox::Transformation camera_pose = cam_model_.getCameraPose();
    voxblox::Point camera_center = camera_pose.getPosition();
    double yaw = pose[3] * 180 / M_PI;

    double fov_y = fov_y_rad_ / M_PI * 180.0f;
    double fov_p = fov_p_rad_ / M_PI * 180.0f;

    double dphi = 10, dtheta = 10;
    double dphi_rad = M_PI * dphi / 180.0f, dtheta_rad = M_PI * dtheta / 180.0f;
    double r;
    int phi, theta;
    double phi_rad, theta_rad;

    Eigen::Vector3d vec;
    for (theta = yaw - fov_y / 2; theta < yaw + fov_y / 2; theta += dtheta) {
        theta_rad = M_PI * theta / 180.0f;
        for (phi = 90 - fov_p / 2 + camera_pitch_; phi < 90 + fov_p / 2 + camera_pitch_; phi += dphi) {
            phi_rad = M_PI * phi / 180.0f;

            voxblox::Pointcloud voxels_ray;
            for (r = 0; r < r_max_; r += voxel_size_) {
                vec[0] = camera_center.x() + r * cos(theta_rad) * sin(phi_rad);
                vec[1] = camera_center.y() + r * sin(theta_rad) * sin(phi_rad);
                vec[2] = camera_center.z() + r * cos(phi_rad);

                if (vec[0] < min_x_ || vec[0] > max_x_ ||
                    vec[1] < min_y_ || vec[1] > max_y_ ||
                    vec[2] < min_z_ || vec[2] > max_z_) {
                    continue;
                }

                VoxelStatus node = getVoxelStatus(vec);

                if (node == kOccupied) {
                    break;
                } else if (node == kFree) {
                    continue;
                } else if (node == kUnknown) {
                    Eigen::Vector3d Voxel;
                    getVoxelCenter(&Voxel, vec);

                    voxblox::Point VoxelCenter;
                    VoxelCenter[0] = Voxel[0];
                    VoxelCenter[1] = Voxel[1];
                    VoxelCenter[2] = Voxel[2];
                    voxels_ray.push_back(VoxelCenter);
                }
            }
            voxels.insert(voxels.end(), voxels_ray.begin(), voxels_ray.end());
        }
    }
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
                    int idx = voxel_flat_index(ix, iy, iz, cached_dim_.x(), cached_dim_.y());
                    uint8_t val = flat_map[idx];

                    if (val == V_OCCUPIED) {
                        break;
                    } else if (val == V_UNKNOWN) {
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

double GainEvaluator::computeFixedGainRaycasting(const Eigen::Vector4d& pose, Eigen::Vector3d offset) {
    CHECK_NOTNULL(tsdf_layer_);

    cam_model_.setBodyPose(voxblox::Transformation(
        Eigen::Quaterniond(Eigen::AngleAxisd(pose[3], Eigen::Vector3d::UnitZ())).cast<float>(),
        pose.head<3>().cast<float>()));

    voxblox::Transformation camera_pose = cam_model_.getCameraPose();
    voxblox::Point camera_center = camera_pose.getPosition();

    double yaw = pose[3] * 180 / M_PI;

    double gain = 0.0;

    double fov_y = fov_y_rad_ / M_PI * 180.0f;
    double fov_p = fov_p_rad_ / M_PI * 180.0f;

    double dphi_rad = voxel_size_ / r_max_;
    double dtheta_rad = voxel_size_ / r_max_;
    double dphi = 180.0f * dphi_rad / M_PI, dtheta = 180.0f * dtheta_rad / M_PI;
    double r;
    double phi, theta;
    double phi_rad, theta_rad;

    Eigen::Vector3d vec;
    double min_x = static_cast<double>(min_x_) + offset[0];
    double min_y = static_cast<double>(min_y_) + offset[1];
    double min_z = static_cast<double>(min_z_) + offset[2];
    double max_x = static_cast<double>(max_x_) + offset[0];
    double max_y = static_cast<double>(max_y_) + offset[1];
    double max_z = static_cast<double>(max_z_) + offset[2];

    for (theta = yaw - fov_y / 2; theta < yaw + fov_y / 2; theta += dtheta) {
        theta_rad = M_PI * theta / 180.0f;
        for (phi = 90 - fov_p / 2 + camera_pitch_; phi < 90 + fov_p / 2 + camera_pitch_; phi += dphi) {
            phi_rad = M_PI * phi / 180.0f;

            double g = 0;
            for (r = 0; r < r_max_; r += voxel_size_) {
                vec[0] = camera_center.x() + r * cos(theta_rad) * sin(phi_rad);
                vec[1] = camera_center.y() + r * sin(theta_rad) * sin(phi_rad);
                vec[2] = camera_center.z() + r * cos(phi_rad);

                if (vec[0] < min_x || vec[0] > max_x ||
                    vec[1] < min_y || vec[1] > max_y ||
                    vec[2] < min_z || vec[2] > max_z) {
                    continue;
                }

                VoxelStatus node = getVoxelStatus(vec);

                if (node == kOccupied) {
                    break;
                } else if (node == kFree) {
                    continue;
                } else if (node == kUnknown) {
                    g += (2 * r * r * voxel_size_ + 1.0 / 6.0 * voxel_size_ * voxel_size_ * voxel_size_) * dtheta_rad * sin(phi_rad) * sin(dphi_rad / 2);
                }
            }
            gain += g;
        }
    }

    return gain;
}

std::pair<double, double> GainEvaluator::computeGainRaycasting(const Eigen::Vector4d& pose, bool optimize_yaw, const Eigen::Vector3d& offset) {
    CHECK_NOTNULL(tsdf_layer_);

    cam_model_.setBodyPose(voxblox::Transformation(
        Eigen::Quaterniond(Eigen::AngleAxisd(pose[3], Eigen::Vector3d::UnitZ())).cast<float>(),
        pose.head<3>().cast<float>()));

    voxblox::Transformation camera_pose = cam_model_.getCameraPose();
    voxblox::Point camera_center = camera_pose.getPosition();

    double gain = 0.0;

    double fov_y = fov_y_rad_ / M_PI * 180.0f;
    double fov_p = fov_p_rad_ / M_PI * 180.0f;

    double dphi_rad = voxel_size_ / r_max_;
    double dtheta_rad = voxel_size_ / r_max_;
    double dphi = 180.0f * dphi_rad / M_PI, dtheta = 180.0f * dtheta_rad / M_PI;
    double r;
    double phi, theta;
    double phi_rad, theta_rad;

    std::map<int, double> gain_per_yaw;

    Eigen::Vector3d vec;
    double min_x = static_cast<double>(min_x_) + offset[0];
    double min_y = static_cast<double>(min_y_) + offset[1];
    double min_z = static_cast<double>(min_z_) + offset[2];
    double max_x = static_cast<double>(max_x_) + offset[0];
    double max_y = static_cast<double>(max_y_) + offset[1];
    double max_z = static_cast<double>(max_z_) + offset[2];

    for (theta = -180; theta < 180; theta += dtheta) {
        theta_rad = M_PI * theta / 180.0f;
        for (phi = 90 - fov_p / 2 + camera_pitch_; phi < 90 + fov_p / 2 + camera_pitch_; phi += dphi) {
            phi_rad = M_PI * phi / 180.0f;

            double g = 0;
            for (r = 0; r < r_max_; r += voxel_size_) {
                vec[0] = camera_center.x() + r * cos(theta_rad) * sin(phi_rad);
                vec[1] = camera_center.y() + r * sin(theta_rad) * sin(phi_rad);
                vec[2] = camera_center.z() + r * cos(phi_rad);

                if (vec[0] < min_x || vec[0] > max_x ||
                    vec[1] < min_y || vec[1] > max_y ||
                    vec[2] < min_z || vec[2] > max_z) {
                    continue;
                }

                VoxelStatus node = getVoxelStatus(vec);

                if (node == kOccupied) {
                    break;
                } else if (node == kFree) {
                    continue;
                } else if (node == kUnknown) {
                    g += (2 * r * r * voxel_size_ + 1.0 / 6.0 * voxel_size_ * voxel_size_ * voxel_size_) * dtheta_rad * sin(phi_rad) * sin(dphi_rad / 2);
                }
            }
            gain += g;
            gain_per_yaw[theta] += g;
        }
    }

    double best_yaw = 0;

    if (!optimize_yaw) {
        double best_yaw_score = 0;
        for (int yaw = -180; yaw < 180; yaw++) {
            double yaw_score = 0;
            for (int fov = -fov_y / 2; fov < fov_y / 2; fov++) {
                int theta = yaw + fov;
                if (theta < -180) {
                    theta += 360;
                }
                if (theta > 180) {
                    theta -= 360;
                }
                yaw_score += gain_per_yaw[theta];
            }

            if (best_yaw_score < yaw_score) {
                best_yaw_score = yaw_score;
                best_yaw = yaw;
            }
        }
        gain = best_yaw_score;
    } else {
        double best_gain = 0;

        int min_yaw_samples = ceil(2 * M_PI / fov_y_rad_);

        std::vector<double> yaws;
        std::vector<double> gains;
        double min_yaw_step = 2 * M_PI / min_yaw_samples;
        double yaw_step = 1;
        int aditional_angles = (360 - min_yaw_samples) / min_yaw_samples;

        for (int k = 0; k < min_yaw_samples; ++k) {
            double yaw_optimized = k * min_yaw_step / M_PI * 180.0f;
            double gain_optimized = 0;
            for (int fov = -fov_y / 2; fov < fov_y / 2; fov++) {
                int theta = yaw_optimized + fov;
                if (theta < -180) {
                    theta += 360;
                }
                if (theta > 180) {
                    theta -= 360;
                }
                gain_optimized += gain_per_yaw[theta];
            }

            yaws.push_back(yaw_optimized);
            gains.push_back(gain_optimized);

            if (gain_optimized > best_gain) {
                best_gain = gain_optimized;
                best_yaw = yaw_optimized;
            }
        }

        std::vector<double> filteredYaws;
        for (int i = 0; i < min_yaw_samples; ++i) {
            int next = (i + 1) % min_yaw_samples;
            if ((gains[i] + gains[next] > best_gain)) {
                filteredYaws.push_back(yaws[i]);
            }
        }

        for (int j = 0; j < filteredYaws.size(); ++j) {
            for (int l = 0; l < aditional_angles; ++l) {
                double yaw_optimized = filteredYaws[j] + yaw_step * (l + 1);
                double gain_optimized = 0;
                for (int fov = -fov_y / 2; fov < fov_y / 2; fov++) {
                    int theta = yaw_optimized + fov;
                    if (theta < -180) {
                        theta += 360;
                    }
                    if (theta > 180) {
                        theta -= 360;
                    }
                    gain_optimized += gain_per_yaw[theta];
                }

                if (gain_optimized > best_gain) {
                    best_gain = gain_optimized;
                    best_yaw = yaw_optimized;
                }
            }
        }

        gain = best_gain;
    }

    double yaw = M_PI * best_yaw / 180.f;

    return std::make_pair(gain, yaw);
}

std::pair<double, double> GainEvaluator::computeGainRaycastingFromSampledYaw(Eigen::Vector4d& position, bool optimize_yaw) {
    double best_gain = 0;
    double best_yaw = 0;

    if (!optimize_yaw) {
        for (int k = 0; k < yaw_samples_; ++k) {
            double yaw = k * 2 * M_PI / yaw_samples_;
            position[3] = yaw;
            double gain = computeFixedGainRaycasting(position);
            if (gain > best_gain) {
                best_gain = gain;
                best_yaw = yaw;
            }
        }
    } else {
        int min_yaw_samples = ceil(2 * M_PI / fov_y_rad_);

        std::vector<double> yaws;
        std::vector<double> gains;
        double min_yaw_step = 2 * M_PI / min_yaw_samples;
        double yaw_step = 2 * M_PI / yaw_samples_;
        int aditional_angles = (yaw_samples_ - min_yaw_samples) / min_yaw_samples;

        for (int k = 0; k < min_yaw_samples; ++k) {
            double yaw = k * min_yaw_step;
            position[3] = yaw;
            double gain = computeFixedGainRaycasting(position);

            yaws.push_back(yaw);
            gains.push_back(gain);

            if (gain > best_gain) {
                best_gain = gain;
                best_yaw = yaw;
            }
        }

        std::vector<double> filteredYaws;
        for (int i = 0; i < min_yaw_samples; ++i) {
            int next = (i + 1) % min_yaw_samples;
            if ((gains[i] + gains[next] > best_gain)) {
                filteredYaws.push_back(yaws[i]);
            }
        }

        for (int j = 0; j < filteredYaws.size(); ++j) {
            for (int l = 0; l < aditional_angles; ++l) {
                double yaw = filteredYaws[j] + yaw_step * (l + 1);
                position[3] = yaw;
                double gain = computeFixedGainRaycasting(position);

                if (gain > best_gain) {
                    best_gain = gain;
                    best_yaw = yaw;
                }
            }
        }
    }

    return std::make_pair(best_gain, best_yaw);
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
                    int flat_idx = voxel_flat_index(ix, iy, iz, dim_x, dim_y);
                    uint8_t global_val = flat_map[flat_idx];
                    if (global_val == V_OCCUPIED) {
                        break;
                    } else if (global_val == V_UNKNOWN) {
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
        std::vector<int> seen;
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
                    for (int idx : top.seen) {
                        --count[idx];
                    }
                    stack.pop_back();
                }
                continue;
            }

            std::vector<float> yaw_gains(theta_bins, 0.0f);
            std::vector<std::vector<int>> seen_per_bin(theta_bins);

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
                            int flat_idx = voxel_flat_index(ix, iy, iz, dim_x, dim_y);
                            uint8_t global_val = flat_map[flat_idx];
                            if (global_val == V_OCCUPIED) {
                                break;
                            } else if (global_val == V_UNKNOWN) {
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

            std::vector<int> seen;
            for (int k = 0; k < sectors; ++k) {
                const std::vector<int>& bin = seen_per_bin[(best_idx + k) % theta_bins];
                seen.insert(seen.end(), bin.begin(), bin.end());
            }
            std::sort(seen.begin(), seen.end());
            seen.erase(std::unique(seen.begin(), seen.end()), seen.end());
            for (int idx : seen) {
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
                    int flat_idx = voxel_flat_index(ix, iy, iz, dim_x, dim_y);

                    uint8_t val = flat_map[flat_idx];

                    if (val == V_OCCUPIED) {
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

static constexpr double kParentNearPlane = 0.1;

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

void GainEvaluator::computeCost(rrt_star::Node* new_node) {
    new_node->cost = new_node->parent->cost + (new_node->point.head(3) - new_node->parent->point.head(3)).norm();
}

void GainEvaluator::computeScore(rrt_star::Node* new_node, double lambda) {
    if (objective_ == "rate_L") {
        new_node->cum_gain = new_node->parent->cum_gain + new_node->gain;
        double L = new_node->cost < 0.1 ? 0.1 : new_node->cost;
        new_node->score = new_node->cum_gain / L;
    } else {
        new_node->score = new_node->parent->score + new_node->gain * exp(-lambda * new_node->cost);
    }
}

void GainEvaluator::computeCostTwo(kino_rrt_star::Trajectory* new_trajectory) {
    new_trajectory->cost1 = new_trajectory->parent->cost1 + new_trajectory->cost1;
    new_trajectory->cost2 = new_trajectory->parent->cost2 + new_trajectory->cost2;
}

void GainEvaluator::computeScore(kino_rrt_star::Trajectory* new_trajectory, double lambda1, double lambda2) {
    new_trajectory->score = new_trajectory->parent->score + new_trajectory->gain * exp(-lambda1 * new_trajectory->cost1 - lambda2 * new_trajectory->cost2);
}

void GainEvaluator::computeSingleScore(kino_rrt_star::Trajectory* new_trajectory, double lambda1, double lambda2) {
    new_trajectory->score = new_trajectory->gain * exp(-lambda1 * new_trajectory->cost1 - lambda2 * new_trajectory->cost2);
}
