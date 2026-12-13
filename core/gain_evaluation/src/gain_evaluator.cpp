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

static constexpr double kMinObservedWeight = 1e-6;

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

    std::vector<uint8_t> grid((size_t)dx * dy * dz, kUnknown);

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
                size_t flat_idx = voxel_flat_index(gx, gy, gz, dx, dy);

                if (voxel.distance <= voxel_size_) {
                    grid[flat_idx] = kOccupied;
                } else {
                    grid[flat_idx] = kFree;
                }
            }
        }
    }

    return grid;
}

sensor_msgs::PointCloud2 GainEvaluator::visualizeGpuMap(const std::vector<uint8_t>& map, const Eigen::Vector3d& origin, const Eigen::Vector3i& dim) {
    pcl::PointCloud<pcl::PointXYZRGB> cloud;

    size_t total_voxels = (size_t)dim.x() * dim.y() * dim.z();

    if (map.size() != total_voxels) {
        ROS_ERROR_THROTTLE(1.0, "GPU Map Size Mismatch! Expected %zu, Got %zu", total_voxels, map.size());
        return sensor_msgs::PointCloud2();
    }

    for (int z = 0; z < dim.z(); ++z) {
        for (int y = 0; y < dim.y(); ++y) {
            for (int x = 0; x < dim.x(); ++x) {
                size_t idx = voxel_flat_index(x, y, z, dim.x(), dim.y());
                uint8_t val = map[idx];

                if (val != kOccupied) {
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
