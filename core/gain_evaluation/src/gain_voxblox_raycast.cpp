#include <map>

#include "gain_evaluation/gain_evaluator.h"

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
