#include "rrt_construction/kino_rrt_star_kd.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kSampleIndexEps = 1e-6;
constexpr int kMaxStopSteps = 1000;
constexpr double kGravity = 9.81;

double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

int stateCount(double duration) {
    return std::max(1, static_cast<int>(std::lround(duration / kino_rrt_star::kDt)));
}

void clipVelocity(Eigen::Vector3d& velocity, Eigen::Vector3d& accel, double max_horizontal_velocity, double max_vertical_velocity) {
    if (velocity.head(2).norm() > max_horizontal_velocity) {
        velocity.head(2) = velocity.head(2).normalized() * max_horizontal_velocity;
        accel[0] = 0;
        accel[1] = 0;
    }
    if (velocity[2] > max_vertical_velocity) {
        velocity[2] = max_vertical_velocity;
        accel[2] = 0;
    } else if (velocity[2] < -max_vertical_velocity) {
        velocity[2] = -max_vertical_velocity;
        accel[2] = 0;
    }
}

double stoppableRate(double distance, double max_accel) {
    const double dt = kino_rrt_star::kDt;
    const double rate_step = max_accel * dt;
    for (int m = 0;; ++m) {
        const double rate = (distance / dt + rate_step * dt * m * (m + 1) / 2.0) / (m + 1);
        if (rate < (m + 1) * rate_step || m >= kMaxStopSteps) {
            return rate;
        }
    }
}

void headingStep(double& heading, double& rate, double target, double max_rate, double max_accel) {
    const double dt = kino_rrt_star::kDt;
    const double error = wrapAngle(target - heading);
    const double desired = std::copysign(std::min(max_rate, stoppableRate(std::abs(error), max_accel)), error);
    rate = std::clamp(desired, rate - max_accel * dt, rate + max_accel * dt);
    rate = std::clamp(rate, -max_rate, max_rate);
    heading = wrapAngle(heading + rate * dt);
}

double referenceSpeed(const Eigen::Vector3d& chord, double max_horizontal_velocity, double max_vertical_velocity) {
    const double t_min = kino_rrt_star::minTimeBound(chord, max_horizontal_velocity, max_vertical_velocity);
    return t_min > 0.0 ? chord.norm() / t_min : max_horizontal_velocity;
}

}

kino_rrt_star::kino_rrt_star() {}

kino_rrt_star::Node::Node(const Eigen::Vector4d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a, double heading_rate)
    : point(p), velocity(v), acceleration(a), heading_rate(heading_rate) {}

kino_rrt_star::Trajectory::Trajectory()
    : parent(nullptr), cost(0.0), gain(0.0), score(0.0), cost1(0.0), cost2(0.0) {}

kino_rrt_star::Trajectory::Trajectory(std::unique_ptr<Node> Node)
    : parent(nullptr), cost(0.0), gain(0.0), score(0.0), cost1(0.0), cost2(0.0) {
    TrajectoryPoints.push_back(std::move(Node));
}

std::unique_ptr<kino_rrt_star::Trajectory> kino_rrt_star::Trajectory::clone() const {
    auto copy = std::make_unique<Trajectory>();
    copy->parent = nullptr;
    copy->cost = cost;
    copy->gain = gain;
    copy->score = score;
    copy->cost1 = cost1;
    copy->cost2 = cost2;
    copy->target_heading = target_heading;
    for (const auto& node : TrajectoryPoints) {
        copy->TrajectoryPoints.push_back(std::make_unique<Node>(*node));
    }
    return copy;
}

void kino_rrt_star::KDTree_data::clear() {
    points.clear();
    data.clear();
}

kino_rrt_star::Trajectory* kino_rrt_star::addKDTreeTrajectory(std::unique_ptr<Trajectory> Trajectory) {
    kino_rrt_star::Trajectory* parentTrajectory = Trajectory->parent;
    kino_rrt_star::Trajectory* observer = tree_data_.addTrajectory(std::move(Trajectory), parentTrajectory);
    kdtree_->addPoints(tree_data_.points.size() - 1, tree_data_.points.size() - 1);
    return observer;
}

void kino_rrt_star::clearKDTree() {
    tree_data_.clear();
    kdtree_ = std::unique_ptr<Tree>(new Tree(3, tree_data_));
}

void kino_rrt_star::initializeKDTreeWithTrajectories(std::vector<std::unique_ptr<Trajectory>>& Trajectories) {
    tree_data_.addTrajectories(Trajectories);
    kdtree_->addPoints(0, tree_data_.points.size() - 1);
}

void kino_rrt_star::computeSamplingDimensions(double radius, Eigen::Vector3d& result) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<double> dis(-radius, radius);

    bool solutionFound = false;
    double rand_x, rand_y, rand_z;
    while (!solutionFound) {
        rand_x = dis(gen);
        rand_y = dis(gen);
        rand_z = dis(gen);
        if (Eigen::Vector3d(rand_x, rand_y, rand_z).norm() > radius) {
            continue;
        }
        solutionFound = true;
    }

    result = Eigen::Vector3d(rand_x, rand_y, rand_z);
}

void kino_rrt_star::computeSamplingDimensionsYaw(double radius, Eigen::Vector4d& result) {
    bool solutionFound = false;
    double rand_x, rand_y, rand_z, rand_yaw;
    while (!solutionFound) {
        rand_x = 2.0 * radius * (((double)rand()) / ((double)RAND_MAX) - 0.5);
        rand_y = 2.0 * radius * (((double)rand()) / ((double)RAND_MAX) - 0.5);
        rand_z = 2.0 * radius * (((double)rand()) / ((double)RAND_MAX) - 0.5);
        if (Eigen::Vector3d(rand_x, rand_y, rand_z).norm() > radius) {
            continue;
        }
        solutionFound = true;
    }
    rand_yaw = 2.0 * M_PI * (((double)rand()) / ((double)RAND_MAX) - 0.5);
    result = Eigen::Vector4d(rand_x, rand_y, rand_z, rand_yaw);
}

void kino_rrt_star::computeAccelerationSampling(double a_max, Eigen::Vector3d& result) {
    bool solutionFound = false;
    double a_x, a_y, a_z;
    while (!solutionFound) {
        a_x = 2.0 * a_max * (((double)rand()) / ((double)RAND_MAX) - 0.5);
        a_y = 2.0 * a_max * (((double)rand()) / ((double)RAND_MAX) - 0.5);
        if (Eigen::Vector2d(a_x, a_y).norm() > a_max) {
            continue;
        }
        solutionFound = true;
    }
    a_z = 2.0 * a_max * (((double)rand()) / ((double)RAND_MAX) - 0.5);
    result = Eigen::Vector3d(a_x, a_y, a_z);
}

void kino_rrt_star::findNearestKD(const Eigen::Vector3d& point, Trajectory*& nearestTrajectory) {
    double query_pt[3] = {point.x(), point.y(), point.z()};
    nanoflann::KNNResultSet<double> resultSet(1);
    size_t index;
    double out_dist_sqr;
    resultSet.init(&index, &out_dist_sqr);
    kdtree_->findNeighbors(resultSet, query_pt, nanoflann::SearchParameters(10));
    nearestTrajectory = tree_data_.data[index].get();
}

void kino_rrt_star::steer_trajectory(Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, double target_heading, Eigen::Vector3d& accel, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory, double duration) {
    const auto edge_start = std::chrono::steady_clock::now();
    const Node& start = *fromTrajectory->TrajectoryPoints.back();
    Eigen::Vector3d position = start.point.head<3>();
    Eigen::Vector3d velocity = start.velocity;
    double heading = start.point[3];
    double heading_rate = start.heading_rate;
    double speed_sum = 0.0;
    const int states = stateCount(duration);

    newTrajectory->parent = fromTrajectory;
    newTrajectory->target_heading = target_heading;
    for (int i = 0; i < states; ++i) {
        clipVelocity(velocity, accel, max_horizontal_velocity, max_vertical_velocity);
        const Eigen::Vector3d new_position = position + velocity * kDt + 0.5 * accel * kDt * kDt;
        headingStep(heading, heading_rate, target_heading, max_heading_velocity, max_heading_acceleration);
        velocity += accel * kDt;
        newTrajectory->TrajectoryPoints.push_back(std::make_unique<Node>(Eigen::Vector4d(new_position.x(), new_position.y(), new_position.z(), heading), velocity, accel, heading_rate));
        newTrajectory->cost2 += (new_position - position).norm();
        speed_sum += velocity.norm();
        position = new_position;
    }
    newTrajectory->cost1 = std::abs(referenceSpeed(position - start.point.head<3>(), max_horizontal_velocity, max_vertical_velocity) - speed_sum / states);
    addEdgeStats(edge_start, newTrajectory->TrajectoryPoints.size());
}

void kino_rrt_star::steer_trajectory_linear(Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, Eigen::Vector3d& accel, std::unique_ptr<Trajectory>& newTrajectory, double duration) {
    const auto edge_start = std::chrono::steady_clock::now();
    const Node& start = *fromTrajectory->TrajectoryPoints.back();
    Eigen::Vector3d position = start.point.head<3>();
    Eigen::Vector3d velocity = start.velocity;
    double speed_sum = 0.0;
    const int states = stateCount(duration);

    newTrajectory->parent = fromTrajectory;
    for (int i = 0; i < states; ++i) {
        clipVelocity(velocity, accel, max_horizontal_velocity, max_vertical_velocity);
        const Eigen::Vector3d new_position = position + velocity * kDt + 0.5 * accel * kDt * kDt;
        const double heading = std::atan2(new_position.y() - position.y(), new_position.x() - position.x());
        velocity += accel * kDt;
        newTrajectory->TrajectoryPoints.push_back(std::make_unique<Node>(Eigen::Vector4d(new_position.x(), new_position.y(), new_position.z(), heading), velocity, accel));
        newTrajectory->cost2 += (new_position - position).norm();
        speed_sum += velocity.norm();
        position = new_position;
    }
    newTrajectory->cost1 = std::abs(referenceSpeed(position - start.point.head<3>(), max_horizontal_velocity, max_vertical_velocity) - speed_sum / states);
    addEdgeStats(edge_start, newTrajectory->TrajectoryPoints.size());
}

void kino_rrt_star::steer_trajectory_angular(Trajectory* fromTrajectory, double target_heading, double max_heading_velocity, double max_heading_acceleration, Trajectory* toChangeTrajectory) {
    const auto edge_start = std::chrono::steady_clock::now();
    const Node& start = *fromTrajectory->TrajectoryPoints.back();
    double heading = start.point[3];
    double heading_rate = start.heading_rate;
    toChangeTrajectory->target_heading = target_heading;
    for (auto& node : toChangeTrajectory->TrajectoryPoints) {
        headingStep(heading, heading_rate, target_heading, max_heading_velocity, max_heading_acceleration);
        node->point[3] = heading;
        node->heading_rate = heading_rate;
    }
    addEdgeStats(edge_start, 0);
}

bool kino_rrt_star::headingReached(const Trajectory* trajectory, double target_heading) {
    return std::abs(wrapAngle(trajectory->TrajectoryPoints.back()->point[3] - target_heading)) <= kHeadingTolerance;
}

double kino_rrt_star::minTimeBound(const Eigen::Vector3d& displacement, double max_horizontal_velocity, double max_vertical_velocity) {
    return std::max(displacement.head<2>().norm() / max_horizontal_velocity, std::abs(displacement.z()) / max_vertical_velocity);
}

void kino_rrt_star::repropagate(const Trajectory* trajectory, Trajectory* newParent, double max_horizontal_velocity, double max_vertical_velocity, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory) {
    Eigen::Vector3d accel = trajectory->TrajectoryPoints.front()->acceleration;
    newTrajectory = std::make_unique<Trajectory>();
    steer_trajectory(newParent, max_horizontal_velocity, max_vertical_velocity, trajectory->target_heading, accel, max_heading_velocity, max_heading_acceleration, newTrajectory, trajectory->TrajectoryPoints.size() * kDt);
}

bool kino_rrt_star::areStatesCollisionFree(const Trajectory* trajectory, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges) {
    double band_distance = 0.0;
    bool escaping = trajectory->parent && distance_at(trajectory->parent->TrajectoryPoints.back()->point.head<3>(), &band_distance) && band_distance < uav_radius;
    for (const auto& node : trajectory->TrajectoryPoints) {
        double distance = 0.0;
        if (!distance_at(node->point.head<3>(), &distance)) {
            if (optimistic_edges) {
                continue;
            }
            return false;
        }
        if (distance < uav_radius) {
            if (!escaping || distance < band_distance) {
                return false;
            }
            band_distance = distance;
            continue;
        }
        escaping = false;
    }
    return true;
}

kino_rrt_star::TimedReference kino_rrt_star::buildReference(const TimedReference& sent, double now, const std::vector<Eigen::Vector4d>& newBranch, int spliceIndex) {
    TimedReference reference;
    reference.dt = sent.dt;
    reference.t0 = now;
    const int sent_size = static_cast<int>(sent.points.size());
    if (sent_size > 0) {
        const double splice_time = sent.t0 + spliceIndex * sent.dt;
        int first = spliceIndex;
        if (now <= splice_time) {
            first = std::max(0, static_cast<int>(std::floor((now - sent.t0) / sent.dt + kSampleIndexEps)));
            first = std::min(first, spliceIndex);
            reference.t0 = sent.t0 + first * sent.dt;
        }
        reference.points.assign(sent.points.begin() + first, sent.points.begin() + spliceIndex + 1);
    }
    reference.points.insert(reference.points.end(), newBranch.begin(), newBranch.end());
    for (size_t i = 1; i < reference.points.size(); ++i) {
        reference.points[i][3] = reference.points[i - 1][3] + wrapAngle(reference.points[i][3] - reference.points[i - 1][3]);
    }
    return reference;
}

kino_rrt_star::TimedReference kino_rrt_star::resampleReference(const TimedReference& reference, double t) {
    TimedReference out;
    out.dt = reference.dt;
    out.t0 = t;
    const int size = static_cast<int>(reference.points.size());
    if (size == 0) {
        return out;
    }
    const double end_time = reference.t0 + (size - 1) * reference.dt;
    const int samples = t >= end_time ? 1 : static_cast<int>(std::ceil((end_time - t) / reference.dt - kSampleIndexEps)) + 1;
    for (int i = 0; i < samples; ++i) {
        const double f = std::clamp((t + i * reference.dt - reference.t0) / reference.dt, 0.0, static_cast<double>(size - 1));
        const int lower = std::min(static_cast<int>(std::floor(f)), size - 1);
        const int upper = std::min(lower + 1, size - 1);
        const double c = f - lower;
        out.points.push_back((1.0 - c) * reference.points[lower] + c * reference.points[upper]);
    }
    return out;
}

Eigen::Quaterniond kino_rrt_star::attitudeFrom(const Eigen::Vector3d& acceleration, double heading) {
    const Eigen::Vector3d up = (acceleration + Eigen::Vector3d(0.0, 0.0, kGravity)).normalized();
    const Eigen::Vector2d ahead(std::cos(heading), std::sin(heading));
    const Eigen::Vector3d front = Eigen::Vector3d(ahead.x(), ahead.y(), -up.head<2>().dot(ahead) / up.z()).normalized();
    Eigen::Matrix3d rotation;
    rotation << front, up.cross(front), up;
    return Eigen::Quaterniond(rotation);
}

void kino_rrt_star::resetEdgeStats() {
    edge_time_us_ = 0.0;
    edge_states_ = 0;
}

double kino_rrt_star::edgeTimeUs() const {
    return edge_time_us_;
}

long kino_rrt_star::edgeStates() const {
    return edge_states_;
}

void kino_rrt_star::addEdgeStats(std::chrono::steady_clock::time_point start, size_t states) {
    edge_time_us_ += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    edge_states_ += static_cast<long>(states);
}

void kino_rrt_star::copyBranchTo(Trajectory* trajectory, std::vector<std::unique_ptr<Trajectory>>& fullTrajectory, Trajectory*& nextBestTrajectory) {
    std::vector<Trajectory*> chain;
    Trajectory* bestInterior = nullptr;
    for (Trajectory* currentTrajectory = trajectory; currentTrajectory; currentTrajectory = currentTrajectory->parent) {
        chain.push_back(currentTrajectory);
        Trajectory* parent = currentTrajectory->parent;
        if (parent && parent->parent) {
            if (!bestInterior || parent->cost2 < bestInterior->cost2) {
                bestInterior = parent;
            }
        }
    }
    std::reverse(chain.begin(), chain.end());

    fullTrajectory.clear();
    Trajectory* prev_clone = nullptr;
    for (Trajectory* original : chain) {
        std::unique_ptr<Trajectory> copy = original->clone();
        copy->parent = prev_clone;
        if (original == bestInterior) {
            nextBestTrajectory = copy.get();
        }
        prev_clone = copy.get();
        fullTrajectory.push_back(std::move(copy));
    }
}

void kino_rrt_star::copyBranchTo(Trajectory* trajectory, std::vector<std::unique_ptr<Trajectory>>& fullTrajectory) {
    std::vector<Trajectory*> chain;
    for (Trajectory* currentTrajectory = trajectory; currentTrajectory; currentTrajectory = currentTrajectory->parent) {
        chain.push_back(currentTrajectory);
    }
    std::reverse(chain.begin(), chain.end());

    fullTrajectory.clear();
    Trajectory* prev_clone = nullptr;
    for (Trajectory* original : chain) {
        std::unique_ptr<Trajectory> copy = original->clone();
        copy->parent = prev_clone;
        prev_clone = copy.get();
        fullTrajectory.push_back(std::move(copy));
    }
}
