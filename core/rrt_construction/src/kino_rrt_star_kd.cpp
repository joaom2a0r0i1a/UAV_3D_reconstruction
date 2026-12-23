#include "rrt_construction/kino_rrt_star_kd.h"
#include "rrt_construction/kino_model.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kSampleIndexEps = 1e-6;
constexpr double kGravity = 9.81;

class Clearance {
  public:
    Clearance(const kino_rrt_star::Trajectory* parent, const kino_rrt_star::DistanceFn& distance_at, double uav_radius, bool optimistic_edges)
        : distance_at_(distance_at), uav_radius_(uav_radius), optimistic_edges_(optimistic_edges) {
        escaping_ = parent && distance_at_(parent->TrajectoryPoints.back()->point.head<3>(), &band_distance_) && band_distance_ < uav_radius_;
    }

    bool allows(const Eigen::Vector3d& position) {
        double distance = 0.0;
        if (!distance_at_(position, &distance)) {
            return optimistic_edges_;
        }
        if (distance >= uav_radius_) {
            escaping_ = false;
            return true;
        }
        const bool leaving = escaping_ && distance >= band_distance_;
        band_distance_ = distance;
        return leaving;
    }

  private:
    const kino_rrt_star::DistanceFn& distance_at_;
    double uav_radius_;
    bool optimistic_edges_;
    double band_distance_ = 0.0;
    bool escaping_;
};

int stateCount(double duration) {
    return std::max(1, static_cast<int>(std::lround(duration / kino_rrt_star::kDt)));
}

double referenceSpeed(const Eigen::Vector3d& chord, double max_horizontal_velocity, double max_vertical_velocity) {
    const double t_min = kino_rrt_star::minTimeBound(chord, max_horizontal_velocity, max_vertical_velocity);
    return t_min > 0.0 ? chord.norm() / t_min : max_horizontal_velocity;
}

}

kino_rrt_star::kino_rrt_star() : model_(&KinoModel::fromName("basic")) {}

double kino_rrt_star::wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

void kino_rrt_star::setModel(const std::string& name, double max_acceleration, double max_jerk, double max_snap) {
    model_ = &KinoModel::fromName(name);
    max_acceleration_ = max_acceleration;
    max_jerk_ = max_jerk;
    max_snap_ = max_snap;
}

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
    copy->target_accel = target_accel;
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
    steer_trajectory_linear(fromTrajectory, max_horizontal_velocity, max_vertical_velocity, accel, newTrajectory, duration);
    steer_trajectory_angular(fromTrajectory, target_heading, max_heading_velocity, max_heading_acceleration, newTrajectory.get());
}

void kino_rrt_star::steer_trajectory_linear(Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, Eigen::Vector3d& accel, std::unique_ptr<Trajectory>& newTrajectory, double duration) {
    const auto edge_start = std::chrono::steady_clock::now();
    const Node& start = *fromTrajectory->TrajectoryPoints.back();
    const KinoLimits limits{max_horizontal_velocity, max_vertical_velocity, 0.0, 0.0, max_acceleration_, max_jerk_, max_snap_};
    Node state = start;
    state.heading_rate = 0.0;
    state.heading_acceleration = 0.0;
    double speed_sum = 0.0;
    const int states = stateCount(duration);

    newTrajectory->parent = fromTrajectory;
    for (int i = 0; i < states; ++i) {
        const Eigen::Vector3d position = state.point.head<3>();
        model_->translate(state, accel, limits, start.velocity);
        const Eigen::Vector3d step = state.point.head<3>() - position;
        state.point[3] = std::atan2(step.y(), step.x());
        if (i == 0) {
            newTrajectory->target_accel = accel;
        }
        newTrajectory->TrajectoryPoints.push_back(std::make_unique<Node>(state));
        newTrajectory->cost2 += step.norm();
        speed_sum += state.velocity.norm();
    }
    newTrajectory->cost1 = std::abs(referenceSpeed(state.point.head<3>() - start.point.head<3>(), max_horizontal_velocity, max_vertical_velocity) - speed_sum / states);
    addEdgeStats(edge_start, newTrajectory->TrajectoryPoints.size());
}

bool kino_rrt_star::isEdgeCollisionFree(const Trajectory* fromTrajectory, double max_horizontal_velocity, double max_vertical_velocity, Eigen::Vector3d accel, double duration, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges, Eigen::Vector3d& end) {
    const auto edge_start = std::chrono::steady_clock::now();
    const KinoLimits limits{max_horizontal_velocity, max_vertical_velocity, 0.0, 0.0, max_acceleration_, max_jerk_, max_snap_};
    const Node& start = *fromTrajectory->TrajectoryPoints.back();
    Clearance clearance(fromTrajectory, distance_at, uav_radius, optimistic_edges);
    Node state = start;
    bool collision_free = true;
    int rolled = 0;
    for (const int states = stateCount(duration); collision_free && rolled < states; ++rolled) {
        model_->translate(state, accel, limits, start.velocity);
        collision_free = clearance.allows(state.point.head<3>());
    }
    addEdgeStats(edge_start, rolled);
    end = state.point.head<3>();
    return collision_free;
}

void kino_rrt_star::steer_trajectory_angular(Trajectory* fromTrajectory, double target_heading, double max_heading_velocity, double max_heading_acceleration, Trajectory* toChangeTrajectory) {
    const auto edge_start = std::chrono::steady_clock::now();
    const KinoLimits limits{0.0, 0.0, max_heading_velocity, max_heading_acceleration, max_acceleration_, max_jerk_, max_snap_};
    Node state = *fromTrajectory->TrajectoryPoints.back();
    toChangeTrajectory->target_heading = target_heading;
    double time_left = toChangeTrajectory->TrajectoryPoints.size() * kDt;
    for (auto& node : toChangeTrajectory->TrajectoryPoints) {
        model_->rotate(state, target_heading, limits, time_left);
        time_left -= kDt;
        node->point[3] = state.point[3];
        node->heading_rate = state.heading_rate;
        node->heading_acceleration = state.heading_acceleration;
    }
    addEdgeStats(edge_start, 0);
}

Eigen::Vector3d kino_rrt_star::brakingAcceleration(const Trajectory* trajectory, double duration) {
    return -trajectory->TrajectoryPoints.back()->velocity / duration;
}

bool kino_rrt_star::headingReached(const Trajectory* trajectory, double target_heading) {
    return std::abs(wrapAngle(trajectory->TrajectoryPoints.back()->point[3] - target_heading)) <= kHeadingTolerance;
}

double kino_rrt_star::minTimeBound(const Eigen::Vector3d& displacement, double max_horizontal_velocity, double max_vertical_velocity) {
    return std::max(displacement.head<2>().norm() / max_horizontal_velocity, std::abs(displacement.z()) / max_vertical_velocity);
}

void kino_rrt_star::repropagate(const Trajectory* trajectory, Trajectory* newParent, double max_horizontal_velocity, double max_vertical_velocity, double max_heading_velocity, double max_heading_acceleration, std::unique_ptr<Trajectory>& newTrajectory) {
    Eigen::Vector3d accel = trajectory->target_accel;
    newTrajectory = std::make_unique<Trajectory>();
    steer_trajectory(newParent, max_horizontal_velocity, max_vertical_velocity, trajectory->target_heading, accel, max_heading_velocity, max_heading_acceleration, newTrajectory, trajectory->TrajectoryPoints.size() * kDt);
}

bool kino_rrt_star::areStatesCollisionFree(const Trajectory* trajectory, const DistanceFn& distance_at, double uav_radius, bool optimistic_edges) {
    Clearance clearance(trajectory->parent, distance_at, uav_radius, optimistic_edges);
    for (const auto& node : trajectory->TrajectoryPoints) {
        if (!clearance.allows(node->point.head<3>())) {
            return false;
        }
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
