#include "kino_adapters.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace ka = kino_adapters;

namespace {

constexpr double kDt = 0.1;
constexpr double kEps = 1e-9;
constexpr double kYawTolerance = 0.2;
constexpr double kReachableYawTime = 1.6;
constexpr double kMaxSeedSpeed = 0.9;

constexpr double kMaxTiltStep = 0.06;
constexpr double kGravity = 9.81;
const ka::Limits kSpeeds[] = {{}, {2.5, 2.5, 2.5, 2.0, 2.0, 40.0, 40.0}, {5.0, 5.0, 5.0, 2.0, 2.0, 60.0, 60.0}};

int failed_cases = 0;
std::string model_name = "basic";

kino_rrt_star modelLib(const ka::Limits& limits = {}) {
    kino_rrt_star lib;
    lib.setModel(model_name, limits.a_max, limits.max_jerk, limits.max_snap);
    return lib;
}

void report(const char* id, bool pass, const std::string& detail) {
    std::printf("%s %s %s %s\n", model_name.c_str(), id, pass ? "PASS" : "FAIL", detail.c_str());
    if (!pass) {
        ++failed_cases;
    }
}

double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

double timeOptimalYaw(double delta, const ka::Limits& limits) {
    const double d = std::abs(delta);
    const double v = limits.heading_vel;
    const double a = limits.heading_accel;
    if (d <= v * v / a) {
        return 2.0 * std::sqrt(d / a);
    }
    return d / v + v / a;
}

std::vector<double> headings(const ka::Traj* parent, const std::vector<const ka::Traj*>& edges) {
    std::vector<double> out{parent->TrajectoryPoints.back()->point[3]};
    for (const ka::Traj* edge : edges) {
        for (const auto& node : edge->TrajectoryPoints) {
            out.push_back(node->point[3]);
        }
    }
    return out;
}

Eigen::Vector3d sampleAccel(std::mt19937& gen, double a_max) {
    std::uniform_real_distribution<double> u(-a_max, a_max);
    Eigen::Vector3d accel;
    do {
        accel = Eigen::Vector3d(u(gen), u(gen), u(gen));
    } while (accel.head<2>().norm() > a_max);
    return accel;
}

Eigen::Vector3d sampleVelocity(std::mt19937& gen, double max_norm) {
    std::uniform_real_distribution<double> u(-max_norm, max_norm);
    Eigen::Vector3d velocity;
    do {
        velocity = Eigen::Vector3d(u(gen), u(gen), u(gen));
    } while (velocity.norm() > max_norm);
    return velocity;
}

using EdgeSteer = std::unique_ptr<ka::Traj> (*)(kino_rrt_star&, ka::Traj*, Eigen::Vector3d, double, const ka::Limits&, double);

struct Style {
    const char* name;
    EdgeSteer steer;
};

const Style kStyles[] = {{"KAEP", ka::steerEdgeKAEP}, {"KRH", ka::steerEdgeKRH}};

void caseK1(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib();
    bool pass = true;
    std::string detail;
    for (const Style& style : kStyles) {
        std::mt19937 gen(1);
        std::uniform_real_distribution<double> angle(-M_PI, M_PI);
        int end_misses = 0;
        int step_misses = 0;
        double worst_end = 0.0;
        double worst_step = 0.0;
        for (int i = 0; i < 1000; ++i) {
            const double start = angle(gen);
            double delta = angle(gen);
            while (timeOptimalYaw(delta, limits) > kReachableYawTime) {
                delta = angle(gen);
            }
            const double target = wrapAngle(start + delta);
            auto root = ka::makeRoot(Eigen::Vector4d(0, 0, 2, start), Eigen::Vector3d::Zero(), 0.0);
            auto edge = style.steer(lib, root.get(), sampleAccel(gen, limits.a_max), target, limits, 2.0);
            const std::vector<double> h = headings(root.get(), {edge.get()});
            const double end_error = std::abs(wrapAngle(h.back() - target));
            worst_end = std::max(worst_end, end_error);
            end_misses += end_error > kYawTolerance + kEps;
            double max_step = 0.0;
            for (size_t k = 1; k < h.size(); ++k) {
                max_step = std::max(max_step, std::abs(wrapAngle(h[k] - h[k - 1])));
            }
            worst_step = std::max(worst_step, max_step);
            step_misses += max_step > limits.heading_vel * kDt + kEps;
        }
        pass = pass && end_misses == 0 && step_misses == 0;
        char buf[200];
        std::snprintf(buf, sizeof(buf), "%s: end>0.2 %d/1000 (worst %.3f rad), step>%.2f %d/1000 (worst %.3f rad); ", style.name, end_misses, worst_end, limits.heading_vel * kDt, step_misses, worst_step);
        detail += buf;
    }
    report("K1", pass, detail);
}

void caseK2(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib();
    bool pass = true;
    std::string detail;
    std::mt19937 gen(2);
    for (const Style& style : kStyles) {
        auto root = ka::makeRoot(Eigen::Vector4d(0, 0, 2, 3.0), Eigen::Vector3d::Zero(), 0.0);
        auto edge = style.steer(lib, root.get(), sampleAccel(gen, limits.a_max), -3.0, limits, 2.0);
        const std::vector<double> h = headings(root.get(), {edge.get()});
        double total = 0.0;
        bool short_way = true;
        for (size_t k = 1; k < h.size(); ++k) {
            const double step = wrapAngle(h[k] - h[k - 1]);
            total += std::abs(step);
            short_way = short_way && step >= -kEps && step <= limits.heading_vel * kDt + kEps;
        }
        const double end_error = std::abs(wrapAngle(h.back() + 3.0));
        const bool ok = short_way && total <= 0.3 + kEps && end_error <= kYawTolerance + kEps;
        pass = pass && ok;
        char buf[200];
        std::snprintf(buf, sizeof(buf), "%s: total rotation %.3f rad, end error %.3f rad, every step in [0, %.2f] %s; ", style.name, total, end_error, limits.heading_vel * kDt, short_way ? "yes" : "no");
        detail += buf;
    }
    report("K2", pass, detail);
}

void caseK3(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib();
    bool pass = true;
    std::string detail;
    for (const Style& style : kStyles) {
        std::mt19937 gen(3);
        std::uniform_real_distribution<double> angle(-M_PI, M_PI);
        int rate_misses = 0;
        int jump_misses = 0;
        int boundary_misses = 0;
        double worst_rate = 0.0;
        double worst_jump = 0.0;
        for (int i = 0; i < 200; ++i) {
            auto root = ka::makeRoot(Eigen::Vector4d(0, 0, 2, angle(gen)), Eigen::Vector3d::Zero(), 0.0);
            auto first = style.steer(lib, root.get(), sampleAccel(gen, limits.a_max), angle(gen), limits, 2.0);
            auto second = style.steer(lib, first.get(), sampleAccel(gen, limits.a_max), angle(gen), limits, 2.0);
            const std::vector<double> h = headings(root.get(), {first.get(), second.get()});
            const size_t boundary = 1 + first->TrajectoryPoints.size();
            double previous_rate = ka::headingRate(*root->TrajectoryPoints.back());
            bool rate_ok = true;
            bool jump_ok = true;
            bool boundary_ok = true;
            for (size_t k = 1; k < h.size(); ++k) {
                const double rate = wrapAngle(h[k] - h[k - 1]) / kDt;
                const double jump = std::abs(rate - previous_rate);
                worst_rate = std::max(worst_rate, std::abs(rate));
                worst_jump = std::max(worst_jump, jump);
                rate_ok = rate_ok && std::abs(rate) <= limits.heading_vel + kEps;
                jump_ok = jump_ok && jump <= limits.heading_accel * kDt + kEps;
                if (k == boundary) {
                    boundary_ok = jump <= limits.heading_accel * kDt + kEps;
                }
                previous_rate = rate;
            }
            rate_misses += !rate_ok;
            jump_misses += !jump_ok;
            boundary_misses += !boundary_ok;
        }
        pass = pass && rate_misses == 0 && jump_misses == 0 && boundary_misses == 0;
        char buf[240];
        std::snprintf(buf, sizeof(buf), "%s: |rate|>2 %d/200 (worst %.3f), |d rate|>%.2f %d/200 (worst %.3f), at the edge boundary %d/200; ", style.name, rate_misses, worst_rate, limits.heading_accel * kDt, jump_misses, worst_jump, boundary_misses);
        detail += buf;
    }
    report("K3", pass, detail);
}

void caseK4(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib();
    const double uav_radius = 0.5;
    const double unknown_from_x = 50.0;
    auto make_distance = [&](const Eigen::Vector3d& obstacle) {
        return [obstacle, unknown_from_x](const Eigen::Vector3d& p, double* distance) {
            if (p.x() > unknown_from_x) {
                return false;
            }
            *distance = (p - obstacle).norm() - 0.3;
            return true;
        };
    };
    auto straight_edge = [&](double x0) {
        auto root = ka::makeRoot(Eigen::Vector4d(x0, 0, 2, 0), Eigen::Vector3d(1, 0, 0), 0.0);
        auto edge = ka::steerEdgeKRH(lib, root.get(), Eigen::Vector3d::Zero(), 0.0, limits, 2.0);
        return std::make_pair(std::move(root), std::move(edge));
    };
    auto blocked = straight_edge(0.0);
    const bool middle_rejected = !ka::collisionFree(blocked.second.get(), make_distance(Eigen::Vector3d(1.0, 0, 2)), uav_radius, false);
    const bool free_accepted = ka::collisionFree(blocked.second.get(), make_distance(Eigen::Vector3d(1.0, 10.0, 2)), uav_radius, false);
    auto unknown = straight_edge(60.0);
    const bool optimistic_passes = ka::collisionFree(unknown.second.get(), make_distance(Eigen::Vector3d(1.0, 10.0, 2)), uav_radius, true);
    const bool strict_fails = !ka::collisionFree(unknown.second.get(), make_distance(Eigen::Vector3d(1.0, 10.0, 2)), uav_radius, false);
    const bool optimistic_still_rejects = !ka::collisionFree(blocked.second.get(), make_distance(Eigen::Vector3d(1.0, 0, 2)), uav_radius, true);
    const bool escape_accepted = ka::collisionFree(blocked.second.get(), make_distance(Eigen::Vector3d(-0.6, 0, 2)), uav_radius, false);
    const bool deeper_rejected = !ka::collisionFree(blocked.second.get(), make_distance(Eigen::Vector3d(0.75, 0, 2)), uav_radius, false);
    char buf[400];
    std::snprintf(buf, sizeof(buf), "middle state in obstacle, end free: rejected %s; free edge: accepted %s; unknown cells: optimistic passes %s, strict fails %s; known obstacle in optimistic mode: rejected %s; start inside the radius moving away: accepted %s, moving closer: rejected %s", middle_rejected ? "yes" : "no", free_accepted ? "yes" : "no", optimistic_passes ? "yes" : "no", strict_fails ? "yes" : "no", optimistic_still_rejects ? "yes" : "no", escape_accepted ? "yes" : "no", deeper_rejected ? "yes" : "no");
    report("K4", middle_rejected && free_accepted && optimistic_passes && strict_fails && optimistic_still_rejects && escape_accepted && deeper_rejected, buf);
}

void caseK5() {
    kino_rrt_star lib = modelLib();
    bool pass = true;
    std::string detail;
    const ka::Limits limit_sets[] = {{1.0, 1.0, 1.0, 2.0, 2.0}, {1.0, 0.6, 1.0, 2.0, 2.0}};
    for (const ka::Limits& limits : limit_sets) {
        std::mt19937 gen(5);
        std::uniform_real_distribution<double> u(-3.0, 3.0);
        double worst_bound = 0.0;
        for (int i = 0; i < 1000; ++i) {
            const Eigen::Vector3d d(u(gen), u(gen), u(gen));
            const double expected = std::max(d.head<2>().norm() / limits.max_horizontal_velocity, std::abs(d.z()) / limits.max_vertical_velocity);
            worst_bound = std::max(worst_bound, std::abs(ka::minTimeBound(d, limits) - expected));
        }
        double worst_cost = 0.0;
        for (int i = 0; i < 1000; ++i) {
            const Eigen::Vector3d v0 = sampleVelocity(gen, std::min(limits.max_horizontal_velocity, limits.max_vertical_velocity));
            auto root = ka::makeRoot(Eigen::Vector4d(0, 0, 2, 0), v0, 0.0);
            auto edge = ka::steerEdgeForCost(lib, root.get(), sampleAccel(gen, limits.a_max), limits);
            const Eigen::Vector3d chord = edge->TrajectoryPoints.back()->point.head<3>() - root->TrajectoryPoints.back()->point.head<3>();
            if (chord.norm() < 1e-6) {
                continue;
            }
            double speed_sum = 0.0;
            for (const auto& node : edge->TrajectoryPoints) {
                speed_sum += node->velocity.norm();
            }
            const double mean_speed = speed_sum / edge->TrajectoryPoints.size();
            const double t_min = std::max(chord.head<2>().norm() / limits.max_horizontal_velocity, std::abs(chord.z()) / limits.max_vertical_velocity);
            const double expected = std::abs(chord.norm() / t_min - mean_speed);
            worst_cost = std::max(worst_cost, std::abs(edge->cost1 - expected));
        }
        const bool ok = worst_bound <= kEps && worst_cost <= kEps;
        pass = pass && ok;
        char buf[200];
        std::snprintf(buf, sizeof(buf), "horizontal %.1f vertical %.1f: worst |bound - max(|dxy|/horizontal, |dz|/vertical)| %.3g s, worst |c1 - (|d|/t_min - mean speed)| %.3g m/s; ", limits.max_horizontal_velocity, limits.max_vertical_velocity, worst_bound, worst_cost);
        detail += buf;
    }
    report("K5", pass, detail);
}

void caseK6(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib();
    auto root = ka::makeRoot(Eigen::Vector4d(0, 0, 2, 0), Eigen::Vector3d::Zero(), 0.0);
    const size_t one = ka::steerEdgeKAEP(lib, root.get(), Eigen::Vector3d(0.5, 0, 0), 0.0, limits, 1.0)->TrajectoryPoints.size();
    const size_t two = ka::steerEdgeKAEP(lib, root.get(), Eigen::Vector3d(0.5, 0, 0), 0.0, limits, 2.0)->TrajectoryPoints.size();
    const size_t one_krh = ka::steerEdgeKRH(lib, root.get(), Eigen::Vector3d(0.5, 0, 0), 0.0, limits, 1.0)->TrajectoryPoints.size();
    const size_t fallback = ka::steerEdgeDefaultDuration(lib, root.get(), Eigen::Vector3d(0.5, 0, 0), limits)->TrajectoryPoints.size();
    char buf[200];
    std::snprintf(buf, sizeof(buf), "duration 1.0: %zu states (KRH %zu), 2.0: %zu states, default: %zu states (want 10, 10, 20, 20)", one, one_krh, two, fallback);
    report("K6", one == 10 && one_krh == 10 && two == 20 && fallback == 20, buf);
}

void caseK7(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib();
    std::mt19937 gen(7);
    std::uniform_real_distribution<double> angle(-M_PI, M_PI);
    std::uniform_real_distribution<double> rate(-1.0, 1.0);
    std::uniform_real_distribution<double> offset(1.0, 3.0);
    int gap_misses = 0;
    int velocity_misses = 0;
    int rate_misses = 0;
    int length_misses = 0;
    double worst_gap = 0.0;
    double worst_velocity = 0.0;
    double worst_rate = 0.0;
    for (int i = 0; i < 200; ++i) {
        auto old_parent = ka::makeRoot(Eigen::Vector4d(0, 0, 2, angle(gen)), sampleVelocity(gen, kMaxSeedSpeed), rate(gen));
        auto edge = ka::steerEdgeKRH(lib, old_parent.get(), sampleAccel(gen, limits.a_max), angle(gen), limits, 2.0);
        const Eigen::Vector3d shift(offset(gen), offset(gen), 0.0);
        auto new_parent = ka::makeRoot(Eigen::Vector4d(shift.x(), shift.y(), 2.5, angle(gen)), sampleVelocity(gen, kMaxSeedSpeed), rate(gen));
        auto moved = ka::reinsert(lib, edge.get(), new_parent.get(), limits);
        const ka::Node& end = *new_parent->TrajectoryPoints.back();
        const ka::Node& first = *moved->TrajectoryPoints.front();
        const double gap = (first.point.head<3>() - end.point.head<3>()).norm();
        const Eigen::Vector3d mean_accel = lib.model().continuous_acceleration ? Eigen::Vector3d(0.5 * (end.acceleration + first.acceleration)) : first.acceleration;
        const double velocity_error = (first.velocity - mean_accel * kDt - end.velocity).norm();
        const double first_rate = wrapAngle(first.point[3] - end.point[3]) / kDt;
        const double rate_jump = std::abs(first_rate - ka::headingRate(end));
        worst_gap = std::max(worst_gap, gap);
        worst_velocity = std::max(worst_velocity, velocity_error);
        worst_rate = std::max(worst_rate, rate_jump);
        gap_misses += gap > limits.max_horizontal_velocity * kDt + kEps;
        velocity_misses += velocity_error > kEps;
        rate_misses += rate_jump > limits.heading_accel * kDt + kEps;
        length_misses += moved->TrajectoryPoints.size() != edge->TrajectoryPoints.size();
    }
    char buf[300];
    std::snprintf(buf, sizeof(buf), "gap>%.2f m %d/200 (worst %.3f), start velocity != parent end %d/200 (worst %.3g), |first rate - parent rate|>%.2f %d/200 (worst %.3f), length changed %d/200", limits.max_horizontal_velocity * kDt, gap_misses, worst_gap, velocity_misses, worst_velocity, limits.heading_accel * kDt, rate_misses, worst_rate, length_misses);
    report("K7", gap_misses == 0 && velocity_misses == 0 && rate_misses == 0 && length_misses == 0, buf);
}

bool samePoint(const Eigen::Vector4d& a, const Eigen::Vector4d& b) {
    return (a.head<3>() - b.head<3>()).norm() <= kEps && std::abs(wrapAngle(a[3] - b[3])) <= kEps;
}

void caseK8() {
    ka::TimedReference sent;
    sent.t0 = 100.0;
    sent.dt = kDt;
    for (int i = 0; i < 25; ++i) {
        sent.points.emplace_back(0.1 * i, 0.05 * i, 2.0, wrapAngle(2.0 + 0.1 * i));
    }
    std::vector<Eigen::Vector4d> branch;
    for (int i = 1; i <= 20; ++i) {
        branch.emplace_back(2.4 + 0.1 * i, 1.2, 2.0, wrapAngle(4.4 + 0.1 * i));
    }
    struct Case {
        const char* name;
        double now;
        int first_old;
        double stamp;
    };
    const Case cases[] = {{"mid-sample", 100.83, 8, 100.8}, {"on a sample", 100.8, 8, 100.8}, {"before start", 99.5, 0, 100.0}, {"after the end", 103.0, 24, 103.0}};
    bool pass = true;
    std::string detail;
    for (const Case& c : cases) {
        const ka::TimedReference out = ka::buildReference(sent, c.now, branch);
        std::vector<Eigen::Vector4d> want(sent.points.begin() + c.first_old, sent.points.end());
        want.insert(want.end(), branch.begin(), branch.end());
        bool same = out.points.size() == want.size();
        for (size_t k = 0; same && k < want.size(); ++k) {
            same = samePoint(out.points[k], want[k]);
        }
        bool continuous = true;
        for (size_t k = 1; k < out.points.size(); ++k) {
            continuous = continuous && std::abs(out.points[k][3] - out.points[k - 1][3]) <= 0.1 + kEps;
        }
        const bool stamp_ok = std::abs(out.t0 - c.stamp) <= kEps && std::abs(out.dt - sent.dt) <= kEps;
        const bool ok = same && continuous && stamp_ok;
        pass = pass && ok;
        char buf[220];
        std::snprintf(buf, sizeof(buf), "%s: %zu points (want %zu) %s, stamp %.3f (want %.3f), raw heading continuous %s; ", c.name, out.points.size(), want.size(), same ? "in order" : "differ", out.t0, c.stamp, continuous ? "yes" : "no");
        detail += buf;
    }

    const ka::TimedReference built = ka::buildReference(sent, 100.83, branch);
    const double built_end = built.t0 + (built.points.size() - 1) * built.dt;
    const Eigen::Vector4d planned_at_now(0.83, 0.415, 2.0, built.points[0][3] + 0.3 * (built.points[1][3] - built.points[0][3]));
    const ka::TimedReference shifted = ka::resampleReference(built, 100.83);
    const size_t shifted_want = static_cast<size_t>(std::ceil((built_end - 100.83) / kDt - 1e-6)) + 1;
    const bool shifted_ok = std::abs(shifted.t0 - 100.83) <= kEps && shifted.points.size() == shifted_want && (shifted.points[0] - planned_at_now).norm() <= 1e-9 && samePoint(shifted.points.back(), built.points.back());
    const ka::TimedReference on_sample = ka::resampleReference(built, built.t0);
    bool identity = on_sample.points.size() == built.points.size();
    for (size_t k = 0; identity && k < built.points.size(); ++k) {
        identity = samePoint(on_sample.points[k], built.points[k]);
    }
    const ka::TimedReference early = ka::resampleReference(built, built.t0 - 0.5);
    const bool held = early.points.size() == built.points.size() + 5 && samePoint(early.points[4], built.points[0]) && samePoint(early.points[5], built.points[0]) && samePoint(early.points[6], built.points[1]);
    pass = pass && shifted_ok && identity && held;

    const int root = 15;
    const ka::TimedReference spliced = ka::spliceReference(sent, 100.83, branch, root);
    std::vector<Eigen::Vector4d> splice_want(sent.points.begin() + 8, sent.points.begin() + root + 1);
    splice_want.insert(splice_want.end(), branch.begin(), branch.end());
    bool splice_same = spliced.points.size() == splice_want.size() && std::abs(spliced.t0 - 100.8) <= kEps;
    for (size_t k = 0; splice_same && k < splice_want.size(); ++k) {
        splice_same = samePoint(spliced.points[k], splice_want[k]);
    }
    const ka::TimedReference spliced_late = ka::spliceReference(sent, 101.7, branch, root);
    const bool late_ok = spliced_late.points.size() == branch.size() + 1 && samePoint(spliced_late.points[0], sent.points[root]) && std::abs(spliced_late.t0 - 101.7) <= kEps;
    pass = pass && splice_same && late_ok;
    char buf[220];
    std::snprintf(buf, sizeof(buf), "resampled at now: stamp %.3f, %zu points (want %zu), first is the planned state at now %s, ends on the branch end %s; on a sample identity %s; before start held %s", shifted.t0, shifted.points.size(), shifted_want, (shifted.points[0] - planned_at_now).norm() <= 1e-9 ? "yes" : "no", samePoint(shifted.points.back(), built.points.back()) ? "yes" : "no", identity ? "yes" : "no", held ? "yes" : "no");
    detail += buf;
    std::snprintf(buf, sizeof(buf), "; spliced at the root (tail dropped): %zu points (want %zu) %s; root already passed: root then branch stamped now %s", spliced.points.size(), splice_want.size(), splice_same ? "in order" : "differ", late_ok ? "yes" : "no");
    detail += buf;
    report("K8", pass, detail);
}

std::vector<ka::Node> flownChain(kino_rrt_star& lib, std::mt19937& gen, const ka::Limits& limits, int edges, std::vector<size_t>* joins) {
    std::uniform_real_distribution<double> angle(-M_PI, M_PI);
    std::vector<ka::Node> states{ka::Node(Eigen::Vector4d(0, 0, 2, angle(gen)), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero())};
    for (int e = 0; e < edges; ++e) {
        ka::Traj root(std::make_unique<ka::Node>(states.back()));
        auto edge = ka::steerEdgeKAEP(lib, &root, sampleAccel(gen, limits.a_max), angle(gen), limits, 2.0);
        joins->push_back(states.size());
        for (const auto& node : edge->TrajectoryPoints) {
            states.push_back(*node);
        }
    }
    return states;
}

void caseK9(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib(limits);
    const KinoModel& model = lib.model();
    std::mt19937 gen(9);
    double speed = 0.0, climb = 0.0, accel = 0.0, jerk = 0.0, heading_rate = 0.0, heading_accel = 0.0;
    for (int i = 0; i < 300; ++i) {
        std::vector<size_t> joins;
        const std::vector<ka::Node> states = flownChain(lib, gen, limits, 6, &joins);
        for (size_t k = 1; k < states.size(); ++k) {
            speed = std::max(speed, states[k].velocity.head<2>().norm());
            climb = std::max(climb, std::abs(states[k].velocity.z()));
            accel = std::max({accel, states[k].acceleration.head<2>().norm(), std::abs(states[k].acceleration.z())});
            jerk = std::max(jerk, (states[k].acceleration - states[k - 1].acceleration).cwiseAbs().maxCoeff() / kDt);
            heading_rate = std::max(heading_rate, std::abs(states[k].heading_rate));
            heading_accel = std::max(heading_accel, std::abs(states[k].heading_rate - states[k - 1].heading_rate) / kDt);
        }
    }
    const double overshoot = model.velocity_overshoot * limits.a_max;
    const double max_jerk = model.continuous_acceleration ? limits.max_jerk : std::numeric_limits<double>::infinity();
    const bool pass = speed <= limits.max_horizontal_velocity + overshoot + kEps && climb <= limits.max_vertical_velocity + overshoot + kEps && accel <= limits.a_max + kEps && jerk <= max_jerk + kEps && heading_rate <= limits.heading_vel + kEps && heading_accel <= limits.heading_accel + kEps;
    char buf[300];
    std::snprintf(buf, sizeof(buf), "300 chains of 6 edges, worst: speed %.3f climb %.3f (limit %.1f + %.2f), acceleration %.3f (%.1f), jerk %.2f (%.0f), heading rate %.3f (2), heading acceleration %.3f (2)", speed, climb, limits.max_horizontal_velocity, overshoot, accel, limits.a_max, jerk, max_jerk, heading_rate, heading_accel);
    report("K9", pass, buf);
}

double tiltOf(const Eigen::Vector3d& acceleration) {
    return std::acos((kino_rrt_star::attitudeFrom(acceleration, 0.0) * Eigen::Vector3d::UnitZ()).z());
}

double steepestTiltRate(const ka::Limits& limits) {
    return std::sqrt(2.0 * limits.max_snap * limits.a_max) / (kGravity - limits.a_max);
}

void caseK10(const ka::Limits& limits, bool judge_as_continuous) {
    kino_rrt_star lib = modelLib(limits);
    if (!lib.model().continuous_acceleration && !judge_as_continuous) {
        std::printf("%s K10 EXEMPT declares no continuous acceleration\n", model_name.c_str());
        return;
    }
    std::mt19937 gen(10);
    double jerk_change = 0.0, accel_step = 0.0, tilt_step = 0.0;
    for (int i = 0; i < 300; ++i) {
        std::vector<size_t> joins;
        const std::vector<ka::Node> states = flownChain(lib, gen, limits, 6, &joins);
        for (size_t join : joins) {
            if (join < 2) {
                continue;
            }
            const Eigen::Vector3d before = (states[join - 1].acceleration - states[join - 2].acceleration) / kDt;
            const Eigen::Vector3d after = (states[join].acceleration - states[join - 1].acceleration) / kDt;
            jerk_change = std::max(jerk_change, (after - before).cwiseAbs().maxCoeff());
            accel_step = std::max(accel_step, (states[join].acceleration - states[join - 1].acceleration).cwiseAbs().maxCoeff());
            tilt_step = std::max(tilt_step, std::abs(tiltOf(states[join].acceleration) - tiltOf(states[join - 1].acceleration)));
        }
    }
    const double max_tilt_step = kMaxTiltStep * steepestTiltRate(limits) / steepestTiltRate(kSpeeds[0]);
    const bool pass = jerk_change <= limits.max_snap * kDt + kEps && tilt_step <= max_tilt_step;
    char buf[300];
    std::snprintf(buf, sizeof(buf), "at 1500 joins, each a replan root copied from the last state: worst jerk change %.2f m/s^3 (limit %.2f), acceleration step %.3f m/s^2, tilt step %.4f rad (limit %.2f)", jerk_change, limits.max_snap * kDt, accel_step, tilt_step, max_tilt_step);
    report("K10", pass, buf);
}

void caseK12(const ka::Limits& limits) {
    kino_rrt_star lib = modelLib(limits);
    std::mt19937 gen(12);
    const double reach = std::min(3.0, 1.5 * limits.max_horizontal_velocity);
    std::uniform_real_distribution<double> side(-reach, reach);
    double worst = 0.0;
    int accepted = 0, rejected = 0, different = 0, stopped = 0;
    for (int i = 0; i < 2000; ++i) {
        const auto parent = ka::makeRoot(Eigen::Vector4d(0, 0, 2, 0), sampleVelocity(gen, limits.max_horizontal_velocity), 0.0);
        const Eigen::Vector3d obstacle(side(gen), side(gen), 2.0 + side(gen));
        auto distance_at = [&obstacle](const Eigen::Vector3d& p, double* distance) {
            *distance = (p - obstacle).norm();
            return p.x() < 2.5;
        };
        const Eigen::Vector3d asked = sampleAccel(gen, limits.a_max);
        Eigen::Vector3d accel = asked;
        const std::vector<Eigen::Vector3d>& positions = lib.edgePositions(parent.get(), limits.max_horizontal_velocity, limits.max_vertical_velocity, accel, 2.0);
        auto edge = std::make_unique<ka::Traj>();
        lib.steer_trajectory_linear(parent.get(), limits.max_horizontal_velocity, limits.max_vertical_velocity, accel, edge, 2.0);
        for (size_t k = 0; k < positions.size(); ++k) {
            worst = std::max(worst, (positions[k] - edge->TrajectoryPoints[k]->point.head<3>()).norm());
        }
        const bool optimistic = i % 2 == 0;
        const bool is_free = kino_rrt_star::arePositionsCollisionFree(parent.get(), positions, distance_at, 1.0, optimistic);
        different += positions.size() != edge->TrajectoryPoints.size() || is_free != kino_rrt_star::areStatesCollisionFree(edge.get(), distance_at, 1.0, optimistic);
        (is_free ? accepted : rejected)++;
        const auto stops = kino_rrt_star::stopsEdge(parent.get(), distance_at, 1.0, optimistic);
        const std::vector<Eigen::Vector3d>& reached = lib.edgePositions(parent.get(), limits.max_horizontal_velocity, limits.max_vertical_velocity, asked, 2.0, stops);
        different += reached.empty() ? is_free : reached.size() != edge->TrajectoryPoints.size() || is_free != kino_rrt_star::arePositionsCollisionFree(parent.get(), reached, distance_at, 1.0, optimistic);
        stopped += reached.empty();
    }
    char buf[240];
    std::snprintf(buf, sizeof(buf), "edge checked before it is built, 2000 edges: %d accepted, %d rejected, %d of them stopped early, %d decisions differ, largest position difference %g m", accepted, rejected, stopped, different, worst);
    report("K12", worst == 0.0 && different == 0 && accepted > 100 && rejected > 100 && stopped > 100, buf);
}

void caseK11(const ka::Limits& limits) {
    kino_rrt_star lib;
    bool refused = false;
    try {
        lib.setModel("no_such_model", limits.a_max, limits.max_jerk, limits.max_snap);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    std::string names;
    bool all_load = true;
    for (const KinoModel& model : KinoModel::all()) {
        lib.setModel(model.name, limits.a_max, limits.max_jerk, limits.max_snap);
        all_load = all_load && lib.model().name == model.name;
        names += " " + model.name;
    }
    std::printf("K11 %s unknown name refused %s, registered names load:%s\n", refused && all_load ? "PASS" : "FAIL", refused ? "yes" : "no", names.c_str());
    failed_cases += !(refused && all_load);
}

}

int main(int argc, char** argv) {
    const ka::Limits limits;
    const std::string judge_as_continuous = argc == 3 && std::strcmp(argv[1], "--as") == 0 ? argv[2] : "";
    for (const KinoModel& model : KinoModel::all()) {
        model_name = model.name;
        caseK1(limits);
        caseK2(limits);
        caseK3(limits);
        caseK4(limits);
        caseK5();
        caseK6(limits);
        caseK7(limits);
        caseK8();
        for (const ka::Limits& speed : kSpeeds) {
            caseK9(speed);
            caseK10(speed, model.name == judge_as_continuous);
            caseK12(speed);
        }
    }
    caseK11(limits);
    std::printf("kino_checks: %d cases FAIL over %zu models\n", failed_cases, KinoModel::all().size());
    return failed_cases == 0 ? 0 : 1;
}
