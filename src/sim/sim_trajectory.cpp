#include "slam/sim/sim_trajectory.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace slam {
namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double angle) {
    angle = std::fmod(angle + kPi, 2.0 * kPi);
    if (angle < 0.0) angle += 2.0 * kPi;
    return angle - kPi;
}

double unwrapNear(double angle, double reference) {
    double out = angle;
    while (out - reference > kPi) out -= 2.0 * kPi;
    while (out - reference < -kPi) out += 2.0 * kPi;
    return out;
}

double smoothStep(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

struct PathSample {
    double x = 0.0;
    double z = 0.0;
    double yaw = 0.0;
};

struct LoopPath {
    std::vector<Eigen::Vector2d> points;
    std::vector<double> cumulative;
    double length = 0.0;

    bool build() {
        if (points.size() < 3) return false;
        cumulative.clear();
        cumulative.reserve(points.size());
        double s = 0.0;
        cumulative.push_back(0.0);
        for (size_t i = 1; i < points.size(); ++i) {
            s += (points[i] - points[i - 1]).norm();
            cumulative.push_back(s);
        }
        length = s;
        return length > 1e-6;
    }

    PathSample sample(double dist, double fraction) const {
        PathSample out;
        if (points.size() < 2 || length <= 1e-6) return out;
        const double limit = length * std::clamp(fraction, 0.01, 1.0);
        if (fraction >= 0.999) {
            dist = std::fmod(dist, length);
            if (dist < 0.0) dist += length;
        } else {
            dist = std::clamp(dist, 0.0, limit);
        }
        auto it = std::upper_bound(cumulative.begin(), cumulative.end(), dist);
        size_t index = 0;
        if (it == cumulative.begin()) {
            index = 0;
        } else {
            index = (size_t)(it - cumulative.begin() - 1);
        }
        index = std::min(index, points.size() - 2);
        const double s0 = cumulative[index];
        const double s1 = cumulative[index + 1];
        const double alpha =
            s1 > s0 ? std::clamp((dist - s0) / (s1 - s0), 0.0, 1.0) : 0.0;
        const Eigen::Vector2d p0 = points[index];
        const Eigen::Vector2d p1 = points[index + 1];
        const Eigen::Vector2d p = p0 * (1.0 - alpha) + p1 * alpha;
        const Eigen::Vector2d tangent = p1 - p0;
        out.x = p.x();
        out.z = p.y();
        out.yaw = std::atan2(tangent.x(), tangent.y());
        return out;
    }
};

void pushPoint(LoopPath& path, double x, double z,
               const Eigen::Vector2d* previous = nullptr) {
    if (previous && (Eigen::Vector2d(x, z) - *previous).norm() < 1e-7) {
        return;
    }
    path.points.emplace_back(x, z);
}

LoopPath buildCirclePath(const SimTrajectoryConfig& config) {
    LoopPath path;
    constexpr int kSteps = 320;
    const double r = std::max(0.5, config.radius);
    for (int i = 0; i <= kSteps; ++i) {
        const double theta = 2.0 * kPi * i / kSteps;
        path.points.emplace_back(
            config.center_x - r * std::cos(theta),
            config.center_z + r * std::sin(theta));
    }
    path.build();
    return path;
}

LoopPath buildSquarePath(const SimTrajectoryConfig& config) {
    LoopPath path;
    const double half = std::max(1.0, config.side_length * 0.5);
    const double radius =
        std::clamp(config.corner_radius, 0.15, std::max(0.16, half - 0.15));
    const double straight = 2.0 * (half - radius);
    const double cx = config.center_x;
    const double cz = config.center_z;

    auto push = [&](double x, double z) {
        if (!path.points.empty() &&
            (Eigen::Vector2d(x, z) - path.points.back()).norm() < 1e-7) {
            return;
        }
        path.points.emplace_back(x, z);
    };
    auto pushLine = [&](double x0, double z0, double x1, double z1) {
        const int steps = std::max(4, (int)std::ceil(
            std::hypot(x1 - x0, z1 - z0) / 0.12));
        for (int i = 0; i <= steps; ++i) {
            const double t = (double)i / steps;
            push(x0 + (x1 - x0) * t, z0 + (z1 - z0) * t);
        }
    };
    auto pushArc = [&](double acx, double acz, double a0, double a1) {
        const int steps = std::max(8, (int)std::ceil(
            std::abs(a1 - a0) * radius / 0.12));
        for (int i = 0; i <= steps; ++i) {
            const double t = (double)i / steps;
            const double a = a0 + (a1 - a0) * t;
            push(acx + radius * std::cos(a), acz + radius * std::sin(a));
        }
    };

    // Clockwise loop in map coordinates: right, down, left, up.
    path.points.emplace_back(cx - half + radius, cz - half);
    pushLine(cx - half + radius, cz - half, cx + half - radius, cz - half);
    pushArc(cx + half - radius, cz - half + radius, -kPi * 0.5, 0.0);
    pushLine(cx + half, cz - half + radius, cx + half, cz + half - radius);
    pushArc(cx + half - radius, cz + half - radius, 0.0, kPi * 0.5);
    pushLine(cx + half - radius, cz + half, cx - half + radius, cz + half);
    pushArc(cx - half + radius, cz + half - radius, kPi * 0.5, kPi);
    pushLine(cx - half, cz + half - radius, cx - half, cz - half + radius);
    pushArc(cx - half + radius, cz - half + radius, kPi, kPi * 1.5);
    path.points.emplace_back(cx - half + radius, cz - half);
    path.build();
    (void)straight;
    return path;
}

LoopPath buildFigureEightPath(const SimTrajectoryConfig& config) {
    LoopPath path;
    constexpr int kSteps = 640;
    const double a = std::max(1.0, config.radius);
    const double b = std::max(0.7, config.radius * 0.72);
    for (int i = 0; i <= kSteps; ++i) {
        const double theta = 2.0 * kPi * i / kSteps;
        path.points.emplace_back(
            config.center_x + a * std::sin(theta),
            config.center_z + b * std::sin(theta) * std::cos(theta));
    }
    path.build();
    return path;
}

double loopLengthForKind(const SimTrajectoryConfig& config,
                         const LoopPath& path) {
    return path.length;
}

void setJumpHeight(const SimTrajectoryConfig& config, double t, double& y) {
    y = 0.0;
    if (config.jump_height <= 0.0 || config.jump_time < 0.0 ||
        config.jump_duration <= 1e-6) {
        return;
    }
    const double u = (t - config.jump_time) / config.jump_duration;
    if (u > 0.0 && u < 1.0) {
        const double s = std::sin(kPi * u);
        y = config.jump_height * s * s;
    }
}

int frameCountFor(const SimTrajectoryConfig& config, double duration) {
    if (config.frame_count > 0) return config.frame_count;
    const int count = (int)std::lround(duration * config.fps) + 1;
    return std::max(1, count);
}

void finishPoses(std::vector<SimPose>& poses,
                 const std::vector<double>& yaw_values, double fps) {
    const double dt = fps > 1e-6 ? 1.0 / fps : 0.0;
    for (size_t i = 0; i < poses.size(); ++i) {
        if (dt <= 0.0) continue;
        const bool next_same =
            i + 1 < poses.size() &&
            poses[i + 1].segment_id == poses[i].segment_id;
        const bool prev_same =
            i > 0 && poses[i - 1].segment_id == poses[i].segment_id;
        if (next_same) {
            poses[i].velocity =
                (poses[i + 1].T_mw.translation() -
                 poses[i].T_mw.translation()) / dt;
        } else if (prev_same) {
            poses[i].velocity =
                (poses[i].T_mw.translation() -
                 poses[i - 1].T_mw.translation()) / dt;
        } else {
            poses[i].velocity.setZero();
        }
        if (next_same) {
            const double dyaw = wrapAngle(yaw_values[i + 1] - yaw_values[i]);
            poses[i].angular_velocity = Eigen::Vector3d(0.0, dyaw / dt, 0.0);
        } else if (prev_same) {
            const double dyaw = wrapAngle(yaw_values[i] - yaw_values[i - 1]);
            poses[i].angular_velocity = Eigen::Vector3d(0.0, dyaw / dt, 0.0);
        } else {
            poses[i].angular_velocity.setZero();
        }
    }
}

} // namespace

double naturalDuration(const SimTrajectoryConfig& config) {
    const double speed = std::max(0.1, config.speed);
    const double turns = std::max(0.05, config.turns);
    if (config.kind == "straight") {
        return config.duration > 0.0 ? config.duration : 8.0;
    }
    if (config.kind == "circle") {
        return 2.0 * kPi * std::max(0.5, config.radius) * turns / speed;
    }
    if (config.kind == "square" || config.kind == "loop") {
        return buildSquarePath(config).length * turns / speed;
    }
    if (config.kind == "figure8") {
        return buildFigureEightPath(config).length * turns / speed;
    }
    if (config.kind == "stop_turn") {
        return 2.0 * config.straight_distance / speed +
               config.pause_duration + config.turn_duration;
    }
    if (config.kind == "teleport" || config.kind == "multi_segment") {
        return config.duration > 0.0 ? config.duration
                                     : config.teleport_time + 5.0;
    }
    return config.duration > 0.0 ? config.duration : 8.0;
}

std::vector<SimPose> generateTrajectory(const SimTrajectoryConfig& config,
                                        const SE3& T_mc) {
    const double fps = config.fps > 0.1 ? config.fps : 30.0;
    const double speed = std::max(0.05, config.speed);
    const double duration =
        config.duration > 0.0 ? config.duration : naturalDuration(config);
    const int frame_count = frameCountFor(config, duration);
    const double turns = std::max(0.05, config.turns);

    LoopPath loop;
    const bool loop_kind = config.kind == "circle" ||
                           config.kind == "square" ||
                           config.kind == "loop" ||
                           config.kind == "figure8";
    if (config.kind == "circle") {
        loop = buildCirclePath(config);
    } else if (config.kind == "square" || config.kind == "loop") {
        loop = buildSquarePath(config);
    } else if (config.kind == "figure8") {
        loop = buildFigureEightPath(config);
    }

    std::vector<SimPose> poses;
    poses.reserve((size_t)frame_count);
    std::vector<double> yaw_values;
    yaw_values.reserve((size_t)frame_count);
    double previous_yaw = config.start_yaw;
    int previous_segment = -1;

    for (int i = 0; i < frame_count; ++i) {
        const double t = i / fps;
        double x = config.start_x;
        double z = config.start_z;
        double y = 0.0;
        double yaw = config.start_yaw;
        int segment_id = 0;

        if (config.kind == "circle" || config.kind == "square" ||
            config.kind == "loop" || config.kind == "figure8") {
            const PathSample sample =
                loop.sample(speed * t, turns >= 0.999 ? 1.0 : turns);
            x = sample.x;
            z = sample.z;
            yaw = sample.yaw;
            setJumpHeight(config, t, y);
            segment_id = 0;
        } else if (config.kind == "stop_turn") {
            const double t1 = config.straight_distance / speed;
            const double t2 = t1 + std::max(0.0, config.pause_duration);
            const double t3 = t2 + std::max(0.0, config.turn_duration);
            if (t <= t1) {
                x = config.start_x +
                    std::sin(config.start_yaw) * speed * t;
                z = config.start_z +
                    std::cos(config.start_yaw) * speed * t;
                yaw = config.start_yaw;
            } else if (t <= t2) {
                x = config.start_x +
                    std::sin(config.start_yaw) * config.straight_distance;
                z = config.start_z +
                    std::cos(config.start_yaw) * config.straight_distance;
                yaw = config.start_yaw;
            } else if (t <= t3) {
                x = config.start_x +
                    std::sin(config.start_yaw) * config.straight_distance;
                z = config.start_z +
                    std::cos(config.start_yaw) * config.straight_distance;
                const double u = (t - t2) /
                                 std::max(1e-6, config.turn_duration);
                yaw = config.start_yaw +
                      config.turn_angle_rad * smoothStep(u);
            } else {
                const double moved = speed * (t - t3);
                x = config.start_x +
                    std::sin(config.start_yaw) * config.straight_distance;
                z = config.start_z +
                    std::cos(config.start_yaw) * config.straight_distance;
                const double final_yaw =
                    config.start_yaw + config.turn_angle_rad;
                x += std::sin(final_yaw) * moved;
                z += std::cos(final_yaw) * moved;
                yaw = final_yaw;
            }
            setJumpHeight(config, t, y);
        } else if (config.kind == "teleport" ||
                   config.kind == "multi_segment") {
            const double tp = config.teleport_time;
            if (t < tp) {
                x = config.start_x + std::sin(config.start_yaw) * speed * t;
                z = config.start_z + std::cos(config.start_yaw) * speed * t;
                yaw = config.start_yaw;
                segment_id = 0;
            } else {
                const double ta = t - tp;
                x = config.teleport_x + std::sin(config.teleport_yaw) *
                                            speed * ta;
                z = config.teleport_z + std::cos(config.teleport_yaw) *
                                            speed * ta;
                yaw = config.teleport_yaw;
                segment_id = 1;
            }
        } else {
            x = config.start_x + std::sin(config.start_yaw) * speed * t;
            z = config.start_z + std::cos(config.start_yaw) * speed * t;
            yaw = config.start_yaw;
            setJumpHeight(config, t, y);
            segment_id = 0;
        }

        if (segment_id == previous_segment) {
            yaw = unwrapNear(yaw, previous_yaw);
        }
        previous_yaw = yaw;
        previous_segment = segment_id;

        SimPose pose;
        pose.frame_index = i;
        pose.timestamp = t;
        pose.segment_id = segment_id;
        pose.T_mc = T_mc;
        pose.T_mw = characterPose(x, y, z, yaw);
        pose.T_cw = pose.T_mw * T_mc.inverse();
        pose.valid = true;
        poses.push_back(pose);
        yaw_values.push_back(yaw);
    }

    finishPoses(poses, yaw_values, fps);
    return poses;
}

} // namespace sim
} // namespace slam
