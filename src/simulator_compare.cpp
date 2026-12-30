#include "slam/sim/sim_json.h"
#include "slam/sim/sim_pose.h"
#include "slam/types.h"
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <string>
#include <vector>

using namespace slam;
using namespace slam::sim;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Options {
    std::string truth;
    std::string estimate;
    std::string vo;
    std::string config;
    std::string output;
    double minimap_ppm = -1.0;
    double max_minimap_rmse_px = -1.0;
    double max_loop_error_px = -1.0;
    double max_vo_ate = -1.0;
};

bool parseDouble(const std::string& text, double& value) {
    try {
        size_t used = 0;
        const double parsed = std::stod(text, &used);
        if (used != text.size() || !std::isfinite(parsed)) return false;
        value = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

void printUsage(std::ostream& out) {
    out << "Usage:\n"
        << "  simulator_compare --truth <poses.jsonl|sim_output> [options]\n\n"
        << "Options:\n"
        << "  --estimate <trajectory.jsonl>  video_slam trajectory to compare\n"
        << "  --vo <vo_trajectory.jsonl>     vo_test trajectory to compare\n"
        << "  --config <config.json>         Simulator config (auto-detected)\n"
        << "  --minimap-px-per-m <n>         Override minimap pixels/meter\n"
        << "  --max-minimap-rmse-px <v>      Fail if raw minimap RMSE exceeds v\n"
        << "  --max-loop-error-px <v>        Fail if final/loop error exceeds v\n"
        << "  --max-vo-ate <v>               Fail if VO ATE exceeds v\n"
        << "  --output <report.json>         Write JSON report\n"
        << "  -h, --help                     Show this help\n";
}

bool parseOptions(int argc, char** argv, Options& options, bool& show_help,
                  std::string& error) {
    show_help = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto need = [&](const char* name, std::string& value) {
            if (i + 1 >= argc) {
                error = std::string(name) + " requires a value";
                return false;
            }
            value = argv[++i];
            return true;
        };
        if (arg == "-h" || arg == "--help") {
            show_help = true;
            return true;
        }
        std::string value;
        if (arg == "--truth") {
            if (!need("--truth", options.truth)) return false;
        } else if (arg == "--estimate") {
            if (!need("--estimate", options.estimate)) return false;
        } else if (arg == "--vo") {
            if (!need("--vo", options.vo)) return false;
        } else if (arg == "--config") {
            if (!need("--config", options.config)) return false;
        } else if (arg == "--output") {
            if (!need("--output", options.output)) return false;
        } else if (arg == "--minimap-px-per-m") {
            if (!need("--minimap-px-per-m", value) ||
                !parseDouble(value, options.minimap_ppm) ||
                options.minimap_ppm <= 0.0) {
                error = "--minimap-px-per-m requires a positive number";
                return false;
            }
        } else if (arg == "--max-minimap-rmse-px") {
            if (!need("--max-minimap-rmse-px", value) ||
                !parseDouble(value, options.max_minimap_rmse_px) ||
                options.max_minimap_rmse_px < 0.0) {
                error = "--max-minimap-rmse-px requires a non-negative number";
                return false;
            }
        } else if (arg == "--max-loop-error-px") {
            if (!need("--max-loop-error-px", value) ||
                !parseDouble(value, options.max_loop_error_px) ||
                options.max_loop_error_px < 0.0) {
                error = "--max-loop-error-px requires a non-negative number";
                return false;
            }
        } else if (arg == "--max-vo-ate") {
            if (!need("--max-vo-ate", value) ||
                !parseDouble(value, options.max_vo_ate) ||
                options.max_vo_ate < 0.0) {
                error = "--max-vo-ate requires a non-negative number";
                return false;
            }
        } else {
            error = "unknown option: " + arg;
            return false;
        }
    }
    if (options.truth.empty()) {
        error = "--truth is required";
        return false;
    }
    return true;
}

double wrapAngle(double angle) {
    angle = std::fmod(angle + kPi, 2.0 * kPi);
    if (angle < 0.0) angle += 2.0 * kPi;
    return angle - kPi;
}

std::string resolveTruthPath(const std::string& path) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(std::filesystem::u8path(path), ec)) {
        return path;
    }
    const std::filesystem::path base = std::filesystem::u8path(path);
    const std::filesystem::path candidates[] = {
        base / "truth" / "poses.jsonl", base / "poses.jsonl"};
    for (const auto& candidate : candidates) {
        if (std::filesystem::is_regular_file(candidate, ec)) {
            return candidate.string();
        }
    }
    return path;
}

std::string autoConfigPath(const std::string& truth_path) {
    const std::filesystem::path p = std::filesystem::u8path(truth_path);
    if (p.filename() == "poses.jsonl") {
        const auto parent = p.parent_path();
        if (parent.filename() == "truth") {
            return (parent.parent_path() / "config.json").string();
        }
        return (parent / "config.json").string();
    }
    return (p.parent_path() / "config.json").string();
}

bool parseMatrix(const JsonValue* value, SE3& T) {
    if (!value || value->type != JsonValue::Type::Array ||
        value->array.size() != 16) {
        return false;
    }
    Matrix4 M;
    for (int i = 0; i < 16; ++i) {
        const JsonValue& element = value->array[i];
        if (element.type != JsonValue::Type::Number ||
            !std::isfinite(element.number)) {
            return false;
        }
        M(i / 4, i % 4) = element.number;
    }
    const Matrix3 R = M.block<3, 3>(0, 0);
    if (std::abs(R.determinant() - 1.0) > 1e-3) return false;
    T = SE3(SO3(R), M.block<3, 1>(0, 3));
    return true;
}

struct TruthFrame {
    int frame = -1;
    double timestamp = 0.0;
    double observed_timestamp = 0.0;
    int segment_id = 0;
    bool valid = true;
    double x = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    bool has_pose = false;
    SE3 T_mw;
    SE3 T_cw;
    SE3 T_mc;
    bool has_T_mw = false;
    bool has_T_cw = false;
    bool has_T_mc = false;
};

struct EstimateFrame {
    int frame = -1;
    double timestamp = 0.0;
    int segment_id = 0;
    bool valid = true;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    int inliers = 0;
    bool has_T_cw = false;
    SE3 T_cw;
};

std::vector<TruthFrame> readTruth(const std::string& path, std::string& error) {
    std::vector<JsonValue> values;
    std::vector<TruthFrame> frames;
    if (!readJsonLines(path, values, &error)) return frames;
    for (size_t i = 0; i < values.size(); ++i) {
        const JsonValue& value = values[i];
        if (value.type != JsonValue::Type::Object) continue;
        TruthFrame frame;
        if (const JsonValue* v = value.find("frame")) {
            frame.frame = (int)std::lround(v->asNumber((double)i));
        } else if (const JsonValue* v = value.find("frame_index")) {
            frame.frame = (int)std::lround(v->asNumber((double)i));
        } else {
            frame.frame = (int)i;
        }
        if (const JsonValue* v = value.find("timestamp")) {
            frame.timestamp = v->asNumber(0.0);
        }
        frame.observed_timestamp = frame.timestamp;
        if (const JsonValue* v = value.find("observed_timestamp")) {
            if (v->type == JsonValue::Type::Number &&
                std::isfinite(v->number)) {
                frame.observed_timestamp = v->number;
            }
        }
        if (const JsonValue* v = value.find("segment_id")) {
            frame.segment_id = (int)std::lround(v->asNumber(0.0));
        }
        if (const JsonValue* v = value.find("valid")) {
            frame.valid = v->asBool(true);
        }
        frame.has_T_mw = parseMatrix(value.find("T_mw"), frame.T_mw);
        frame.has_T_cw = parseMatrix(value.find("T_cw"), frame.T_cw);
        frame.has_T_mc = parseMatrix(value.find("T_mc"), frame.T_mc);
        frame.has_pose = frame.has_T_mw;

        bool got_minimap = false;
        if (const JsonValue* mm = value.find("minimap")) {
            if (mm->type == JsonValue::Type::Object) {
                frame.x = mm->find("x") ? mm->find("x")->asNumber(0.0) : 0.0;
                frame.z = mm->find("z") ? mm->find("z")->asNumber(0.0) : 0.0;
                frame.yaw = mm->find("yaw") ? mm->find("yaw")->asNumber(0.0)
                                            : 0.0;
                got_minimap = mm->find("x") && mm->find("z") &&
                              mm->find("yaw");
            }
        }
        if (!got_minimap && frame.has_T_mw) {
            const Eigen::Vector3d t = frame.T_mw.translation();
            frame.x = t.x();
            frame.z = t.z();
            frame.yaw = yawFromSE3(frame.T_mw);
        }
        frames.push_back(frame);
    }
    return frames;
}

std::vector<EstimateFrame> readEstimate(const std::string& path,
                                        std::string& error) {
    std::vector<JsonValue> values;
    std::vector<EstimateFrame> frames;
    if (!readJsonLines(path, values, &error)) return frames;
    for (size_t i = 0; i < values.size(); ++i) {
        const JsonValue& value = values[i];
        if (value.type != JsonValue::Type::Object) continue;
        EstimateFrame frame;
        if (const JsonValue* v = value.find("frame_index")) {
            frame.frame = (int)std::lround(v->asNumber((double)i));
        } else if (const JsonValue* v = value.find("frame")) {
            frame.frame = (int)std::lround(v->asNumber((double)i));
        } else {
            frame.frame = (int)i;
        }
        if (const JsonValue* v = value.find("timestamp")) {
            frame.timestamp = v->asNumber(0.0);
        }
        if (const JsonValue* v = value.find("segment_id")) {
            frame.segment_id = (int)std::lround(v->asNumber(0.0));
        }
        if (const JsonValue* v = value.find("valid")) {
            frame.valid = v->asBool(true);
        }
        if (const JsonValue* v = value.find("x")) frame.x = v->asNumber(0.0);
        if (const JsonValue* v = value.find("y")) frame.y = v->asNumber(0.0);
        if (const JsonValue* v = value.find("z")) frame.z = v->asNumber(0.0);
        if (const JsonValue* v = value.find("yaw")) {
            frame.yaw = v->asNumber(0.0);
        }
        if (const JsonValue* v = value.find("inliers")) {
            frame.inliers = (int)std::lround(v->asNumber(0.0));
        }
        frame.has_T_cw = parseMatrix(value.find("T_cw"), frame.T_cw);
        frames.push_back(frame);
    }
    return frames;
}

struct ErrorStats {
    int count = 0;
    double rmse = 0.0;
    double max = 0.0;
    double final = 0.0;
    double yaw_rmse_deg = 0.0;
    double yaw_max_deg = 0.0;
};

bool umeyama2D(const std::vector<Eigen::Vector2d>& src,
               const std::vector<Eigen::Vector2d>& dst, double& scale,
               Eigen::Matrix2d& R, Eigen::Vector2d& t) {
    if (src.size() != dst.size() || src.size() < 2) return false;
    Eigen::Vector2d mu_s = Eigen::Vector2d::Zero();
    Eigen::Vector2d mu_d = Eigen::Vector2d::Zero();
    for (size_t i = 0; i < src.size(); ++i) {
        mu_s += src[i];
        mu_d += dst[i];
    }
    mu_s /= (double)src.size();
    mu_d /= (double)dst.size();
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    double var_s = 0.0;
    for (size_t i = 0; i < src.size(); ++i) {
        const Eigen::Vector2d a = src[i] - mu_s;
        const Eigen::Vector2d b = dst[i] - mu_d;
        cov += a * b.transpose();
        var_s += a.squaredNorm();
    }
    if (var_s < 1e-9) return false;
    Eigen::JacobiSVD<Eigen::Matrix2d> svd(
        cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2d D = Eigen::Matrix2d::Identity();
    if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0) {
        D(1, 1) = -1.0;
    }
    R = svd.matrixV() * D * svd.matrixU().transpose();
    scale = (svd.singularValues().array() * D.diagonal().array()).sum() /
            var_s;
    t = mu_d - scale * R * mu_s;
    return std::isfinite(scale) && scale > 1e-9;
}

bool umeyama3D(const std::vector<Eigen::Vector3d>& src,
               const std::vector<Eigen::Vector3d>& dst, double& scale,
               Eigen::Matrix3d& R, Eigen::Vector3d& t) {
    if (src.size() != dst.size() || src.size() < 3) return false;
    Eigen::Vector3d mu_s = Eigen::Vector3d::Zero();
    Eigen::Vector3d mu_d = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < src.size(); ++i) {
        mu_s += src[i];
        mu_d += dst[i];
    }
    mu_s /= (double)src.size();
    mu_d /= (double)dst.size();
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    double var_s = 0.0;
    for (size_t i = 0; i < src.size(); ++i) {
        const Eigen::Vector3d a = src[i] - mu_s;
        const Eigen::Vector3d b = dst[i] - mu_d;
        cov += a * b.transpose();
        var_s += a.squaredNorm();
    }
    if (var_s < 1e-9) return false;
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(
        cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
    if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0) {
        D(2, 2) = -1.0;
    }
    R = svd.matrixV() * D * svd.matrixU().transpose();
    scale = (svd.singularValues().array() * D.diagonal().array()).sum() /
            var_s;
    t = mu_d - scale * R * mu_s;
    return std::isfinite(scale) && scale > 1e-9;
}

double rotationAngle(const Matrix3& R) {
    const double cosine =
        std::clamp((R.trace() - 1.0) * 0.5, -1.0, 1.0);
    const Eigen::Vector3d skew(R(2, 1) - R(1, 2),
                               R(0, 2) - R(2, 0),
                               R(1, 0) - R(0, 1));
    return std::atan2(0.5 * skew.norm(), cosine);
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    bool show_help = false;
    std::string error;
    if (!parseOptions(argc, argv, options, show_help, error)) {
        std::cerr << "Argument error: " << error << "\n\n";
        printUsage(std::cerr);
        return 2;
    }
    if (show_help) {
        printUsage(std::cout);
        return 0;
    }

    const std::string truth_path = resolveTruthPath(options.truth);
    std::string config_path = options.config;
    if (config_path.empty()) config_path = autoConfigPath(truth_path);

    double minimap_ppm = options.minimap_ppm;
    std::string minimap_mode = "locked";
    if (minimap_ppm <= 0.0) minimap_ppm = 4.0;
    if (!config_path.empty()) {
        std::error_code ec;
        if (std::filesystem::is_regular_file(
                std::filesystem::u8path(config_path), ec)) {
            JsonValue config;
            std::string config_error;
            if (!readJsonFile(config_path, config, &config_error)) {
                std::cerr << "Config error: " << config_error << "\n";
                return 2;
            }
            if (minimap_mode == "locked") {
                const JsonValue* mm = config.find("minimap");
                if (mm && mm->find("mode")) {
                    minimap_mode = mm->find("mode")->asString("locked");
                }
            }
            if (options.minimap_ppm <= 0.0) {
                double value = 0.0;
                const JsonValue* mm = config.find("minimap");
                if (mm && mm->find("effective_px_per_m")) {
                    value = mm->find("effective_px_per_m")->asNumber(0.0);
                }
                if (value <= 0.0 && mm && mm->find("px_per_m_at_1080p")) {
                    const double base =
                        mm->find("px_per_m_at_1080p")->asNumber(4.0);
                    double height = 1080.0;
                    if (const JsonValue* h = config.find("height")) {
                        height = h->asNumber(1080.0);
                    }
                    value = base * height / 1080.0;
                }
                if (value > 0.0) minimap_ppm = value;
            }
        }
    }

    std::vector<TruthFrame> truth =
        readTruth(truth_path, error);
    if (!error.empty()) {
        std::cerr << "Truth error: " << error << "\n";
        return 2;
    }
    if (truth.empty()) {
        std::cerr << "No truth frames in " << truth_path << "\n";
        return 2;
    }

    // Truth contract check: T_mw == T_cw * T_mc.
    double contract_translation = 0.0;
    double contract_rotation = 0.0;
    for (const TruthFrame& frame : truth) {
        if (!frame.has_T_mw || !frame.has_T_cw || !frame.has_T_mc) continue;
        const SE3 product = frame.T_cw * frame.T_mc;
        contract_translation =
            std::max(contract_translation,
                     (frame.T_mw.translation() -
                      product.translation()).norm());
        contract_rotation = std::max(
            contract_rotation,
            rotationAngle(frame.T_mw.rotationMatrix().transpose() *
                          product.rotationMatrix()));
    }

    ErrorStats raw_stats;
    ErrorStats aligned_stats;
    double aligned_scale = 1.0;
    double aligned_yaw_offset_deg = 0.0;
    double loop_closure_error_px = 0.0;
    double max_timestamp_diff = 0.0;
    int matched_frames = 0;
    int truth_valid_frames = 0;
    for (const TruthFrame& frame : truth) {
        if (frame.valid) ++truth_valid_frames;
    }
    int estimate_frames = 0;
    int estimate_valid_frames = 0;
    bool has_minimap_compare = false;
    double minimap_yaw_rmse_deg = 0.0;
    double minimap_yaw_max_deg = 0.0;

    if (!options.estimate.empty()) {
        std::vector<EstimateFrame> estimate =
            readEstimate(options.estimate, error);
        if (!error.empty()) {
            std::cerr << "Estimate error: " << error << "\n";
            return 2;
        }
        estimate_frames = (int)estimate.size();
        std::map<int, size_t> truth_by_frame;
        for (size_t i = 0; i < truth.size(); ++i) {
            truth_by_frame[truth[i].frame] = i;
        }
        struct Pair {
            const TruthFrame* truth;
            const EstimateFrame* estimate;
        };
        std::vector<Pair> pairs;
        for (const EstimateFrame& est : estimate) {
            if (!est.valid) continue;
            ++estimate_valid_frames;
            auto it = truth_by_frame.find(est.frame);
            if (it == truth_by_frame.end()) continue;
            const TruthFrame& tr = truth[it->second];
            if (!tr.valid) continue;
            pairs.push_back(Pair{&tr, &est});
            max_timestamp_diff =
                std::max(max_timestamp_diff,
                         std::abs(tr.observed_timestamp - est.timestamp));
        }
        matched_frames = (int)pairs.size();
        if (pairs.size() >= 2) {
            has_minimap_compare = true;
            const TruthFrame& anchor = *pairs.front().truth;
            std::vector<double> raw_sq;
            std::vector<double> yaw_sq;
            double raw_max = 0.0;
            double raw_final = 0.0;
            double yaw_max = 0.0;
            std::vector<Eigen::Vector2d> src;
            std::vector<Eigen::Vector2d> dst;
            std::vector<double> expected_yaw;
            std::vector<double> estimate_yaw;
            src.reserve(pairs.size());
            dst.reserve(pairs.size());
            for (const Pair& pair : pairs) {
                const TruthFrame& tr = *pair.truth;
                const EstimateFrame& est = *pair.estimate;
                const double exp_x = (tr.x - anchor.x) * minimap_ppm;
                const double exp_z = (tr.z - anchor.z) * minimap_ppm;
                const double exp_yaw =
                    minimap_mode == "follow"
                        ? wrapAngle(tr.yaw - anchor.yaw)
                        : wrapAngle(tr.yaw);
                const double dx = est.x - exp_x;
                const double dz = est.z - exp_z;
                const double dist = std::hypot(dx, dz);
                raw_max = std::max(raw_max, dist);
                raw_final = dist;
                raw_sq.push_back(dist * dist);
                const double yaw_error =
                    wrapAngle(est.yaw - exp_yaw) * 180.0 / kPi;
                yaw_max = std::max(yaw_max, std::abs(yaw_error));
                yaw_sq.push_back(yaw_error * yaw_error);
                src.emplace_back(est.x, est.z);
                dst.emplace_back(exp_x, exp_z);
                expected_yaw.push_back(exp_yaw);
                estimate_yaw.push_back(est.yaw);
            }
            raw_stats.count = (int)pairs.size();
            raw_stats.rmse =
                std::sqrt(std::accumulate(raw_sq.begin(), raw_sq.end(), 0.0) /
                          (double)raw_sq.size());
            raw_stats.max = raw_max;
            raw_stats.final = raw_final;
            raw_stats.yaw_rmse_deg =
                std::sqrt(std::accumulate(yaw_sq.begin(), yaw_sq.end(), 0.0) /
                          (double)yaw_sq.size());
            raw_stats.yaw_max_deg = yaw_max;

            Eigen::Matrix2d R = Eigen::Matrix2d::Identity();
            Eigen::Vector2d t = Eigen::Vector2d::Zero();
            if (umeyama2D(src, dst, aligned_scale, R, t)) {
                const double yaw_offset =
                    std::atan2(R(1, 0), R(0, 0));
                aligned_yaw_offset_deg = yaw_offset * 180.0 / kPi;
                std::vector<double> aligned_sq;
                std::vector<double> aligned_yaw_sq;
                double aligned_max = 0.0;
                double aligned_final = 0.0;
                double aligned_yaw_max = 0.0;
                for (size_t i = 0; i < src.size(); ++i) {
                    const Eigen::Vector2d p = aligned_scale * R * src[i] + t;
                    const double dist = (p - dst[i]).norm();
                    aligned_max = std::max(aligned_max, dist);
                    aligned_final = dist;
                    aligned_sq.push_back(dist * dist);
                    const double aligned_yaw =
                        wrapAngle(estimate_yaw[i] + yaw_offset -
                                  expected_yaw[i]) *
                        180.0 / kPi;
                    aligned_yaw_max =
                        std::max(aligned_yaw_max, std::abs(aligned_yaw));
                    aligned_yaw_sq.push_back(aligned_yaw * aligned_yaw);
                }
                aligned_stats.count = (int)src.size();
                aligned_stats.rmse = std::sqrt(
                    std::accumulate(aligned_sq.begin(), aligned_sq.end(), 0.0) /
                    (double)aligned_sq.size());
                aligned_stats.max = aligned_max;
                aligned_stats.final = aligned_final;
                aligned_stats.yaw_rmse_deg = std::sqrt(
                    std::accumulate(aligned_yaw_sq.begin(),
                                    aligned_yaw_sq.end(), 0.0) /
                    (double)aligned_yaw_sq.size());
                aligned_stats.yaw_max_deg = aligned_yaw_max;
            }
            const EstimateFrame& last_est = *pairs.back().estimate;
            const TruthFrame& last_truth = *pairs.back().truth;
            const double exp_last_x =
                (last_truth.x - anchor.x) * minimap_ppm;
            const double exp_last_z =
                (last_truth.z - anchor.z) * minimap_ppm;
            loop_closure_error_px =
                std::hypot(last_est.x - exp_last_x,
                           last_est.z - exp_last_z);
            minimap_yaw_rmse_deg = raw_stats.yaw_rmse_deg;
            minimap_yaw_max_deg = raw_stats.yaw_max_deg;
        }
    }

    // Optional VO evaluation.
    bool has_vo = false;
    int vo_frames = 0;
    int vo_matched = 0;
    double vo_ate = 0.0;
    double vo_ate_max = 0.0;
    double vo_scale = 1.0;
    double vo_yaw_rmse_deg = 0.0;
    double vo_inlier_mean = 0.0;
    if (!options.vo.empty()) {
        std::vector<EstimateFrame> vo = readEstimate(options.vo, error);
        if (!error.empty()) {
            std::cerr << "VO error: " << error << "\n";
            return 2;
        }
        vo_frames = (int)vo.size();
        std::map<int, size_t> truth_by_frame;
        for (size_t i = 0; i < truth.size(); ++i) {
            truth_by_frame[truth[i].frame] = i;
        }
        struct VoPair {
            const TruthFrame* truth;
            const EstimateFrame* vo;
        };
        std::vector<VoPair> pairs;
        double inlier_sum = 0.0;
        for (const EstimateFrame& est : vo) {
            if (!est.valid) continue;
            auto it = truth_by_frame.find(est.frame);
            if (it == truth_by_frame.end()) continue;
            const TruthFrame& tr = truth[it->second];
            if (!tr.valid || !tr.has_T_cw) continue;
            pairs.push_back(VoPair{&tr, &est});
            inlier_sum += est.inliers;
        }
        vo_matched = (int)pairs.size();
        if (pairs.size() >= 3) {
            has_vo = true;
            std::vector<Eigen::Vector3d> src;
            std::vector<Eigen::Vector3d> dst;
            std::vector<double> yaw_diff;
            for (const VoPair& pair : pairs) {
                const Eigen::Vector3d truth_p =
                    pair.truth->T_cw.translation();
                const Eigen::Vector3d vo_p(
                    pair.vo->x, pair.vo->y, pair.vo->z);
                src.push_back(vo_p);
                dst.push_back(truth_p);
                const double truth_yaw = yawFromSE3(pair.truth->T_cw);
                yaw_diff.push_back(wrapAngle(pair.vo->yaw - truth_yaw));
            }
            Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
            Eigen::Vector3d t = Eigen::Vector3d::Zero();
            if (umeyama3D(src, dst, vo_scale, R, t)) {
                std::vector<double> sq;
                double max_dist = 0.0;
                for (size_t i = 0; i < src.size(); ++i) {
                    const Eigen::Vector3d p = vo_scale * R * src[i] + t;
                    const double dist = (p - dst[i]).norm();
                    max_dist = std::max(max_dist, dist);
                    sq.push_back(dist * dist);
                }
                vo_ate = std::sqrt(
                    std::accumulate(sq.begin(), sq.end(), 0.0) /
                    (double)sq.size());
                vo_ate_max = max_dist;
            }
            // Relative yaw error after removing a constant frame offset.
            std::vector<double> rel_yaw;
            const double yaw0 = yaw_diff.front();
            for (double value : yaw_diff) {
                rel_yaw.push_back(wrapAngle(value - yaw0));
            }
            std::vector<double> yaw_sq;
            for (double value : rel_yaw) {
                yaw_sq.push_back(value * value);
            }
            vo_yaw_rmse_deg =
                std::sqrt(std::accumulate(yaw_sq.begin(), yaw_sq.end(), 0.0) /
                          (double)yaw_sq.size()) *
                180.0 / kPi;
            vo_inlier_mean =
                inlier_sum / std::max(1, vo_matched);
        }
    }

    const double valid_ratio =
        truth_valid_frames > 0
            ? (double)matched_frames / (double)truth_valid_frames
            : 0.0;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Truth: " << truth_path << " (frames=" << truth.size()
              << ", valid=" << truth_valid_frames << ")\n";
    std::cout << "Truth contract max error: translation="
              << contract_translation
              << " m, rotation=" << contract_rotation * 180.0 / kPi
              << " deg\n";
    if (has_minimap_compare) {
        std::cout << "Minimap compare: mode=" << minimap_mode
                  << ", ppm=" << minimap_ppm
                  << ", matched=" << matched_frames
                  << ", estimate_valid=" << estimate_valid_frames << "/"
                  << estimate_frames << ", valid_ratio=" << valid_ratio
                  << "\n";
        std::cout << "  raw: rmse=" << raw_stats.rmse
                  << " px, max=" << raw_stats.max
                  << " px, final=" << raw_stats.final
                  << " px, yaw_rmse=" << raw_stats.yaw_rmse_deg
                  << " deg, yaw_max=" << raw_stats.yaw_max_deg << " deg\n";
        std::cout << "  similarity aligned: rmse=" << aligned_stats.rmse
                  << " px, max=" << aligned_stats.max
                  << " px, final=" << aligned_stats.final
                  << " px, scale=" << aligned_scale
                  << ", yaw_rmse=" << aligned_stats.yaw_rmse_deg
                  << " deg\n";
        std::cout << "  loop/final error=" << loop_closure_error_px
                  << " px, max timestamp diff=" << max_timestamp_diff
                  << " s\n";
    } else {
        std::cout << "Minimap compare: not run (provide --estimate)\n";
    }
    if (has_vo) {
        std::cout << "VO compare: matched=" << vo_matched << "/" << vo_frames
                  << ", scale=" << vo_scale
                  << ", ATE rmse=" << vo_ate
                  << ", max=" << vo_ate_max
                  << ", yaw_rmse=" << vo_yaw_rmse_deg
                  << " deg, mean_inliers=" << vo_inlier_mean << "\n";
    } else if (!options.vo.empty()) {
        std::cout << "VO compare: not enough matched frames\n";
    }

    bool threshold_failed = false;
    if (options.max_minimap_rmse_px >= 0.0 &&
        (!has_minimap_compare ||
         raw_stats.rmse > options.max_minimap_rmse_px)) {
        threshold_failed = true;
    }
    if (options.max_loop_error_px >= 0.0 &&
        (!has_minimap_compare ||
         loop_closure_error_px > options.max_loop_error_px)) {
        threshold_failed = true;
    }
    if (options.max_vo_ate >= 0.0 &&
        (!has_vo || vo_ate > options.max_vo_ate)) {
        threshold_failed = true;
    }

    if (!options.output.empty()) {
        std::ofstream out(options.output, std::ios::out | std::ios::trunc);
        if (!out) {
            std::cerr << "Cannot write report: " << options.output << "\n";
            return 2;
        }
        out << "{\n"
            << "  \"truth\": \"" << jsonEscape(truth_path) << "\",\n"
            << "  \"truth_frames\": " << truth.size() << ",\n"
            << "  \"truth_valid_frames\": " << truth_valid_frames << ",\n"
            << "  \"estimate\": \"" << jsonEscape(options.estimate) << "\",\n"
            << "  \"estimate_frames\": " << estimate_frames << ",\n"
            << "  \"matched_frames\": " << matched_frames << ",\n"
            << "  \"valid_ratio\": " << jsonNumber(valid_ratio, 9) << ",\n"
            << "  \"truth_contract\": {\"max_translation_error\": "
            << jsonNumber(contract_translation, 12)
            << ", \"max_rotation_error_deg\": "
            << jsonNumber(contract_rotation * 180.0 / kPi, 12) << "},\n"
            << "  \"minimap\": {\n"
            << "    \"pixels_per_meter\": " << jsonNumber(minimap_ppm, 9)
            << ",\n"
            << "    \"mode\": \"" << jsonEscape(minimap_mode) << "\",\n"
            << "    \"raw_rmse_px\": " << jsonNumber(raw_stats.rmse, 9)
            << ",\n"
            << "    \"raw_max_px\": " << jsonNumber(raw_stats.max, 9)
            << ",\n"
            << "    \"raw_final_px\": " << jsonNumber(raw_stats.final, 9)
            << ",\n"
            << "    \"raw_yaw_rmse_deg\": "
            << jsonNumber(minimap_yaw_rmse_deg, 9) << ",\n"
            << "    \"raw_yaw_max_deg\": "
            << jsonNumber(minimap_yaw_max_deg, 9) << ",\n"
            << "    \"aligned_rmse_px\": "
            << jsonNumber(aligned_stats.rmse, 9) << ",\n"
            << "    \"aligned_max_px\": "
            << jsonNumber(aligned_stats.max, 9) << ",\n"
            << "    \"aligned_final_px\": "
            << jsonNumber(aligned_stats.final, 9) << ",\n"
            << "    \"aligned_scale\": " << jsonNumber(aligned_scale, 9)
            << ",\n"
            << "    \"aligned_yaw_offset_deg\": "
            << jsonNumber(aligned_yaw_offset_deg, 9) << ",\n"
            << "    \"aligned_yaw_rmse_deg\": "
            << jsonNumber(aligned_stats.yaw_rmse_deg, 9) << ",\n"
            << "    \"loop_closure_error_px\": "
            << jsonNumber(loop_closure_error_px, 9) << ",\n"
            << "    \"max_timestamp_diff_s\": "
            << jsonNumber(max_timestamp_diff, 9) << "\n"
            << "  },\n"
            << "  \"vo\": {\n"
            << "    \"available\": " << (has_vo ? "true" : "false") << ",\n"
            << "    \"matched_frames\": " << vo_matched << ",\n"
            << "    \"scale\": " << jsonNumber(vo_scale, 9) << ",\n"
            << "    \"ate_rmse\": " << jsonNumber(vo_ate, 9) << ",\n"
            << "    \"ate_max\": " << jsonNumber(vo_ate_max, 9) << ",\n"
            << "    \"yaw_rmse_deg\": " << jsonNumber(vo_yaw_rmse_deg, 9)
            << ",\n"
            << "    \"mean_inliers\": " << jsonNumber(vo_inlier_mean, 9)
            << "\n"
            << "  },\n"
            << "  \"thresholds_failed\": "
            << (threshold_failed ? "true" : "false") << "\n"
            << "}\n";
    }
    return threshold_failed ? 1 : 0;
}
