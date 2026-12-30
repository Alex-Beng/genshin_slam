#include "slam/sim/sim_noise.h"
#include "slam/sim/ui_renderer.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <vector>

namespace slam {
namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

uint64_t splitmix64(uint64_t& state) {
    uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

uint64_t seedFor(uint64_t seed, uint64_t frame, uint64_t salt) {
    uint64_t state = seed ^ (frame * 0x9e3779b97f4a7c15ULL) ^
                     (salt * 0xbf58476d1ce4e5b9ULL);
    return splitmix64(state);
}

struct Rng {
    uint64_t state = 0;

    explicit Rng(uint64_t seed) : state(seed ? seed : 1u) {}

    uint64_t next() { return splitmix64(state); }

    double uniform() {
        return (double)(next() >> 11) * (1.0 / 9007199254740992.0);
    }

    double range(double lo, double hi) {
        return lo + (hi - lo) * uniform();
    }
};

double hashUnit(uint64_t x) {
    uint64_t state = x + 0x9e3779b97f4a7c15ULL;
    return (double)(splitmix64(state) >> 11) * (1.0 / 9007199254740992.0);
}

std::string lowerText(std::string text) {
    for (char& c : text) {
        c = (char)std::tolower((unsigned char)c);
    }
    return text;
}

} // namespace

SimNoiseConfig makeNoisePreset(NoiseLevel level, unsigned seed) {
    SimNoiseConfig config;
    config.level = level;
    config.seed = seed;
    switch (level) {
        case NoiseLevel::None:
            break;
        case NoiseLevel::Light:
            config.pixel_sigma = 2.0;
            config.blur_sigma = 0.35;
            config.jpeg_quality = 94;
            config.drop_probability = 0.0;
            config.timestamp_jitter_ms = 5.0;
            config.roi_offset_px = 1;
            config.minimap_scale_jitter = 0.01;
            config.occlusion_probability = 0.01;
            config.dynamic_ui_probability = 0.02;
            break;
        case NoiseLevel::Medium:
            config.pixel_sigma = 5.5;
            config.blur_sigma = 0.70;
            config.jpeg_quality = 82;
            config.drop_probability = 0.015;
            config.timestamp_jitter_ms = 15.0;
            config.roi_offset_px = 2;
            config.minimap_scale_jitter = 0.025;
            config.occlusion_probability = 0.04;
            config.dynamic_ui_probability = 0.06;
            break;
        case NoiseLevel::Strong:
            config.pixel_sigma = 11.0;
            config.blur_sigma = 1.15;
            config.jpeg_quality = 66;
            config.drop_probability = 0.04;
            config.timestamp_jitter_ms = 30.0;
            config.roi_offset_px = 4;
            config.minimap_scale_jitter = 0.05;
            config.occlusion_probability = 0.10;
            config.dynamic_ui_probability = 0.15;
            break;
    }
    return config;
}

bool tryParseNoiseLevel(const std::string& text, NoiseLevel& level) {
    const std::string value = lowerText(text);
    if (value == "none" || value == "off" || value == "clean" || value == "0") {
        level = NoiseLevel::None;
        return true;
    }
    if (value == "light" || value == "low" || value == "1") {
        level = NoiseLevel::Light;
        return true;
    }
    if (value == "medium" || value == "med" || value == "2") {
        level = NoiseLevel::Medium;
        return true;
    }
    if (value == "strong" || value == "high" || value == "3") {
        level = NoiseLevel::Strong;
        return true;
    }
    return false;
}

NoiseLevel parseNoiseLevel(const std::string& text) {
    NoiseLevel level = NoiseLevel::None;
    tryParseNoiseLevel(text, level);
    return level;
}

const char* noiseLevelName(NoiseLevel level) {
    switch (level) {
        case NoiseLevel::Light: return "light";
        case NoiseLevel::Medium: return "medium";
        case NoiseLevel::Strong: return "strong";
        default: return "none";
    }
}

SimNoiseModel::SimNoiseModel(SimNoiseConfig config) : config_(config) {}

FrameNoiseState SimNoiseModel::sample(
    int frame_index, double timestamp,
    const MinimapRenderConfig& minimap) const {
    FrameNoiseState state;
    Rng rng(seedFor(config_.seed, (uint64_t)frame_index, 0x51a7u));
    state.dropped = rng.uniform() < config_.drop_probability;
    state.occluded = rng.uniform() < config_.occlusion_probability;
    state.dynamic_ui = rng.uniform() < config_.dynamic_ui_probability;
    const double jitter = rng.range(-1.0, 1.0) *
                          config_.timestamp_jitter_ms * 0.001;
    state.observed_timestamp = timestamp + jitter;
    state.minimap_offset = cv::Point2f(
        (float)(rng.range(-1.0, 1.0) * config_.roi_offset_px),
        (float)(rng.range(-1.0, 1.0) * config_.roi_offset_px));
    state.minimap_scale =
        1.0 + rng.range(-1.0, 1.0) * config_.minimap_scale_jitter;

    const cv::Point2f center(
        (float)(minimap.center_frac_x * minimap.frame_width) +
            state.minimap_offset.x,
        (float)(minimap.center_frac_y * minimap.frame_height) +
            state.minimap_offset.y);
    const double radius = std::max(
        8.0, minimap.radius_frac * minimap.frame_height *
                 state.minimap_scale);

    const double occ_angle = rng.range(0.0, 2.0 * kPi);
    const double occ_fraction = rng.range(0.42, 0.78);
    state.occluder_center = cv::Point2f(
        center.x + (float)(std::cos(occ_angle) * radius * occ_fraction),
        center.y + (float)(std::sin(occ_angle) * radius * occ_fraction));
    const double occ_w = rng.range(0.28, 0.48) * radius;
    const double occ_h = rng.range(0.22, 0.42) * radius;
    state.occluder_size = cv::Size2f((float)occ_w, (float)occ_h);

    const double ui_angle = rng.range(0.0, 2.0 * kPi);
    const double ui_fraction = rng.range(0.62, 0.88);
    state.dynamic_ui_center = cv::Point2f(
        center.x + (float)(std::cos(ui_angle) * radius * ui_fraction),
        center.y + (float)(std::sin(ui_angle) * radius * ui_fraction));
    state.dynamic_ui_radius =
        (float)std::max(2.0, radius * rng.range(0.035, 0.052));
    return state;
}

void SimNoiseModel::applyNoise(cv::Mat& frame, int frame_index,
                               unsigned salt) const {
    if (frame.empty()) return;
    if (config_.blur_sigma > 0.01) {
        cv::GaussianBlur(frame, frame, cv::Size(0, 0), config_.blur_sigma);
    }
    if (config_.pixel_sigma <= 1e-6 || frame.channels() != 3 ||
        frame.depth() != CV_8U) {
        return;
    }
    Rng rng(seedFor(config_.seed, (uint64_t)frame_index, salt));
    const uint64_t chroma_seed =
        seedFor(config_.seed, (uint64_t)frame_index, salt ^ 0x6368726fu);
    const double sigma = config_.pixel_sigma;
    for (int y = 0; y < frame.rows; ++y) {
        cv::Vec3b* row = frame.ptr<cv::Vec3b>(y);
        for (int x = 0; x < frame.cols; ++x) {
            const double gaussian =
                (rng.uniform() + rng.uniform() + rng.uniform() - 1.5) *
                2.0 * sigma;
            for (int c = 0; c < 3; ++c) {
                const double chroma =
                    (hashUnit(chroma_seed ^ ((uint64_t)y << 32) ^
                              ((uint64_t)x << 8) ^ (uint64_t)c ^
                              (uint64_t)frame_index) -
                     0.5) *
                    0.35 * sigma;
                const double value = row[x][c] + gaussian * 0.85 + chroma;
                row[x][c] = (uchar)std::clamp(std::lround(value), 0L, 255L);
            }
        }
    }
}

void SimNoiseModel::applyCompression(cv::Mat& frame, int frame_index,
                                     unsigned salt) const {
    if (frame.empty() || config_.jpeg_quality >= 100) return;
    (void)frame_index;
    (void)salt;
    std::vector<uchar> encoded;
    const std::vector<int> params{
        cv::IMWRITE_JPEG_QUALITY,
        std::clamp(config_.jpeg_quality, 1, 100)};
    if (!cv::imencode(".jpg", frame, encoded, params)) return;
    cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (!decoded.empty()) frame = decoded;
}

void SimNoiseModel::drawMinimapDegradations(cv::Mat& frame,
                                            const FrameNoiseState& state,
                                            const cv::Point2f& center,
                                            float radius) const {
    if (frame.empty()) return;
    if (state.occluded && state.occluder_size.width > 1.0f &&
        state.occluder_size.height > 1.0f) {
        const cv::Point oc = cv::Point((int)std::lround(state.occluder_center.x),
                                       (int)std::lround(state.occluder_center.y));
        const cv::Size axes(
            std::max(2, (int)std::lround(state.occluder_size.width * 0.5f)),
            std::max(2, (int)std::lround(state.occluder_size.height * 0.5f)));
        cv::Rect roi(oc.x - axes.width - 2, oc.y - axes.height - 2,
                     axes.width * 2 + 4, axes.height * 2 + 4);
        roi &= cv::Rect(0, 0, frame.cols, frame.rows);
        if (!roi.empty()) {
            cv::Mat patch = frame(roi).clone();
            cv::ellipse(patch, oc - roi.tl(), axes, 18.0, 0.0, 360.0,
                        cv::Scalar(42, 47, 51), -1, cv::LINE_AA);
            cv::ellipse(patch, oc - roi.tl(), axes, 18.0, 0.0, 360.0,
                        cv::Scalar(78, 86, 90), 2, cv::LINE_AA);
            cv::addWeighted(patch, 0.82, frame(roi), 0.18, 0.0, frame(roi));
        }
    }
    if (state.dynamic_ui && state.dynamic_ui_radius > 1.0f) {
        const cv::Point p(
            (int)std::lround(state.dynamic_ui_center.x),
            (int)std::lround(state.dynamic_ui_center.y));
        const int r = std::max(2, (int)std::lround(state.dynamic_ui_radius));
        cv::circle(frame, p, r, cv::Scalar(244, 246, 242), -1, cv::LINE_AA);
        cv::circle(frame, p, r + 1, cv::Scalar(42, 45, 48), 1, cv::LINE_AA);
    }
    (void)center;
    (void)radius;
}

SimFrameImages composeNoisyFrames(
    const cv::Mat& scene_rgb,
    const cv::Mat& minimap_base,
    const SimNoiseModel& noise,
    int frame_index,
    bool blackout,
    const std::function<void(cv::Mat&)>& draw_composite_ui) {
    SimFrameImages images;
    images.scene = scene_rgb.clone();
    images.minimap = minimap_base.clone();
    noise.applyNoise(images.scene, frame_index, 1);
    noise.applyNoise(images.minimap, frame_index, 2);
    images.composite = images.minimap.clone();
    if (draw_composite_ui) draw_composite_ui(images.composite);
    if (blackout) {
        UIRenderer::applyBlackout(images.scene);
        UIRenderer::applyBlackout(images.minimap);
        UIRenderer::applyBlackout(images.composite);
    }
    noise.applyCompression(images.scene, frame_index, 1);
    noise.applyCompression(images.minimap, frame_index, 2);
    noise.applyCompression(images.composite, frame_index, 3);
    return images;
}

} // namespace sim
} // namespace slam
