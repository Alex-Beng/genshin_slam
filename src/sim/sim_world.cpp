#include "slam/sim/sim_world.h"
#include "slam/sim/sim_json.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>

namespace slam {
namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

uint32_t mixHash(uint32_t h) {
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    h ^= h >> 16;
    return h;
}

const std::vector<cv::Scalar>& palette() {
    static const std::vector<cv::Scalar> colors = {
        cv::Scalar(45, 55, 155),   cv::Scalar(40, 110, 175),
        cv::Scalar(45, 150, 170),  cv::Scalar(45, 135, 70),
        cv::Scalar(130, 145, 50),  cv::Scalar(165, 105, 45),
        cv::Scalar(150, 65, 135),  cv::Scalar(55, 95, 140),
        cv::Scalar(125, 140, 150), cv::Scalar(155, 160, 155),
        cv::Scalar(70, 165, 175),  cv::Scalar(185, 95, 45),
        cv::Scalar(60, 115, 150),  cv::Scalar(95, 140, 85),
        cv::Scalar(120, 80, 165),  cv::Scalar(45, 120, 125)};
    return colors;
}

cv::Scalar jitterColor(const cv::Scalar& color, cv::RNG& rng, int amount = 18) {
    cv::Scalar out = color;
    for (int i = 0; i < 3; ++i) {
        out[i] = std::clamp(out[i] + rng.uniform(-amount, amount + 1),
                            20.0, 185.0);
    }
    return out;
}

cv::Scalar scaleColor(const cv::Scalar& color, double factor) {
    cv::Scalar out;
    for (int i = 0; i < 3; ++i) {
        out[i] = std::clamp(color[i] * factor, 18.0, 188.0);
    }
    return out;
}

std::array<cv::Point, 4> boxCorners(double cx, double cz, double width,
                                    double depth, double yaw,
                                    double offset_x = 0.0,
                                    double offset_z = 0.0) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double hx = width * 0.5;
    const double hz = depth * 0.5;
    const double local[4][2] = {
        {-hx, -hz}, {hx, -hz}, {hx, hz}, {-hx, hz}};
    std::array<cv::Point, 4> corners;
    for (int i = 0; i < 4; ++i) {
        const double lx = local[i][0];
        const double lz = local[i][1];
        corners[i] = cv::Point(
            (int)std::lround(cx + offset_x + c * lx + s * lz),
            (int)std::lround(cz + offset_z - s * lx + c * lz));
    }
    return corners;
}

} // namespace

SimWorld::SimWorld(SimWorldConfig config) : config_(config) {
    generate();
}

void SimWorld::generate() {
    const int width = std::max(64, (int)std::lround(
        config_.width_m * config_.world_px_per_m));
    const int height = std::max(64, (int)std::lround(
        config_.depth_m * config_.world_px_per_m));
    world_map_.create(height, width, CV_8UC3);
    walkable_mask_.create(height, width, CV_8U);
    obstacle_mask_.create(height, width, CV_8U);
    semantic_index_.create(height, width, CV_8U);
    semantic_map_.create(height, width, CV_8UC3);
    low_texture_mask_.create(height, width, CV_8U);
    objects_.clear();

    drawBaseTerrain();
    drawRoadsAndPlaza();
    drawRepeatedTexture();
    addFineDetail();
    generateObjects();
    drawObjects();
    drawMasks();
}

cv::Point SimWorld::mapPoint(double x, double z) const {
    const cv::Point2d p = worldToMap(x, z);
    return cv::Point((int)std::lround(p.x), (int)std::lround(p.y));
}

cv::Point2d SimWorld::worldToMap(double x, double z) const {
    return cv::Point2d(
        world_map_.cols * 0.5 + x * config_.world_px_per_m,
        world_map_.rows * 0.5 + z * config_.world_px_per_m);
}

bool SimWorld::mapToWorld(const cv::Point2d& px, double& x, double& z) const {
    if (world_map_.empty() || config_.world_px_per_m <= 0.0) return false;
    x = (px.x - world_map_.cols * 0.5) / config_.world_px_per_m;
    z = (px.y - world_map_.rows * 0.5) / config_.world_px_per_m;
    return true;
}

cv::Vec3b SimWorld::sampleWorldMap(double x, double z) const {
    if (world_map_.empty()) return cv::Vec3b(72, 104, 70);
    const double w = (double)world_map_.cols;
    const double h = (double)world_map_.rows;
    double u = w * 0.5 + x * config_.world_px_per_m;
    double v = h * 0.5 + z * config_.world_px_per_m;
    u = std::fmod(u, w);
    if (u < 0.0) u += w;
    v = std::fmod(v, h);
    if (v < 0.0) v += h;

    const int x0 = (int)std::floor(u);
    const int y0 = (int)std::floor(v);
    const int x1 = (x0 + 1) % world_map_.cols;
    const int y1 = (y0 + 1) % world_map_.rows;
    const int xa = std::clamp(x0, 0, world_map_.cols - 1);
    const int ya = std::clamp(y0, 0, world_map_.rows - 1);
    const float fx = (float)(u - std::floor(u));
    const float fy = (float)(v - std::floor(v));

    const cv::Vec3b p00 = world_map_.at<cv::Vec3b>(ya, xa);
    const cv::Vec3b p10 = world_map_.at<cv::Vec3b>(ya, x1);
    const cv::Vec3b p01 = world_map_.at<cv::Vec3b>(y1, xa);
    const cv::Vec3b p11 = world_map_.at<cv::Vec3b>(y1, x1);
    cv::Vec3b out;
    for (int c = 0; c < 3; ++c) {
        const float top = p00[c] * (1.0f - fx) + p10[c] * fx;
        const float bottom = p01[c] * (1.0f - fx) + p11[c] * fx;
        out[c] = (uchar)std::clamp(top * (1.0f - fy) + bottom * fy,
                                   0.0f, 255.0f);
    }
    return out;
}

cv::Scalar SimWorld::semanticColor(int semantic_id) const {
    switch (semantic_id) {
        case 1: return cv::Scalar(95, 95, 98);
        case 2: return cv::Scalar(150, 158, 155);
        case 3: return cv::Scalar(150, 100, 70);
        case 4: return cv::Scalar(165, 110, 50);
        case 5: return cv::Scalar(55, 135, 70);
        case 6: return cv::Scalar(145, 65, 135);
        case 7: return cv::Scalar(45, 150, 175);
        case 8: return cv::Scalar(110, 115, 120);
        default: return cv::Scalar(72, 104, 70);
    }
}

int SimWorld::semanticAt(double x, double z) const {
    if (semantic_index_.empty()) return 0;
    const cv::Point2d p = worldToMap(x, z);
    const int px = (int)std::lround(p.x);
    const int py = (int)std::lround(p.y);
    if (px < 0 || py < 0 || px >= semantic_index_.cols ||
        py >= semantic_index_.rows) {
        return 0;
    }
    return (int)semantic_index_.at<uchar>(py, px);
}

bool SimWorld::isWalkable(double x, double z) const {
    if (walkable_mask_.empty()) return true;
    const cv::Point2d p = worldToMap(x, z);
    const int px = std::clamp((int)std::lround(p.x), 0,
                              walkable_mask_.cols - 1);
    const int py = std::clamp((int)std::lround(p.y), 0,
                              walkable_mask_.rows - 1);
    return walkable_mask_.at<uchar>(py, px) != 0;
}

bool SimWorld::isObstacle(double x, double z) const {
    if (obstacle_mask_.empty()) return false;
    const cv::Point2d p = worldToMap(x, z);
    const int px = std::clamp((int)std::lround(p.x), 0,
                              obstacle_mask_.cols - 1);
    const int py = std::clamp((int)std::lround(p.y), 0,
                              obstacle_mask_.rows - 1);
    return obstacle_mask_.at<uchar>(py, px) != 0;
}

bool SimWorld::isLowTexture(double x, double z) const {
    if (low_texture_mask_.empty()) return false;
    const cv::Point2d p = worldToMap(x, z);
    const int px = (int)std::lround(p.x);
    const int py = (int)std::lround(p.y);
    if (px < 0 || py < 0 || px >= low_texture_mask_.cols ||
        py >= low_texture_mask_.rows) {
        return false;
    }
    return low_texture_mask_.at<uchar>(py, px) != 0;
}

void SimWorld::setSemantic(int semantic_id,
                           const std::vector<cv::Point>& polygon) {
    if (polygon.size() < 3) return;
    const std::vector<std::vector<cv::Point>> polygons{polygon};
    cv::fillPoly(semantic_index_, polygons, cv::Scalar(semantic_id));
}

void SimWorld::drawBaseTerrain() {
    cv::RNG rng(config_.seed);
    world_map_.setTo(cv::Scalar(72, 104, 70));
    semantic_index_.setTo(0);
    low_texture_mask_.setTo(0);

    for (int i = 0; i < 280; ++i) {
        const cv::Point center(rng.uniform(0, world_map_.cols),
                               rng.uniform(0, world_map_.rows));
        const cv::Size axes(rng.uniform(18, 130), rng.uniform(14, 90));
        const double angle = rng.uniform(0.0, 180.0);
        cv::Scalar color(rng.uniform(48, 96), rng.uniform(86, 142),
                         rng.uniform(54, 112));
        cv::ellipse(world_map_, center, axes, angle, 0.0, 360.0, color, -1,
                    cv::LINE_AA);
    }

    cv::GaussianBlur(world_map_, world_map_, cv::Size(5, 5), 1.0);
}

void SimWorld::drawRoadsAndPlaza() {
    const double ppm = config_.world_px_per_m;
    const int road_line = std::max(2, (int)std::lround(0.22 * ppm));
    const cv::Scalar asphalt(66, 69, 72);
    const cv::Scalar lane(62, 156, 174);
    const cv::Scalar curb(128, 137, 135);

    auto worldRect = [&](double x0, double x1, double z0, double z1) {
        const cv::Point p0 = mapPoint(x0, z0);
        const cv::Point p1 = mapPoint(x1, z1);
        return cv::Rect(cv::Point(std::min(p0.x, p1.x),
                                  std::min(p0.y, p1.y)),
                        cv::Point(std::max(p0.x, p1.x),
                                  std::max(p0.y, p1.y))) &
               cv::Rect(0, 0, world_map_.cols, world_map_.rows);
    };
    auto fillRoad = [&](double x0, double x1, double z0, double z1) {
        const cv::Rect r = worldRect(x0, x1, z0, z1);
        if (r.empty()) return;
        cv::rectangle(world_map_, r, asphalt, -1);
        cv::rectangle(semantic_index_, r, cv::Scalar(1), -1);
    };

    const double world_half_x = config_.width_m * 0.5;
    const double world_half_z = config_.depth_m * 0.5;

    // Ring road around the central plaza.
    fillRoad(-20.0, 20.0, -20.0, -16.0);
    fillRoad(-20.0, 20.0, 16.0, 20.0);
    fillRoad(-20.0, -16.0, -20.0, 20.0);
    fillRoad(16.0, 20.0, -20.0, 20.0);

    // Four approach roads outside the ring.
    fillRoad(-2.2, 2.2, -world_half_z, -20.0);
    fillRoad(-2.2, 2.2, 20.0, world_half_z);
    fillRoad(-world_half_x, -20.0, -2.2, 2.2);
    fillRoad(20.0, world_half_x, -2.2, 2.2);

    // Curbs around the ring.
    cv::rectangle(world_map_, mapPoint(-20.0, -20.0), mapPoint(20.0, 20.0),
                  curb, road_line);
    cv::rectangle(world_map_, mapPoint(-16.0, -16.0), mapPoint(16.0, 16.0),
                  curb, road_line);

    // Central plaza.
    const int plaza_radius = (int)std::lround(15.5 * ppm);
    cv::circle(world_map_, mapPoint(0.0, 0.0), plaza_radius,
               cv::Scalar(150, 158, 155), -1, cv::LINE_AA);
    cv::circle(semantic_index_, mapPoint(0.0, 0.0), plaza_radius,
               cv::Scalar(2), -1);

    // Plaza stone tiles.
    for (int ix = -7; ix <= 7; ++ix) {
        for (int iz = -7; iz <= 7; ++iz) {
            const double cx = (ix + 0.5) * 2.0;
            const double cz = (iz + 0.5) * 2.0;
            if (std::hypot(cx, cz) > 14.35) continue;
            const cv::Rect tile = worldRect(cx - 0.94, cx + 0.94,
                                            cz - 0.94, cz + 0.94);
            if (tile.empty()) continue;
            const cv::Scalar base =
                ((ix + iz) & 1) ? cv::Scalar(162, 158, 140)
                                : cv::Scalar(139, 153, 160);
            cv::rectangle(world_map_, tile, base, -1);
            cv::rectangle(world_map_, tile, cv::Scalar(96, 108, 112),
                          std::max(1, road_line / 2));

            const uint32_t h = mixHash((uint32_t)(ix * 73856093) ^
                                       (uint32_t)(iz * 19349663) ^
                                       config_.seed);
            const cv::Scalar accent = palette()[h % palette().size()];
            if ((h >> 8) % 3 == 0) {
                cv::circle(world_map_, mapPoint(cx, cz),
                           (int)std::lround(0.55 * ppm), accent, -1,
                           cv::LINE_AA);
            } else if ((h >> 8) % 3 == 1) {
                std::vector<cv::Point> diamond{
                    mapPoint(cx, cz - 0.65), mapPoint(cx + 0.65, cz),
                    mapPoint(cx, cz + 0.65), mapPoint(cx - 0.65, cz)};
                cv::fillConvexPoly(world_map_, diamond, accent, cv::LINE_AA);
                cv::polylines(world_map_, diamond, true, cv::Scalar(35, 42, 45),
                              std::max(1, road_line / 2), cv::LINE_AA);
            } else {
                cv::rectangle(world_map_, mapPoint(cx - 0.55, cz - 0.55),
                              mapPoint(cx + 0.55, cz + 0.55), accent, -1);
                cv::rectangle(world_map_, mapPoint(cx - 0.55, cz - 0.55),
                              mapPoint(cx + 0.55, cz + 0.55),
                              cv::Scalar(35, 42, 45),
                              std::max(1, road_line / 2));
            }
        }
    }

    // Concentric rings and radial spokes.
    const cv::Scalar seam(98, 112, 116);
    for (double r : {14.9, 10.4, 6.6, 3.3}) {
        cv::circle(world_map_, mapPoint(0.0, 0.0),
                   (int)std::lround(r * ppm), seam,
                   std::max(2, (int)std::lround(0.22 * ppm)), cv::LINE_AA);
    }
    for (int i = 0; i < 12; ++i) {
        const double a = i * kPi / 6.0;
        cv::line(world_map_,
                 mapPoint(std::cos(a) * 3.3, std::sin(a) * 3.3),
                 mapPoint(std::cos(a) * 14.8, std::sin(a) * 14.8), seam,
                 std::max(1, (int)std::lround(0.16 * ppm)), cv::LINE_AA);
    }

    // Compass star at the plaza center.
    for (int i = 0; i < 8; ++i) {
        const double a0 = i * kPi / 4.0;
        const double a1 = a0 + kPi / 4.0;
        const double mid = (a0 + a1) * 0.5;
        const double r0 = (i & 1) ? 1.4 : 3.0;
        const double r1 = (i & 1) ? 3.0 : 1.4;
        std::vector<cv::Point> wedge{
            mapPoint(std::cos(a0) * 1.1, std::sin(a0) * 1.1),
            mapPoint(std::cos(a0) * r0, std::sin(a0) * r0),
            mapPoint(std::cos(mid) * r1, std::sin(mid) * r1),
            mapPoint(std::cos(a1) * r1, std::sin(a1) * r1),
            mapPoint(std::cos(a1) * 1.1, std::sin(a1) * 1.1)};
        cv::fillConvexPoly(world_map_, wedge,
                           palette()[(i * 3 + 2) % palette().size()],
                           cv::LINE_AA);
        cv::polylines(world_map_, wedge, true, cv::Scalar(35, 38, 42),
                      std::max(1, road_line / 2), cv::LINE_AA);
    }
    cv::circle(world_map_, mapPoint(0.0, 0.0),
               (int)std::lround(0.8 * ppm), cv::Scalar(40, 45, 50), -1,
               cv::LINE_AA);

    // Dashed lane markings.
    auto dashedLine = [&](double x0, double z0, double x1, double z1,
                          double dash, double gap) {
        const double dx = x1 - x0;
        const double dz = z1 - z0;
        const double len = std::hypot(dx, dz);
        if (len < 1e-6) return;
        const double ux = dx / len;
        const double uz = dz / len;
        for (double s = 0.0; s < len; s += dash + gap) {
            const double e = std::min(len, s + dash);
            cv::line(world_map_, mapPoint(x0 + ux * s, z0 + uz * s),
                     mapPoint(x0 + ux * e, z0 + uz * e), lane,
                     std::max(2, (int)std::lround(0.18 * ppm)),
                     cv::LINE_AA);
        }
    };
    dashedLine(-19.5, -18.0, 19.5, -18.0, 1.7, 1.4);
    dashedLine(-19.5, 18.0, 19.5, 18.0, 1.7, 1.4);
    dashedLine(-18.0, -19.5, -18.0, 19.5, 1.7, 1.4);
    dashedLine(18.0, -19.5, 18.0, 19.5, 1.7, 1.4);
    dashedLine(0.0, -world_half_z + 0.5, 0.0, -20.5, 1.7, 1.4);
    dashedLine(0.0, 20.5, 0.0, world_half_z - 0.5, 1.7, 1.4);
    dashedLine(-world_half_x + 0.5, 0.0, -20.5, 0.0, 1.7, 1.4);
    dashedLine(20.5, 0.0, world_half_x - 0.5, 0.0, 1.7, 1.4);

    // Crosswalks where the four radial roads meet the ring road.
    const cv::Scalar zebra(78, 167, 181);
    for (int i = 0; i < 4; ++i) {
        const cv::Rect r = worldRect(-2.1, 2.1, -19.7 + i * 0.95,
                                     -19.2 + i * 0.95);
        cv::rectangle(world_map_, r, zebra, -1);
    }
    for (int i = 0; i < 4; ++i) {
        const cv::Rect r = worldRect(-2.1, 2.1, 16.3 + i * 0.95,
                                     16.8 + i * 0.95);
        cv::rectangle(world_map_, r, zebra, -1);
    }
    for (int i = 0; i < 4; ++i) {
        const cv::Rect r = worldRect(-19.7 + i * 0.95, -19.2 + i * 0.95,
                                     -2.1, 2.1);
        cv::rectangle(world_map_, r, zebra, -1);
    }
    for (int i = 0; i < 4; ++i) {
        const cv::Rect r = worldRect(16.3 + i * 0.95, 16.8 + i * 0.95,
                                     -2.1, 2.1);
        cv::rectangle(world_map_, r, zebra, -1);
    }

    // Park footpaths from the ring road toward the world boundary.
    const cv::Scalar path_color(132, 152, 160);
    for (int sx : {-1, 1}) {
        for (int sz : {-1, 1}) {
            std::vector<cv::Point> pts;
            for (int i = 0; i <= 12; ++i) {
                const double t = i / 12.0;
                const double x = sx * (20.0 + 17.0 * t);
                const double z = sz * (20.0 + 17.0 * t +
                                       3.2 * std::sin(t * kPi * 1.5));
                pts.push_back(mapPoint(x, z));
            }
            cv::polylines(world_map_, pts, false, path_color,
                          std::max(4, (int)std::lround(1.7 * ppm)),
                          cv::LINE_AA);
            cv::polylines(semantic_index_, pts, false, cv::Scalar(1),
                          std::max(4, (int)std::lround(1.7 * ppm)));
        }
    }

    // River along the far west edge.
    std::vector<cv::Point> river_left;
    std::vector<cv::Point> river_right;
    std::vector<cv::Point> river_center;
    for (int i = 0; i <= 48; ++i) {
        const double z = -world_half_z + i * (config_.depth_m / 48.0);
        const double wiggle = 0.65 * std::sin(z * 0.36) +
                              0.25 * std::sin(z * 0.95 + 0.8);
        const double cx = -36.1 + wiggle;
        river_left.push_back(mapPoint(cx - 1.7, z));
        river_right.push_back(mapPoint(cx + 1.7, z));
        river_center.push_back(mapPoint(cx, z));
    }
    std::vector<cv::Point> river_poly = river_left;
    river_poly.insert(river_poly.end(), river_right.rbegin(),
                      river_right.rend());
    cv::fillPoly(world_map_, std::vector<std::vector<cv::Point>>{river_poly},
                 cv::Scalar(165, 112, 50), cv::LINE_AA);
    setSemantic(4, river_poly);
    cv::polylines(world_map_, river_left, false, cv::Scalar(70, 90, 70),
                  std::max(3, (int)std::lround(0.6 * ppm)), cv::LINE_AA);
    cv::polylines(world_map_, river_right, false, cv::Scalar(70, 90, 70),
                  std::max(3, (int)std::lround(0.6 * ppm)), cv::LINE_AA);
    for (int k = 0; k < 3; ++k) {
        std::vector<cv::Point> wave;
        for (size_t i = 0; i < river_center.size(); ++i) {
            cv::Point p = river_center[i];
            p.x += (int)std::lround(std::sin(i * 0.8 + k * 1.7) *
                                    (0.55 + 0.25 * k) * ppm);
            wave.push_back(p);
        }
        cv::polylines(world_map_, wave, false, cv::Scalar(188, 144, 76),
                      std::max(1, (int)std::lround(0.16 * ppm)),
                      cv::LINE_AA);
    }
}

void SimWorld::drawRepeatedTexture() {
    const double ppm = config_.world_px_per_m;
    auto worldRect = [&](double x0, double x1, double z0, double z1) {
        const cv::Point p0 = mapPoint(x0, z0);
        const cv::Point p1 = mapPoint(x1, z1);
        return cv::Rect(cv::Point(std::min(p0.x, p1.x),
                                  std::min(p0.y, p1.y)),
                        cv::Point(std::max(p0.x, p1.x),
                                  std::max(p0.y, p1.y))) &
               cv::Rect(0, 0, world_map_.cols, world_map_.rows);
    };

    if (config_.low_texture) {
        const cv::Rect patch = worldRect(-14.0, -3.0, -14.0, -3.0);
        if (!patch.empty()) {
            cv::rectangle(world_map_, patch, cv::Scalar(151, 159, 162), -1);
            cv::rectangle(semantic_index_, patch, cv::Scalar(2), -1);
            cv::rectangle(low_texture_mask_, patch, cv::Scalar(255), -1);
            for (int y = patch.y; y < patch.y + patch.height; ++y) {
                const float t = (float)(y - patch.y) /
                                std::max(1, patch.height - 1);
                for (int x = patch.x; x < patch.x + patch.width; ++x) {
                    const int delta = (int)std::lround(8.0f * (t - 0.5f));
                    cv::Vec3b& p = world_map_.at<cv::Vec3b>(y, x);
                    p[0] = (uchar)std::clamp((int)p[0] + delta, 0, 255);
                    p[1] = (uchar)std::clamp((int)p[1] + delta, 0, 255);
                    p[2] = (uchar)std::clamp((int)p[2] + delta, 0, 255);
                }
            }
        }
    }

    if (config_.repeated_texture) {
        const double x0 = 2.0;
        const double z0 = 2.0;
        const int tiles_x = 5;
        const int tiles_z = 4;
        const double tile = 2.0;
        for (int ix = 0; ix < tiles_x; ++ix) {
            for (int iz = 0; iz < tiles_z; ++iz) {
                const double cx = x0 + (ix + 0.5) * tile;
                const double cz = z0 + (iz + 0.5) * tile;
                const cv::Rect r = worldRect(cx - 0.92, cx + 0.92,
                                             cz - 0.92, cz + 0.92);
                if (r.empty()) continue;
                const cv::Scalar base =
                    ((ix + iz) & 1) ? cv::Scalar(52, 126, 148)
                                    : cv::Scalar(154, 82, 62);
                cv::rectangle(world_map_, r, base, -1);
                cv::rectangle(world_map_, r, cv::Scalar(35, 38, 42),
                              std::max(2, (int)std::lround(0.18 * ppm)));
                cv::circle(world_map_, mapPoint(cx, cz),
                           (int)std::lround(0.58 * ppm),
                           cv::Scalar(48, 150, 172), -1, cv::LINE_AA);
                cv::circle(world_map_, mapPoint(cx, cz),
                           (int)std::lround(0.26 * ppm),
                           cv::Scalar(154, 82, 62), -1, cv::LINE_AA);
                cv::line(world_map_, mapPoint(cx - 0.7, cz - 0.7),
                         mapPoint(cx + 0.7, cz + 0.7),
                         cv::Scalar(40, 150, 168),
                         std::max(2, (int)std::lround(0.16 * ppm)),
                         cv::LINE_AA);
                const cv::Rect sem = worldRect(cx - 0.95, cx + 0.95,
                                               cz - 0.95, cz + 0.95);
                cv::rectangle(semantic_index_, sem, cv::Scalar(6), -1);
            }
        }
    }
}

void SimWorld::addFineDetail() {
    cv::RNG rng(config_.seed ^ 0x9e3779b9u);
    const double ppm = config_.world_px_per_m;
    const double half_x = config_.width_m * 0.5 - 2.0;
    const double half_z = config_.depth_m * 0.5 - 2.0;

    for (int i = 0; i < 1450; ++i) {
        const double x = rng.uniform(-half_x, half_x);
        const double z = rng.uniform(-half_z, half_z);
        const cv::Point2d mp = worldToMap(x, z);
        const int px = (int)std::lround(mp.x);
        const int py = (int)std::lround(mp.y);
        if (px < 0 || py < 0 || px >= world_map_.cols ||
            py >= world_map_.rows) {
            continue;
        }
        if (low_texture_mask_.at<uchar>(py, px) != 0) continue;
        if (semantic_index_.at<uchar>(py, px) == 4) continue;

        const double size = rng.uniform(0.45, 1.25);
        const cv::Scalar color = jitterColor(
            palette()[rng.uniform(0, (int)palette().size())], rng, 16);
        const cv::Scalar outline(28, 32, 34);
        const int kind = rng.uniform(0, 4);
        if (kind == 0) {
            cv::circle(world_map_, mapPoint(x, z),
                       std::max(1, (int)std::lround(size * 0.5 * ppm)),
                       color, -1, cv::LINE_AA);
            cv::circle(world_map_, mapPoint(x, z),
                       std::max(2, (int)std::lround(size * 0.5 * ppm)),
                       outline, 1, cv::LINE_AA);
        } else if (kind == 1) {
            const cv::Rect r(
                (int)std::lround(px - size * 0.5 * ppm),
                (int)std::lround(py - size * 0.4 * ppm),
                std::max(2, (int)std::lround(size * ppm)),
                std::max(2, (int)std::lround(size * 0.8 * ppm)));
            cv::rectangle(world_map_, r, color, -1);
            cv::rectangle(world_map_, r, outline, 1);
        } else if (kind == 2) {
            const double a = rng.uniform(0.0, kPi);
            const double dx = std::cos(a) * size * 0.65;
            const double dz = std::sin(a) * size * 0.65;
            cv::line(world_map_, mapPoint(x - dx, z - dz),
                     mapPoint(x + dx, z + dz), color,
                     std::max(2, (int)std::lround(size * 0.35 * ppm)),
                     cv::LINE_AA);
            cv::line(world_map_, mapPoint(x - dx, z - dz),
                     mapPoint(x + dx, z + dz), outline, 1, cv::LINE_AA);
        } else {
            std::vector<cv::Point> tri{
                mapPoint(x, z - size * 0.55),
                mapPoint(x + size * 0.55, z + size * 0.45),
                mapPoint(x - size * 0.55, z + size * 0.45)};
            cv::fillConvexPoly(world_map_, tri, color, cv::LINE_AA);
            cv::polylines(world_map_, tri, true, outline, 1, cv::LINE_AA);
        }
    }

    for (int y = 0; y < world_map_.rows; ++y) {
        cv::Vec3b* row = world_map_.ptr<cv::Vec3b>(y);
        const uchar* low = low_texture_mask_.ptr<uchar>(y);
        for (int x = 0; x < world_map_.cols; ++x) {
            if (low[x] != 0) continue;
            const uint32_t h = mixHash((uint32_t)x * 73856093u ^
                                       (uint32_t)y * 19349663u ^
                                       config_.seed);
            const int delta = (int)(h % 19u) - 9;
            for (int c = 0; c < 3; ++c) {
                row[x][c] = (uchar)std::clamp(
                    (int)row[x][c] + (delta * 7) / 10, 0, 255);
            }
        }
    }
}

void SimWorld::generateObjects() {
    cv::RNG rng(config_.seed ^ 0x51ed270bu);
    const auto& colors = palette();
    int next_id = 1;

    auto addBox = [&](const std::string& name, const std::string& type,
                      double x, double z, double width, double height,
                      double depth, double yaw, const cv::Scalar& color,
                      int semantic_id, bool obstacle) {
        SimObject object;
        object.id = next_id++;
        object.name = name;
        object.type = type;
        object.center = Eigen::Vector3d(x, height * 0.5, z);
        object.size = Eigen::Vector3d(width, height, depth);
        object.yaw = yaw;
        object.color = color;
        object.semantic_id = semantic_id;
        object.walkable = !obstacle;
        object.obstacle = obstacle;
        objects_.push_back(object);
        return object.id;
    };

    struct BuildingSlot {
        double x;
        double z;
        bool mid;
    };
    const std::vector<BuildingSlot> buildings = {
        {-26, -30, false}, {-13, -30, false}, {0, -30, false},
        {13, -30, false},  {26, -30, false},  {-26, 30, false},
        {-13, 30, false},  {0, 30, false},    {13, 30, false},
        {26, 30, false},   {-28, -14, false}, {-28, 0, false},
        {-28, 14, false},  {28, -14, false},  {28, 0, false},
        {28, 14, false},   {23, -10, true},   {23, 10, true},
        {-23, -10, true},  {-23, 10, true},   {-10, -23, true},
        {10, -23, true},   {-10, 23, true},   {10, 23, true}};

    for (size_t i = 0; i < buildings.size(); ++i) {
        const auto& slot = buildings[i];
        const double footprint = slot.mid ? rng.uniform(5.2, 6.2)
                                          : rng.uniform(7.0, 9.4);
        const double depth = slot.mid ? rng.uniform(5.2, 6.2)
                                      : rng.uniform(6.8, 9.4);
        const double height = slot.mid ? rng.uniform(6.0, 11.5)
                                       : rng.uniform(7.0, 15.5);
        const double yaw = rng.uniform(-0.07, 0.07);
        const cv::Scalar color =
            jitterColor(colors[rng.uniform(0, (int)colors.size())], rng, 12);
        addBox("building_" + std::to_string(i), "building", slot.x, slot.z,
               footprint, height, depth, yaw, color, 3, true);
    }

    const std::vector<std::pair<double, double>> pillar_positions = {
        {12.0, 5.5},  {12.0, -5.5}, {-12.0, 5.5},  {-12.0, -5.5},
        {5.5, 12.0},  {-5.5, 12.0}, {5.5, -12.0},  {-5.5, -12.0}};
    for (const auto& p : pillar_positions) {
        if (config_.low_texture && p.first < -3.0 && p.second < -3.0) {
            continue;
        }
        addBox("pillar_" + std::to_string(next_id), "pillar", p.first,
               p.second, 0.95, 4.6, 0.95, 0.0,
               jitterColor(colors[10], rng, 10), 7, true);
    }

    const std::vector<std::pair<double, double>> planter_positions = {
        {10.5, 10.5}, {10.5, -10.5}, {-10.5, 10.5}, {-10.5, -10.5}};
    for (const auto& p : planter_positions) {
        if (config_.low_texture && p.first < -3.0 && p.second < -3.0) {
            continue;
        }
        addBox("planter_" + std::to_string(next_id), "planter", p.first,
               p.second, 2.1, 1.45, 2.1, 0.0,
               jitterColor(colors[rng.uniform(0, (int)colors.size())], rng, 12),
               7, true);
    }

    const std::vector<std::pair<double, double>> landmark_positions = {
        {13.5, 13.5}, {13.5, -13.5}, {-13.5, 13.5}, {-13.5, -13.5}};
    for (const auto& p : landmark_positions) {
        if (config_.low_texture && p.first < -3.0 && p.second < -3.0) {
            continue;
        }
        addBox("landmark_" + std::to_string(next_id), "landmark", p.first,
               p.second, 1.45, 6.3, 1.45, 0.0,
               cv::Scalar(42, 152, 176), 7, true);
    }

    auto overlaps = [&](double x, double z, double radius) {
        for (const auto& o : objects_) {
            if (o.type == "tree_trunk" || o.type == "tree_canopy") {
                continue;
            }
            const double other_radius =
                std::max(o.size.x(), o.size.z()) * 0.5;
            if (std::hypot(x - o.center.x(), z - o.center.z()) <
                radius + other_radius + 1.1) {
                return true;
            }
        }
        return false;
    };

    int tree_count = 0;
    for (int attempt = 0; attempt < 260 && tree_count < 26; ++attempt) {
        const double angle = rng.uniform(0.0, 2.0 * kPi);
        const double radius = rng.uniform(21.5, 36.5);
        const double x = std::cos(angle) * radius;
        const double z = std::sin(angle) * radius;
        if (std::abs(x) > 37.0 || std::abs(z) > 37.0) continue;
        if (x < -33.0) continue;
        if (std::abs(std::abs(x) - 18.0) < 2.8 ||
            std::abs(std::abs(z) - 18.0) < 2.8) {
            continue;
        }
        if (overlaps(x, z, 2.2)) continue;
        const double scale = rng.uniform(0.85, 1.25);
        const cv::Scalar leaf_color(
            rng.uniform(42, 68), rng.uniform(115, 155),
            rng.uniform(52, 82));
        addBox("tree_trunk_" + std::to_string(tree_count), "tree_trunk",
               x, z, 0.7 * scale, 3.2 * scale, 0.7 * scale, 0.0,
               cv::Scalar(42, 86, 122), 5, true);
        addBox("tree_canopy_" + std::to_string(tree_count), "tree_canopy",
               x, z, 3.2 * scale, 3.0 * scale, 3.2 * scale, 0.0,
               jitterColor(leaf_color, rng, 10), 5, false);
        ++tree_count;
    }

    int rock_count = 0;
    for (int attempt = 0; attempt < 180 && rock_count < 14; ++attempt) {
        const double x = rng.uniform(-32.0, 36.0);
        const double z = rng.uniform(-36.0, 36.0);
        if (std::hypot(x, z) < 21.0) continue;
        if (x < -33.0) continue;
        if (std::abs(std::abs(x) - 18.0) < 2.8 ||
            std::abs(std::abs(z) - 18.0) < 2.8) {
            continue;
        }
        if (overlaps(x, z, 1.2)) continue;
        const double size = rng.uniform(1.1, 2.2);
        addBox("rock_" + std::to_string(rock_count), "rock", x, z, size,
               size * rng.uniform(0.55, 0.9), size * rng.uniform(0.75, 1.15),
               rng.uniform(0.0, kPi),
               jitterColor(cv::Scalar(102, 110, 118), rng, 12), 8, true);
        ++rock_count;
    }
}

void SimWorld::drawObjects() {
    const int ppm = (int)std::lround(config_.world_px_per_m);
    auto worldPolygon = [&](const std::array<cv::Point, 4>& corners) {
        std::vector<cv::Point> poly(corners.begin(), corners.end());
        return poly;
    };
    auto fillWorldPoly = [&](const std::vector<cv::Point>& poly,
                             const cv::Scalar& color) {
        cv::fillConvexPoly(world_map_, poly, color, cv::LINE_AA);
    };

    for (const auto& obj : objects_) {
        const double x = obj.center.x();
        const double z = obj.center.z();
        const double w = obj.size.x();
        const double d = obj.size.z();

        if (obj.type == "building") {
            const auto shadow = boxCorners(x, z, w, d, obj.yaw, 0.8, 0.8);
            cv::fillConvexPoly(world_map_, worldPolygon(shadow),
                               cv::Scalar(46, 62, 54), cv::LINE_AA);
            const auto corners = boxCorners(x, z, w, d, obj.yaw);
            const std::vector<cv::Point> poly = worldPolygon(corners);
            const cv::Scalar roof = scaleColor(obj.color, 1.12);
            fillWorldPoly(poly, roof);
            cv::polylines(world_map_, poly, true, cv::Scalar(30, 33, 36),
                          std::max(2, ppm / 8), cv::LINE_AA);

            const auto inner =
                boxCorners(x, z, w * 0.70, d * 0.70, obj.yaw);
            const std::vector<cv::Point> inner_poly = worldPolygon(inner);
            const cv::Scalar inner_color = scaleColor(obj.color, 0.76);
            fillWorldPoly(inner_poly, inner_color);
            cv::polylines(world_map_, inner_poly, true,
                          cv::Scalar(38, 42, 46),
                          std::max(1, ppm / 14), cv::LINE_AA);

            const uint32_t h = mixHash((uint32_t)obj.id * 2654435761u ^
                                       config_.seed);
            const cv::Scalar accent = palette()[h % palette().size()];
            cv::line(world_map_, mapPoint(x - w * 0.28, z),
                     mapPoint(x + w * 0.28, z), accent,
                     std::max(2, ppm / 9), cv::LINE_AA);
            cv::circle(world_map_, mapPoint(x, z),
                       std::max(3, ppm / 9), accent, -1, cv::LINE_AA);
            if ((h >> 6) & 1) {
                cv::rectangle(world_map_, mapPoint(x - w * 0.22, z - d * 0.22),
                              mapPoint(x + w * 0.22, z + d * 0.22),
                              cv::Scalar(42, 48, 52),
                              std::max(1, ppm / 20));
            } else {
                cv::circle(world_map_, mapPoint(x, z),
                           std::max(4, ppm / 6),
                           cv::Scalar(40, 45, 48),
                           std::max(2, ppm / 14), cv::LINE_AA);
            }
        } else if (obj.type == "tree_canopy") {
            const cv::Point center = mapPoint(x, z);
            const int radius = std::max(4, (int)std::lround(
                std::max(w, d) * 0.5 * ppm));
            cv::circle(world_map_, center, radius, obj.color, -1, cv::LINE_AA);
            cv::circle(world_map_, center, radius, cv::Scalar(30, 56, 34),
                       std::max(2, ppm / 10), cv::LINE_AA);
            cv::circle(world_map_, center, std::max(2, radius / 2),
                       scaleColor(obj.color, 1.35f * 0.72f), -1, cv::LINE_AA);
            cv::circle(world_map_, center, std::max(1, radius / 7),
                       cv::Scalar(32, 62, 36), -1, cv::LINE_AA);
        } else if (obj.type == "tree_trunk") {
            cv::circle(world_map_, mapPoint(x, z),
                       std::max(2, (int)std::lround(0.35 * ppm)),
                       cv::Scalar(38, 68, 92), -1, cv::LINE_AA);
        } else if (obj.type == "rock") {
            const auto corners = boxCorners(x, z, w, d, obj.yaw);
            const std::vector<cv::Point> poly = worldPolygon(corners);
            fillWorldPoly(poly, obj.color);
            cv::polylines(world_map_, poly, true, cv::Scalar(38, 42, 46),
                          std::max(2, ppm / 10), cv::LINE_AA);
            cv::line(world_map_, mapPoint(x - w * 0.25, z - d * 0.2),
                     mapPoint(x + w * 0.2, z + d * 0.25),
                     cv::Scalar(58, 62, 66),
                     std::max(1, ppm / 16), cv::LINE_AA);
        } else {
            const auto shadow = boxCorners(x, z, w, d, obj.yaw, 0.35, 0.35);
            cv::fillConvexPoly(world_map_, worldPolygon(shadow),
                               cv::Scalar(52, 62, 58), cv::LINE_AA);
            const auto corners = boxCorners(x, z, w, d, obj.yaw);
            const std::vector<cv::Point> poly = worldPolygon(corners);
            fillWorldPoly(poly, obj.color);
            cv::polylines(world_map_, poly, true, cv::Scalar(30, 34, 38),
                          std::max(2, ppm / 12), cv::LINE_AA);
            const cv::Point center = mapPoint(x, z);
            const int r = std::max(2, (int)std::lround(
                std::max(w, d) * 0.26 * ppm));
            cv::circle(world_map_, center, r,
                       (obj.type == "planter") ? cv::Scalar(48, 132, 68)
                                               : cv::Scalar(180, 132, 54),
                       -1, cv::LINE_AA);
            cv::circle(world_map_, center, r, cv::Scalar(36, 40, 44),
                       std::max(1, ppm / 16), cv::LINE_AA);
            if (obj.type == "landmark") {
                cv::line(world_map_, mapPoint(x - w * 0.35, z),
                         mapPoint(x + w * 0.35, z),
                         cv::Scalar(42, 70, 145),
                         std::max(2, ppm / 10), cv::LINE_AA);
            }
        }
    }
}

void SimWorld::drawMasks() {
    walkable_mask_.setTo(255);
    obstacle_mask_.setTo(0);

    const double ppm = config_.world_px_per_m;
    auto fillMaskRect = [&](double x0, double x1, double z0, double z1,
                            uchar walkable, uchar obstacle) {
        const cv::Point p0 = mapPoint(x0, z0);
        const cv::Point p1 = mapPoint(x1, z1);
        cv::Rect r(cv::Point(std::min(p0.x, p1.x), std::min(p0.y, p1.y)),
                   cv::Point(std::max(p0.x, p1.x), std::max(p0.y, p1.y)));
        r &= cv::Rect(0, 0, world_map_.cols, world_map_.rows);
        if (r.empty()) return;
        cv::rectangle(walkable_mask_, r, cv::Scalar(walkable), -1);
        cv::rectangle(obstacle_mask_, r, cv::Scalar(obstacle), -1);
    };
    fillMaskRect(-38.0, -34.5, -config_.depth_m * 0.5,
                 config_.depth_m * 0.5, 0, 255);

    for (const auto& obj : objects_) {
        const auto corners = boxCorners(
            obj.center.x(), obj.center.z(), obj.size.x(), obj.size.z(),
            obj.yaw);
        const std::vector<cv::Point> poly(corners.begin(), corners.end());
        setSemantic(obj.semantic_id, poly);
        if (obj.obstacle) {
            cv::fillConvexPoly(walkable_mask_, poly, cv::Scalar(0),
                               cv::LINE_AA);
            cv::fillConvexPoly(obstacle_mask_, poly, cv::Scalar(255),
                               cv::LINE_AA);
        }
    }

    std::array<cv::Vec3b, 9> lut;
    for (int i = 0; i < 9; ++i) {
        const cv::Scalar c = semanticColor(i);
        lut[i] = cv::Vec3b((uchar)c[0], (uchar)c[1], (uchar)c[2]);
    }
    for (int y = 0; y < semantic_map_.rows; ++y) {
        const uchar* src = semantic_index_.ptr<uchar>(y);
        cv::Vec3b* dst = semantic_map_.ptr<cv::Vec3b>(y);
        for (int x = 0; x < semantic_map_.cols; ++x) {
            dst[x] = lut[std::min<int>(src[x], 8)];
        }
    }
    (void)ppm;
}

bool SimWorld::saveMaps(const std::string& map_dir, std::string* error) const {
    std::error_code ec;
    std::filesystem::create_directories(map_dir, ec);
    if (ec) {
        if (error) *error = "cannot create map directory: " + ec.message();
        return false;
    }
    const std::filesystem::path dir(map_dir);
    if (!cv::imwrite((dir / "world_map.png").string(), world_map_)) {
        if (error) *error = "cannot write world_map.png";
        return false;
    }
    const int minimap_w = std::max(64, (int)std::lround(
        config_.width_m * config_.minimap_px_per_m_at_1080p));
    const int minimap_h = std::max(64, (int)std::lround(
        config_.depth_m * config_.minimap_px_per_m_at_1080p));
    cv::Mat minimap_map;
    cv::resize(world_map_, minimap_map, cv::Size(minimap_w, minimap_h), 0.0,
               0.0, cv::INTER_AREA);
    if (!cv::imwrite((dir / "minimap_map.png").string(), minimap_map) ||
        !cv::imwrite((dir / "semantic_map.png").string(), semantic_map_) ||
        !cv::imwrite((dir / "walkable_mask.png").string(), walkable_mask_) ||
        !cv::imwrite((dir / "obstacle_mask.png").string(), obstacle_mask_)) {
        if (error) *error = "cannot write map images";
        return false;
    }

    std::ofstream out(dir / "semantic_map.json");
    if (!out) {
        if (error) *error = "cannot write semantic_map.json";
        return false;
    }
    out << "{\n  \"world\": {\"width_m\": "
        << jsonNumber(config_.width_m)
        << ", \"depth_m\": " << jsonNumber(config_.depth_m)
        << ", \"px_per_m\": " << jsonNumber(config_.world_px_per_m)
        << ", \"minimap_px_per_m_at_1080p\": "
        << jsonNumber(config_.minimap_px_per_m_at_1080p) << "},\n";
    out << "  \"classes\": [\n";
    const char* class_names[9] = {
        "grass", "road", "plaza", "building", "water",
        "vegetation", "repeated_texture", "landmark", "obstacle"};
    for (int i = 0; i < 9; ++i) {
        const cv::Scalar c = semanticColor(i);
        out << "    {\"id\": " << i << ", \"name\": \""
            << class_names[i] << "\", \"color_bgr\": ["
            << (int)c[0] << ", " << (int)c[1] << ", " << (int)c[2]
            << "]}" << (i + 1 < 9 ? "," : "") << "\n";
    }
    out << "  ],\n  \"objects\": [\n";
    for (size_t i = 0; i < objects_.size(); ++i) {
        const SimObject& o = objects_[i];
        out << "    {\"id\": " << o.id << ", \"name\": \""
            << jsonEscape(o.name) << "\", \"type\": \""
            << jsonEscape(o.type) << "\", \"position\": ["
            << jsonNumber(o.center.x()) << ", "
            << jsonNumber(o.center.y()) << ", "
            << jsonNumber(o.center.z()) << "], \"size\": ["
            << jsonNumber(o.size.x()) << ", " << jsonNumber(o.size.y())
            << ", " << jsonNumber(o.size.z()) << "], \"yaw\": "
            << jsonNumber(o.yaw) << ", \"semantic_id\": " << o.semantic_id
            << ", \"walkable\": " << (o.walkable ? "true" : "false")
            << ", \"obstacle\": " << (o.obstacle ? "true" : "false")
            << "}" << (i + 1 < objects_.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
    return true;
}

} // namespace sim
} // namespace slam
