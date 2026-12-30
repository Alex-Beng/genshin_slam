#include "slam/sim/camera_renderer.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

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

double hash01(int a, int b, int c) {
    const uint32_t h = mixHash((uint32_t)a * 73856093u ^
                               (uint32_t)b * 19349663u ^
                               (uint32_t)c * 83492791u);
    return (double)(h & 0x00ffffffu) / 16777215.0;
}

double fract(double value) {
    return value - std::floor(value);
}

uchar clampByte(double value) {
    return (uchar)std::clamp(std::lround(value), 0L, 255L);
}

cv::Vec3b scaleColor(const cv::Vec3b& color, double factor) {
    return cv::Vec3b(clampByte(color[0] * factor),
                     clampByte(color[1] * factor),
                     clampByte(color[2] * factor));
}

cv::Vec3b blendColor(const cv::Vec3b& a, const cv::Vec3b& b, double t) {
    t = std::clamp(t, 0.0, 1.0);
    return cv::Vec3b(
        clampByte(a[0] * (1.0 - t) + b[0] * t),
        clampByte(a[1] * (1.0 - t) + b[1] * t),
        clampByte(a[2] * (1.0 - t) + b[2] * t));
}

cv::Vec3b scalarToVec(const cv::Scalar& c) {
    return cv::Vec3b((uchar)c[0], (uchar)c[1], (uchar)c[2]);
}

cv::Vec3b faceAlbedo(const SimObject& obj, int face, double s, double t,
                     const Eigen::Vector3d& world_pos) {
    const cv::Vec3b base((uchar)obj.color[0], (uchar)obj.color[1],
                         (uchar)obj.color[2]);
    const double grain =
        (hash01((int)std::floor(world_pos.x() * 7.0),
                (int)std::floor(world_pos.y() * 7.0),
                (int)std::floor(world_pos.z() * 7.0)) -
         0.5) * 22.0;

    if (obj.type == "building") {
        if (face == 4) {
            cv::Vec3b roof = scaleColor(base, 0.80);
            const double gx = fract(s / 1.25);
            const double gz = fract(t / 1.25);
            if (gx < 0.06 || gx > 0.94 || gz < 0.06 || gz > 0.94) {
                roof = scaleColor(roof, 0.62);
            }
            const int cell_x = (int)std::floor(s / 2.5);
            const int cell_z = (int)std::floor(t / 2.5);
            const double h = hash01(obj.id, cell_x, cell_z);
            if (h > 0.72) {
                const cv::Vec3b accent = scaleColor(base, 1.55);
                roof = blendColor(roof, accent, 0.65);
            } else if (h < 0.16) {
                roof = scaleColor(roof, 0.60);
            }
            return scaleColor(roof, 1.0 + grain / 180.0);
        }

        constexpr double bay = 2.15;
        constexpr double floor_h = 2.95;
        const int bay_i = (int)std::floor(s / bay);
        const int floor_i = (int)std::floor(t / floor_h);
        const double u = fract(s / bay);
        const double v = fract(t / floor_h);
        cv::Vec3b color = scaleColor(base, 0.92);
        if (u < 0.05 || u > 0.95 || v < 0.08 || v > 0.94) {
            color = scaleColor(base, 0.56);
        } else if (u > 0.20 && u < 0.80 && v > 0.22 && v < 0.78) {
            const double h = hash01(obj.id + face * 17, bay_i, floor_i);
            if (h > 0.74) {
                color = cv::Vec3b(72, 178, 208);
            } else {
                color = cv::Vec3b(78, 54, 36);
            }
            if (v > 0.68 && u < 0.30) {
                color = blendColor(color, cv::Vec3b(190, 190, 182), 0.55);
            }
        }
        if (floor_i == 0) color = scaleColor(color, 0.75);
        return scaleColor(color, 1.0 + grain / 180.0);
    }

    if (obj.type == "landmark" || obj.type == "pillar") {
        cv::Vec3b color = base;
        const double band = fract(t / 1.35);
        if (band < 0.28) {
            color = scaleColor(base, 0.58);
        } else if (band > 0.72) {
            color = cv::Vec3b(198, 153, 55);
        }
        const double diamond =
            std::abs(fract((s + t) / 1.5) - 0.5) +
            std::abs(fract((s - t) / 1.5) - 0.5);
        if (diamond < 0.35) {
            color = cv::Vec3b(48, 174, 190);
        }
        return scaleColor(color, 1.0 + grain / 160.0);
    }

    if (obj.type == "tree_canopy") {
        cv::Vec3b color = base;
        const double h = hash01((int)(s * 3.0) + obj.id * 5,
                                (int)(t * 3.0), face);
        color = scaleColor(color, 0.72 + 0.62 * h);
        if (fract(s / 1.1) < 0.12 || fract(t / 1.3) < 0.10) {
            color = scaleColor(color, 0.64);
        }
        return scaleColor(color, 1.0 + grain / 150.0);
    }

    if (obj.type == "tree_trunk") {
        cv::Vec3b color = base;
        if (fract(s / 0.38) < 0.24) color = scaleColor(color, 0.60);
        return scaleColor(color, 1.0 + grain / 140.0);
    }

    if (obj.type == "rock") {
        cv::Vec3b color = base;
        const double crack = std::abs(
            fract((s * 0.9 + t * 0.7 + obj.id * 0.37) / 1.7) - 0.5);
        if (crack < 0.035) color = scaleColor(color, 0.48);
        return scaleColor(color, 1.0 + grain / 130.0);
    }

    if (obj.type == "planter") {
        cv::Vec3b color = base;
        if (t < obj.size.y() * 0.55) {
            color = scaleColor(base, 0.70);
        } else {
            const double h = hash01((int)(s * 4.0), (int)(t * 4.0), obj.id);
            color = cv::Vec3b(clampByte(42 + 24 * h),
                              clampByte(118 + 38 * h),
                              clampByte(56 + 20 * h));
        }
        return scaleColor(color, 1.0 + grain / 170.0);
    }

    cv::Vec3b color = base;
    if (fract(s / 1.1) < 0.08 || fract(t / 0.9) < 0.08) {
        color = scaleColor(color, 0.62);
    }
    return scaleColor(color, 1.0 + grain / 170.0);
}

struct ClipVertex {
    Eigen::Vector3d world;
    Eigen::Vector3d cam;
    double s = 0.0;
    double t = 0.0;
};

ClipVertex lerpVertex(const ClipVertex& a, const ClipVertex& b, double alpha) {
    ClipVertex out;
    out.world = a.world * (1.0 - alpha) + b.world * alpha;
    out.cam = a.cam * (1.0 - alpha) + b.cam * alpha;
    out.s = a.s * (1.0 - alpha) + b.s * alpha;
    out.t = a.t * (1.0 - alpha) + b.t * alpha;
    return out;
}

std::vector<ClipVertex> clipNearPlane(const std::vector<ClipVertex>& polygon,
                                      double near_plane) {
    std::vector<ClipVertex> out;
    if (polygon.empty()) return out;
    out.reserve(polygon.size() + 2);
    for (size_t i = 0; i < polygon.size(); ++i) {
        const ClipVertex& a = polygon[i];
        const ClipVertex& b = polygon[(i + 1) % polygon.size()];
        const bool in_a = a.cam.z() >= near_plane;
        const bool in_b = b.cam.z() >= near_plane;
        if (in_a) out.push_back(a);
        if (in_a != in_b) {
            const double denom = b.cam.z() - a.cam.z();
            const double alpha =
                std::abs(denom) > 1e-9
                    ? (near_plane - a.cam.z()) / denom
                    : 0.0;
            out.push_back(lerpVertex(a, b, std::clamp(alpha, 0.0, 1.0)));
        }
    }
    return out;
}

struct ScreenVertex {
    double x = 0.0;
    double y = 0.0;
    double inv_z = 0.0;
    double s = 0.0;
    double t = 0.0;
    Eigen::Vector3d world;
};

} // namespace

Camera3DRenderer::Camera3DRenderer(SimCameraRenderConfig config)
    : config_(config) {
    buildRays();
}

void Camera3DRenderer::buildRays() {
    const int width = std::max(1, config_.width);
    const int height = std::max(1, config_.height);
    rays_.resize((size_t)width * height);
    const double inv_fx = 1.0 / std::max(1e-6, config_.fx);
    const double inv_fy = 1.0 / std::max(1e-6, config_.fy);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            Ray& ray = rays_[(size_t)y * width + x];
            ray.x = (float)((x + 0.5 - config_.cx) * inv_fx);
            ray.y = (float)((y + 0.5 - config_.cy) * inv_fy);
            ray.z = 1.0f;
        }
    }
}

bool Camera3DRenderer::render(const SimWorld& world, const SimPose& pose,
                              CameraRender& out) const {
    const int width = config_.width;
    const int height = config_.height;
    if (width <= 0 || height <= 0 || world.worldMap().empty()) return false;
    if ((int)rays_.size() != width * height) return false;

    out.rgb.create(height, width, CV_8UC3);
    out.depth.create(height, width, CV_32FC1);
    out.depth.setTo(cv::Scalar(0.0));
    cv::Mat zbuf(height, width, CV_32FC1);
    zbuf.setTo(cv::Scalar(config_.far_plane));
    if (config_.render_semantic) {
        out.semantic.create(height, width, CV_8UC3);
    } else {
        out.semantic.release();
    }

    const Matrix3 R_wc = pose.T_cw.rotationMatrix();
    const Eigen::Vector3d camera = pose.T_cw.translation();
    const Eigen::Vector3d camera_up = R_wc * Eigen::Vector3d(0.0, -1.0, 0.0);
    (void)camera_up;
    const Matrix3 R_cw = R_wc.transpose();
    const Eigen::Vector3d light_dir =
        Eigen::Vector3d(0.35, 0.85, -0.25).normalized();
    const cv::Vec3b fog_color(198, 208, 214);
    const cv::Vec3b sky_top(205, 160, 115);
    const cv::Vec3b sky_horizon(205, 216, 226);

    for (int y = 0; y < height; ++y) {
        cv::Vec3b* rgb_row = out.rgb.ptr<cv::Vec3b>(y);
        float* depth_row = out.depth.ptr<float>(y);
        float* zbuf_row = zbuf.ptr<float>(y);
        cv::Vec3b* sem_row =
            config_.render_semantic ? out.semantic.ptr<cv::Vec3b>(y) : nullptr;
        const double sky_t = (double)y / std::max(1, height - 1);
        const cv::Vec3b sky = blendColor(sky_top, sky_horizon, sky_t);
        for (int x = 0; x < width; ++x) {
            const Ray& ray = rays_[(size_t)y * width + x];
            const Eigen::Vector3d dir_world =
                R_wc * Eigen::Vector3d(ray.x, ray.y, ray.z);
            if (dir_world.y() < -1e-5 && camera.y() > 0.0) {
                const double dist = -camera.y() / dir_world.y();
                if (dist > 0.0 && dist < config_.far_plane) {
                    const double wx = camera.x() + dist * dir_world.x();
                    const double wz = camera.z() + dist * dir_world.z();
                    cv::Vec3b color = world.sampleWorldMap(wx, wz);
                    if (!world.config().low_texture ||
                        !world.isLowTexture(wx, wz)) {
                        const double gx = std::abs(fract(wx * 0.5) - 0.5);
                        const double gz = std::abs(fract(wz * 0.5) - 0.5);
                        if (gx > 0.485 || gz > 0.485) {
                            color = scaleColor(color, 0.72);
                        }
                        const double h = hash01(
                            (int)std::floor(wx * 16.0),
                            (int)std::floor(wz * 16.0), 17);
                        color = scaleColor(color, 0.88 + 0.24 * h);
                    }
                    const double fog = std::clamp(
                        (dist - config_.fog_start) /
                            std::max(1e-3, config_.fog_end -
                                               config_.fog_start),
                        0.0, 0.76);
                    color = blendColor(color, fog_color, fog);
                    rgb_row[x] = color;
                    depth_row[x] = (float)dist;
                    zbuf_row[x] = (float)dist;
                    if (sem_row) {
                        const int semantic = world.semanticAt(wx, wz);
                        sem_row[x] =
                            scalarToVec(world.semanticColor(semantic));
                    }
                    continue;
                }
            }
            rgb_row[x] = sky;
            depth_row[x] = 0.0f;
            zbuf_row[x] = (float)config_.far_plane;
            if (sem_row) sem_row[x] = cv::Vec3b(226, 196, 150);
        }
    }

    auto rasterizeTriangle = [&](const ScreenVertex& a, const ScreenVertex& b,
                                 const ScreenVertex& c, const SimObject& obj,
                                 int face, double shade) {
        const double area =
            (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
        if (std::abs(area) < 1e-8) return;
        const double inv_area = 1.0 / area;
        const int min_x = std::max(
            0, (int)std::floor(std::min({a.x, b.x, c.x})));
        const int max_x = std::min(
            width - 1, (int)std::ceil(std::max({a.x, b.x, c.x})));
        const int min_y = std::max(
            0, (int)std::floor(std::min({a.y, b.y, c.y})));
        const int max_y = std::min(
            height - 1, (int)std::ceil(std::max({a.y, b.y, c.y})));
        if (min_x > max_x || min_y > max_y) return;

        for (int py = min_y; py <= max_y; ++py) {
            float* zbuf_row = zbuf.ptr<float>(py);
            cv::Vec3b* rgb_row = out.rgb.ptr<cv::Vec3b>(py);
            float* depth_row = out.depth.ptr<float>(py);
            cv::Vec3b* sem_row =
                config_.render_semantic ? out.semantic.ptr<cv::Vec3b>(py)
                                        : nullptr;
            const double sy = py + 0.5;
            for (int px = min_x; px <= max_x; ++px) {
                const double sx = px + 0.5;
                const double w0 =
                    ((b.y - c.y) * (sx - c.x) +
                     (c.x - b.x) * (sy - c.y)) * inv_area;
                const double w1 =
                    ((c.y - a.y) * (sx - a.x) +
                     (a.x - c.x) * (sy - a.y)) * inv_area;
                const double w2 = 1.0 - w0 - w1;
                if (w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6) continue;

                const double inv_z =
                    w0 * a.inv_z + w1 * b.inv_z + w2 * c.inv_z;
                if (inv_z <= 1e-9) continue;
                const double z = 1.0 / inv_z;
                if (z <= config_.near_plane || z >= zbuf_row[px] - 1e-4) {
                    continue;
                }
                const double s_val =
                    (w0 * a.s * a.inv_z + w1 * b.s * b.inv_z +
                     w2 * c.s * c.inv_z) * z;
                const double t_val =
                    (w0 * a.t * a.inv_z + w1 * b.t * b.inv_z +
                     w2 * c.t * c.inv_z) * z;
                const Eigen::Vector3d world_pos =
                    (a.world * (w0 * a.inv_z) +
                     b.world * (w1 * b.inv_z) +
                     c.world * (w2 * c.inv_z)) * z;

                cv::Vec3b color =
                    faceAlbedo(obj, face, s_val, t_val, world_pos);
                color = scaleColor(color, shade);
                const double fog = std::clamp(
                    (z - config_.fog_start) /
                        std::max(1e-3,
                                 config_.fog_end - config_.fog_start),
                    0.0, 0.74);
                color = blendColor(color, fog_color, fog);
                rgb_row[px] = color;
                depth_row[px] = (float)z;
                zbuf_row[px] = (float)z;
                if (sem_row) {
                    sem_row[px] =
                        scalarToVec(world.semanticColor(obj.semantic_id));
                }
            }
        }
    };

    const int face_indices[5][4] = {
        {1, 2, 6, 5}, // +X
        {3, 0, 4, 7}, // -X
        {2, 3, 7, 6}, // +Z
        {0, 1, 5, 4}, // -Z
        {4, 5, 6, 7}  // +Y (roof)
    };
    const Eigen::Vector3d local_normals[5] = {
        Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(-1, 0, 0),
        Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(0, 0, -1),
        Eigen::Vector3d(0, 1, 0)};

    for (const SimObject& obj : world.objects()) {
        const double hx = obj.size.x() * 0.5;
        const double hy = obj.size.y() * 0.5;
        const double hz = obj.size.z() * 0.5;
        const double c = std::cos(obj.yaw);
        const double s = std::sin(obj.yaw);
        const double cx = obj.center.x();
        const double cy = obj.center.y();
        const double cz = obj.center.z();

        Eigen::Vector3d local[8];
        const double signs[8][3] = {
            {-1, -1, -1}, {1, -1, -1}, {1, -1, 1}, {-1, -1, 1},
            {-1, 1, -1},  {1, 1, -1},  {1, 1, 1},  {-1, 1, 1}};
        Eigen::Vector3d world_pos[8];
        for (int i = 0; i < 8; ++i) {
            local[i] = Eigen::Vector3d(signs[i][0] * hx,
                                       signs[i][1] * hy,
                                       signs[i][2] * hz);
            world_pos[i] = Eigen::Vector3d(
                cx + c * local[i].x() + s * local[i].z(),
                cy + local[i].y(),
                cz - s * local[i].x() + c * local[i].z());
        }

        for (int face = 0; face < 5; ++face) {
            const int* fi = face_indices[face];
            const Eigen::Vector3d face_center =
                (world_pos[fi[0]] + world_pos[fi[1]] + world_pos[fi[2]] +
                 world_pos[fi[3]]) * 0.25;
            Eigen::Vector3d normal_world =
                (world_pos[fi[1]] - world_pos[fi[0]])
                    .cross(world_pos[fi[2]] - world_pos[fi[0]])
                    .normalized();
            if (normal_world.dot(face_center -
                                 Eigen::Vector3d(cx, cy, cz)) < 0.0) {
                normal_world = -normal_world;
            }
            if (normal_world.dot(camera - face_center) <= 0.0) continue;

            const double shade =
                std::clamp(config_.ambient +
                               (1.0 - config_.ambient) *
                                   std::max(0.0, normal_world.dot(light_dir)),
                           0.25, 1.35);
            std::vector<ClipVertex> polygon;
            polygon.reserve(4);
            for (int k = 0; k < 4; ++k) {
                const int index = fi[k];
                const Eigen::Vector3d local_normal = local_normals[face];
                ClipVertex v;
                v.world = world_pos[index];
                v.cam = R_cw * (v.world - camera);
                if (std::abs(local_normal.x()) > 0.5) {
                    v.s = local[index].z() + hz;
                    v.t = local[index].y() + hy;
                } else if (std::abs(local_normal.z()) > 0.5) {
                    v.s = local[index].x() + hx;
                    v.t = local[index].y() + hy;
                } else {
                    v.s = local[index].x() + hx;
                    v.t = local[index].z() + hz;
                }
                polygon.push_back(v);
            }
            const std::vector<ClipVertex> clipped =
                clipNearPlane(polygon, config_.near_plane);
            if (clipped.size() < 3) continue;

            std::vector<ScreenVertex> screen;
            screen.reserve(clipped.size());
            bool all_left = true, all_right = true;
            bool all_top = true, all_bottom = true;
            for (const ClipVertex& v : clipped) {
                const double inv_z = 1.0 / v.cam.z();
                ScreenVertex sv;
                sv.x = config_.cx + config_.fx * v.cam.x() * inv_z;
                sv.y = config_.cy + config_.fy * v.cam.y() * inv_z;
                sv.inv_z = inv_z;
                sv.s = v.s;
                sv.t = v.t;
                sv.world = v.world;
                screen.push_back(sv);
                all_left = all_left && sv.x < 0.0;
                all_right = all_right && sv.x >= width;
                all_top = all_top && sv.y < 0.0;
                all_bottom = all_bottom && sv.y >= height;
            }
            if (all_left || all_right || all_top || all_bottom) continue;

            for (size_t k = 1; k + 1 < screen.size(); ++k) {
                rasterizeTriangle(screen[0], screen[k], screen[k + 1], obj,
                                  face, shade);
            }
        }
    }

    return true;
}

} // namespace sim
} // namespace slam
