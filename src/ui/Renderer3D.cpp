#include "ui/Renderer3D.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <thread>

namespace ui {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;

inline float edgeFn(float ax, float ay, float bx, float by, float px, float py) {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

void rasterizeTriZ(const cv::Vec3f& c0, const cv::Vec3f& c1, const cv::Vec3f& c2,
                   float fx, float fy, float cx, float cy,
                   int W, int H,
                   const cv::Vec3b& shaded_col,
                   cv::Mat& img, std::vector<float>& zbuf) {
    float u0 = cx + fx * (c0[0] / c0[2]);
    float v0 = cy - fy * (c0[1] / c0[2]);
    float u1 = cx + fx * (c1[0] / c1[2]);
    float v1 = cy - fy * (c1[1] / c1[2]);
    float u2 = cx + fx * (c2[0] / c2[2]);
    float v2 = cy - fy * (c2[1] / c2[2]);

    float area = edgeFn(u0, v0, u1, v1, u2, v2);
    if (std::abs(area) < 1e-4f) return;
    const float inv_area = 1.0f / area;

    int x0 = std::max(0, static_cast<int>(std::floor(std::min({u0, u1, u2}))));
    int x1 = std::min(W - 1, static_cast<int>(std::ceil(std::max({u0, u1, u2}))));
    int y0 = std::max(0, static_cast<int>(std::floor(std::min({v0, v1, v2}))));
    int y1 = std::min(H - 1, static_cast<int>(std::ceil(std::max({v0, v1, v2}))));
    if (x0 > x1 || y0 > y1) return;

    const float iz0 = 1.0f / c0[2];
    const float iz1 = 1.0f / c1[2];
    const float iz2 = 1.0f / c2[2];

    for (int y = y0; y <= y1; ++y) {
        uint8_t* row = img.ptr<uint8_t>(y);
        float* zrow = zbuf.data() + static_cast<size_t>(y) * W;
        float py = static_cast<float>(y) + 0.5f;
        for (int x = x0; x <= x1; ++x) {
            float px = static_cast<float>(x) + 0.5f;
            float w0 = edgeFn(u1, v1, u2, v2, px, py) * inv_area;
            float w1 = edgeFn(u2, v2, u0, v0, px, py) * inv_area;
            float w2 = edgeFn(u0, v0, u1, v1, px, py) * inv_area;
            if (w0 >= -1e-4f && w1 >= -1e-4f && w2 >= -1e-4f) {
                float iz = w0 * iz0 + w1 * iz1 + w2 * iz2;
                float z = (iz > 1e-6f) ? (1.0f / iz) : 1e6f;
                if (z < zrow[x]) {
                    zrow[x] = z;
                    uint8_t* p = row + x * 3;
                    p[0] = shaded_col[0];
                    p[1] = shaded_col[1];
                    p[2] = shaded_col[2];
                }
            }
        }
    }
}
}  // namespace

Renderer3D::Renderer3D(const sim::SimConfig& cfg)
    : cfg_(cfg), car_mesh_(cfg.vehicle, cfg.camera) {}

void Renderer3D::cycleMode() {
    if (mode_ == SpectatorMode::FOLLOW_3D) mode_ = SpectatorMode::ORBIT_3D;
    else if (mode_ == SpectatorMode::ORBIT_3D) mode_ = SpectatorMode::TOP_DOWN;
    else mode_ = SpectatorMode::FOLLOW_3D;
}

std::string Renderer3D::modeName() const {
    switch (mode_) {
        case SpectatorMode::FOLLOW_3D: return "3D Follow";
        case SpectatorMode::ORBIT_3D: return "3D Orbit";
        case SpectatorMode::TOP_DOWN: return "2D Top-Down";
    }
    return "3D";
}

void Renderer3D::orbitDrag(double dx_px, double dy_px) {
    mode_ = SpectatorMode::ORBIT_3D;
    orbit_yaw_offset_ -= dx_px * 0.008;
    orbit_pitch_deg_ = std::max(8.0, std::min(78.0, orbit_pitch_deg_ + dy_px * 0.35));
}

void Renderer3D::orbitZoom(double delta) {
    mode_ = SpectatorMode::ORBIT_3D;
    orbit_dist_ = std::max(0.55, std::min(3.8, orbit_dist_ - delta * 0.12));
}

void Renderer3D::ensureTopDownCache(int width, int height, const sim::TrackGenerator& track) {
    if (has_cache_ && cached_seed_ == track.seed() &&
        cached_type_ == track.trackType() &&
        cached_topdown_.cols == width && cached_topdown_.rows == height) {
        return;
    }

    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    track.getTightWorldBounds(min_x, max_x, min_y, max_y);

    const double pad = 0.55;
    min_x -= pad; max_x += pad; min_y -= pad; max_y += pad;

    const double span_x = std::max(0.5, max_x - min_x);
    const double span_y = std::max(0.5, max_y - min_y);
    const int margin_px = 24;
    td_scale_ = std::min((width - 2 * margin_px) / span_x, (height - 2 * margin_px) / span_y);

    const int draw_w = static_cast<int>(std::round(span_x * td_scale_));
    const int draw_h = static_cast<int>(std::round(span_y * td_scale_));
    td_off_x_ = (width - draw_w) / 2;
    td_off_y_ = (height - draw_h) / 2;
    td_min_x_ = min_x;
    td_max_y_ = max_y;

    cached_topdown_ = cv::Mat(height, width, CV_8UC3, track.floorColorBgr());
    const cv::Mat& src = track.topDownMap();
    cv::Point2d tl = track.worldToMapPx(min_x, max_y);
    cv::Point2d br = track.worldToMapPx(max_x, min_y);
    int sx0 = std::max(0, static_cast<int>(std::floor(tl.x)));
    int sy0 = std::max(0, static_cast<int>(std::floor(tl.y)));
    int sx1 = std::min(src.cols, static_cast<int>(std::ceil(br.x)));
    int sy1 = std::min(src.rows, static_cast<int>(std::ceil(br.y)));
    if (sx1 > sx0 && sy1 > sy0) {
        cv::Mat resized;
        cv::resize(src(cv::Rect(sx0, sy0, sx1 - sx0, sy1 - sy0)), resized,
                   cv::Size(draw_w, draw_h), 0, 0, cv::INTER_AREA);
        resized.copyTo(cached_topdown_(cv::Rect(td_off_x_, td_off_y_, draw_w, draw_h)));
    }
    cached_seed_ = track.seed();
    cached_type_ = track.trackType();
    has_cache_ = true;
}

void Renderer3D::renderTopDown(cv::Mat& panel_bgr,
                               int width, int height,
                               const sim::TrackGenerator& track,
                               const sim::VehicleModel& vehicle,
                               const std::array<bool, 4>& wheel_on_line,
                               const std::array<bool, 4>& wheel_in_box,
                               const std::vector<cv::Point2d>& trajectory) {
    ensureTopDownCache(width, height, track);
    cached_topdown_.copyTo(panel_bgr);

    auto toPx = [&](double wx, double wy) -> cv::Point {
        return cv::Point(
            td_off_x_ + static_cast<int>(std::round((wx - td_min_x_) * td_scale_)),
            td_off_y_ + static_cast<int>(std::round((td_max_y_ - wy) * td_scale_)));
    };

    if (trajectory.size() >= 2) {
        std::vector<cv::Point> pts;
        pts.reserve(trajectory.size());
        for (const auto& p : trajectory) pts.push_back(toPx(p.x, p.y));
        cv::polylines(panel_bgr, pts, false, cv::Scalar(255, 220, 40), 2, cv::LINE_AA);
    }

    const auto& vs = vehicle.state();
    const double c = std::cos(vs.theta);
    const double s = std::sin(vs.theta);
    auto drawRotRect = [&](double cx, double cy, double lx, double ly,
                           cv::Scalar fill, cv::Scalar edge) {
        double hx = 0.5 * lx, hy = 0.5 * ly;
        double dx[4] = {hx, hx, -hx, -hx}, dy[4] = {hy, -hy, -hy, hy};
        std::vector<cv::Point> pts;
        for (int i = 0; i < 4; ++i) {
            pts.push_back(toPx(cx + dx[i] * c - dy[i] * s, cy + dx[i] * s + dy[i] * c));
        }
        cv::fillPoly(panel_bgr, std::vector<std::vector<cv::Point>>{pts}, fill);
        cv::polylines(panel_bgr, pts, true, edge, 1, cv::LINE_AA);
    };

    const auto wheels = vehicle.getWheelCentersWorld();
    for (size_t i = 0; i < 4; ++i) {
        cv::Scalar wcol(42, 44, 48);
        if (wheel_on_line[i]) wcol = cv::Scalar(50, 50, 245);
        else if (wheel_in_box[i]) wcol = cv::Scalar(160, 240, 80);
        drawRotRect(wheels[i].first, wheels[i].second,
                    2.0 * cfg_.vehicle.wheel_radius, cfg_.vehicle.wheel_width,
                    wcol, cv::Scalar(200, 200, 200));
    }

    drawRotRect(vs.x, vs.y, cfg_.vehicle.body_length, cfg_.vehicle.body_width,
                cv::Scalar(165, 172, 180), cv::Scalar(245, 245, 245));
    auto cam_pos = vehicle.getCameraPosWorld(cfg_.camera);
    drawRotRect(cam_pos.first, cam_pos.second, 0.04, 0.05,
                cv::Scalar(255, 200, 40), cv::Scalar(20, 20, 20));
    cv::arrowedLine(panel_bgr, toPx(vs.x, vs.y),
                    toPx(vs.x + 0.24 * c, vs.y + 0.24 * s),
                    cv::Scalar(60, 255, 90), 2, cv::LINE_AA, 0, 0.28);
}

void Renderer3D::drawMiniMapAndWheels(cv::Mat& panel_bgr,
                                      const sim::TrackGenerator& track,
                                      const sim::VehicleModel& vehicle,
                                      const std::array<bool, 4>& wheel_on_line,
                                      const std::array<bool, 4>& wheel_in_box,
                                      const std::vector<cv::Point2d>& trajectory) {
    // Bottom-left 4-wheel status indicator widget
    const int wx = 12;
    const int wy = panel_bgr.rows - 92;
    cv::Mat roi = panel_bgr(cv::Rect(wx, wy, 224, 80));
    roi *= 0.35;
    cv::rectangle(panel_bgr, cv::Rect(wx, wy, 224, 80), cv::Scalar(90, 95, 105), 1);
    cv::putText(panel_bgr, "4-Wheel Status", cv::Point(wx + 8, wy + 18),
                cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(225, 230, 235), 1);

    const char* labels[4] = {"FL", "FR", "RL", "RR"};
    for (int i = 0; i < 4; ++i) {
        int col_x = wx + 10 + i * 52;
        int col_y = wy + 28;
        cv::Scalar box_col(60, 185, 85);  // Green OK
        const char* st = "OK";
        if (wheel_on_line[i]) {
            box_col = cv::Scalar(55, 55, 240);  // Red On Line
            st = "LINE";
        } else if (wheel_in_box[i]) {
            box_col = cv::Scalar(210, 210, 60);  // Cyan In Box
            st = "BOX";
        }
        cv::rectangle(panel_bgr, cv::Rect(col_x, col_y, 44, 42), box_col, cv::FILLED);
        cv::rectangle(panel_bgr, cv::Rect(col_x, col_y, 44, 42), cv::Scalar(230, 230, 230), 1);
        cv::putText(panel_bgr, labels[i], cv::Point(col_x + 11, col_y + 16),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(20, 20, 20), 1);
        cv::putText(panel_bgr, st, cv::Point(col_x + 5, col_y + 34),
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(15, 15, 15), 1);
    }

    // Mini trajectory inset in top-right of 3D panel (when not in top-down mode)
    if (mode_ != SpectatorMode::TOP_DOWN) {
        ensureTopDownCache(180, 110, track);
        cv::Rect inset(panel_bgr.cols - 192, 12, 180, 110);
        cached_topdown_.copyTo(panel_bgr(inset));
        auto toMini = [&](double x, double y) -> cv::Point {
            return cv::Point(
                inset.x + td_off_x_ + static_cast<int>(std::round((x - td_min_x_) * td_scale_)),
                inset.y + td_off_y_ + static_cast<int>(std::round((td_max_y_ - y) * td_scale_)));
        };
        if (trajectory.size() >= 2) {
            std::vector<cv::Point> pts;
            for (const auto& p : trajectory) pts.push_back(toMini(p.x, p.y));
            cv::polylines(panel_bgr, pts, false, cv::Scalar(255, 220, 40), 1, cv::LINE_AA);
        }
        const auto& vs = vehicle.state();
        cv::circle(panel_bgr, toMini(vs.x, vs.y), 3, cv::Scalar(60, 255, 90), -1);
        cv::rectangle(panel_bgr, inset, cv::Scalar(120, 130, 145), 1);
    }
}

void Renderer3D::render(cv::Mat& panel_bgr,
                        int width, int height,
                        const sim::TrackGenerator& track,
                        const sim::ArenaScene3D& arena,
                        const sim::VehicleModel& vehicle,
                        double wheel_spin_rad,
                        const std::array<bool, 4>& wheel_on_line,
                        const std::array<bool, 4>& wheel_in_box,
                        const std::vector<cv::Point2d>& trajectory) {
    if (panel_bgr.rows != height || panel_bgr.cols != width || panel_bgr.type() != CV_8UC3) {
        panel_bgr.create(height, width, CV_8UC3);
    }

    if (mode_ == SpectatorMode::TOP_DOWN) {
        renderTopDown(panel_bgr, width, height, track, vehicle, wheel_on_line, wheel_in_box, trajectory);
        drawMiniMapAndWheels(panel_bgr, track, vehicle, wheel_on_line, wheel_in_box, trajectory);
        cv::rectangle(panel_bgr, cv::Rect(10, 10, 390, 28), cv::Scalar(20, 24, 30), cv::FILLED);
        cv::putText(panel_bgr,
                    cv::format("2D Top-Down | Seed:%u | [C] Switch View", track.seed()),
                    cv::Point(18, 29), cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(235, 240, 245), 1);
        return;
    }

    const auto& vs = vehicle.state();
    cv::Vec3f eye;
    cv::Vec3f target;
    if (mode_ == SpectatorMode::FOLLOW_3D) {
        const float ch_c = static_cast<float>(std::cos(vs.theta));
        const float ch_s = static_cast<float>(std::sin(vs.theta));
        eye = cv::Vec3f(static_cast<float>(vs.x) - 1.15f * ch_c,
                        static_cast<float>(vs.y) - 1.15f * ch_s,
                        0.72f);
        target = cv::Vec3f(static_cast<float>(vs.x) + 0.50f * ch_c,
                           static_cast<float>(vs.y) + 0.50f * ch_s,
                           0.08f);
    } else {
        double p_rad = orbit_pitch_deg_ * kDeg2Rad;
        double yaw = vs.theta + kPi + orbit_yaw_offset_;
        double horiz = orbit_dist_ * std::cos(p_rad);
        double vz = orbit_dist_ * std::sin(p_rad);
        eye = cv::Vec3f(static_cast<float>(vs.x + horiz * std::cos(yaw)),
                        static_cast<float>(vs.y + horiz * std::sin(yaw)),
                        static_cast<float>(std::max(0.12, 0.08 + vz)));
        target = cv::Vec3f(static_cast<float>(vs.x), static_cast<float>(vs.y), 0.08f);
    }

    // Clamp eye inside arena bounds so camera never clips outside perimeter walls
    eye[0] = std::max(static_cast<float>(arena.minX() + 0.08),
                      std::min(static_cast<float>(arena.maxX() - 0.08), eye[0]));
    eye[1] = std::max(static_cast<float>(arena.minY() + 0.08),
                      std::min(static_cast<float>(arena.maxY() - 0.08), eye[1]));
    eye[2] = std::max(0.10f, std::min(static_cast<float>(arena.ceilingHeight() - 0.10), eye[2]));

    cv::Vec3f fwd = target - eye;
    float fwd_len = std::sqrt(fwd.dot(fwd));
    if (fwd_len < 1e-4f) fwd = cv::Vec3f(1, 0, 0);
    else fwd *= (1.0f / fwd_len);

    cv::Vec3f world_up(0.0f, 0.0f, 1.0f);
    cv::Vec3f right = fwd.cross(world_up);
    float r_len = std::sqrt(right.dot(right));
    if (r_len < 1e-4f) right = cv::Vec3f(0, -1, 0);
    else right *= (1.0f / r_len);
    cv::Vec3f up = right.cross(fwd);

    const float vfov_rad = static_cast<float>(52.0 * kDeg2Rad);
    const float f_px = (0.5f * height) / std::tan(0.5f * vfov_rad);
    const float cx = 0.5f * width;
    const float cy = 0.5f * height;

    zbuf_.assign(static_cast<size_t>(width) * static_cast<size_t>(height), 1e30f);

    const float car_x = static_cast<float>(vs.x);
    const float car_y = static_cast<float>(vs.y);
    const float car_c = static_cast<float>(std::cos(vs.theta));
    const float car_s = static_cast<float>(std::sin(vs.theta));

    // Pass 1: Multithreaded analytical ray-trace for 3D arena (floor, 50x30 baffles, white ceiling)
    unsigned int hw = std::thread::hardware_concurrency();
    unsigned int num_threads = std::max(2u, std::min(8u, hw == 0 ? 4u : hw));
    std::vector<std::thread> workers;
    workers.reserve(num_threads);
    const int rows_per = height / static_cast<int>(num_threads);

    for (unsigned int t = 0; t < num_threads; ++t) {
        int y0 = static_cast<int>(t) * rows_per;
        int y1 = (t + 1 == num_threads) ? height : (y0 + rows_per);
        workers.emplace_back([&, y0, y1]() {
            for (int v = y0; v < y1; ++v) {
                uint8_t* dst = panel_bgr.ptr<uint8_t>(v);
                float* zrow = zbuf_.data() + static_cast<size_t>(v) * width;
                float yn = -(static_cast<float>(v) + 0.5f - cy) / f_px;
                for (int u = 0; u < width; ++u) {
                    float xn = (static_cast<float>(u) + 0.5f - cx) / f_px;
                    cv::Vec3f dir = fwd + xn * right + yn * up;
                    float inv_d = 1.0f / std::sqrt(dir.dot(dir));
                    dir *= inv_d;

                    sim::RayHit hit = arena.sampleRay(
                        eye[0], eye[1], eye[2],
                        dir[0], dir[1], dir[2],
                        track, true, car_x, car_y, car_c, car_s);

                    uint8_t* p = dst + u * 3;
                    p[0] = hit.color[0];
                    p[1] = hit.color[1];
                    p[2] = hit.color[2];
                    zrow[u] = hit.t * dir.dot(fwd);
                }
            }
        });
    }
    for (auto& w : workers) w.join();

    // Helper: transform world point to camera space (xc right, yc up, zc forward)
    auto worldToCam = [&](const cv::Vec3f& p) -> cv::Vec3f {
        cv::Vec3f rel = p - eye;
        return cv::Vec3f(rel.dot(right), rel.dot(up), rel.dot(fwd));
    };

    // Pass 2: Software Z-buffer projection of 3D trajectory line at Z=0.004m
    if (trajectory.size() >= 2) {
        for (size_t i = 1; i < trajectory.size(); ++i) {
            cv::Vec3f c0 = worldToCam(cv::Vec3f(static_cast<float>(trajectory[i - 1].x),
                                                static_cast<float>(trajectory[i - 1].y), 0.005f));
            cv::Vec3f c1 = worldToCam(cv::Vec3f(static_cast<float>(trajectory[i].x),
                                                static_cast<float>(trajectory[i].y), 0.005f));
            if (c0[2] > 0.1f && c1[2] > 0.1f) {
                cv::Point p0(static_cast<int>(cx + f_px * (c0[0] / c0[2])),
                             static_cast<int>(cy - f_px * (c0[1] / c0[2])));
                cv::Point p1(static_cast<int>(cx + f_px * (c1[0] / c1[2])),
                             static_cast<int>(cy - f_px * (c1[1] / c1[2])));
                cv::line(panel_bgr, p0, p1, cv::Scalar(255, 220, 40), 2, cv::LINE_AA);
            }
        }
    }

    // Pass 3: Software Z-buffer rasterization of 3D NavBOX car mesh
    const auto tris = car_mesh_.buildWorldTriangles(
        vehicle.pose(), wheel_spin_rad, wheel_on_line, wheel_in_box);
    cv::Vec3f light_dir(0.35f, 0.25f, 0.90f);
    light_dir *= (1.0f / std::sqrt(light_dir.dot(light_dir)));

    const float z_near = 0.05f;
    for (const auto& tri : tris) {
        // Backface cull in world space
        if ((tri.v0 - eye).dot(tri.normal) > 0.0f) continue;

        float ndotl = std::max(0.0f, tri.normal.dot(light_dir));
        float shade = 0.48f + 0.52f * ndotl;
        cv::Vec3b shaded(
            static_cast<uint8_t>(std::min(255.0f, tri.color[0] * shade)),
            static_cast<uint8_t>(std::min(255.0f, tri.color[1] * shade)),
            static_cast<uint8_t>(std::min(255.0f, tri.color[2] * shade)));

        cv::Vec3f cam_pts[3] = {worldToCam(tri.v0), worldToCam(tri.v1), worldToCam(tri.v2)};
        // Near-plane clipping
        std::vector<cv::Vec3f> clipped;
        for (int i = 0; i < 3; ++i) {
            const cv::Vec3f& a = cam_pts[i];
            const cv::Vec3f& b = cam_pts[(i + 1) % 3];
            bool a_in = a[2] >= z_near;
            bool b_in = b[2] >= z_near;
            if (a_in) clipped.push_back(a);
            if (a_in != b_in) {
                float t = (z_near - a[2]) / (b[2] - a[2]);
                clipped.push_back(a + t * (b - a));
            }
        }
        if (clipped.size() >= 3) {
            for (size_t k = 1; k + 1 < clipped.size(); ++k) {
                rasterizeTriZ(clipped[0], clipped[k], clipped[k + 1],
                              f_px, f_px, cx, cy, width, height, shaded, panel_bgr, zbuf_);
            }
        }
    }

    drawMiniMapAndWheels(panel_bgr, track, vehicle, wheel_on_line, wheel_in_box, trajectory);

    // Top-left header badge
    cv::rectangle(panel_bgr, cv::Rect(10, 10, 420, 28), cv::Scalar(20, 24, 30), cv::FILLED);
    cv::putText(panel_bgr,
                cv::format("3D Arena (%s) | Seed:%u | [C] Switch [Drag] Orbit",
                           modeName().c_str(), track.seed()),
                cv::Point(18, 29), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(235, 240, 245), 1);
}

}  // namespace ui
