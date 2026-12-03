#include "sim/ArenaScene3D.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace sim {

namespace {
constexpr double kPi = 3.14159265358979323846;

bool intersectAabb(float ox, float oy, float oz,
                   float inv_dx, float inv_dy, float inv_dz,
                   float x0, float x1, float y0, float y1, float z0, float z1,
                   float max_t, float& out_t, int& out_face) {
    float t1 = (x0 - ox) * inv_dx;
    float t2 = (x1 - ox) * inv_dx;
    int f_min = 0, f_max = 1;
    if (t1 > t2) { std::swap(t1, t2); std::swap(f_min, f_max); }
    float tmin = t1;
    float tmax = t2;
    int hit_face = f_min;

    float ty1 = (y0 - oy) * inv_dy;
    float ty2 = (y1 - oy) * inv_dy;
    int fy_min = 2, fy_max = 3;
    if (ty1 > ty2) { std::swap(ty1, ty2); std::swap(fy_min, fy_max); }
    if (ty1 > tmin) { tmin = ty1; hit_face = fy_min; }
    if (ty2 < tmax) { tmax = ty2; }
    if (tmin > tmax) return false;

    float tz1 = (z0 - oz) * inv_dz;
    float tz2 = (z1 - oz) * inv_dz;
    int fz_min = 4, fz_max = 5;
    if (tz1 > tz2) { std::swap(tz1, tz2); std::swap(fz_min, fz_max); }
    if (tz1 > tmin) { tmin = tz1; hit_face = fz_min; }
    if (tz2 < tmax) { tmax = tz2; }
    if (tmin > tmax) return false;

    if (tmin > 1e-4f && tmin < max_t) {
        out_t = tmin;
        out_face = hit_face;
        return true;
    }
    return false;
}

cv::Mat makeLedBloomTexture(const cv::Mat& crisp, double edge_sigma, double halo_sigma, double halo_gain) {
    cv::Mat f_crisp;
    crisp.convertTo(f_crisp, CV_32FC3, 1.0 / 255.0);

    cv::Mat f_edge;
    cv::GaussianBlur(f_crisp, f_edge, cv::Size(0, 0), edge_sigma);

    cv::Mat f_halo;
    cv::GaussianBlur(f_crisp, f_halo, cv::Size(0, 0), halo_sigma);

    // Bright green LED core + soft bloom halo
    cv::Mat f_out = f_edge * 0.85f + f_halo * static_cast<float>(halo_gain);
    cv::Mat out;
    f_out.convertTo(out, CV_8UC3, 255.0);
    return out;
}
}  // namespace

ArenaScene3D::ArenaScene3D(const TrackGenerator& track) {
    buildBaffleTexture();
    buildTrafficLightTextures();
    rebuildFromTrack(track);
}

void ArenaScene3D::buildBaffleTexture() {
    const int W = 250;
    const int H = 150;
    baffle_tex_ = cv::Mat(H, W, CV_8UC3);

    const cv::Vec3b blue_col(150, 55, 25);
    const cv::Vec3b white_col(240, 242, 246);
    const cv::Vec3b seam_col(95, 98, 105);
    const cv::Vec3b top_border_col(175, 180, 188);

    for (int py = 0; py < H; ++py) {
        double z_cm = (H - 1 - py) * 0.2;
        int stripe = std::min(5, std::max(0, static_cast<int>(z_cm / 5.0)));
        cv::Vec3b col = (stripe % 2 == 0) ? white_col : blue_col;
        if (py < 2) col = top_border_col;
        cv::Vec3b* row = baffle_tex_.ptr<cv::Vec3b>(py);
        for (int px = 0; px < W; ++px) {
            row[px] = (px < 2 || px >= W - 2) ? seam_col : col;
        }
    }
}

void ArenaScene3D::buildTrafficLightTextures() {
    const int S = 190;
    const cv::Scalar bg(22, 24, 28);
    const cv::Scalar green(40, 245, 40);
    const cv::Scalar border(55, 58, 64);

    tl_left_tex_ = cv::Mat(S, S, CV_8UC3, bg);
    cv::rectangle(tl_left_tex_, cv::Rect(0, 0, S, S), border, 4);
    std::vector<cv::Point> left_head = {{18, 95}, {98, 28}, {98, 162}};
    cv::fillPoly(tl_left_tex_, std::vector<std::vector<cv::Point>>{left_head}, green);
    cv::rectangle(tl_left_tex_, cv::Rect(95, 76, 77, 38), green, cv::FILLED);

    cv::flip(tl_left_tex_, tl_right_tex_, 1);

    tl_red_tex_ = cv::Mat(S, S, CV_8UC3, cv::Scalar(35, 35, 245));
    cv::rectangle(tl_red_tex_, cv::Rect(0, 0, S, S), border, 4);

    // 5-level distance-dependent LED bloom textures (for Map 3)
    const double edge_sigmas[5] = {3.2, 6.5, 12.5, 22.0, 34.0};
    const double halo_sigmas[5] = {10.0, 18.0, 26.0, 36.0, 48.0};
    const double halo_gains[5]  = {0.42, 0.55, 0.72, 0.90, 1.10};

    for (int i = 0; i < 5; ++i) {
        tl_left_bloom_[i] = makeLedBloomTexture(tl_left_tex_, edge_sigmas[i], halo_sigmas[i], halo_gains[i]);
        cv::flip(tl_left_bloom_[i], tl_right_bloom_[i], 1);
    }
}

void ArenaScene3D::buildEnvironmentMaps(uint32_t seed) {
    env_w_ = std::max(16, static_cast<int>(std::ceil((max_x_ - min_x_) / env_res_)) + 1);
    env_h_ = std::max(16, static_cast<int>(std::ceil((max_y_ - min_y_) / env_res_)) + 1);

    const size_t total = static_cast<size_t>(env_w_) * static_cast<size_t>(env_h_);
    std::vector<float> height_field(total, 0.0f);
    illum_map_.assign(total, 1.0f);
    wrinkle_normals_.assign(total, cv::Vec2f(0.0f, 0.0f));
    lamps_.clear();

    std::mt19937 rng(seed ^ 0x9E3779B9u);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> u_ang(0.0, 2.0 * kPi);

    // 1. Irregular carpet wrinkles: 3 smooth low-freq wave octaves + 7 elongated creases
    struct Wave { double kx, ky, phase, amp; };
    std::vector<Wave> waves;
    for (int i = 0; i < 4; ++i) {
        double wl = 0.65 + 1.35 * u01(rng);
        double a = u_ang(rng);
        double k = 2.0 * kPi / wl;
        waves.push_back({k * std::cos(a), k * std::sin(a), u_ang(rng), 0.004 + 0.004 * u01(rng)});
    }

    struct Crease { double cx, cy, ux, uy, len_s2, wid_s2, amp; };
    std::vector<Crease> creases;
    for (int i = 0; i < 7; ++i) {
        double cx = min_x_ + 0.4 + (max_x_ - min_x_ - 0.8) * u01(rng);
        double cy = min_y_ + 0.4 + (max_y_ - min_y_ - 0.8) * u01(rng);
        double a = u_ang(rng);
        double len = 0.35 + 0.65 * u01(rng);
        double wid = 0.035 + 0.035 * u01(rng);
        double amp = (u01(rng) > 0.5 ? 1.0 : -1.0) * (0.007 + 0.006 * u01(rng));
        creases.push_back({cx, cy, std::cos(a), std::sin(a),
                           1.0 / (2.0 * len * len), 1.0 / (2.0 * wid * wid), amp});
    }

    // 2. Uneven lighting: directional gradient + 4 bright overhead lamp pools + 3 dim shadow zones
    const double grad_ang = u_ang(rng);
    const double grad_gx = std::cos(grad_ang);
    const double grad_gy = std::sin(grad_ang);
    const double center_x = 0.5 * (min_x_ + max_x_);
    const double center_y = 0.5 * (min_y_ + max_y_);

    struct Pool { double x, y, inv_2r2, amp; };
    std::vector<Pool> pools;
    for (int i = 0; i < 4; ++i) {
        double lx = min_x_ + 0.6 + (max_x_ - min_x_ - 1.2) * u01(rng);
        double ly = min_y_ + 0.5 + (max_y_ - min_y_ - 1.0) * u01(rng);
        double rad = 1.0 + 0.7 * u01(rng);
        double amp = 0.16 + 0.10 * u01(rng);
        pools.push_back({lx, ly, 1.0 / (2.0 * rad * rad), amp});
        lamps_.emplace_back(static_cast<float>(lx), static_cast<float>(ly), static_cast<float>(ceiling_h_));
    }
    for (int i = 0; i < 3; ++i) {
        double sx = min_x_ + 0.5 + (max_x_ - min_x_ - 1.0) * u01(rng);
        double sy = min_y_ + 0.5 + (max_y_ - min_y_ - 1.0) * u01(rng);
        double rad = 0.8 + 0.6 * u01(rng);
        double amp = -(0.18 + 0.10 * u01(rng));
        pools.push_back({sx, sy, 1.0 / (2.0 * rad * rad), amp});
    }

    for (int iy = 0; iy < env_h_; ++iy) {
        double wy = min_y_ + iy * env_res_;
        for (int ix = 0; ix < env_w_; ++ix) {
            double wx = min_x_ + ix * env_res_;
            size_t idx = static_cast<size_t>(iy) * env_w_ + ix;

            double h = 0.0;
            for (const auto& w : waves) {
                h += w.amp * std::sin(w.kx * wx + w.ky * wy + w.phase);
            }
            for (const auto& cr : creases) {
                double dx = wx - cr.cx;
                double dy = wy - cr.cy;
                double u = dx * cr.ux + dy * cr.uy;
                double v = -dx * cr.uy + dy * cr.ux;
                h += cr.amp * std::exp(-(u * u * cr.len_s2 + v * v * cr.wid_s2));
            }
            height_field[idx] = static_cast<float>(h);

            double il = 0.94 + 0.07 * ((wx - center_x) * grad_gx + (wy - center_y) * grad_gy);
            for (const auto& p : pools) {
                double dx = wx - p.x;
                double dy = wy - p.y;
                il += p.amp * std::exp(-(dx * dx + dy * dy) * p.inv_2r2);
            }
            illum_map_[idx] = static_cast<float>(std::max(0.58, std::min(1.28, il)));
        }
    }

    // Finite-difference wrinkle normals (scaled for realistic mat folds)
    const float inv_2dx = 1.0f / (2.0f * env_res_);
    for (int iy = 1; iy < env_h_ - 1; ++iy) {
        for (int ix = 1; ix < env_w_ - 1; ++ix) {
            size_t idx = static_cast<size_t>(iy) * env_w_ + ix;
            float dhdx = (height_field[idx + 1] - height_field[idx - 1]) * inv_2dx;
            float dhdy = (height_field[idx + env_w_] - height_field[idx - env_w_]) * inv_2dx;
            float nx = std::max(-0.32f, std::min(0.32f, -dhdx * 1.4f));
            float ny = std::max(-0.32f, std::min(0.32f, -dhdy * 1.4f));
            wrinkle_normals_[idx] = cv::Vec2f(nx, ny);
        }
    }
}

void ArenaScene3D::sampleEnv(float wx, float wy, float& out_illum, float& out_nx, float& out_ny) const {
    if (env_w_ <= 1 || env_h_ <= 1) {
        out_illum = 1.0f; out_nx = 0.0f; out_ny = 0.0f;
        return;
    }
    float fx = std::max(0.0f, std::min(static_cast<float>(env_w_ - 1.001f), (wx - static_cast<float>(min_x_)) / env_res_));
    float fy = std::max(0.0f, std::min(static_cast<float>(env_h_ - 1.001f), (wy - static_cast<float>(min_y_)) / env_res_));
    int ix = static_cast<int>(fx);
    int iy = static_cast<int>(fy);
    float ax = fx - ix;
    float ay = fy - iy;
    float w00 = (1.0f - ax) * (1.0f - ay);
    float w10 = ax * (1.0f - ay);
    float w01 = (1.0f - ax) * ay;
    float w11 = ax * ay;

    size_t i00 = static_cast<size_t>(iy) * env_w_ + ix;
    size_t i10 = i00 + 1;
    size_t i01 = i00 + env_w_;
    size_t i11 = i01 + 1;

    out_illum = illum_map_[i00] * w00 + illum_map_[i10] * w10 + illum_map_[i01] * w01 + illum_map_[i11] * w11;
    out_nx = wrinkle_normals_[i00][0] * w00 + wrinkle_normals_[i10][0] * w10 +
             wrinkle_normals_[i01][0] * w01 + wrinkle_normals_[i11][0] * w11;
    out_ny = wrinkle_normals_[i00][1] * w00 + wrinkle_normals_[i10][1] * w10 +
             wrinkle_normals_[i01][1] * w01 + wrinkle_normals_[i11][1] * w11;
}

void ArenaScene3D::cycleTrafficLight() {
    if (tl_state_ == TrafficLightState::GREEN_LEFT) tl_state_ = TrafficLightState::GREEN_RIGHT;
    else tl_state_ = TrafficLightState::GREEN_LEFT;
}

void ArenaScene3D::rebuildFromTrack(const TrackGenerator& track) {
    double tx_min = 0.0, tx_max = 0.0, ty_min = 0.0, ty_max = 0.0;
    track.getTightWorldBounds(tx_min, tx_max, ty_min, ty_max);

    const double base_pad = 0.85;
    if (isYMap(track.trackType())) {
        max_x_ = track.finishBackX() + 0.03;
        double desired_x0 = tx_min - base_pad;
        double span_x = std::ceil((max_x_ - desired_x0) / baffle_w_) * baffle_w_;
        min_x_ = max_x_ - span_x;
    } else {
        double x0 = tx_min - base_pad;
        double x1 = tx_max + base_pad;
        double span_x = std::ceil((x1 - x0) / baffle_w_) * baffle_w_;
        double extra_x = 0.5 * (span_x - (x1 - x0));
        min_x_ = x0 - extra_x;
        max_x_ = x1 + extra_x;
    }

    double y0 = ty_min - base_pad;
    double y1 = ty_max + base_pad;
    double span_y = std::ceil((y1 - y0) / baffle_w_) * baffle_w_;
    double extra_y = 0.5 * (span_y - (y1 - y0));
    min_y_ = y0 - extra_y;
    max_y_ = y1 + extra_y;

    has_traffic_light_ = track.hasTrafficLight();
    if (has_traffic_light_) {
        auto tl = track.trafficLightAnchor();
        tl_x_ = static_cast<float>(tl.x);
        tl_y_ = static_cast<float>(tl.y);
        tl_state_ = track.defaultTrafficLightState();
    }

    realistic_env_ = (track.trackType() == TrackType::REALISTIC_Y);
    buildEnvironmentMaps(track.seed());
}

RayHit ArenaScene3D::sampleRay(float ox, float oy, float oz,
                               float dx, float dy, float dz,
                               const TrackGenerator& track,
                               bool apply_car_shadow,
                               float car_x, float car_y,
                               float car_cos, float car_sin) const {
    RayHit hit;
    float best_t = 1e30f;
    int hit_plane = -1;

    if (dz < -1e-6f) {
        float t = -oz / dz;
        if (t > 1e-4f && t < best_t) { best_t = t; hit_plane = 0; }
    } else if (dz > 1e-6f) {
        float t = (static_cast<float>(ceiling_h_) - oz) / dz;
        if (t > 1e-4f && t < best_t) { best_t = t; hit_plane = 1; }
    }

    if (dx < -1e-6f) {
        float t = (static_cast<float>(min_x_) - ox) / dx;
        if (t > 1e-4f && t < best_t) { best_t = t; hit_plane = 2; }
    } else if (dx > 1e-6f) {
        float t = (static_cast<float>(max_x_) - ox) / dx;
        if (t > 1e-4f && t < best_t) { best_t = t; hit_plane = 3; }
    }

    if (dy < -1e-6f) {
        float t = (static_cast<float>(min_y_) - oy) / dy;
        if (t > 1e-4f && t < best_t) { best_t = t; hit_plane = 4; }
    } else if (dy > 1e-6f) {
        float t = (static_cast<float>(max_y_) - oy) / dy;
        if (t > 1e-4f && t < best_t) { best_t = t; hit_plane = 5; }
    }

    if (has_traffic_light_) {
        const float inv_dx = (std::abs(dx) > 1e-7f) ? (1.0f / dx) : 1e12f;
        const float inv_dy = (std::abs(dy) > 1e-7f) ? (1.0f / dy) : 1e12f;
        const float inv_dz = (std::abs(dz) > 1e-7f) ? (1.0f / dz) : 1e12f;

        float tx1 = (tl_x_ - 0.035f - ox) * inv_dx;
        float tx2 = (tl_x_ + 0.055f - ox) * inv_dx;
        if (tx1 > tx2) std::swap(tx1, tx2);
        float ty1 = (tl_y_ - 0.125f - oy) * inv_dy;
        float ty2 = (tl_y_ + 0.125f - oy) * inv_dy;
        if (ty1 > ty2) std::swap(ty1, ty2);
        float tz1 = (0.0f - oz) * inv_dz;
        float tz2 = (0.250f - oz) * inv_dz;
        if (tz1 > tz2) std::swap(tz1, tz2);
        float t_enter = std::max({tx1, ty1, tz1});
        float t_exit = std::min({tx2, ty2, tz2});

        if (t_enter <= t_exit && t_exit > 1e-4f && t_enter < best_t) {
            float tl_best_t = best_t;
            cv::Vec3b tl_col;
            bool tl_hit = false;

            float st = 0.0f;
            int sf = -1;
            if (intersectAabb(ox, oy, oz, inv_dx, inv_dy, inv_dz,
                              tl_x_, tl_x_ + 0.025f,
                              tl_y_ - 0.095f, tl_y_ + 0.095f,
                              0.055f, 0.245f,
                              tl_best_t, st, sf)) {
                tl_best_t = st;
                tl_hit = true;
                if (sf == 0) {
                    float hy = oy + st * dy;
                    float hz = oz + st * dz;
                    int px = std::min(189, std::max(0, static_cast<int>(((tl_y_ + 0.095f - hy) / 0.19f) * 190.0f)));
                    int py = std::min(189, std::max(0, static_cast<int>(((0.245f - hz) / 0.19f) * 190.0f)));

                    if (realistic_env_ && tl_state_ != TrafficLightState::RED_STOP) {
                        const auto& bloom_arr = (tl_state_ == TrafficLightState::GREEN_RIGHT)
                            ? tl_right_bloom_ : tl_left_bloom_;
                        float lvl = std::max(0.0f, std::min(4.0f, (st - 0.70f) / 0.525f));
                        int l0 = static_cast<int>(lvl);
                        int l1 = std::min(4, l0 + 1);
                        float frac = lvl - l0;
                        cv::Vec3b c0 = bloom_arr[l0].at<cv::Vec3b>(py, px);
                        cv::Vec3b c1 = bloom_arr[l1].at<cv::Vec3b>(py, px);
                        tl_col[0] = static_cast<uint8_t>(c0[0] * (1.0f - frac) + c1[0] * frac);
                        tl_col[1] = static_cast<uint8_t>(c0[1] * (1.0f - frac) + c1[1] * frac);
                        tl_col[2] = static_cast<uint8_t>(c0[2] * (1.0f - frac) + c1[2] * frac);
                    } else {
                        const cv::Mat& tex = (tl_state_ == TrafficLightState::GREEN_LEFT)
                            ? tl_left_tex_
                            : ((tl_state_ == TrafficLightState::GREEN_RIGHT) ? tl_right_tex_ : tl_red_tex_);
                        tl_col = tex.at<cv::Vec3b>(py, px);
                    }
                } else {
                    tl_col = cv::Vec3b(34, 36, 40);
                }
            }

            for (float ly : {tl_y_ - 0.045f, tl_y_ + 0.045f}) {
                if (intersectAabb(ox, oy, oz, inv_dx, inv_dy, inv_dz,
                                  tl_x_ + 0.005f, tl_x_ + 0.020f,
                                  ly - 0.008f, ly + 0.008f,
                                  0.015f, 0.055f,
                                  tl_best_t, st, sf)) {
                    tl_best_t = st;
                    tl_hit = true;
                    tl_col = cv::Vec3b(78, 82, 88);
                }
            }

            if (intersectAabb(ox, oy, oz, inv_dx, inv_dy, inv_dz,
                              tl_x_ - 0.030f, tl_x_ + 0.050f,
                              tl_y_ - 0.120f, tl_y_ + 0.120f,
                              0.0f, 0.015f,
                              tl_best_t, st, sf)) {
                tl_best_t = st;
                tl_hit = true;
                tl_col = (sf == 5) ? cv::Vec3b(96, 100, 106) : cv::Vec3b(68, 72, 78);
            }

            if (tl_hit) {
                hit.t = tl_best_t;
                hit.color = tl_col;
                hit.surface = HitSurface::TRAFFIC_LIGHT;
                return hit;
            }
        }
    }

    const float hx = ox + best_t * dx;
    const float hy = oy + best_t * dy;
    const float hz = oz + best_t * dz;
    hit.t = best_t;

    if (hit_plane == 0) {
        hit.surface = HitSurface::FLOOR;
        const cv::Mat& map = track.topDownMap();
        const float inv_res = static_cast<float>(1.0 / track.resolution());
        const float fx = (hx - static_cast<float>(track.originX())) * inv_res;
        const float fy = (static_cast<float>(track.originYTop()) - hy) * inv_res;
        const int ix = static_cast<int>(std::floor(fx));
        const int iy = static_cast<int>(std::floor(fy));

        cv::Vec3b col;
        if (ix >= 0 && ix < map.cols - 1 && iy >= 0 && iy < map.rows - 1) {
            const float ax = fx - static_cast<float>(ix);
            const float ay = fy - static_cast<float>(iy);
            const float w00 = (1.0f - ax) * (1.0f - ay);
            const float w10 = ax * (1.0f - ay);
            const float w01 = (1.0f - ax) * ay;
            const float w11 = ax * ay;
            const uint8_t* r0 = map.data + static_cast<size_t>(iy) * map.step + ix * 3;
            const uint8_t* r1 = r0 + map.step;
            col[0] = static_cast<uint8_t>(r0[0] * w00 + r0[3] * w10 + r1[0] * w01 + r1[3] * w11);
            col[1] = static_cast<uint8_t>(r0[1] * w00 + r0[4] * w10 + r1[1] * w01 + r1[4] * w11);
            col[2] = static_cast<uint8_t>(r0[2] * w00 + r0[5] * w10 + r1[2] * w01 + r1[5] * w11);
        } else {
            cv::Scalar fc = track.floorColorBgr();
            col = cv::Vec3b(static_cast<uint8_t>(fc[0]),
                            static_cast<uint8_t>(fc[1]),
                            static_cast<uint8_t>(fc[2]));
        }

        if (realistic_env_) {
            float illum = 1.0f, nx = 0.0f, ny = 0.0f;
            sampleEnv(hx, hy, illum, nx, ny);
            float nz = std::sqrt(std::max(0.1f, 1.0f - nx * nx - ny * ny));
            float diff = illum * (1.0f + 0.55f * (nx * 0.6f + ny * 0.5f));

            // View-dependent Blinn-Phong specular reflection from overhead ceiling lamps
            float spec = 0.0f;
            const float vx_v = -dx;
            const float vy_v = -dy;
            const float vz_v = -dz;
            for (const auto& lamp : lamps_) {
                float lx = lamp[0] - hx;
                float ly = lamp[1] - hy;
                float lz = lamp[2];
                float inv_l = 1.0f / std::sqrt(lx * lx + ly * ly + lz * lz);
                lx *= inv_l; ly *= inv_l; lz *= inv_l;

                float h_x = lx + vx_v;
                float h_y = ly + vy_v;
                float h_z = lz + vz_v;
                float h_len2 = h_x * h_x + h_y * h_y + h_z * h_z;
                if (h_len2 > 1e-4f) {
                    float ndh = (nx * h_x + ny * h_y + nz * h_z) / std::sqrt(h_len2);
                    if (ndh > 0.72f) {
                        float s2 = ndh * ndh;
                        float s4 = s2 * s2;
                        float s8 = s4 * s4;
                        spec += s8 * s8;
                    }
                }
            }
            float glare = std::min(0.65f, spec * 0.55f) * 255.0f;
            col[0] = static_cast<uint8_t>(std::min(255.0f, col[0] * diff + glare));
            col[1] = static_cast<uint8_t>(std::min(255.0f, col[1] * diff + glare * 0.94f));
            col[2] = static_cast<uint8_t>(std::min(255.0f, col[2] * diff + glare * 0.88f));
        }

        if (apply_car_shadow) {
            const float rx = hx - car_x;
            const float ry = hy - car_y;
            const float lx = rx * car_cos + ry * car_sin;
            const float ly = -rx * car_sin + ry * car_cos;
            const float r2 = (lx * lx) / (0.19f * 0.19f) + (ly * ly) / (0.15f * 0.15f);
            if (r2 < 1.25f) {
                float factor = (r2 < 0.70f) ? 0.42f : (0.42f + 0.58f * ((r2 - 0.70f) / 0.55f));
                col[0] = static_cast<uint8_t>(col[0] * factor);
                col[1] = static_cast<uint8_t>(col[1] * factor);
                col[2] = static_cast<uint8_t>(col[2] * factor);
            }
        }
        hit.color = col;
        return hit;
    }

    if (hit_plane == 1) {
        hit.surface = HitSurface::CEILING;
        float gx = std::abs(hx - std::round(hx));
        float gy = std::abs(hy - std::round(hy));
        if (gx < 0.015f || gy < 0.015f) {
            hit.color = cv::Vec3b(226, 229, 234);
        } else {
            float lx = std::abs(std::fmod(std::abs(hx) + 0.5f, 1.8f) - 0.9f);
            float ly = std::abs(std::fmod(std::abs(hy) + 0.5f, 1.8f) - 0.9f);
            hit.color = (lx < 0.22f && ly < 0.07f) ? cv::Vec3b(255, 255, 255) : cv::Vec3b(246, 248, 251);
        }
        return hit;
    }

    float shade = 1.0f;
    float u_wall = 0.0f;
    if (hit_plane == 2)      { u_wall = hy - static_cast<float>(min_y_); shade = 0.96f; }
    else if (hit_plane == 3) { u_wall = static_cast<float>(max_y_) - hy; shade = 0.90f; }
    else if (hit_plane == 4) { u_wall = static_cast<float>(max_x_) - hx; shade = 0.93f; }
    else                     { u_wall = hx - static_cast<float>(min_x_); shade = 1.00f; }

    if (realistic_env_) {
        float illum = 1.0f, nx = 0.0f, ny = 0.0f;
        sampleEnv(hx, hy, illum, nx, ny);
        shade *= illum;
    }

    if (hz <= static_cast<float>(baffle_h_)) {
        hit.surface = HitSurface::BAFFLE;
        float u_mod = std::fmod(std::max(0.0f, u_wall), static_cast<float>(baffle_w_));
        int tx = std::min(baffle_tex_.cols - 1, std::max(0, static_cast<int>((u_mod / baffle_w_) * baffle_tex_.cols)));
        int ty = std::min(baffle_tex_.rows - 1, std::max(0, static_cast<int>((1.0f - hz / static_cast<float>(baffle_h_)) * (baffle_tex_.rows - 1))));
        cv::Vec3b c = baffle_tex_.at<cv::Vec3b>(ty, tx);
        hit.color = cv::Vec3b(static_cast<uint8_t>(std::min(255.0f, c[0] * shade)),
                              static_cast<uint8_t>(std::min(255.0f, c[1] * shade)),
                              static_cast<uint8_t>(std::min(255.0f, c[2] * shade)));
    } else {
        hit.surface = HitSurface::WALL_UPPER;
        float z_t = std::min(1.0f, std::max(0.0f, (hz - static_cast<float>(baffle_h_)) / static_cast<float>(ceiling_h_ - baffle_h_)));
        float base = (234.0f + 12.0f * z_t) * shade;
        hit.color = cv::Vec3b(static_cast<uint8_t>(std::min(255.0f, base)),
                              static_cast<uint8_t>(std::min(255.0f, base + 2.0f)),
                              static_cast<uint8_t>(std::min(255.0f, base + 5.0f)));
    }
    return hit;
}

bool ArenaScene3D::checkWallCollision(double x, double y, double theta, const VehicleParams&) const {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double x_rear = -0.162;
    const double x_front = 0.178;
    const double y_half = 0.130;
    const double lx[4] = {x_front, x_front, x_rear, x_rear};
    const double ly[4] = {y_half, -y_half, -y_half, y_half};
    for (int i = 0; i < 4; ++i) {
        double wx = x + lx[i] * c - ly[i] * s;
        double wy = y + lx[i] * s + ly[i] * c;
        if (wx < min_x_ || wx > max_x_ || wy < min_y_ || wy > max_y_) {
            return true;
        }
        if (has_traffic_light_) {
            if (wx > tl_x_ - 0.032 && wx < tl_x_ + 0.052 &&
                wy > tl_y_ - 0.122 && wy < tl_y_ + 0.122) {
                return true;
            }
        }
    }
    return false;
}

CollisionResult ArenaScene3D::resolveCarCollision(double& x, double& y, double& theta,
                                                  double& vx, double& vy, double& wz,
                                                  const VehicleParams&) const {
    CollisionResult res;

    const double x_rear = -0.162;
    const double x_front = 0.178;
    const double y_half = 0.130;
    const double cx_local = 0.5 * (x_rear + x_front);
    const double hx = 0.5 * (x_front - x_rear);
    const double hy = y_half;

    const double inv_Iz = 1.0 / ((1.0 / 12.0) * ((2.0 * hx) * (2.0 * hx) + (2.0 * hy) * (2.0 * hy)));
    const double restitution = 0.06;
    const double friction = 0.40;

    auto applyRigidImpulse = [&](double px, double py, double nx, double ny) {
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        double v_wx = vx * c - vy * s;
        double v_wy = vx * s + vy * c;

        const double rx = px - x;
        const double ry = py - y;
        const double vc_x = v_wx - wz * ry;
        const double vc_y = v_wy + wz * rx;

        const double vn = vc_x * nx + vc_y * ny;
        if (vn >= 0.0) return;

        const double rn = rx * ny - ry * nx;
        const double denom_n = 1.0 + (rn * rn) * inv_Iz;
        const double jn = -(1.0 + restitution) * vn / denom_n;

        v_wx += jn * nx;
        v_wy += jn * ny;
        wz += (rn * jn) * inv_Iz;

        const double tx = -ny;
        const double ty = nx;
        const double vt = vc_x * tx + vc_y * ty;
        const double rt = rx * ty - ry * tx;
        const double denom_t = 1.0 + (rt * rt) * inv_Iz;
        const double jt = std::max(-friction * jn, std::min(friction * jn, -vt / denom_t));

        v_wx += jt * tx;
        v_wy += jt * ty;
        wz += (rt * jt) * inv_Iz;

        vx = v_wx * c + v_wy * s;
        vy = -v_wx * s + v_wy * c;
    };

    for (int iter = 0; iter < 3; ++iter) {
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        double ox = x + cx_local * c;
        double oy = y + cx_local * s;

        auto getCorners = [&](double& min_cx, double& max_cx, double& min_cy, double& max_cy,
                              int& i_min_x, int& i_max_x, int& i_min_y, int& i_max_y,
                              double cx_arr[4], double cy_arr[4]) {
            const double sx[4] = { 1.0,  1.0, -1.0, -1.0};
            const double sy[4] = { 1.0, -1.0, -1.0,  1.0};
            min_cx = 1e9; max_cx = -1e9; min_cy = 1e9; max_cy = -1e9;
            i_min_x = i_max_x = i_min_y = i_max_y = 0;
            for (int k = 0; k < 4; ++k) {
                cx_arr[k] = ox + sx[k] * hx * c - sy[k] * hy * s;
                cy_arr[k] = oy + sx[k] * hx * s + sy[k] * hy * c;
                if (cx_arr[k] < min_cx) { min_cx = cx_arr[k]; i_min_x = k; }
                if (cx_arr[k] > max_cx) { max_cx = cx_arr[k]; i_max_x = k; }
                if (cy_arr[k] < min_cy) { min_cy = cy_arr[k]; i_min_y = k; }
                if (cy_arr[k] > max_cy) { max_cy = cy_arr[k]; i_max_y = k; }
            }
        };

        double min_cx, max_cx, min_cy, max_cy;
        int imnx, imxx, imny, imxy;
        double cx_arr[4], cy_arr[4];
        getCorners(min_cx, max_cx, min_cy, max_cy, imnx, imxx, imny, imxy, cx_arr, cy_arr);

        if (min_cx < min_x_) {
            double pen = min_x_ - min_cx;
            x += pen; ox += pen;
            res.hit = true; res.hit_wall = true;
            applyRigidImpulse(cx_arr[imnx] + pen, cy_arr[imnx], 1.0, 0.0);
        }
        getCorners(min_cx, max_cx, min_cy, max_cy, imnx, imxx, imny, imxy, cx_arr, cy_arr);
        if (max_cx > max_x_) {
            double pen = max_cx - max_x_;
            x -= pen; ox -= pen;
            res.hit = true; res.hit_wall = true;
            applyRigidImpulse(cx_arr[imxx] - pen, cy_arr[imxx], -1.0, 0.0);
        }
        getCorners(min_cx, max_cx, min_cy, max_cy, imnx, imxx, imny, imxy, cx_arr, cy_arr);
        if (min_cy < min_y_) {
            double pen = min_y_ - min_cy;
            y += pen; oy += pen;
            res.hit = true; res.hit_wall = true;
            applyRigidImpulse(cx_arr[imny], cy_arr[imny] + pen, 0.0, 1.0);
        }
        getCorners(min_cx, max_cx, min_cy, max_cy, imnx, imxx, imny, imxy, cx_arr, cy_arr);
        if (max_cy > max_y_) {
            double pen = max_cy - max_y_;
            y -= pen; oy -= pen;
            res.hit = true; res.hit_wall = true;
            applyRigidImpulse(cx_arr[imxy], cy_arr[imxy] - pen, 0.0, -1.0);
        }

        if (has_traffic_light_) {
            const double bx0 = tl_x_ - 0.032;
            const double bx1 = tl_x_ + 0.052;
            const double by0 = tl_y_ - 0.122;
            const double by1 = tl_y_ + 0.122;
            const double bx = 0.5 * (bx0 + bx1);
            const double by = 0.5 * (by0 + by1);
            const double bhx = 0.5 * (bx1 - bx0);
            const double bhy = 0.5 * (by1 - by0);

            const double axes_x[4] = {1.0, 0.0, c, -s};
            const double axes_y[4] = {0.0, 1.0, s,  c};

            bool separated = false;
            double min_pen = 1e9;
            double best_nx = 0.0;
            double best_ny = 0.0;

            for (int a = 0; a < 4; ++a) {
                double ax = axes_x[a];
                double ay = axes_y[a];
                double r_obb = hx * std::abs(ax * c + ay * s) + hy * std::abs(-ax * s + ay * c);
                double r_box = bhx * std::abs(ax) + bhy * std::abs(ay);
                double d_center = (ox - bx) * ax + (oy - by) * ay;
                double overlap = (r_obb + r_box) - std::abs(d_center);
                if (overlap <= 0.0) {
                    separated = true;
                    break;
                }
                if (overlap < min_pen) {
                    min_pen = overlap;
                    double sign = (d_center >= 0.0) ? 1.0 : -1.0;
                    best_nx = ax * sign;
                    best_ny = ay * sign;
                }
            }

            if (!separated && min_pen > 0.0) {
                x += best_nx * min_pen;
                y += best_ny * min_pen;
                ox += best_nx * min_pen;
                oy += best_ny * min_pen;
                res.hit = true;
                res.hit_traffic_light = true;

                double best_proj = 1e9;
                double pcx = ox, pcy = oy;
                const double sx[4] = { 1.0,  1.0, -1.0, -1.0};
                const double sy[4] = { 1.0, -1.0, -1.0,  1.0};
                for (int k = 0; k < 4; ++k) {
                    double px = ox + sx[k] * hx * c - sy[k] * hy * s;
                    double py = oy + sx[k] * hx * s + sy[k] * hy * c;
                    double pr = px * best_nx + py * best_ny;
                    if (pr < best_proj) {
                        best_proj = pr;
                        pcx = px;
                        pcy = py;
                    }
                }
                pcx = std::max(bx0, std::min(bx1, pcx));
                pcy = std::max(by0, std::min(by1, pcy));
                applyRigidImpulse(pcx, pcy, best_nx, best_ny);
            }
        }
    }

    return res;
}

}  // namespace sim
