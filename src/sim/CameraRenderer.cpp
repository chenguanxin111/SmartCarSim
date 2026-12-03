#include "sim/CameraRenderer.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <random>
#include <thread>
#include <vector>

namespace sim {

namespace {
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
}  // namespace

CameraRenderer::CameraRenderer(const CameraParams& params) : params_(params) {
    buildLut();
    resetEffects(42);
}

void CameraRenderer::resetEffects(uint32_t seed) {
    prev_frame_.release();
    effect_rng_.seed(seed ^ 0xA24B77u);
    std::uniform_real_distribution<double> d_t1(7.0, 17.5);
    std::uniform_real_distribution<double> d_t2(23.5, 37.5);
    std::uniform_real_distribution<double> d_dur(0.25, 0.35);

    double t1 = d_t1(effect_rng_);
    double t2 = d_t2(effect_rng_);
    jitter_win1_ = {t1, t1 + d_dur(effect_rng_)};
    jitter_win2_ = {t2, t2 + d_dur(effect_rng_)};
}

void CameraRenderer::buildLut() {
    const int w = params_.width;
    const int h = params_.height;
    lut_.resize(static_cast<size_t>(w) * static_cast<size_t>(h));

    std::vector<cv::Point2f> pixels;
    pixels.reserve(static_cast<size_t>(w) * static_cast<size_t>(h));
    for (int v = 0; v < h; ++v) {
        for (int u = 0; u < w; ++u) {
            pixels.emplace_back(static_cast<float>(u) + 0.5f, static_cast<float>(v) + 0.5f);
        }
    }

    cv::Mat K = (cv::Mat_<double>(3, 3) <<
        params_.fx, 0.0, params_.cx,
        0.0, params_.fy, params_.cy,
        0.0, 0.0, 1.0);
    cv::Mat D = (cv::Mat_<double>(1, 5) <<
        params_.k1, params_.k2, params_.p1, params_.p2, params_.k3);

    std::vector<cv::Point2f> norm_pts;
    cv::undistortPoints(pixels, norm_pts, K, D);

    const double rr = params_.roll_deg * kDeg2Rad;
    const double rp = params_.pitch_deg * kDeg2Rad;
    const double ry = params_.yaw_deg * kDeg2Rad;
    const double cr = std::cos(rr), sr = std::sin(rr);
    const double cp = std::cos(rp), sp = std::sin(rp);
    const double cy = std::cos(ry), sy = std::sin(ry);

    const double r00 = cy * cp, r01 = cy * sp * sr - sy * cr, r02 = cy * sp * cr + sy * sr;
    const double r10 = sy * cp, r11 = sy * sp * sr + cy * cr, r12 = sy * sp * cr - cy * sr;
    const double r20 = -sp,     r21 = cp * sr,                r22 = cp * cr;

    for (size_t i = 0; i < norm_pts.size(); ++i) {
        const double d0x = 1.0;
        const double d0y = -norm_pts[i].x;
        const double d0z = -norm_pts[i].y;

        const double dx = r00 * d0x + r01 * d0y + r02 * d0z;
        const double dy = r10 * d0x + r11 * d0y + r12 * d0z;
        const double dz = r20 * d0x + r21 * d0y + r22 * d0z;
        const double inv_len = 1.0 / std::sqrt(dx * dx + dy * dy + dz * dz);

        lut_[i] = {
            static_cast<float>(dx * inv_len),
            static_cast<float>(dy * inv_len),
            static_cast<float>(dz * inv_len)
        };
    }
}

void CameraRenderer::renderRows(int y_begin,
                                int y_end,
                                const VehiclePose2D& pose,
                                const TrackGenerator& track,
                                const ArenaScene3D& arena,
                                cv::Mat& out_bgr) const {
    const int w = params_.width;
    const float c = static_cast<float>(std::cos(pose.theta));
    const float s = static_cast<float>(std::sin(pose.theta));

    const float ox = static_cast<float>(pose.x + params_.mount_x * c - params_.mount_y * s);
    const float oy = static_cast<float>(pose.y + params_.mount_x * s + params_.mount_y * c);
    const float oz = static_cast<float>(params_.mount_z);

    for (int v = y_begin; v < y_end; ++v) {
        const RayLutEntry* lut_row = lut_.data() + static_cast<size_t>(v) * w;
        uint8_t* dst = out_bgr.ptr<uint8_t>(v);
        for (int u = 0; u < w; ++u) {
            const RayLutEntry& r = lut_row[u];
            const float wx = r.dx * c - r.dy * s;
            const float wy = r.dx * s + r.dy * c;
            const RayHit hit = arena.sampleRay(ox, oy, oz, wx, wy, r.dz, track, false);
            uint8_t* p = dst + u * 3;
            p[0] = hit.color[0];
            p[1] = hit.color[1];
            p[2] = hit.color[2];
        }
    }
}

void CameraRenderer::render(const VehiclePose2D& pose,
                            const TrackGenerator& track,
                            const ArenaScene3D& arena,
                            cv::Mat& out_bgr,
                            bool use_multithread,
                            bool add_noise) const {
    if (out_bgr.rows != params_.height || out_bgr.cols != params_.width || out_bgr.type() != CV_8UC3) {
        out_bgr.create(params_.height, params_.width, CV_8UC3);
    }

    if (use_multithread) {
        unsigned int hw = std::thread::hardware_concurrency();
        unsigned int num_threads = std::max(2u, std::min(8u, hw == 0 ? 4u : hw));
        std::vector<std::thread> workers;
        workers.reserve(num_threads);
        const int rows_per = params_.height / static_cast<int>(num_threads);
        for (unsigned int t = 0; t < num_threads; ++t) {
            int y0 = static_cast<int>(t) * rows_per;
            int y1 = (t + 1 == num_threads) ? params_.height : (y0 + rows_per);
            workers.emplace_back([&, y0, y1]() {
                renderRows(y0, y1, pose, track, arena, out_bgr);
            });
        }
        for (auto& w : workers) {
            w.join();
        }
    } else {
        renderRows(0, params_.height, pose, track, arena, out_bgr);
    }

    if (add_noise) {
        cv::Mat noise(out_bgr.size(), CV_16SC3);
        cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(4.0));
        cv::Mat tmp16;
        out_bgr.convertTo(tmp16, CV_16SC3);
        tmp16 += noise;
        tmp16.convertTo(out_bgr, CV_8UC3);
    }
}

void CameraRenderer::applyRealisticCameraEffects(cv::Mat& bgr,
                                                 double sim_time,
                                                 double vx,
                                                 double wz,
                                                 bool& out_jitter_active) {
    out_jitter_active = false;
    if (bgr.empty()) return;

    // 1. Camera-space LED green halo spill (only affects bright green LED pixels)
    {
        cv::Mat small_bgr;
        cv::resize(bgr, small_bgr, cv::Size(bgr.cols / 4, bgr.rows / 4), 0, 0, cv::INTER_AREA);
        cv::Mat green_only = cv::Mat::zeros(small_bgr.size(), CV_8UC3);
        for (int y = 0; y < small_bgr.rows; ++y) {
            const uint8_t* src = small_bgr.ptr<uint8_t>(y);
            uint8_t* dst = green_only.ptr<uint8_t>(y);
            for (int x = 0; x < small_bgr.cols; ++x) {
                uint8_t b = src[x * 3 + 0];
                uint8_t g = src[x * 3 + 1];
                uint8_t r = src[x * 3 + 2];
                if (g > 155 && g > r + 45 && g > b + 45) {
                    dst[x * 3 + 1] = g;
                }
            }
        }
        cv::GaussianBlur(green_only, green_only, cv::Size(11, 11), 3.2);
        cv::Mat halo_full;
        cv::resize(green_only, halo_full, bgr.size(), 0, 0, cv::INTER_LINEAR);
        cv::addWeighted(bgr, 1.0, halo_full, 0.30, 0.0, bgr);
    }

    // 2. Motion blur (horizontal smear from yaw rate + temporal persistence from velocity)
    int k_horiz = 1 + 2 * std::min(6, static_cast<int>(std::round(std::abs(wz) * 11.0)));
    if (k_horiz >= 3) {
        cv::blur(bgr, bgr, cv::Size(k_horiz, 1));
    }

    if (!prev_frame_.empty() && prev_frame_.size() == bgr.size()) {
        double alpha_prev = std::min(0.48, 0.06 + 1.45 * std::abs(vx) + 0.32 * std::abs(wz));
        if (alpha_prev > 0.05) {
            cv::addWeighted(bgr, 1.0 - alpha_prev, prev_frame_, alpha_prev, 0.0, bgr);
        }
    }
    prev_frame_ = bgr.clone();

    // 3. Exactly 2 rare random camera noise + jitter bursts per run
    bool in_burst = (sim_time >= jitter_win1_.first && sim_time <= jitter_win1_.second) ||
                    (sim_time >= jitter_win2_.first && sim_time <= jitter_win2_.second);
    if (in_burst) {
        out_jitter_active = true;
        std::uniform_real_distribution<double> d_shift(-3.0, 3.0);
        std::uniform_real_distribution<double> d_exp(0.86, 1.14);
        double dx = d_shift(effect_rng_);
        double dy = d_shift(effect_rng_);
        cv::Mat M = (cv::Mat_<double>(2, 3) << 1.0, 0.0, dx, 0.0, 1.0, dy);
        cv::Mat shifted;
        cv::warpAffine(bgr, shifted, M, bgr.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

        double exp_scale = d_exp(effect_rng_);
        cv::Mat tmp16;
        shifted.convertTo(tmp16, CV_16SC3, exp_scale);
        cv::Mat noise(bgr.size(), CV_16SC3);
        cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(16.0));
        tmp16 += noise;
        tmp16.convertTo(bgr, CV_8UC3);

        // Sparse salt-and-pepper impulses (~0.35%)
        std::uniform_int_distribution<int> d_x(0, bgr.cols - 1);
        std::uniform_int_distribution<int> d_y(0, bgr.rows - 1);
        int n_sp = (bgr.cols * bgr.rows) / 280;
        for (int i = 0; i < n_sp; ++i) {
            uint8_t val = (i % 2 == 0) ? 245 : 10;
            bgr.at<cv::Vec3b>(d_y(effect_rng_), d_x(effect_rng_)) = cv::Vec3b(val, val, val);
        }
    } else {
        // Minimal natural sensor grain outside bursts
        cv::Mat noise(bgr.size(), CV_16SC3);
        cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(2.0));
        cv::Mat tmp16;
        bgr.convertTo(tmp16, CV_16SC3);
        tmp16 += noise;
        tmp16.convertTo(bgr, CV_8UC3);
    }
}

void CameraRenderer::renderNaive(const VehiclePose2D& pose,
                                 const TrackGenerator& track,
                                 const ArenaScene3D& arena,
                                 cv::Mat& out_bgr) const {
    const int w = params_.width;
    const int h = params_.height;
    if (out_bgr.rows != h || out_bgr.cols != w || out_bgr.type() != CV_8UC3) {
        out_bgr.create(h, w, CV_8UC3);
    }

    cv::Mat K = (cv::Mat_<double>(3, 3) <<
        params_.fx, 0.0, params_.cx,
        0.0, params_.fy, params_.cy,
        0.0, 0.0, 1.0);
    cv::Mat D = (cv::Mat_<double>(1, 5) <<
        params_.k1, params_.k2, params_.p1, params_.p2, params_.k3);

    const double rr = params_.roll_deg * kDeg2Rad;
    const double rp = params_.pitch_deg * kDeg2Rad;
    const double ry = params_.yaw_deg * kDeg2Rad;
    const double cr = std::cos(rr), sr = std::sin(rr);
    const double cp = std::cos(rp), sp = std::sin(rp);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double r00 = cy * cp, r01 = cy * sp * sr - sy * cr, r02 = cy * sp * cr + sy * sr;
    const double r10 = sy * cp, r11 = sy * sp * sr + cy * cr, r12 = sy * sp * cr - cy * sr;
    const double r20 = -sp,     r21 = cp * sr,                r22 = cp * cr;

    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    const float ox = static_cast<float>(pose.x + params_.mount_x * c - params_.mount_y * s);
    const float oy = static_cast<float>(pose.y + params_.mount_x * s + params_.mount_y * c);
    const float oz = static_cast<float>(params_.mount_z);

    std::vector<cv::Point2f> single_in(1), single_out(1);
    for (int v = 0; v < h; ++v) {
        for (int u = 0; u < w; ++u) {
            single_in[0] = cv::Point2f(static_cast<float>(u) + 0.5f, static_cast<float>(v) + 0.5f);
            cv::undistortPoints(single_in, single_out, K, D);
            const double d0x = 1.0, d0y = -single_out[0].x, d0z = -single_out[0].y;
            const double dx = r00 * d0x + r01 * d0y + r02 * d0z;
            const double dy = r10 * d0x + r11 * d0y + r12 * d0z;
            const double dz = r20 * d0x + r21 * d0y + r22 * d0z;
            const double wx = dx * c - dy * s;
            const double wy = dx * s + dy * c;
            const RayHit hit = arena.sampleRay(ox, oy, oz,
                                               static_cast<float>(wx),
                                               static_cast<float>(wy),
                                               static_cast<float>(dz),
                                               track, false);
            out_bgr.at<cv::Vec3b>(v, u) = hit.color;
        }
    }
}

}  // namespace sim
