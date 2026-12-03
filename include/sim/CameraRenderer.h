#pragma once

#include "sim/ArenaScene3D.h"
#include "sim/SimConfig.h"
#include "sim/TrackGenerator.h"
#include "sim/VehicleModel.h"

#include <opencv2/core.hpp>

#include <cstdint>
#include <random>
#include <utility>
#include <vector>

namespace sim {

struct RayLutEntry {
    float dx = 1.0f;
    float dy = 0.0f;
    float dz = 0.0f;
};

class CameraRenderer {
public:
    explicit CameraRenderer(const CameraParams& params);

    void resetEffects(uint32_t seed);

    void render(const VehiclePose2D& pose,
                const TrackGenerator& track,
                const ArenaScene3D& arena,
                cv::Mat& out_bgr,
                bool use_multithread = true,
                bool add_noise = false) const;

    void applyRealisticCameraEffects(cv::Mat& bgr,
                                     double sim_time,
                                     double vx,
                                     double wz,
                                     bool& out_jitter_active);

    // Naive uncached per-pixel undistort + 3D ray intersection (for benchmark comparison)
    void renderNaive(const VehiclePose2D& pose,
                     const TrackGenerator& track,
                     const ArenaScene3D& arena,
                     cv::Mat& out_bgr) const;

    int width() const { return params_.width; }
    int height() const { return params_.height; }
    const CameraParams& params() const { return params_; }

private:
    void buildLut();
    void renderRows(int y_begin,
                    int y_end,
                    const VehiclePose2D& pose,
                    const TrackGenerator& track,
                    const ArenaScene3D& arena,
                    cv::Mat& out_bgr) const;

    CameraParams params_;
    std::vector<RayLutEntry> lut_;

    // Realistic camera degradation state
    cv::Mat prev_frame_;
    std::pair<double, double> jitter_win1_{10.0, 10.30};
    std::pair<double, double> jitter_win2_{28.0, 28.30};
    std::mt19937 effect_rng_{42};
};

}  // namespace sim
