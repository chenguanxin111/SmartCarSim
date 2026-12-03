#pragma once

#include "sim/ArenaScene3D.h"
#include "sim/CarMesh3D.h"
#include "sim/SimConfig.h"
#include "sim/TrackGenerator.h"
#include "sim/VehicleModel.h"

#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ui {

enum class SpectatorMode {
    FOLLOW_3D = 0,
    ORBIT_3D = 1,
    TOP_DOWN = 2
};

class Renderer3D {
public:
    explicit Renderer3D(const sim::SimConfig& cfg);

    void cycleMode();
    SpectatorMode mode() const { return mode_; }
    std::string modeName() const;

    void setMode(SpectatorMode m) { mode_ = m; }
    void orbitDrag(double dx_px, double dy_px);
    void orbitZoom(double delta);

    void render(cv::Mat& panel_bgr,
                int width, int height,
                const sim::TrackGenerator& track,
                const sim::ArenaScene3D& arena,
                const sim::VehicleModel& vehicle,
                double wheel_spin_rad,
                const std::array<bool, 4>& wheel_on_line,
                const std::array<bool, 4>& wheel_in_box,
                const std::vector<cv::Point2d>& trajectory);

private:
    void ensureTopDownCache(int width, int height, const sim::TrackGenerator& track);
    void renderTopDown(cv::Mat& panel_bgr,
                       int width, int height,
                       const sim::TrackGenerator& track,
                       const sim::VehicleModel& vehicle,
                       const std::array<bool, 4>& wheel_on_line,
                       const std::array<bool, 4>& wheel_in_box,
                       const std::vector<cv::Point2d>& trajectory);
    void drawMiniMapAndWheels(cv::Mat& panel_bgr,
                              const sim::TrackGenerator& track,
                              const sim::VehicleModel& vehicle,
                              const std::array<bool, 4>& wheel_on_line,
                              const std::array<bool, 4>& wheel_in_box,
                              const std::vector<cv::Point2d>& trajectory);

    sim::SimConfig cfg_;
    sim::CarMesh3D car_mesh_;
    SpectatorMode mode_ = SpectatorMode::FOLLOW_3D;

    double orbit_yaw_offset_ = 0.55;
    double orbit_pitch_deg_ = 28.0;
    double orbit_dist_ = 1.35;

    std::vector<float> zbuf_;

    // Top-down & mini-map cache
    uint32_t cached_seed_ = 0;
    sim::TrackType cached_type_ = sim::TrackType::S_CURVE;
    bool has_cache_ = false;
    cv::Mat cached_topdown_;
    double td_min_x_ = 0.0, td_max_y_ = 0.0, td_scale_ = 100.0;
    int td_off_x_ = 0, td_off_y_ = 0;
};

}  // namespace ui
