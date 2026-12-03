#pragma once

#include "controller/IController.h"
#include "eval/Evaluator.h"
#include "sim/ArenaScene3D.h"
#include "sim/SimConfig.h"
#include "sim/TrackGenerator.h"
#include "sim/VehicleModel.h"
#include "ui/Renderer3D.h"

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>

namespace ui {

struct DashboardFrameInput {
    const sim::SimConfig* config = nullptr;
    const sim::TrackGenerator* track = nullptr;
    const sim::ArenaScene3D* arena = nullptr;
    const sim::VehicleModel* vehicle = nullptr;
    const eval::Evaluator* evaluator = nullptr;
    const cv::Mat* camera_bgr = nullptr;
    const cv::Mat* debug_bgr = nullptr;
    ctrl::ControllerTelemetry ctrl_tel{};
    std::string controller_name;
    double wheel_spin_rad = 0.0;
    bool manual_mode = false;
    bool manual_intervened = false;
    bool paused = false;
    bool waiting_client = false;
    bool client_connected = false;
    bool has_debug_image = false;
    bool noise_enabled = false;
    bool jitter_active = false;
    double render_ms = 0.0;
    uint16_t server_port = 9000;
    std::string platform_hash_short;
    std::string platform_verify_status;
};

class IVisualizer {
public:
    virtual ~IVisualizer() = default;
    virtual cv::Mat renderDashboard(const DashboardFrameInput& in) = 0;
};

class OpenCvVisualizer : public IVisualizer {
public:
    explicit OpenCvVisualizer(const sim::SimConfig& cfg);
    cv::Mat renderDashboard(const DashboardFrameInput& in) override;

    Renderer3D& renderer3D() { return renderer3d_; }
    static constexpr int kLeftW = 800;
    static constexpr int kRightW = 480;
    static constexpr int kTotalW = kLeftW + kRightW;  // 1280
    static constexpr int kTotalH = 720;

private:
    Renderer3D renderer3d_;
};

}  // namespace ui
