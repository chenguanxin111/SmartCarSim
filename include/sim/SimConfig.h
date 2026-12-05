#pragma once

#include <cstdint>
#include <string>

namespace sim {

struct VehicleParams {
    double wheel_radius = 0.045;
    double wheel_width = 0.04;
    double wheelbase = 0.23;
    double track = 0.215;
    double body_length = 0.32;
    double body_width = 0.255;
};

struct CameraParams {
    int width = 640;
    int height = 480;
    int fps = 30;
    double fx = 408.3402101581281;
    double fy = 395.2268247618557;
    double cx = 307.0004209549627;
    double cy = 217.8239049359823;
    double k1 = -0.3385508120913989;
    double k2 = 0.09456479699160246;
    double p1 = 0.002718225250091101;
    double p2 = -0.004764765778121995;
    double k3 = 0.0;
    double mount_x = 0.17;
    double mount_y = 0.0;
    double mount_z = 0.12;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;
    double roll_deg = 0.0;
};

struct MotionParams {
    double control_rate_hz = 10.0;
    double odom_rate_hz = 20.0;
    double integration_hz = 100.0;
    double max_vx = 0.5;
    double max_vy = 0.1;
    double max_wz = 0.6;
    double gain_vx = 0.93;
    double gain_wz = 0.85;
    double delay_s = 0.15;
    double tau_s = 0.2;
    double cmd_timeout_s = 0.2;
};

enum class TrackType {
    S_CURVE = 1,
    Y_JUNCTION = 2,
    REALISTIC_Y = 3
};

inline bool isYMap(TrackType t) {
    return t == TrackType::Y_JUNCTION || t == TrackType::REALISTIC_Y;
}

enum class TrafficLightState {
    GREEN_LEFT = 0,
    GREEN_RIGHT = 1,
    RED_STOP = 2
};

struct TrackParams {
    TrackType track_type = TrackType::S_CURVE;
    double lane_width = 0.42;
    double line_width = 0.01;
    double finish_box_size = 0.50;
    double map_resolution = 0.002;
    uint32_t seed = 42;
};

struct SimConfig {
    VehicleParams vehicle;
    CameraParams camera;
    MotionParams motion;
    TrackParams track;
    std::string loaded_from;
};

SimConfig loadSimConfig(const std::string& jsonPath);
std::string resolveConfigPath(const std::string& explicitPath);

}  // namespace sim
