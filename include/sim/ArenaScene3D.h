#pragma once

#include "sim/SimConfig.h"
#include "sim/TrackGenerator.h"
#include "sim/VehicleModel.h"

#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace sim {

enum class HitSurface : uint8_t {
    FLOOR = 0,
    BAFFLE = 1,
    WALL_UPPER = 2,
    CEILING = 3,
    TRAFFIC_LIGHT = 4
};

struct RayHit {
    cv::Vec3b color{0, 0, 0};
    float t = 0.0f;
    HitSurface surface = HitSurface::FLOOR;
};

struct CollisionResult {
    bool hit = false;
    bool hit_wall = false;
    bool hit_traffic_light = false;
};

class ArenaScene3D {
public:
    explicit ArenaScene3D(const TrackGenerator& track);

    void rebuildFromTrack(const TrackGenerator& track);

    void setTrafficLightState(TrafficLightState state) { tl_state_ = state; }
    void cycleTrafficLight();
    TrafficLightState trafficLightState() const { return tl_state_; }
    bool hasTrafficLight() const { return has_traffic_light_; }

    void setRealisticVisuals(bool enabled) { realistic_env_ = enabled; }
    bool realisticVisuals() const { return realistic_env_; }

    double minX() const { return min_x_; }
    double maxX() const { return max_x_; }
    double minY() const { return min_y_; }
    double maxY() const { return max_y_; }
    double baffleWidth() const { return baffle_w_; }
    double baffleHeight() const { return baffle_h_; }
    double ceilingHeight() const { return ceiling_h_; }

    RayHit sampleRay(float ox, float oy, float oz,
                     float dx, float dy, float dz,
                     const TrackGenerator& track,
                     bool apply_car_shadow = false,
                     float car_x = 0.0f, float car_y = 0.0f,
                     float car_cos = 1.0f, float car_sin = 0.0f) const;

    bool checkWallCollision(double x, double y, double theta, const VehicleParams& vp) const;

    CollisionResult resolveCarCollision(double& x, double& y, double& theta,
                                        double& vx, double& vy, double& wz,
                                        const VehicleParams& vp) const;

private:
    void buildBaffleTexture();
    void buildTrafficLightTextures();
    void buildEnvironmentMaps(uint32_t seed);
    void sampleEnv(float wx, float wy, float& out_illum, float& out_nx, float& out_ny) const;

    double min_x_ = -1.5;
    double max_x_ = 5.5;
    double min_y_ = -2.0;
    double max_y_ = 2.0;
    double baffle_w_ = 0.50;
    double baffle_h_ = 0.30;
    double ceiling_h_ = 2.60;

    bool has_traffic_light_ = false;
    float tl_x_ = 0.0f;
    float tl_y_ = 0.0f;
    TrafficLightState tl_state_ = TrafficLightState::GREEN_LEFT;

    bool realistic_env_ = false;
    int env_w_ = 0;
    int env_h_ = 0;
    float env_res_ = 0.02f;
    std::vector<float> illum_map_;
    std::vector<cv::Vec2f> wrinkle_normals_;
    std::vector<cv::Vec3f> lamps_;

    cv::Mat baffle_tex_;     // 250x150 BGR (50cm W x 30cm H, white stripe at bottom)
    cv::Mat tl_left_tex_;    // 190x190 BGR (ideal)
    cv::Mat tl_right_tex_;   // 190x190 BGR (ideal)
    cv::Mat tl_red_tex_;     // 190x190 BGR
    std::array<cv::Mat, 5> tl_left_bloom_;
    std::array<cv::Mat, 5> tl_right_bloom_;
};

}  // namespace sim
