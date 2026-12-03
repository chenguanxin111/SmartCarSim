#pragma once

#include "mini_ros/Messages.h"
#include "sim/SimConfig.h"

#include <array>
#include <cstdint>
#include <deque>
#include <random>
#include <utility>

namespace sim {

class ArenaScene3D;

struct VehiclePose2D {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

struct VehicleState {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    double cmd_vx = 0.0;
    double cmd_vy = 0.0;
    double cmd_wz = 0.0;
};

class VehicleModel {
public:
    VehicleModel(const VehicleParams& v_params, const MotionParams& m_params);

    void reset(const VehiclePose2D& start_pose, uint32_t seed = 42);
    void onCmdVel(const geometry_msgs::Twist& cmd, double sim_time);
    void step(double dt, double sim_time, const ArenaScene3D* arena = nullptr);

    bool lastCollisionHit() const { return last_hit_; }
    bool lastHitWall() const { return last_hit_wall_; }
    bool lastHitTrafficLight() const { return last_hit_tl_; }

    const VehicleState& state() const { return state_; }
    VehiclePose2D pose() const { return {state_.x, state_.y, state_.theta}; }
    nav_msgs::Odometry getOdometry(double sim_time, uint32_t seq) const;

    // Order: FL, FR, RL, RR in world coordinates (meters)
    std::array<std::pair<double, double>, 4> getWheelCentersWorld() const;
    std::pair<double, double> getCameraPosWorld(const CameraParams& cam) const;

    static double normalizeAngle(double a);

private:
    struct TimedTwist {
        double stamp = 0.0;
        double vx = 0.0;
        double vy = 0.0;
        double wz = 0.0;
    };

    VehicleParams v_params_;
    MotionParams m_params_;
    VehicleState state_{};
    double odom_x_ = 0.0;
    double odom_y_ = 0.0;
    double odom_yaw_ = 0.0;
    double odom_vx_ = 0.0;
    double odom_vy_ = 0.0;
    double odom_wz_ = 0.0;
    double slip_scale_vx_ = 1.0;
    double slip_scale_wz_ = 1.0;
    double yaw_drift_bias_ = 0.0;
    std::mt19937 odom_rng_{42};
    std::deque<TimedTwist> cmd_buffer_;
    double last_cmd_time_ = -1e9;
    bool last_hit_ = false;
    bool last_hit_wall_ = false;
    bool last_hit_tl_ = false;
};

}  // namespace sim
