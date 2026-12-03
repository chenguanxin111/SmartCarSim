#include "sim/VehicleModel.h"
#include "sim/ArenaScene3D.h"

#include <algorithm>
#include <cmath>

namespace sim {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}
}  // namespace

double VehicleModel::normalizeAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

VehicleModel::VehicleModel(const VehicleParams& v_params, const MotionParams& m_params)
    : v_params_(v_params), m_params_(m_params) {}

void VehicleModel::reset(const VehiclePose2D& start_pose, uint32_t seed) {
    state_ = VehicleState{};
    state_.x = start_pose.x;
    state_.y = start_pose.y;
    state_.theta = normalizeAngle(start_pose.theta);
    odom_x_ = 0.0;
    odom_y_ = 0.0;
    odom_yaw_ = 0.0;
    odom_vx_ = 0.0;
    odom_vy_ = 0.0;
    odom_wz_ = 0.0;
    odom_rng_.seed(seed ^ 0x5A17C0DEu);
    std::uniform_real_distribution<double> scale_dist(0.985, 1.015);
    std::uniform_real_distribution<double> bias_dist(-0.004, 0.004);
    slip_scale_vx_ = scale_dist(odom_rng_);
    slip_scale_wz_ = scale_dist(odom_rng_);
    yaw_drift_bias_ = bias_dist(odom_rng_);
    cmd_buffer_.clear();
    last_cmd_time_ = -1e9;
    last_hit_ = false;
    last_hit_wall_ = false;
    last_hit_tl_ = false;
}

void VehicleModel::onCmdVel(const geometry_msgs::Twist& cmd, double sim_time) {
    TimedTwist tt;
    tt.stamp = sim_time;
    tt.vx = clampVal(cmd.linear.x, -m_params_.max_vx, m_params_.max_vx);
    tt.vy = clampVal(cmd.linear.y, -m_params_.max_vy, m_params_.max_vy);
    tt.wz = clampVal(cmd.angular.z, -m_params_.max_wz, m_params_.max_wz);

    cmd_buffer_.push_back(tt);
    last_cmd_time_ = sim_time;

    while (cmd_buffer_.size() > 256) {
        cmd_buffer_.pop_front();
    }
}

void VehicleModel::step(double dt, double sim_time, const ArenaScene3D* arena) {
    double target_vx = 0.0;
    double target_vy = 0.0;
    double target_wz = 0.0;

    if (last_cmd_time_ >= 0.0 && (sim_time - last_cmd_time_) <= m_params_.cmd_timeout_s) {
        const double delayed_time = sim_time - m_params_.delay_s;
        for (auto it = cmd_buffer_.rbegin(); it != cmd_buffer_.rend(); ++it) {
            if (it->stamp <= delayed_time) {
                target_vx = it->vx;
                target_vy = it->vy;
                target_wz = it->wz;
                break;
            }
        }
    }

    state_.cmd_vx = target_vx;
    state_.cmd_vy = target_vy;
    state_.cmd_wz = target_wz;

    const double tau = std::max(1e-4, m_params_.tau_s);
    const double a = std::exp(-dt / tau);
    state_.vx = a * state_.vx + (1.0 - a) * m_params_.gain_vx * target_vx;
    state_.vy = a * state_.vy + (1.0 - a) * m_params_.gain_vx * target_vy;
    state_.wz = a * state_.wz + (1.0 - a) * m_params_.gain_wz * target_wz;

    last_hit_ = false;
    last_hit_wall_ = false;
    last_hit_tl_ = false;

    const bool is_moving =
        (std::abs(state_.vx) > 1e-4 || std::abs(state_.vy) > 1e-4 || std::abs(state_.wz) > 1e-4);

    // Subtle physical tire slip during motion
    double eff_vx = state_.vx;
    double eff_vy = state_.vy;
    double eff_wz = state_.wz;
    if (is_moving) {
        const double slip_long = 1.0 - std::min(0.025, 0.008 * std::abs(state_.wz) + 0.004 * std::abs(state_.vx));
        const double slip_lat = -0.008 * state_.vx * state_.wz;
        eff_vx = state_.vx * slip_long;
        eff_vy = state_.vy + slip_lat;
        eff_wz = state_.wz * (1.0 - 0.01 * std::min(1.0, std::abs(state_.wz)));
    }

    const int substeps = arena ? 2 : 1;
    const double sub_dt = dt / static_cast<double>(substeps);
    for (int i = 0; i < substeps; ++i) {
        const double c = std::cos(state_.theta);
        const double s = std::sin(state_.theta);
        state_.x += (eff_vx * c - eff_vy * s) * sub_dt;
        state_.y += (eff_vx * s + eff_vy * c) * sub_dt;
        state_.theta = normalizeAngle(state_.theta + eff_wz * sub_dt);

        if (arena) {
            CollisionResult cr = arena->resolveCarCollision(
                state_.x, state_.y, state_.theta,
                state_.vx, state_.vy, state_.wz,
                v_params_);
            if (cr.hit) {
                last_hit_ = true;
                last_hit_wall_ = last_hit_wall_ || cr.hit_wall;
                last_hit_tl_ = last_hit_tl_ || cr.hit_traffic_light;
            }
        }
    }

    // Relative wheel-odometry integration (starts at 0,0,0 on each reset; never exposes world coordinates)
    if (is_moving) {
        std::normal_distribution<double> noise_vx(0.0, 0.0025);
        std::normal_distribution<double> noise_wz(0.0, 0.004);
        odom_vx_ = state_.vx * slip_scale_vx_ + noise_vx(odom_rng_);
        odom_vy_ = state_.vy;
        odom_wz_ = state_.wz * slip_scale_wz_ + yaw_drift_bias_ + noise_wz(odom_rng_);
        const double oc = std::cos(odom_yaw_);
        const double os = std::sin(odom_yaw_);
        odom_x_ += (odom_vx_ * oc - odom_vy_ * os) * dt;
        odom_y_ += (odom_vx_ * os + odom_vy_ * oc) * dt;
        odom_yaw_ = normalizeAngle(odom_yaw_ + odom_wz_ * dt);
    } else {
        odom_vx_ = 0.0;
        odom_vy_ = 0.0;
        odom_wz_ = 0.0;
    }
}

nav_msgs::Odometry VehicleModel::getOdometry(double sim_time, uint32_t seq) const {
    nav_msgs::Odometry msg;
    msg.header.seq = seq;
    msg.header.stamp = mini_ros::Time::fromSec(sim_time);
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_footprint";

    msg.pose.position.x = odom_x_;
    msg.pose.position.y = odom_y_;
    msg.pose.position.z = 0.0;
    msg.pose.orientation = geometry_msgs::Quaternion::fromYaw(odom_yaw_);

    msg.twist.linear.x = odom_vx_;
    msg.twist.linear.y = odom_vy_;
    msg.twist.angular.z = odom_wz_;
    return msg;
}

std::array<std::pair<double, double>, 4> VehicleModel::getWheelCentersWorld() const {
    const double hx = 0.5 * v_params_.wheelbase;
    const double hy = 0.5 * v_params_.track;
    const std::array<std::pair<double, double>, 4> local = {{
        { hx,  hy},  // FL
        { hx, -hy},  // FR
        {-hx,  hy},  // RL
        {-hx, -hy}   // RR
    }};
    const double c = std::cos(state_.theta);
    const double s = std::sin(state_.theta);
    std::array<std::pair<double, double>, 4> world;
    for (size_t i = 0; i < 4; ++i) {
        world[i] = {
            state_.x + local[i].first * c - local[i].second * s,
            state_.y + local[i].first * s + local[i].second * c
        };
    }
    return world;
}

std::pair<double, double> VehicleModel::getCameraPosWorld(const CameraParams& cam) const {
    const double c = std::cos(state_.theta);
    const double s = std::sin(state_.theta);
    return {
        state_.x + cam.mount_x * c - cam.mount_y * s,
        state_.y + cam.mount_x * s + cam.mount_y * c
    };
}

}  // namespace sim
