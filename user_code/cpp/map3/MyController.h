#pragma once

#include "controller/IController.h"

#include <cstdint>
#include <mutex>

namespace ctrl {

/**
 * Map 3 (考核关卡) 用户控制主控类 (必须保留类名 ctrl::MyController)
 * 允许在 user_code/cpp/map3/ 下继续拆分多个 .h / .cpp 文件与参数文件，CMake 会自动编译收录。
 */
class MyController : public IController {
public:
    std::string name() const override { return "MyController_map3"; }
    void init(mini_ros::NodeHandle& nh, const sim::SimConfig& cfg) override;
    void reset() override;
    ControllerTelemetry getTelemetry() const override;

private:
    void loadUserParams();
    void onImage(const sensor_msgs::Image& msg);
    void onOdom(const nav_msgs::Odometry& msg);

    sim::SimConfig cfg_{};
    mini_ros::Publisher<geometry_msgs::Twist> cmd_pub_;
    mini_ros::Publisher<std_msgs::String> voice_pub_;
    mini_ros::Publisher<sensor_msgs::Image> debug_pub_;  // 可选：发布到 /debug/image 显示在右下小窗
    mini_ros::Subscriber img_sub_;
    mini_ros::Subscriber odom_sub_;

    mutable std::mutex mtx_;
    ControllerTelemetry telemetry_{};

    double example_speed_ = 0.10;

    // /odom 缓存（发车及重置后从 0,0,0 起算，非绝对坐标）
    double odom_x_ = 0.0;
    double odom_y_ = 0.0;
    double odom_yaw_ = 0.0;
    double odom_vx_ = 0.0;
    double odom_wz_ = 0.0;

    uint64_t frame_count_ = 0;
};

}  // namespace ctrl
