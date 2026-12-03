#include "MyController.h"
#include "sim/JsonLite.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace ctrl {

void MyController::loadUserParams() {
    namespace fs = std::filesystem;
    const char* candidates[] = {
        "user_code/cpp/map2/params.json",
        "../user_code/cpp/map2/params.json",
        "../../user_code/cpp/map2/params.json",
        "SmartCarSim/user_code/cpp/map2/params.json"
    };
    for (const char* path : candidates) {
        if (!fs::exists(path)) continue;
        std::ifstream ifs(path);
        if (!ifs.is_open()) continue;
        std::ostringstream oss;
        oss << ifs.rdbuf();
        try {
            sim::JsonValue root = sim::parseJsonString(oss.str());
            example_speed_ = root.getNumber("example_speed", example_speed_);
            std::cout << "[MyController_map2] Loaded params: " << path << "\n";
        } catch (const std::exception& e) {
            std::cerr << "[MyController_map2] Failed to parse " << path << ": " << e.what() << "\n";
        }
        return;
    }
}

void MyController::init(mini_ros::NodeHandle& nh, const sim::SimConfig& cfg) {
    cfg_ = cfg;
    loadUserParams();
    reset();

    cmd_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 8);
    voice_pub_ = nh.advertise<std_msgs::String>("/voice/announce", 4);
    debug_pub_ = nh.advertise<sensor_msgs::Image>("/debug/image", 2);

    img_sub_ = nh.subscribe<sensor_msgs::Image>(
        "/camera/image_raw", 2,
        [this](const sensor_msgs::Image& msg) { onImage(msg); });
    odom_sub_ = nh.subscribe<nav_msgs::Odometry>(
        "/odom", 4,
        [this](const nav_msgs::Odometry& msg) { onOdom(msg); });
}

void MyController::reset() {
    // 仿真端连接或按 [R] 重置时会自动调用本函数；请在此复位用户自定义状态与缓存
    std::lock_guard<std::mutex> lock(mtx_);
    odom_x_ = 0.0;
    odom_y_ = 0.0;
    odom_yaw_ = 0.0;
    odom_vx_ = 0.0;
    odom_wz_ = 0.0;
    frame_count_ = 0;

    telemetry_ = ControllerTelemetry{};
    telemetry_.state_text = "READY";
}

void MyController::onOdom(const nav_msgs::Odometry& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    odom_x_ = msg.pose.position.x;
    odom_y_ = msg.pose.position.y;
    odom_yaw_ = msg.pose.orientation.toYaw();
    odom_vx_ = msg.twist.linear.x;
    odom_wz_ = msg.twist.angular.z;
}

void MyController::onImage(const sensor_msgs::Image& msg) {
    if (msg.data.empty()) return;
    const auto t0 = std::chrono::steady_clock::now();

    // =========================================================================
    // Map 2 控制编写区（可在 user_code/cpp/map2/ 下拆分多个源码与配置文件）：
    // - 订阅输入：/camera/image_raw (640x480 bgr8), /odom (相对里程计)
    // - 控制输出：/cmd_vel (geometry_msgs::Twist)
    // - 语音播报：/voice/announce ("左转" / "右转" / "停车完成")
    // - 可选调试图：/debug/image (sensor_msgs::Image，默认不发布)
    // =========================================================================

    geometry_msgs::Twist cmd;
    cmd.linear.x = example_speed_;
    cmd.angular.z = 0.0;
    cmd_pub_.publish(cmd);

    const auto t1 = std::chrono::steady_clock::now();
    const double compute_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    std::lock_guard<std::mutex> lock(mtx_);
    ++frame_count_;
    telemetry_.compute_ms = compute_ms;
    telemetry_.state_text = "MAP2_TEMPLATE";
}

ControllerTelemetry MyController::getTelemetry() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return telemetry_;
}

}  // namespace ctrl
