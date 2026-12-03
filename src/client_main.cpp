#include "MyController.h"
#include "mini_ros/MiniRos.h"
#include "net/TcpTransport.h"
#include "sim/SimConfig.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>

namespace {

std::atomic<bool> g_stop_requested{false};

void onSignal(int) {
    g_stop_requested.store(true, std::memory_order_release);
}

struct ClientCli {
    std::string host = "127.0.0.1";
    uint16_t port = 9000;
    std::string config_path;
};

ClientCli parseArgs(int argc, char** argv) {
    ClientCli opt;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto nextVal = [&](std::string& out) -> bool {
            if (i + 1 < argc) {
                out = argv[++i];
                return true;
            }
            return false;
        };
        if (arg == "--host") {
            nextVal(opt.host);
        } else if (arg == "--port") {
            std::string v;
            if (nextVal(v)) opt.port = static_cast<uint16_t>(std::stoul(v));
        } else if (arg == "--config") {
            nextVal(opt.config_path);
        }
    }
    return opt;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    ClientCli opt = parseArgs(argc, argv);

    std::string cfg_path = sim::resolveConfigPath(opt.config_path);
    sim::SimConfig cfg = sim::loadSimConfig(cfg_path);

    auto bus = std::make_shared<mini_ros::TopicBus>();
    mini_ros::NodeHandle ctrl_nh(bus);
    mini_ros::NodeHandle bridge_nh(bus);

    auto controller = std::make_unique<ctrl::MyController>();
    controller->init(ctrl_nh, cfg);

    net::SimTcpClient tcp;

    auto img_pub = bridge_nh.advertise<sensor_msgs::Image>("/camera/image_raw", 2);
    auto odom_pub = bridge_nh.advertise<nav_msgs::Odometry>("/odom", 4);

    auto cmd_sub = bridge_nh.subscribe<geometry_msgs::Twist>(
        "/cmd_vel", 8,
        [&](const geometry_msgs::Twist& msg) {
            tcp.sendCmdVel(msg);
        });

    auto voice_sub = bridge_nh.subscribe<std_msgs::String>(
        "/voice/announce", 4,
        [&](const std_msgs::String& msg) {
            tcp.sendVoiceAnnounce(msg.data);
        });

    auto dbg_sub = bridge_nh.subscribe<sensor_msgs::Image>(
        "/debug/image", 2,
        [&](const sensor_msgs::Image& msg) {
            if (!msg.data.empty()) {
                tcp.sendDebugImage(msg);
            }
        });

    tcp.start(opt.host, opt.port, controller->name(), "C++");
    std::cout << "[UserController] Connecting to " << opt.host << ":" << opt.port
              << " (" << controller->name() << ")...\n";

    auto last_tel_time = std::chrono::steady_clock::now();

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        tcp.waitForEvent(30);

        net::SimResetMsg rmsg;
        while (tcp.popSimReset(rmsg)) {
            bus->clearQueues();
            bus->setSimTime(0.0);
            controller->reset();
            std::cout << "[UserController] Reset triggered by simulator (reset_id="
                      << rmsg.reset_id << ", seed=" << rmsg.seed
                      << ", map=" << rmsg.map_id << ")\n";
        }

        nav_msgs::Odometry odom;
        if (tcp.popLatestOdom(odom)) {
            bus->setSimTime(odom.header.stamp.sec);
            odom_pub.publish(odom);
            bus->spinOnce();
        }

        sensor_msgs::Image img;
        if (tcp.popLatestCameraImage(img)) {
            bus->setSimTime(img.header.stamp.sec);
            img_pub.publish(img);
            bus->spinOnce();

            const auto tel = controller->getTelemetry();
            tcp.sendTelemetry(tel.compute_ms, tel.state_text);
            last_tel_time = std::chrono::steady_clock::now();
        } else {
            auto now = std::chrono::steady_clock::now();
            if (tcp.isConnected() &&
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_tel_time).count() >= 500) {
                const auto tel = controller->getTelemetry();
                tcp.sendTelemetry(tel.compute_ms, tel.state_text);
                last_tel_time = now;
            }
        }
    }

    tcp.stop();
    std::cout << "[UserController] Exited.\n";
    return 0;
}
