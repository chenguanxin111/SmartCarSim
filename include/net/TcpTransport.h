#pragma once

#include "mini_ros/Messages.h"
#include "net/Protocol.h"

#include <opencv2/core.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace net {

struct ServerClientInfo {
    bool connected = false;
    std::string name = "No Client";
    std::string lang;
    std::string state_text = "WAITING";
    double compute_ms = 0.0;
};

class SimTcpServer {
public:
    SimTcpServer() = default;
    ~SimTcpServer();

    SimTcpServer(const SimTcpServer&) = delete;
    SimTcpServer& operator=(const SimTcpServer&) = delete;

    bool start(const std::string& bind_host, uint16_t port);
    void stop();

    bool isClientConnected() const { return client_connected_.load(std::memory_order_acquire); }
    bool consumeJustConnected();

    // Non-blocking latest-wins outbound calls from simulation loop
    void publishCameraImage(const sensor_msgs::Image& img);
    void publishOdom(const nav_msgs::Odometry& odom);
    void publishSimReset(const SimResetMsg& msg);

    // Inbound polls on simulation loop
    std::vector<geometry_msgs::Twist> popCmdVels();
    std::vector<std::string> popVoiceAnnounces();
    void getLatestDebugImage(cv::Mat& out, bool& has_dbg) const;
    void clearDebugImage();
    ServerClientInfo getClientInfo() const;

private:
    void acceptAndReadLoop();
    void sendLoop();
    void dropClient();

    std::string bind_host_ = "127.0.0.1";
    uint16_t port_ = 9000;

    std::atomic<bool> running_{false};
    std::atomic<bool> client_connected_{false};
    std::atomic<bool> just_connected_{false};

    intptr_t listen_fd_ = -1;
    mutable std::mutex sock_mtx_;
    intptr_t client_fd_ = -1;

    std::thread accept_thread_;
    std::thread send_thread_;

    // Outbound slots (latest-wins for image/odom, FIFO for reset)
    mutable std::mutex out_mtx_;
    std::condition_variable out_cv_;
    bool has_out_img_ = false;
    std::vector<uint8_t> out_img_payload_;
    bool has_out_odom_ = false;
    std::vector<uint8_t> out_odom_payload_;
    std::deque<std::vector<uint8_t>> out_resets_;

    // Inbound slots
    mutable std::mutex in_mtx_;
    std::vector<geometry_msgs::Twist> in_cmds_;
    std::vector<std::string> in_voices_;
    bool has_dbg_img_ = false;
    cv::Mat dbg_img_;
    ClientHelloMsg client_hello_{"No Client", ""};
    ClientTelemetryMsg client_tel_{0.0, "WAITING"};
};

class SimTcpClient {
public:
    SimTcpClient() = default;
    ~SimTcpClient();

    SimTcpClient(const SimTcpClient&) = delete;
    SimTcpClient& operator=(const SimTcpClient&) = delete;

    void start(const std::string& host, uint16_t port,
               const std::string& client_name, const std::string& lang);
    void stop();

    bool isConnected() const { return connected_.load(std::memory_order_acquire); }

    // Wait briefly until new inbound event (image, odom, or sim_reset) or timeout
    bool waitForEvent(int timeout_ms);

    bool popSimReset(SimResetMsg& out);
    bool popLatestOdom(nav_msgs::Odometry& out);
    bool popLatestCameraImage(sensor_msgs::Image& out);

    bool sendCmdVel(const geometry_msgs::Twist& cmd);
    bool sendVoiceAnnounce(const std::string& text);
    bool sendDebugImage(const sensor_msgs::Image& img);
    bool sendTelemetry(double compute_ms, const std::string& state_text);

private:
    void ioLoop();
    bool sendFrame(MsgType type, const std::vector<uint8_t>& payload);
    void closeSocket();

    std::string host_ = "127.0.0.1";
    uint16_t port_ = 9000;
    std::string client_name_ = "MyController";
    std::string lang_ = "cpp";

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};

    std::thread io_thread_;
    mutable std::mutex send_mtx_;
    intptr_t sock_fd_ = -1;

    mutable std::mutex in_mtx_;
    std::condition_variable in_cv_;
    std::deque<SimResetMsg> resets_;
    bool has_odom_ = false;
    nav_msgs::Odometry latest_odom_{};
    bool has_img_ = false;
    sensor_msgs::Image latest_img_{};
};

}  // namespace net
