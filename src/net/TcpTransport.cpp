#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <csignal>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

#include "net/TcpTransport.h"

#include <chrono>
#include <cstring>
#include <iostream>

namespace net {

namespace {

#ifdef _WIN32
using SockHandle = SOCKET;
constexpr SockHandle kInvalidSock = INVALID_SOCKET;

class WsaGuard {
public:
    WsaGuard() {
        WSADATA wsa{};
        ok_ = (WSAStartup(MAKEWORD(2, 2), &wsa) == 0);
    }
    ~WsaGuard() {
        if (ok_) WSACleanup();
    }
    bool ok() const { return ok_; }
private:
    bool ok_ = false;
};

void ensureNetworkInit() {
    static WsaGuard guard;
}

void closeNativeSock(intptr_t fd) {
    if (fd != static_cast<intptr_t>(kInvalidSock) && fd >= 0) {
        closesocket(static_cast<SOCKET>(fd));
    }
}

void shutdownNativeSock(intptr_t fd) {
    if (fd != static_cast<intptr_t>(kInvalidSock) && fd >= 0) {
        shutdown(static_cast<SOCKET>(fd), SD_BOTH);
    }
}

bool waitReadable(intptr_t fd, int timeout_ms) {
    WSAPOLLFD pfd{};
    pfd.fd = static_cast<SOCKET>(fd);
    pfd.events = POLLRDNORM;
    int r = WSAPoll(&pfd, 1, timeout_ms);
    return r > 0 && (pfd.revents & (POLLRDNORM | POLLHUP | POLLERR));
}

#else
using SockHandle = int;
constexpr SockHandle kInvalidSock = -1;

void ensureNetworkInit() {
    static bool sigpipe_ignored = []() {
        std::signal(SIGPIPE, SIG_IGN);
        return true;
    }();
    (void)sigpipe_ignored;
}

void closeNativeSock(intptr_t fd) {
    if (fd >= 0) {
        ::close(static_cast<int>(fd));
    }
}

void shutdownNativeSock(intptr_t fd) {
    if (fd >= 0) {
        ::shutdown(static_cast<int>(fd), SHUT_RDWR);
    }
}

bool waitReadable(intptr_t fd, int timeout_ms) {
    struct pollfd pfd{};
    pfd.fd = static_cast<int>(fd);
    pfd.events = POLLIN;
    int r = ::poll(&pfd, 1, timeout_ms);
    return r > 0;
}
#endif

void configureConnectedSocket(intptr_t fd) {
    SockHandle s = static_cast<SockHandle>(fd);
    int nodelay = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));
#ifdef _WIN32
    DWORD timeout_ms = 2000;
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
#else
    struct timeval tv{};
    tv.tv_sec = 2;
    tv.tv_usec = 0;
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tv), sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tv), sizeof(tv));
#endif
}

bool sendAll(intptr_t fd, const uint8_t* data, size_t len) {
    SockHandle s = static_cast<SockHandle>(fd);
    size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        int n = ::send(s, reinterpret_cast<const char*>(data + sent),
                       static_cast<int>(len - sent), 0);
        if (n <= 0) return false;
#else
        ssize_t n = ::send(s, data + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
#endif
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool recvAll(intptr_t fd, uint8_t* data, size_t len, const std::atomic<bool>& running) {
    SockHandle s = static_cast<SockHandle>(fd);
    size_t got = 0;
    while (got < len) {
        if (!running.load(std::memory_order_acquire)) return false;
        if (!waitReadable(fd, 150)) {
            continue;
        }
#ifdef _WIN32
        int n = ::recv(s, reinterpret_cast<char*>(data + got),
                       static_cast<int>(len - got), 0);
        if (n <= 0) return false;
#else
        ssize_t n = ::recv(s, data + got, len - got, 0);
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
        if (n <= 0) return false;
#endif
        got += static_cast<size_t>(n);
    }
    return true;
}

bool writePacket(intptr_t fd, MsgType type, const std::vector<uint8_t>& payload) {
    uint8_t hdr[kFrameHeaderBytes];
    encodeHeader(hdr, type, static_cast<uint32_t>(payload.size()));
    if (!sendAll(fd, hdr, kFrameHeaderBytes)) return false;
    if (!payload.empty() && !sendAll(fd, payload.data(), payload.size())) return false;
    return true;
}

bool readPacket(intptr_t fd, MsgType& type, std::vector<uint8_t>& payload, const std::atomic<bool>& running) {
    uint8_t hdr_buf[kFrameHeaderBytes];
    if (!recvAll(fd, hdr_buf, kFrameHeaderBytes, running)) return false;
    FrameHeader hdr;
    if (!decodeHeader(hdr_buf, hdr) || hdr.magic != kFrameMagic || hdr.payload_size > kMaxPayloadBytes) {
        return false;
    }
    type = static_cast<MsgType>(hdr.msg_type);
    payload.resize(hdr.payload_size);
    if (hdr.payload_size > 0 && !recvAll(fd, payload.data(), hdr.payload_size, running)) {
        return false;
    }
    return true;
}

bool fillSockAddr(const std::string& host, uint16_t port, sockaddr_in& addr) {
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (host.empty() || host == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        return true;
    }
    return inet_pton(AF_INET, host.c_str(), &addr.sin_addr) == 1;
}

}  // namespace

// ============================================================================
// SimTcpServer
// ============================================================================

SimTcpServer::~SimTcpServer() {
    stop();
}

bool SimTcpServer::start(const std::string& bind_host, uint16_t port) {
    stop();
    ensureNetworkInit();

    bind_host_ = bind_host;
    port_ = port;

    SockHandle ls = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (ls == kInvalidSock) {
        std::cerr << "[SimTcpServer] Failed to create socket.\n";
        return false;
    }

    int reuse = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    sockaddr_in addr{};
    if (!fillSockAddr(bind_host_, port_, addr)) {
        std::cerr << "[SimTcpServer] Invalid bind host: " << bind_host_ << "\n";
        closeNativeSock(static_cast<intptr_t>(ls));
        return false;
    }

    if (::bind(ls, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "[SimTcpServer] Bind failed on " << bind_host_ << ":" << port_ << "\n";
        closeNativeSock(static_cast<intptr_t>(ls));
        return false;
    }

    if (::listen(ls, 4) != 0) {
        std::cerr << "[SimTcpServer] Listen failed on " << bind_host_ << ":" << port_ << "\n";
        closeNativeSock(static_cast<intptr_t>(ls));
        return false;
    }

    listen_fd_ = static_cast<intptr_t>(ls);
    running_.store(true, std::memory_order_release);
    accept_thread_ = std::thread(&SimTcpServer::acceptAndReadLoop, this);
    send_thread_ = std::thread(&SimTcpServer::sendLoop, this);
    return true;
}

void SimTcpServer::stop() {
    running_.store(false, std::memory_order_release);
    out_cv_.notify_all();

    if (listen_fd_ >= 0) {
        shutdownNativeSock(listen_fd_);
        closeNativeSock(listen_fd_);
        listen_fd_ = -1;
    }
    dropClient();

    if (accept_thread_.joinable()) accept_thread_.join();
    if (send_thread_.joinable()) send_thread_.join();
}

void SimTcpServer::dropClient() {
    intptr_t fd_to_close = -1;
    {
        std::lock_guard<std::mutex> lock(sock_mtx_);
        fd_to_close = client_fd_;
        client_fd_ = -1;
    }
    if (fd_to_close >= 0) {
        shutdownNativeSock(fd_to_close);
        closeNativeSock(fd_to_close);
    }
    client_connected_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(in_mtx_);
        client_hello_ = ClientHelloMsg{"No Client", ""};
        client_tel_ = ClientTelemetryMsg{0.0, "WAITING"};
        has_dbg_img_ = false;
        dbg_img_.release();
    }
}

bool SimTcpServer::consumeJustConnected() {
    return just_connected_.exchange(false, std::memory_order_acq_rel);
}

void SimTcpServer::publishCameraImage(const sensor_msgs::Image& img) {
    if (!isClientConnected()) return;
    auto payload = encodeCameraImage(img);
    {
        std::lock_guard<std::mutex> lock(out_mtx_);
        out_img_payload_ = std::move(payload);
        has_out_img_ = true;
    }
    out_cv_.notify_one();
}

void SimTcpServer::publishOdom(const nav_msgs::Odometry& odom) {
    if (!isClientConnected()) return;
    auto payload = encodeOdom(odom);
    {
        std::lock_guard<std::mutex> lock(out_mtx_);
        out_odom_payload_ = std::move(payload);
        has_out_odom_ = true;
    }
    out_cv_.notify_one();
}

void SimTcpServer::publishSimReset(const SimResetMsg& msg) {
    if (!isClientConnected()) return;
    auto payload = encodeSimReset(msg);
    {
        std::lock_guard<std::mutex> lock(out_mtx_);
        has_out_img_ = false;
        has_out_odom_ = false;
        if (out_resets_.size() >= 8) out_resets_.pop_front();
        out_resets_.push_back(std::move(payload));
    }
    out_cv_.notify_one();
}

std::vector<geometry_msgs::Twist> SimTcpServer::popCmdVels() {
    std::lock_guard<std::mutex> lock(in_mtx_);
    std::vector<geometry_msgs::Twist> out;
    out.swap(in_cmds_);
    return out;
}

std::vector<std::string> SimTcpServer::popVoiceAnnounces() {
    std::lock_guard<std::mutex> lock(in_mtx_);
    std::vector<std::string> out;
    out.swap(in_voices_);
    return out;
}

void SimTcpServer::getLatestDebugImage(cv::Mat& out, bool& has_dbg) const {
    std::lock_guard<std::mutex> lock(in_mtx_);
    has_dbg = has_dbg_img_ && !dbg_img_.empty();
    if (has_dbg) {
        out = dbg_img_.clone();
    } else {
        out.release();
    }
}

void SimTcpServer::clearDebugImage() {
    std::lock_guard<std::mutex> lock(in_mtx_);
    has_dbg_img_ = false;
    dbg_img_.release();
}

ServerClientInfo SimTcpServer::getClientInfo() const {
    ServerClientInfo info;
    info.connected = isClientConnected();
    std::lock_guard<std::mutex> lock(in_mtx_);
    info.name = client_hello_.name;
    info.lang = client_hello_.lang;
    info.state_text = client_tel_.state_text;
    info.compute_ms = client_tel_.compute_ms;
    return info;
}

void SimTcpServer::acceptAndReadLoop() {
    while (running_.load(std::memory_order_acquire)) {
        if (listen_fd_ < 0) break;
        if (!waitReadable(listen_fd_, 150)) continue;

        sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        SockHandle cs = ::accept(static_cast<SockHandle>(listen_fd_),
                                 reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (cs == kInvalidSock) continue;

        dropClient();
        configureConnectedSocket(static_cast<intptr_t>(cs));
        {
            std::lock_guard<std::mutex> lock(out_mtx_);
            has_out_img_ = false;
            has_out_odom_ = false;
            out_resets_.clear();
        }
        {
            std::lock_guard<std::mutex> lock(in_mtx_);
            in_cmds_.clear();
            in_voices_.clear();
            has_dbg_img_ = false;
            dbg_img_.release();
            client_hello_ = ClientHelloMsg{"Controller", ""};
            client_tel_ = ClientTelemetryMsg{0.0, "CONNECTED"};
        }
        {
            std::lock_guard<std::mutex> lock(sock_mtx_);
            client_fd_ = static_cast<intptr_t>(cs);
        }
        client_connected_.store(true, std::memory_order_release);
        just_connected_.store(true, std::memory_order_release);
        std::cout << "[SimTcpServer] Controller client connected.\n";

        while (running_.load(std::memory_order_acquire) && isClientConnected()) {
            MsgType type{};
            std::vector<uint8_t> payload;
            if (!readPacket(static_cast<intptr_t>(cs), type, payload, running_)) {
                break;
            }
            if (type == MsgType::CMD_VEL) {
                geometry_msgs::Twist cmd;
                if (decodeCmdVel(payload, cmd)) {
                    std::lock_guard<std::mutex> lock(in_mtx_);
                    if (in_cmds_.size() > 64) in_cmds_.erase(in_cmds_.begin());
                    in_cmds_.push_back(cmd);
                }
            } else if (type == MsgType::VOICE_ANNOUNCE) {
                std::string text;
                if (decodeVoiceAnnounce(payload, text)) {
                    std::lock_guard<std::mutex> lock(in_mtx_);
                    in_voices_.push_back(std::move(text));
                }
            } else if (type == MsgType::DEBUG_IMAGE) {
                cv::Mat dbg;
                if (decodeDebugImage(payload, dbg)) {
                    std::lock_guard<std::mutex> lock(in_mtx_);
                    dbg_img_ = std::move(dbg);
                    has_dbg_img_ = true;
                }
            } else if (type == MsgType::CLIENT_HELLO) {
                ClientHelloMsg hello;
                if (decodeClientHello(payload, hello)) {
                    std::lock_guard<std::mutex> lock(in_mtx_);
                    client_hello_ = std::move(hello);
                }
            } else if (type == MsgType::CLIENT_TELEMETRY) {
                ClientTelemetryMsg tel;
                if (decodeClientTelemetry(payload, tel)) {
                    std::lock_guard<std::mutex> lock(in_mtx_);
                    client_tel_ = std::move(tel);
                }
            }
        }

        std::cout << "[SimTcpServer] Controller client disconnected.\n";
        dropClient();
    }
}

void SimTcpServer::sendLoop() {
    while (running_.load(std::memory_order_acquire)) {
        MsgType msg_type{};
        std::vector<uint8_t> payload;
        {
            std::unique_lock<std::mutex> lock(out_mtx_);
            out_cv_.wait_for(lock, std::chrono::milliseconds(50), [&]() {
                return !running_.load(std::memory_order_acquire) ||
                       !out_resets_.empty() || has_out_odom_ || has_out_img_;
            });
            if (!running_.load(std::memory_order_acquire)) break;
            if (!out_resets_.empty()) {
                msg_type = MsgType::SIM_RESET;
                payload = std::move(out_resets_.front());
                out_resets_.pop_front();
            } else if (has_out_odom_) {
                msg_type = MsgType::ODOM;
                payload = std::move(out_odom_payload_);
                has_out_odom_ = false;
            } else if (has_out_img_) {
                msg_type = MsgType::CAMERA_IMAGE;
                payload = std::move(out_img_payload_);
                has_out_img_ = false;
            } else {
                continue;
            }
        }

        intptr_t fd = -1;
        {
            std::lock_guard<std::mutex> lock(sock_mtx_);
            fd = client_fd_;
        }
        if (fd < 0) continue;

        if (!writePacket(fd, msg_type, payload)) {
            dropClient();
        }
    }
}

// ============================================================================
// SimTcpClient
// ============================================================================

SimTcpClient::~SimTcpClient() {
    stop();
}

void SimTcpClient::start(const std::string& host, uint16_t port,
                         const std::string& client_name, const std::string& lang) {
    stop();
    ensureNetworkInit();
    host_ = host;
    port_ = port;
    client_name_ = client_name;
    lang_ = lang;
    running_.store(true, std::memory_order_release);
    io_thread_ = std::thread(&SimTcpClient::ioLoop, this);
}

void SimTcpClient::stop() {
    running_.store(false, std::memory_order_release);
    in_cv_.notify_all();
    closeSocket();
    if (io_thread_.joinable()) io_thread_.join();
}

void SimTcpClient::closeSocket() {
    intptr_t fd_to_close = -1;
    {
        std::lock_guard<std::mutex> lock(send_mtx_);
        fd_to_close = sock_fd_;
        sock_fd_ = -1;
    }
    if (fd_to_close >= 0) {
        shutdownNativeSock(fd_to_close);
        closeNativeSock(fd_to_close);
    }
    connected_.store(false, std::memory_order_release);
}

bool SimTcpClient::waitForEvent(int timeout_ms) {
    std::unique_lock<std::mutex> lock(in_mtx_);
    return in_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]() {
        return !running_.load(std::memory_order_acquire) ||
               !resets_.empty() || has_odom_ || has_img_;
    });
}

bool SimTcpClient::popSimReset(SimResetMsg& out) {
    std::lock_guard<std::mutex> lock(in_mtx_);
    if (resets_.empty()) return false;
    out = resets_.front();
    resets_.pop_front();
    return true;
}

bool SimTcpClient::popLatestOdom(nav_msgs::Odometry& out) {
    std::lock_guard<std::mutex> lock(in_mtx_);
    if (!has_odom_) return false;
    out = std::move(latest_odom_);
    has_odom_ = false;
    return true;
}

bool SimTcpClient::popLatestCameraImage(sensor_msgs::Image& out) {
    std::lock_guard<std::mutex> lock(in_mtx_);
    if (!has_img_) return false;
    out = std::move(latest_img_);
    has_img_ = false;
    return true;
}

bool SimTcpClient::sendFrame(MsgType type, const std::vector<uint8_t>& payload) {
    std::lock_guard<std::mutex> lock(send_mtx_);
    if (sock_fd_ < 0 || !connected_.load(std::memory_order_acquire)) return false;
    if (!writePacket(sock_fd_, type, payload)) {
        shutdownNativeSock(sock_fd_);
        closeNativeSock(sock_fd_);
        sock_fd_ = -1;
        connected_.store(false, std::memory_order_release);
        return false;
    }
    return true;
}

bool SimTcpClient::sendCmdVel(const geometry_msgs::Twist& cmd) {
    return sendFrame(MsgType::CMD_VEL, encodeCmdVel(cmd));
}

bool SimTcpClient::sendVoiceAnnounce(const std::string& text) {
    return sendFrame(MsgType::VOICE_ANNOUNCE, encodeVoiceAnnounce(text));
}

bool SimTcpClient::sendDebugImage(const sensor_msgs::Image& img) {
    return sendFrame(MsgType::DEBUG_IMAGE, encodeDebugImage(img));
}

bool SimTcpClient::sendTelemetry(double compute_ms, const std::string& state_text) {
    return sendFrame(MsgType::CLIENT_TELEMETRY, encodeClientTelemetry({compute_ms, state_text}));
}

void SimTcpClient::ioLoop() {
    while (running_.load(std::memory_order_acquire)) {
        SockHandle s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (s == kInvalidSock) {
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            continue;
        }
        sockaddr_in addr{};
        if (!fillSockAddr(host_, port_, addr) ||
            ::connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            closeNativeSock(static_cast<intptr_t>(s));
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            continue;
        }

        configureConnectedSocket(static_cast<intptr_t>(s));
        {
            std::lock_guard<std::mutex> lock(send_mtx_);
            sock_fd_ = static_cast<intptr_t>(s);
        }
        connected_.store(true, std::memory_order_release);
        std::cout << "[SimTcpClient] Connected to " << host_ << ":" << port_ << "\n";

        sendFrame(MsgType::CLIENT_HELLO, encodeClientHello({client_name_, lang_}));

        while (running_.load(std::memory_order_acquire) && connected_.load(std::memory_order_acquire)) {
            MsgType type{};
            std::vector<uint8_t> payload;
            if (!readPacket(static_cast<intptr_t>(s), type, payload, running_)) {
                break;
            }
            if (type == MsgType::CAMERA_IMAGE) {
                sensor_msgs::Image img;
                if (decodeCameraImage(payload, img)) {
                    {
                        std::lock_guard<std::mutex> lock(in_mtx_);
                        latest_img_ = std::move(img);
                        has_img_ = true;
                    }
                    in_cv_.notify_one();
                }
            } else if (type == MsgType::ODOM) {
                nav_msgs::Odometry odom;
                if (decodeOdom(payload, odom)) {
                    {
                        std::lock_guard<std::mutex> lock(in_mtx_);
                        latest_odom_ = std::move(odom);
                        has_odom_ = true;
                    }
                    in_cv_.notify_one();
                }
            } else if (type == MsgType::SIM_RESET) {
                SimResetMsg rst;
                if (decodeSimReset(payload, rst)) {
                    {
                        std::lock_guard<std::mutex> lock(in_mtx_);
                        has_img_ = false;
                        has_odom_ = false;
                        resets_.push_back(rst);
                    }
                    in_cv_.notify_one();
                }
            }
        }

        std::cout << "[SimTcpClient] Disconnected from server.\n";
        closeSocket();
        if (running_.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
    }
}

}  // namespace net
