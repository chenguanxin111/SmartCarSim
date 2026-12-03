#pragma once

#include "mini_ros/Messages.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace net {

constexpr uint32_t kFrameMagic = 0x53435331u;  // "SCS1"
constexpr size_t kFrameHeaderBytes = 16;
constexpr uint32_t kMaxPayloadBytes = 16u * 1024u * 1024u;

enum class MsgType : uint16_t {
    CAMERA_IMAGE = 1,
    ODOM = 2,
    SIM_RESET = 3,
    CMD_VEL = 4,
    VOICE_ANNOUNCE = 5,
    DEBUG_IMAGE = 6,
    CLIENT_HELLO = 7,
    CLIENT_TELEMETRY = 8
};

struct FrameHeader {
    uint32_t magic = kFrameMagic;
    uint16_t msg_type = 0;
    uint16_t flags = 0;
    uint32_t payload_size = 0;
    uint32_t reserved = 0;
};

struct SimResetMsg {
    uint32_t reset_id = 0;
    uint32_t seed = 0;
    uint32_t map_id = 3;
};

struct ClientHelloMsg {
    std::string name;
    std::string lang;
};

struct ClientTelemetryMsg {
    double compute_ms = 0.0;
    std::string state_text;
};

class ByteWriter {
public:
    void reserve(size_t n) { buf_.reserve(n); }

    void writeU16(uint16_t v) {
        buf_.push_back(static_cast<uint8_t>(v & 0xFFu));
        buf_.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    }

    void writeU32(uint32_t v) {
        buf_.push_back(static_cast<uint8_t>(v & 0xFFu));
        buf_.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
        buf_.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
        buf_.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
    }

    void writeF64(double v) {
        uint64_t bits = 0;
        std::memcpy(&bits, &v, sizeof(bits));
        for (int i = 0; i < 8; ++i) {
            buf_.push_back(static_cast<uint8_t>((bits >> (8 * i)) & 0xFFu));
        }
    }

    void writeString(const std::string& s) {
        writeU32(static_cast<uint32_t>(s.size()));
        if (!s.empty()) {
            const auto* p = reinterpret_cast<const uint8_t*>(s.data());
            buf_.insert(buf_.end(), p, p + s.size());
        }
    }

    void writeBytes(const uint8_t* data, uint32_t len) {
        writeU32(len);
        if (len > 0 && data) {
            buf_.insert(buf_.end(), data, data + len);
        }
    }

    std::vector<uint8_t> take() { return std::move(buf_); }

private:
    std::vector<uint8_t> buf_;
};

class ByteReader {
public:
    ByteReader(const uint8_t* data, size_t size) : data_(data), size_(size) {}

    bool readU16(uint16_t& out) {
        if (pos_ + 2 > size_) return false;
        out = static_cast<uint16_t>(data_[pos_]) |
              (static_cast<uint16_t>(data_[pos_ + 1]) << 8);
        pos_ += 2;
        return true;
    }

    bool readU32(uint32_t& out) {
        if (pos_ + 4 > size_) return false;
        out = static_cast<uint32_t>(data_[pos_]) |
              (static_cast<uint32_t>(data_[pos_ + 1]) << 8) |
              (static_cast<uint32_t>(data_[pos_ + 2]) << 16) |
              (static_cast<uint32_t>(data_[pos_ + 3]) << 24);
        pos_ += 4;
        return true;
    }

    bool readF64(double& out) {
        if (pos_ + 8 > size_) return false;
        uint64_t bits = 0;
        for (int i = 0; i < 8; ++i) {
            bits |= static_cast<uint64_t>(data_[pos_ + i]) << (8 * i);
        }
        std::memcpy(&out, &bits, sizeof(out));
        pos_ += 8;
        return true;
    }

    bool readString(std::string& out) {
        uint32_t len = 0;
        if (!readU32(len)) return false;
        if (pos_ + len > size_) return false;
        out.assign(reinterpret_cast<const char*>(data_ + pos_), len);
        pos_ += len;
        return true;
    }

    bool readBytesView(const uint8_t*& ptr, uint32_t& len) {
        if (!readU32(len)) return false;
        if (pos_ + len > size_) return false;
        ptr = data_ + pos_;
        pos_ += len;
        return true;
    }

private:
    const uint8_t* data_ = nullptr;
    size_t size_ = 0;
    size_t pos_ = 0;
};

inline void encodeHeader(uint8_t out[kFrameHeaderBytes], MsgType type, uint32_t payload_size,
                         uint16_t flags = 0, uint32_t reserved = 0) {
    ByteWriter w;
    w.reserve(kFrameHeaderBytes);
    w.writeU32(kFrameMagic);
    w.writeU16(static_cast<uint16_t>(type));
    w.writeU16(flags);
    w.writeU32(payload_size);
    w.writeU32(reserved);
    auto v = w.take();
    std::memcpy(out, v.data(), kFrameHeaderBytes);
}

inline bool decodeHeader(const uint8_t in[kFrameHeaderBytes], FrameHeader& hdr) {
    ByteReader r(in, kFrameHeaderBytes);
    return r.readU32(hdr.magic) &&
           r.readU16(hdr.msg_type) &&
           r.readU16(hdr.flags) &&
           r.readU32(hdr.payload_size) &&
           r.readU32(hdr.reserved);
}

inline std::vector<uint8_t> encodeCameraImage(const sensor_msgs::Image& img) {
    cv::Mat continuous = img.data.isContinuous() ? img.data : img.data.clone();
    const uint32_t width = static_cast<uint32_t>(continuous.cols);
    const uint32_t height = static_cast<uint32_t>(continuous.rows);
    const uint32_t data_len = static_cast<uint32_t>(continuous.total() * continuous.elemSize());
    const std::string enc = img.encoding.empty() ? "bgr8" : img.encoding;

    ByteWriter w;
    w.reserve(32 + enc.size() + data_len);
    w.writeU32(img.header.seq);
    w.writeF64(img.header.stamp.sec);
    w.writeU32(width);
    w.writeU32(height);
    w.writeString(enc);
    w.writeBytes(continuous.empty() ? nullptr : continuous.data, data_len);
    return w.take();
}

inline bool decodeCameraImage(const std::vector<uint8_t>& buf, sensor_msgs::Image& out) {
    ByteReader r(buf.data(), buf.size());
    uint32_t seq = 0, width = 0, height = 0, data_len = 0;
    double stamp = 0.0;
    std::string enc;
    const uint8_t* ptr = nullptr;
    if (!r.readU32(seq) || !r.readF64(stamp) || !r.readU32(width) || !r.readU32(height) ||
        !r.readString(enc) || !r.readBytesView(ptr, data_len)) {
        return false;
    }
    if (width == 0 || height == 0 || width > 4096 || height > 4096) return false;
    const size_t expected_bgr = static_cast<size_t>(width) * static_cast<size_t>(height) * 3u;
    if (data_len != expected_bgr) return false;

    out.header.seq = seq;
    out.header.stamp = mini_ros::Time::fromSec(stamp);
    out.header.frame_id = "camera_frame";
    out.width = static_cast<int>(width);
    out.height = static_cast<int>(height);
    out.encoding = enc;
    out.data = cv::Mat(static_cast<int>(height), static_cast<int>(width), CV_8UC3);
    std::memcpy(out.data.data, ptr, data_len);
    return true;
}

inline std::vector<uint8_t> encodeOdom(const nav_msgs::Odometry& odom) {
    ByteWriter w;
    w.reserve(60);
    w.writeU32(odom.header.seq);
    w.writeF64(odom.header.stamp.sec);
    w.writeF64(odom.pose.position.x);
    w.writeF64(odom.pose.position.y);
    w.writeF64(odom.pose.orientation.toYaw());
    w.writeF64(odom.twist.linear.x);
    w.writeF64(odom.twist.linear.y);
    w.writeF64(odom.twist.angular.z);
    return w.take();
}

inline bool decodeOdom(const std::vector<uint8_t>& buf, nav_msgs::Odometry& out) {
    ByteReader r(buf.data(), buf.size());
    uint32_t seq = 0;
    double stamp = 0.0, x = 0.0, y = 0.0, yaw = 0.0, vx = 0.0, vy = 0.0, wz = 0.0;
    if (!r.readU32(seq) || !r.readF64(stamp) || !r.readF64(x) || !r.readF64(y) ||
        !r.readF64(yaw) || !r.readF64(vx) || !r.readF64(vy) || !r.readF64(wz)) {
        return false;
    }
    out.header.seq = seq;
    out.header.stamp = mini_ros::Time::fromSec(stamp);
    out.header.frame_id = "odom";
    out.child_frame_id = "base_footprint";
    out.pose.position = {x, y, 0.0};
    out.pose.orientation = geometry_msgs::Quaternion::fromYaw(yaw);
    out.twist.linear = {vx, vy, 0.0};
    out.twist.angular = {0.0, 0.0, wz};
    return true;
}

inline std::vector<uint8_t> encodeSimReset(const SimResetMsg& msg) {
    ByteWriter w;
    w.reserve(12);
    w.writeU32(msg.reset_id);
    w.writeU32(msg.seed);
    w.writeU32(msg.map_id);
    return w.take();
}

inline bool decodeSimReset(const std::vector<uint8_t>& buf, SimResetMsg& out) {
    ByteReader r(buf.data(), buf.size());
    return r.readU32(out.reset_id) && r.readU32(out.seed) && r.readU32(out.map_id);
}

inline std::vector<uint8_t> encodeCmdVel(const geometry_msgs::Twist& cmd) {
    ByteWriter w;
    w.reserve(24);
    w.writeF64(cmd.linear.x);
    w.writeF64(cmd.linear.y);
    w.writeF64(cmd.angular.z);
    return w.take();
}

inline bool decodeCmdVel(const std::vector<uint8_t>& buf, geometry_msgs::Twist& out) {
    ByteReader r(buf.data(), buf.size());
    out = geometry_msgs::Twist{};
    return r.readF64(out.linear.x) && r.readF64(out.linear.y) && r.readF64(out.angular.z);
}

inline std::vector<uint8_t> encodeVoiceAnnounce(const std::string& text) {
    ByteWriter w;
    w.reserve(4 + text.size());
    w.writeString(text);
    return w.take();
}

inline bool decodeVoiceAnnounce(const std::vector<uint8_t>& buf, std::string& out) {
    ByteReader r(buf.data(), buf.size());
    return r.readString(out);
}

inline std::vector<uint8_t> encodeDebugImage(const sensor_msgs::Image& img) {
    cv::Mat continuous = img.data.isContinuous() ? img.data : img.data.clone();
    const uint32_t width = static_cast<uint32_t>(continuous.cols);
    const uint32_t height = static_cast<uint32_t>(continuous.rows);
    const uint32_t data_len = static_cast<uint32_t>(continuous.total() * continuous.elemSize());
    const std::string enc = img.encoding.empty() ? "bgr8" : img.encoding;

    ByteWriter w;
    w.reserve(20 + enc.size() + data_len);
    w.writeU32(width);
    w.writeU32(height);
    w.writeString(enc);
    w.writeBytes(continuous.empty() ? nullptr : continuous.data, data_len);
    return w.take();
}

inline bool decodeDebugImage(const std::vector<uint8_t>& buf, cv::Mat& out) {
    ByteReader r(buf.data(), buf.size());
    uint32_t width = 0, height = 0, data_len = 0;
    std::string enc;
    const uint8_t* ptr = nullptr;
    if (!r.readU32(width) || !r.readU32(height) || !r.readString(enc) ||
        !r.readBytesView(ptr, data_len)) {
        return false;
    }
    if (width == 0 || height == 0 || width > 2048 || height > 2048) return false;
    if (enc == "bgr8") {
        const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height) * 3u;
        if (data_len != expected) return false;
        out = cv::Mat(static_cast<int>(height), static_cast<int>(width), CV_8UC3);
        std::memcpy(out.data, ptr, data_len);
        return true;
    }
    return false;
}

inline std::vector<uint8_t> encodeClientHello(const ClientHelloMsg& msg) {
    ByteWriter w;
    w.reserve(8 + msg.name.size() + msg.lang.size());
    w.writeString(msg.name);
    w.writeString(msg.lang);
    return w.take();
}

inline bool decodeClientHello(const std::vector<uint8_t>& buf, ClientHelloMsg& out) {
    ByteReader r(buf.data(), buf.size());
    return r.readString(out.name) && r.readString(out.lang);
}

inline std::vector<uint8_t> encodeClientTelemetry(const ClientTelemetryMsg& msg) {
    ByteWriter w;
    w.reserve(12 + msg.state_text.size());
    w.writeF64(msg.compute_ms);
    w.writeString(msg.state_text);
    return w.take();
}

inline bool decodeClientTelemetry(const std::vector<uint8_t>& buf, ClientTelemetryMsg& out) {
    ByteReader r(buf.data(), buf.size());
    return r.readF64(out.compute_ms) && r.readString(out.state_text);
}

}  // namespace net
