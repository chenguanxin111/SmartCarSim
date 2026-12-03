#pragma once

#include <opencv2/core.hpp>

#include <cmath>
#include <cstdint>
#include <string>

namespace mini_ros {

struct Time {
    double sec = 0.0;

    double toSec() const { return sec; }
    static Time fromSec(double s) { return Time{s}; }
};

}  // namespace mini_ros

namespace std_msgs {

struct Header {
    uint32_t seq = 0;
    mini_ros::Time stamp{};
    std::string frame_id;
};

struct String {
    std::string data;
};

}  // namespace std_msgs

namespace geometry_msgs {

struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Twist {
    Vector3 linear;
    Vector3 angular;
};

struct Point {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Quaternion {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;

    static Quaternion fromYaw(double yaw) {
        Quaternion q;
        q.z = std::sin(0.5 * yaw);
        q.w = std::cos(0.5 * yaw);
        return q;
    }

    double toYaw() const {
        return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    }
};

struct Pose {
    Point position;
    Quaternion orientation;
};

}  // namespace geometry_msgs

namespace nav_msgs {

struct Odometry {
    std_msgs::Header header;
    std::string child_frame_id;
    geometry_msgs::Pose pose;
    geometry_msgs::Twist twist;
};

}  // namespace nav_msgs

namespace sensor_msgs {

struct Image {
    std_msgs::Header header;
    int width = 0;
    int height = 0;
    std::string encoding = "bgr8";
    cv::Mat data;  // Shallow reference-counted handle avoids unnecessary deep copies
};

}  // namespace sensor_msgs
