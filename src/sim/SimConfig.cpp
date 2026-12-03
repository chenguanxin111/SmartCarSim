#include "sim/SimConfig.h"
#include "sim/JsonLite.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace sim {

std::string resolveConfigPath(const std::string& explicitPath) {
    namespace fs = std::filesystem;
    if (!explicitPath.empty()) {
        if (fs::exists(explicitPath)) return explicitPath;
    }
    const char* candidates[] = {
        "sim_config.json",
        "../sim_config.json",
        "../../sim_config.json",
        "SmartCarSim/sim_config.json"
    };
    for (const char* p : candidates) {
        if (fs::exists(p)) return p;
    }
    return explicitPath;
}

SimConfig loadSimConfig(const std::string& jsonPath) {
    SimConfig cfg;
    if (jsonPath.empty()) return cfg;

    std::ifstream ifs(jsonPath);
    if (!ifs.is_open()) {
        std::cerr << "[SimConfig] Could not open '" << jsonPath << "', using defaults.\n";
        return cfg;
    }

    std::ostringstream oss;
    oss << ifs.rdbuf();
    try {
        JsonValue root = parseJsonString(oss.str());
        cfg.loaded_from = jsonPath;

        if (const JsonValue* v = root.get("vehicle")) {
            cfg.vehicle.wheel_radius = v->getNumber("wheel_radius", cfg.vehicle.wheel_radius);
            cfg.vehicle.wheel_width = v->getNumber("wheel_width", cfg.vehicle.wheel_width);
            cfg.vehicle.wheelbase = v->getNumber("wheelbase", cfg.vehicle.wheelbase);
            cfg.vehicle.track = v->getNumber("track", cfg.vehicle.track);
            cfg.vehicle.body_length = v->getNumber("body_outer_length_approx", cfg.vehicle.body_length);
            cfg.vehicle.body_width = v->getNumber("body_outer_width_approx", cfg.vehicle.body_width);
        }

        if (const JsonValue* c = root.get("camera")) {
            if (const JsonValue* st = c->get("stream")) {
                cfg.camera.width = st->getInt("width", cfg.camera.width);
                cfg.camera.height = st->getInt("height", cfg.camera.height);
                cfg.camera.fps = st->getInt("fps", cfg.camera.fps);
            }
            if (const JsonValue* in = c->get("intrinsics")) {
                cfg.camera.fx = in->getNumber("fx", cfg.camera.fx);
                cfg.camera.fy = in->getNumber("fy", cfg.camera.fy);
                cfg.camera.cx = in->getNumber("cx", cfg.camera.cx);
                cfg.camera.cy = in->getNumber("cy", cfg.camera.cy);
            }
            if (const JsonValue* dist = c->get("distortion")) {
                cfg.camera.k1 = dist->getNumber("k1", cfg.camera.k1);
                cfg.camera.k2 = dist->getNumber("k2", cfg.camera.k2);
                cfg.camera.p1 = dist->getNumber("p1", cfg.camera.p1);
                cfg.camera.p2 = dist->getNumber("p2", cfg.camera.p2);
                cfg.camera.k3 = dist->getNumber("k3", cfg.camera.k3);
            }
            if (const JsonValue* m = c->get("mount")) {
                cfg.camera.mount_x = m->getNumber("x_from_center", cfg.camera.mount_x);
                cfg.camera.mount_y = m->getNumber("y_from_center", cfg.camera.mount_y);
                cfg.camera.mount_z = m->getNumber("height", cfg.camera.mount_z);
                cfg.camera.pitch_deg = m->getNumber("pitch_deg", cfg.camera.pitch_deg);
                cfg.camera.yaw_deg = m->getNumber("yaw_deg", cfg.camera.yaw_deg);
                cfg.camera.roll_deg = m->getNumber("roll_deg", cfg.camera.roll_deg);
            }
        }

        if (const JsonValue* mm = root.get("motion_model")) {
            cfg.motion.control_rate_hz = mm->getNumber("control_rate_hz", cfg.motion.control_rate_hz);
            cfg.motion.odom_rate_hz = mm->getNumber("odom_rate_hz", cfg.motion.odom_rate_hz);
            cfg.motion.integration_hz = mm->getNumber("integration_hz", cfg.motion.integration_hz);
            if (const JsonValue* lim = mm->get("limits")) {
                cfg.motion.max_vx = lim->getNumber("max_vx", cfg.motion.max_vx);
                cfg.motion.max_vy = lim->getNumber("max_vy", cfg.motion.max_vy);
                cfg.motion.max_wz = lim->getNumber("max_wz", cfg.motion.max_wz);
            }
            if (const JsonValue* resp = mm->get("response")) {
                cfg.motion.gain_vx = resp->getNumber("gain_vx", cfg.motion.gain_vx);
                cfg.motion.gain_wz = resp->getNumber("gain_wz", cfg.motion.gain_wz);
                cfg.motion.delay_s = resp->getNumber("delay_s", cfg.motion.delay_s);
                cfg.motion.tau_s = resp->getNumber("tau_s", cfg.motion.tau_s);
            }
        }

        if (const JsonValue* ros = root.get("ros_interface")) {
            cfg.motion.cmd_timeout_s = ros->getNumber("cmd_timeout_s", cfg.motion.cmd_timeout_s);
        }

        if (const JsonValue* tr = root.get("track")) {
            cfg.track.lane_width = tr->getNumber("lane_width", cfg.track.lane_width);
            cfg.track.line_width = tr->getNumber("line_width", cfg.track.line_width);
            cfg.track.finish_box_size = tr->getNumber("finish_box_size", cfg.track.finish_box_size);
            cfg.track.map_resolution = tr->getNumber("map_resolution", cfg.track.map_resolution);
        }
    } catch (const std::exception& e) {
        std::cerr << "[SimConfig] JSON parse warning (" << e.what() << "), falling back to defaults.\n";
    }

    return cfg;
}

}  // namespace sim
