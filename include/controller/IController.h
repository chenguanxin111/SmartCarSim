#pragma once

#include "mini_ros/MiniRos.h"
#include "sim/SimConfig.h"

#include <string>

namespace ctrl {

struct ControllerTelemetry {
    double compute_ms = 0.0;
    std::string state_text = "IDLE";
};

class IController {
public:
    virtual ~IController() = default;
    virtual std::string name() const = 0;
    virtual void init(mini_ros::NodeHandle& nh, const sim::SimConfig& cfg) = 0;
    virtual void reset() = 0;
    virtual ControllerTelemetry getTelemetry() const = 0;
};

}  // namespace ctrl
