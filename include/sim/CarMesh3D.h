#pragma once

#include "sim/SimConfig.h"
#include "sim/VehicleModel.h"

#include <opencv2/core.hpp>

#include <array>
#include <vector>

namespace sim {

struct Tri3D {
    cv::Vec3f v0;
    cv::Vec3f v1;
    cv::Vec3f v2;
    cv::Vec3f normal;
    cv::Vec3b color;
};

class CarMesh3D {
public:
    explicit CarMesh3D(const VehicleParams& vp, const CameraParams& cp);

    std::vector<Tri3D> buildWorldTriangles(
        const VehiclePose2D& pose,
        double wheel_spin_rad,
        const std::array<bool, 4>& wheel_on_line,
        const std::array<bool, 4>& wheel_in_box) const;

private:
    VehicleParams vp_;
    CameraParams cp_;
};

}  // namespace sim
