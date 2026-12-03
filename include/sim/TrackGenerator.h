#pragma once

#include "sim/SimConfig.h"
#include "sim/VehicleModel.h"

#include <opencv2/core.hpp>

#include <cstdint>
#include <vector>

namespace sim {

struct CenterlinePoint {
    double x = 0.0;
    double y = 0.0;
    double psi = 0.0;
    double kappa = 0.0;
    double s = 0.0;
};

struct TrackQuery {
    double s = 0.0;
    double progress = 0.0;
    double signed_cte = 0.0;
    double yaw_err = 0.0;
    double finish_local_u = 0.0;
    double finish_local_v = 0.0;
    int box_index = -1;  // 0=SINGLE/LEFT, 1=RIGHT
    bool inside_finish_box = false;
    bool past_exit = false;
};

class TrackGenerator {
public:
    explicit TrackGenerator(const TrackParams& params);

    void generate(uint32_t seed);
    void setTrackType(TrackType t) { params_.track_type = t; }
    TrackType trackType() const { return params_.track_type; }

    uint32_t seed() const { return seed_; }
    const TrackParams& params() const { return params_; }
    double totalLength() const { return total_length_; }

    VehiclePose2D getStartPose() const { return start_pose_; }
    VehiclePose2D getFinishAnchor() const {
        return finish_anchors_.empty() ? VehiclePose2D{} : finish_anchors_.front();
    }
    const std::vector<VehiclePose2D>& finishAnchors() const { return finish_anchors_; }
    bool hasTrafficLight() const { return isYMap(params_.track_type); }
    VehiclePose2D trafficLightAnchor() const { return traffic_light_anchor_; }
    TrafficLightState defaultTrafficLightState() const { return default_tl_state_; }
    double finishBackX() const { return finish_back_x_; }
    double junctionBarX() const { return junction_bar_x_; }

    TrackQuery queryTrackPose(double wx, double wy, double theta) const;
    bool isPenaltyLineAtWorld(double wx, double wy) const;
    bool checkWheelPatchOnPenaltyLine(double wcx, double wcy, double theta,
                                      double half_len, double half_wid) const;

    const cv::Mat& topDownMap() const { return map_bgr_; }
    const cv::Mat& penaltyMask() const { return penalty_mask_; }
    const std::vector<CenterlinePoint>& centerline() const { return centerline_; }
    const std::vector<std::vector<CenterlinePoint>>& branchCenterlines() const { return branches_; }
    const std::vector<cv::Point2d>& leftEdge() const { return left_edge_; }
    const std::vector<cv::Point2d>& rightEdge() const { return right_edge_; }
    const std::vector<std::vector<cv::Point2d>>& finishBoxOutlines() const { return finish_outlines_; }
    void getTightWorldBounds(double& min_x, double& max_x, double& min_y, double& max_y) const;

    double originX() const { return origin_x_; }
    double originYTop() const { return origin_y_top_; }
    double resolution() const { return params_.map_resolution; }
    cv::Scalar floorColorBgr() const { return floor_bgr_; }

    cv::Point2d worldToMapPx(double wx, double wy) const {
        return cv::Point2d((wx - origin_x_) / params_.map_resolution,
                           (origin_y_top_ - wy) / params_.map_resolution);
    }

private:
    void generateSCurve(uint32_t seed);
    void generateYJunction(uint32_t seed);
    void rasterizeMap(const std::vector<std::vector<cv::Point2d>>& visual_polylines,
                      const std::vector<std::vector<cv::Point2d>>& penalty_polylines,
                      const std::vector<std::vector<cv::Point2d>>& safe_gap_spans = {});

    TrackParams params_;
    uint32_t seed_ = 42;
    double total_length_ = 0.0;
    VehiclePose2D start_pose_{0.18, 0.0, 0.0};
    std::vector<VehiclePose2D> finish_anchors_;
    VehiclePose2D traffic_light_anchor_{};
    TrafficLightState default_tl_state_ = TrafficLightState::GREEN_LEFT;
    double finish_back_x_ = 0.0;
    double junction_bar_x_ = 0.0;

    std::vector<CenterlinePoint> centerline_;
    std::vector<std::vector<CenterlinePoint>> branches_;
    std::vector<cv::Point2d> left_edge_;
    std::vector<cv::Point2d> right_edge_;
    std::vector<std::vector<cv::Point2d>> finish_outlines_;
    std::vector<std::vector<cv::Point2d>> all_draw_polylines_;

    cv::Mat map_bgr_;
    cv::Mat penalty_mask_;
    double origin_x_ = 0.0;
    double origin_y_top_ = 0.0;
    cv::Scalar floor_bgr_{115, 25, 25};   // Deep blue BGR
    cv::Scalar line_bgr_{242, 245, 248};  // White BGR
};

}  // namespace sim
