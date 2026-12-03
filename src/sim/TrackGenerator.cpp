#include "sim/TrackGenerator.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace sim {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
}  // namespace

TrackGenerator::TrackGenerator(const TrackParams& params) : params_(params) {
    generate(params.seed);
}

void TrackGenerator::generate(uint32_t seed) {
    seed_ = seed;
    centerline_.clear();
    branches_.clear();
    left_edge_.clear();
    right_edge_.clear();
    finish_anchors_.clear();
    finish_outlines_.clear();
    all_draw_polylines_.clear();

    if (isYMap(params_.track_type)) {
        generateYJunction(seed);
    } else {
        generateSCurve(seed);
    }
}

void TrackGenerator::generateSCurve(uint32_t seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist_len(1.55, 2.05);
    std::uniform_real_distribution<double> dist_mid(0.25, 0.45);
    std::uniform_real_distribution<double> dist_ang_deg(26.0, 46.0);
    std::uniform_int_distribution<int> dist_sign(0, 1);

    const double L_start = 0.65;
    const double L1 = dist_len(rng);
    const double L_mid = dist_mid(rng);
    const double L2 = dist_len(rng);
    const double L_end = 0.65;

    const double s1 = (dist_sign(rng) == 0) ? 1.0 : -1.0;
    const double s2 = -s1;
    const double dtheta1 = dist_ang_deg(rng) * kDeg2Rad;
    const double dtheta2 = dist_ang_deg(rng) * kDeg2Rad;

    const double ds = 0.005;
    const double total_len = L_start + L1 + L_mid + L2 + L_end;
    const int num_steps = static_cast<int>(std::round(total_len / ds));

    auto kappaAt = [&](double s) -> double {
        if (s < L_start) return 0.0;
        double s_rel = s - L_start;
        if (s_rel < L1) {
            double u = s_rel / L1;
            return s1 * (dtheta1 / L1) * (1.0 - std::cos(2.0 * kPi * u));
        }
        s_rel -= L1;
        if (s_rel < L_mid) return 0.0;
        s_rel -= L_mid;
        if (s_rel < L2) {
            double u = s_rel / L2;
            return s2 * (dtheta2 / L2) * (1.0 - std::cos(2.0 * kPi * u));
        }
        return 0.0;
    };

    double x = 0.0, y = 0.0, psi = 0.0, s = 0.0;
    centerline_.reserve(num_steps + 1);
    for (int i = 0; i <= num_steps; ++i) {
        double k = kappaAt(s);
        centerline_.push_back({x, y, psi, k, s});
        if (i < num_steps) {
            double k_mid = kappaAt(s + 0.5 * ds);
            double psi_mid = psi + 0.5 * ds * k_mid;
            x += ds * std::cos(psi_mid);
            y += ds * std::sin(psi_mid);
            psi = VehicleModel::normalizeAngle(psi + ds * k_mid);
            s += ds;
        }
    }

    total_length_ = centerline_.back().s;
    start_pose_ = VehiclePose2D{0.18, 0.0, 0.0};
    VehiclePose2D fin{centerline_.back().x, centerline_.back().y, centerline_.back().psi};
    finish_anchors_.push_back(fin);
    finish_back_x_ = fin.x + params_.finish_box_size + 0.5 * params_.line_width;

    const double half_lane_center = 0.5 * (params_.lane_width + params_.line_width);
    left_edge_.reserve(centerline_.size());
    right_edge_.reserve(centerline_.size());
    for (const auto& pt : centerline_) {
        double nx = -std::sin(pt.psi);
        double ny = std::cos(pt.psi);
        left_edge_.emplace_back(pt.x + half_lane_center * nx, pt.y + half_lane_center * ny);
        right_edge_.emplace_back(pt.x - half_lane_center * nx, pt.y - half_lane_center * ny);
    }

    const double box_len = params_.finish_box_size;
    const double box_half_w = 0.5 * (params_.finish_box_size + params_.line_width);
    const double box_back_u = box_len + 0.5 * params_.line_width;
    const double fc = std::cos(fin.theta);
    const double fs = std::sin(fin.theta);
    auto boxToWorld = [&](double u, double v) -> cv::Point2d {
        return cv::Point2d(fin.x + u * fc - v * fs, fin.y + u * fs + v * fc);
    };

    std::vector<cv::Point2d> box_outline = {
        boxToWorld(0.0, half_lane_center),
        boxToWorld(0.0, box_half_w),
        boxToWorld(box_back_u, box_half_w),
        boxToWorld(box_back_u, -box_half_w),
        boxToWorld(0.0, -box_half_w),
        boxToWorld(0.0, -half_lane_center)
    };
    finish_outlines_.push_back(box_outline);

    std::vector<std::vector<cv::Point2d>> visual_lines = {left_edge_, right_edge_, box_outline};
    std::vector<std::vector<cv::Point2d>> penalty_lines = {left_edge_, right_edge_, box_outline};
    all_draw_polylines_ = visual_lines;
    rasterizeMap(visual_lines, penalty_lines);
}

void TrackGenerator::generateYJunction(uint32_t seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist_start(0.35, 0.55);
    std::uniform_real_distribution<double> dist_c1_len(1.65, 2.05);
    std::uniform_real_distribution<double> dist_c1_ang(50.0, 66.0);
    std::uniform_real_distribution<double> dist_approach(0.80, 1.00);
    std::uniform_real_distribution<double> dist_b_pre(0.32, 0.54);
    std::uniform_real_distribution<double> dist_b_curve(1.12, 1.38);
    std::uniform_int_distribution<int> dist_coin(0, 1);

    const double c1_sign = (dist_coin(rng) == 0) ? 1.0 : -1.0;
    const double start_lat_offset = (dist_coin(rng) == 0) ? 0.04 : -0.04;
    default_tl_state_ = (dist_coin(rng) == 0) ? TrafficLightState::GREEN_LEFT : TrafficLightState::GREEN_RIGHT;

    const double L_start = dist_start(rng);
    const double L_c1 = dist_c1_len(rng);
    const double c1_ang = dist_c1_ang(rng) * kDeg2Rad;
    const double L_app = dist_approach(rng);
    const double trunk_len = L_start + L_c1 + L_app;

    const double ds = 0.005;
    const int n_trunk = static_cast<int>(std::round(trunk_len / ds));

    auto kappaTrunk = [&](double s) -> double {
        if (s < L_start) return 0.0;
        double sr = s - L_start;
        if (sr < L_c1) {
            double u = sr / L_c1;
            return c1_sign * (c1_ang / L_c1) * (1.0 - std::cos(2.0 * kPi * u));
        }
        return 0.0;
    };

    std::vector<CenterlinePoint> raw_trunk;
    raw_trunk.reserve(n_trunk + 1);
    double x = 0.0, y = 0.0, psi = 0.0, s = 0.0;
    for (int i = 0; i <= n_trunk; ++i) {
        raw_trunk.push_back({x, y, psi, kappaTrunk(s), s});
        if (i < n_trunk) {
            double km = kappaTrunk(s + 0.5 * ds);
            double pm = psi + 0.5 * ds * km;
            x += ds * std::cos(pm);
            y += ds * std::sin(pm);
            psi = VehicleModel::normalizeAngle(psi + ds * km);
            s += ds;
        }
    }

    // Transform trunk so end of L_approach lands at (0.0, 0.0) with heading psi = 0.0 (+X)
    const auto end_raw = raw_trunk.back();
    const double rc = std::cos(-end_raw.psi);
    const double rs = std::sin(-end_raw.psi);

    centerline_.reserve(raw_trunk.size());
    for (const auto& pt : raw_trunk) {
        double dx = pt.x - end_raw.x;
        double dy = pt.y - end_raw.y;
        centerline_.push_back({
            dx * rc - dy * rs,
            dx * rs + dy * rc,
            VehicleModel::normalizeAngle(pt.psi - end_raw.psi),
            pt.kappa,
            pt.s
        });
    }

    // Extend trunk straight to x = xc so outer arcs connect with zero gap
    const double R_out = 0.75;
    const double sin45 = std::sin(45.0 * kDeg2Rad);
    const double cos45 = std::cos(45.0 * kDeg2Rad);
    const double X_bar = 0.92;
    const double xc = X_bar - 0.59312 + R_out * (1.0 - cos45 - sin45);  // ~ +0.016 m
    const double half_lane_center = 0.5 * (params_.lane_width + params_.line_width);  // 0.215 m

    while (centerline_.back().x + ds <= xc + 1e-6) {
        auto last = centerline_.back();
        centerline_.push_back({last.x + ds, 0.0, 0.0, 0.0, last.s + ds});
    }
    if (centerline_.back().x < xc) {
        auto last = centerline_.back();
        centerline_.push_back({xc, 0.0, 0.0, 0.0, last.s + (xc - last.x)});
    }

    // Start pose: 50cm behind s=0 with +/-4cm lateral offset
    const auto& p0 = centerline_.front();
    start_pose_.x = p0.x - 0.50 * std::cos(p0.psi) - start_lat_offset * std::sin(p0.psi);
    start_pose_.y = p0.y - 0.50 * std::sin(p0.psi) + start_lat_offset * std::cos(p0.psi);
    start_pose_.theta = p0.psi;

    junction_bar_x_ = X_bar;
    traffic_light_anchor_ = VehiclePose2D{X_bar + 1.00, 0.0, 0.0};

    // Build trunk left & right edges up to x = xc
    for (const auto& pt : centerline_) {
        double nx = -std::sin(pt.psi);
        double ny = std::cos(pt.psi);
        left_edge_.emplace_back(pt.x + half_lane_center * nx, pt.y + half_lane_center * ny);
        right_edge_.emplace_back(pt.x - half_lane_center * nx, pt.y - half_lane_center * ny);
    }

    // Append outer circular arcs from alpha=0 to alpha=45 deg
    const int arc_steps = 24;
    for (int i = 1; i <= arc_steps; ++i) {
        double a = (45.0 * kDeg2Rad) * (static_cast<double>(i) / arc_steps);
        double ax = xc + R_out * std::sin(a);
        double ay = half_lane_center + R_out * (1.0 - std::cos(a));
        left_edge_.emplace_back(ax, ay);
        right_edge_.emplace_back(ax, -ay);
    }

    // Tangent endpoint of outer arc -> start of ±45° branch centerlines
    const double xt = xc + R_out * sin45;
    const double yt = half_lane_center + R_out * (1.0 - cos45);

    struct BranchSpec {
        double side;  // +1 left, -1 right
        double pre_len;
        double curve_len;
        std::vector<CenterlinePoint> raw_pts;
    };
    BranchSpec bspecs[2] = {
        { 1.0, dist_b_pre(rng), dist_b_curve(rng), {} },
        {-1.0, dist_b_pre(rng), dist_b_curve(rng), {} }
    };

    double max_curve_end_x = 0.0;
    for (auto& bs : bspecs) {
        // Centerline starts at (xt + 0.215*sin45, side*(yt - 0.215*cos45)) heading side*45°
        double bx = xt + half_lane_center * sin45;
        double by = bs.side * (yt - half_lane_center * cos45);
        double bpsi = bs.side * (45.0 * kDeg2Rad);
        double bs_s = centerline_.back().s;

        const double total_b = bs.pre_len + bs.curve_len;
        const int nb = static_cast<int>(std::round(total_b / ds));
        auto kappaB = [&](double u_s) -> double {
            if (u_s < bs.pre_len) return 0.0;
            double sr = u_s - bs.pre_len;
            double u = sr / bs.curve_len;
            return (-bs.side) * ((45.0 * kDeg2Rad) / bs.curve_len) * (1.0 - std::cos(2.0 * kPi * u));
        };

        double ls = 0.0;
        for (int i = 0; i <= nb; ++i) {
            bs.raw_pts.push_back({bx, by, bpsi, kappaB(ls), bs_s + ls});
            if (i < nb) {
                double km = kappaB(ls + 0.5 * ds);
                double pm = bpsi + 0.5 * ds * km;
                bx += ds * std::cos(pm);
                by += ds * std::sin(pm);
                bpsi = VehicleModel::normalizeAngle(bpsi + ds * km);
                ls += ds;
            }
        }
        bs.raw_pts.back().psi = 0.0;
        max_curve_end_x = std::max(max_curve_end_x, bs.raw_pts.back().x);
    }

    // Extend BOTH branches straight along +X so each ends with >=30cm straight and aligns flush at box_entry_x
    const double box_entry_x = max_curve_end_x + 0.30;
    finish_back_x_ = box_entry_x + params_.finish_box_size + 0.5 * params_.line_width;

    std::vector<std::vector<cv::Point2d>> visual_lines;
    std::vector<std::vector<cv::Point2d>> penalty_lines;

    // 40 cm horizontal bar at Y-junction
    std::vector<cv::Point2d> junc_bar = {
        {X_bar, -0.20},
        {X_bar,  0.20}
    };

    // Inner branch lines start at (X_bar, ±0.20) along ±45° until meeting branch centerline's inner projection
    std::vector<cv::Point2d> left_inner_full;
    std::vector<cv::Point2d> right_inner_full;
    left_inner_full.emplace_back(X_bar, 0.20);
    right_inner_full.emplace_back(X_bar, -0.20);

    double max_branch_s = 0.0;
    for (int bi = 0; bi < 2; ++bi) {
        auto& bs = bspecs[bi];
        double end_x = bs.raw_pts.back().x;
        double end_y = bs.raw_pts.back().y;
        double last_s = bs.raw_pts.back().s;
        while (end_x + ds <= box_entry_x + 1e-6) {
            end_x += ds;
            last_s += ds;
            bs.raw_pts.push_back({end_x, end_y, 0.0, 0.0, last_s});
        }
        if (bs.raw_pts.back().x < box_entry_x) {
            bs.raw_pts.push_back({box_entry_x, end_y, 0.0, 0.0, last_s + (box_entry_x - end_x)});
        }
        max_branch_s = std::max(max_branch_s, bs.raw_pts.back().s);
        branches_.push_back(bs.raw_pts);

        std::vector<cv::Point2d> b_outer;
        std::vector<cv::Point2d> b_inner;
        for (const auto& pt : bs.raw_pts) {
            double nx = -std::sin(pt.psi);
            double ny = std::cos(pt.psi);
            cv::Point2d p_left(pt.x + half_lane_center * nx, pt.y + half_lane_center * ny);
            cv::Point2d p_right(pt.x - half_lane_center * nx, pt.y - half_lane_center * ny);
            if (bs.side > 0) {
                b_outer.push_back(p_left);
                // Only start inner edge after X_bar along the +45° ray
                if ((p_right.x - X_bar) * cos45 + (p_right.y - 0.20) * sin45 >= 0.0) {
                    b_inner.push_back(p_right);
                }
            } else {
                b_outer.push_back(p_right);
                if ((p_left.x - X_bar) * cos45 - (p_left.y + 0.20) * sin45 >= 0.0) {
                    b_inner.push_back(p_left);
                }
            }
        }

        if (bs.side > 0) {
            left_edge_.insert(left_edge_.end(), b_outer.begin(), b_outer.end());
            left_inner_full.insert(left_inner_full.end(), b_inner.begin(), b_inner.end());
        } else {
            right_edge_.insert(right_edge_.end(), b_outer.begin(), b_outer.end());
            right_inner_full.insert(right_inner_full.end(), b_inner.begin(), b_inner.end());
        }

        // Complete 4-sided 50x50cm parking box at branch end
        VehiclePose2D fin{box_entry_x, end_y, 0.0};
        finish_anchors_.push_back(fin);

        const double box_len = params_.finish_box_size;
        const double box_half_w = 0.5 * (params_.finish_box_size + params_.line_width);
        const double box_back_u = box_len + 0.5 * params_.line_width;

        // Visual outline: complete closed 4-sided square box
        std::vector<cv::Point2d> closed_box = {
            {fin.x, fin.y + box_half_w},
            {fin.x + box_back_u, fin.y + box_half_w},
            {fin.x + box_back_u, fin.y - box_half_w},
            {fin.x, fin.y - box_half_w},
            {fin.x, fin.y + box_half_w}
        };
        finish_outlines_.push_back(closed_box);
        visual_lines.push_back(closed_box);

        // Penalty outline: exempts the entrance opening (|v| <= half_lane_center at u=0)
        std::vector<cv::Point2d> penalty_box = {
            {fin.x, fin.y + half_lane_center},
            {fin.x, fin.y + box_half_w},
            {fin.x + box_back_u, fin.y + box_half_w},
            {fin.x + box_back_u, fin.y - box_half_w},
            {fin.x, fin.y - box_half_w},
            {fin.x, fin.y - half_lane_center}
        };
        penalty_lines.push_back(penalty_box);
    }

    total_length_ = max_branch_s;

    visual_lines.push_back(left_edge_);
    visual_lines.push_back(right_edge_);
    visual_lines.push_back(junc_bar);
    visual_lines.push_back(left_inner_full);
    visual_lines.push_back(right_inner_full);

    penalty_lines.push_back(left_edge_);
    penalty_lines.push_back(right_edge_);
    penalty_lines.push_back(junc_bar);
    penalty_lines.push_back(left_inner_full);
    penalty_lines.push_back(right_inner_full);

    all_draw_polylines_ = visual_lines;

    std::vector<std::vector<cv::Point2d>> safe_gap_spans;
    if (params_.track_type == TrackType::REALISTIC_Y) {
        // 1. Trunk start straight (left or right)
        std::vector<cv::Point2d> span_start;
        // 2. Curve 1 INNER edge ONLY (outer edge strictly excluded)
        std::vector<cv::Point2d> span_c1_inner;
        // 3. Trunk approach straight (stopping 0.20m before junction mouth)
        std::vector<cv::Point2d> span_approach;

        const bool app_use_left = (dist_coin(rng) == 0);
        const bool start_use_left = (dist_coin(rng) == 0);

        for (const auto& pt : centerline_) {
            double nx = -std::sin(pt.psi);
            double ny = std::cos(pt.psi);
            cv::Point2d pl(pt.x + half_lane_center * nx, pt.y + half_lane_center * ny);
            cv::Point2d pr(pt.x - half_lane_center * nx, pt.y - half_lane_center * ny);

            if (pt.s >= 0.06 && pt.s <= L_start - 0.06) {
                span_start.push_back(start_use_left ? pl : pr);
            } else if (pt.s >= L_start + 0.16 && pt.s <= L_start + L_c1 - 0.16) {
                // Inner edge of Curve 1: left if turning left (c1_sign > 0), right if turning right
                span_c1_inner.push_back((c1_sign > 0) ? pl : pr);
            } else if (pt.s >= L_start + L_c1 + 0.12 && pt.s <= L_start + L_c1 + L_app - 0.22) {
                span_approach.push_back(app_use_left ? pl : pr);
            }
        }

        // 4 & 5. Left and Right branch safe zones (INNER edges & exit straights, avoiding outer curves and junction turn)
        std::vector<cv::Point2d> branch_safe[2];
        for (int bi = 0; bi < 2; ++bi) {
            const auto& bs = bspecs[bi];
            const double s_base = centerline_.back().s;
            for (const auto& pt : bs.raw_pts) {
                double local_s = pt.s - s_base;
                if (pt.x > box_entry_x - 0.12) continue;  // Keep last 12cm before parking box intact
                double nx = -std::sin(pt.psi);
                double ny = std::cos(pt.psi);
                cv::Point2d p_left(pt.x + half_lane_center * nx, pt.y + half_lane_center * ny);
                cv::Point2d p_right(pt.x - half_lane_center * nx, pt.y - half_lane_center * ny);

                bool in_straight_exit = (local_s >= bs.pre_len + bs.curve_len + 0.04);
                bool in_inner_curve = (local_s >= 0.42 && local_s < bs.pre_len + bs.curve_len);
                if (in_inner_curve || in_straight_exit) {
                    // Inner edge is right edge for left branch (side>0), left edge for right branch (side<0)
                    branch_safe[bi].push_back((bs.side > 0) ? p_right : p_left);
                }
            }
        }

        if (span_start.size() >= 20) safe_gap_spans.push_back(std::move(span_start));
        if (span_c1_inner.size() >= 20) safe_gap_spans.push_back(std::move(span_c1_inner));
        if (span_approach.size() >= 20) safe_gap_spans.push_back(std::move(span_approach));
        if (branch_safe[0].size() >= 20) safe_gap_spans.push_back(std::move(branch_safe[0]));
        if (branch_safe[1].size() >= 20) safe_gap_spans.push_back(std::move(branch_safe[1]));
    }

    rasterizeMap(visual_lines, penalty_lines, safe_gap_spans);
}

void TrackGenerator::getTightWorldBounds(double& min_x, double& max_x,
                                         double& min_y, double& max_y) const {
    min_x = std::numeric_limits<double>::max();
    max_x = std::numeric_limits<double>::lowest();
    min_y = std::numeric_limits<double>::max();
    max_y = std::numeric_limits<double>::lowest();
    auto expand = [&](double wx, double wy) {
        min_x = std::min(min_x, wx);
        max_x = std::max(max_x, wx);
        min_y = std::min(min_y, wy);
        max_y = std::max(max_y, wy);
    };
    for (const auto& poly : all_draw_polylines_) {
        for (const auto& p : poly) expand(p.x, p.y);
    }
    expand(start_pose_.x, start_pose_.y);
}

void TrackGenerator::rasterizeMap(const std::vector<std::vector<cv::Point2d>>& visual_polylines,
                                  const std::vector<std::vector<cv::Point2d>>& penalty_polylines,
                                  const std::vector<std::vector<cv::Point2d>>& safe_gap_spans) {
    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    getTightWorldBounds(min_x, max_x, min_y, max_y);

    const double margin = 1.8;
    min_x -= margin;
    max_x += margin;
    min_y -= margin;
    max_y += margin;

    origin_x_ = min_x;
    origin_y_top_ = max_y;

    const double res = params_.map_resolution;
    const int map_w = std::max(64, static_cast<int>(std::ceil((max_x - min_x) / res)));
    const int map_h = std::max(64, static_cast<int>(std::ceil((max_y - min_y) / res)));

    map_bgr_ = cv::Mat(map_h, map_w, CV_8UC3, floor_bgr_);
    penalty_mask_ = cv::Mat(map_h, map_w, CV_8UC1, cv::Scalar(0));

    const int line_px = std::max(1, static_cast<int>(std::round(params_.line_width / res)));

    auto toIntPts = [&](const std::vector<cv::Point2d>& pts) {
        std::vector<cv::Point> ipoints;
        ipoints.reserve(pts.size());
        for (const auto& p : pts) {
            cv::Point2d mp = worldToMapPx(p.x, p.y);
            ipoints.emplace_back(static_cast<int>(std::round(mp.x)),
                                 static_cast<int>(std::round(mp.y)));
        }
        return ipoints;
    };

    for (const auto& poly : visual_polylines) {
        if (poly.size() < 2) continue;
        cv::polylines(map_bgr_, toIntPts(poly), false, line_bgr_, line_px, cv::LINE_AA);
    }
    for (const auto& poly : penalty_polylines) {
        if (poly.size() < 2) continue;
        cv::polylines(penalty_mask_, toIntPts(poly), false, cv::Scalar(255), line_px, cv::LINE_8);
    }

    // Carve 5 random 5~10cm missing white-line patches on visual map ONLY (penalty_mask stays intact)
    if (!safe_gap_spans.empty()) {
        std::mt19937 gap_rng(seed_ ^ 0x5A3C91u);
        std::uniform_real_distribution<double> dist_gap_len(0.05, 0.10);  // 5~10 cm
        const int total_gaps = 5;
        for (int g = 0; g < total_gaps; ++g) {
            const auto& span = safe_gap_spans[static_cast<size_t>(g) % safe_gap_spans.size()];
            if (span.size() < 12) continue;
            double gap_m = dist_gap_len(gap_rng);
            int gap_pts = std::max(8, static_cast<int>(std::round(gap_m / 0.005)));
            if (gap_pts >= static_cast<int>(span.size()) - 2) {
                gap_pts = std::max(4, static_cast<int>(span.size()) / 2);
            }
            std::uniform_int_distribution<int> dist_idx(0, static_cast<int>(span.size()) - gap_pts - 1);
            int idx0 = dist_idx(gap_rng);
            std::vector<cv::Point> erase_pts;
            erase_pts.reserve(gap_pts);
            for (int k = 0; k < gap_pts; ++k) {
                cv::Point2d mp = worldToMapPx(span[idx0 + k].x, span[idx0 + k].y);
                erase_pts.emplace_back(static_cast<int>(std::round(mp.x)),
                                       static_cast<int>(std::round(mp.y)));
            }
            cv::polylines(map_bgr_, erase_pts, false, floor_bgr_, line_px + 3, cv::LINE_8);
        }
    }

    cv::GaussianBlur(map_bgr_, map_bgr_, cv::Size(3, 3), 0.55);
}

bool TrackGenerator::isPenaltyLineAtWorld(double wx, double wy) const {
    if (penalty_mask_.empty()) return false;
    cv::Point2d mp = worldToMapPx(wx, wy);
    int ix = static_cast<int>(std::round(mp.x));
    int iy = static_cast<int>(std::round(mp.y));
    if (ix < 0 || ix >= penalty_mask_.cols || iy < 0 || iy >= penalty_mask_.rows) {
        return false;
    }
    return penalty_mask_.at<uint8_t>(iy, ix) > 0;
}

bool TrackGenerator::checkWheelPatchOnPenaltyLine(double wcx, double wcy, double theta,
                                                  double half_len, double half_wid) const {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    for (int ix = -1; ix <= 1; ++ix) {
        for (int iy = -1; iy <= 1; ++iy) {
            double lx = ix * half_len;
            double ly = iy * half_wid;
            double wx = wcx + lx * c - ly * s;
            double wy = wcy + lx * s + ly * c;
            if (isPenaltyLineAtWorld(wx, wy)) return true;
        }
    }
    return false;
}

TrackQuery TrackGenerator::queryTrackPose(double wx, double wy, double theta) const {
    TrackQuery q;
    if (centerline_.empty()) return q;

    const double box_half = 0.5 * params_.finish_box_size;
    // Check all finish boxes first
    for (size_t bi = 0; bi < finish_anchors_.size(); ++bi) {
        const auto& fa = finish_anchors_[bi];
        const double dx_f = wx - fa.x;
        const double dy_f = wy - fa.y;
        const double fc = std::cos(fa.theta);
        const double fs = std::sin(fa.theta);
        double u = dx_f * fc + dy_f * fs;
        double v = -dx_f * fs + dy_f * fc;
        if (u >= 0.0 && std::abs(v) <= box_half + 0.30) {
            q.box_index = static_cast<int>(bi);
            q.finish_local_u = u;
            q.finish_local_v = v;
            q.past_exit = true;
            q.inside_finish_box = (u >= 0.015 &&
                                   u <= params_.finish_box_size - 0.015 &&
                                   std::abs(v) <= box_half - 0.015);
            q.signed_cte = v;
            q.yaw_err = VehicleModel::normalizeAngle(theta - fa.theta);
            q.s = total_length_;
            q.progress = 1.0;
            return q;
        }
    }

    // Closest point across trunk + branches
    CenterlinePoint best_pt = centerline_.front();
    double best_d2 = std::numeric_limits<double>::max();

    auto searchVec = [&](const std::vector<CenterlinePoint>& vec) {
        for (const auto& pt : vec) {
            double dx = wx - pt.x;
            double dy = wy - pt.y;
            double d2 = dx * dx + dy * dy;
            if (d2 < best_d2) {
                best_d2 = d2;
                best_pt = pt;
            }
        }
    };
    searchVec(centerline_);
    for (const auto& br : branches_) searchVec(br);

    q.s = best_pt.s;
    q.progress = (total_length_ > 1e-6) ? std::min(1.0, std::max(0.0, best_pt.s / total_length_)) : 0.0;
    const double nx = -std::sin(best_pt.psi);
    const double ny = std::cos(best_pt.psi);
    q.signed_cte = (wx - best_pt.x) * nx + (wy - best_pt.y) * ny;
    q.yaw_err = VehicleModel::normalizeAngle(theta - best_pt.psi);
    return q;
}

}  // namespace sim
