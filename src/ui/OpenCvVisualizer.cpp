#include "ui/OpenCvVisualizer.h"

#include <opencv2/imgproc.hpp>

namespace ui {

OpenCvVisualizer::OpenCvVisualizer(const sim::SimConfig& cfg) : renderer3d_(cfg) {}

cv::Mat OpenCvVisualizer::renderDashboard(const DashboardFrameInput& in) {
    cv::Mat canvas(kTotalH, kTotalW, CV_8UC3, cv::Scalar(28, 30, 34));

    if (!in.track || !in.arena || !in.vehicle || !in.config || !in.evaluator) {
        return canvas;
    }

    const auto sum = in.evaluator->summary();
    const auto& vs = in.vehicle->state();
    const int map_num = (in.track->trackType() == sim::TrackType::REALISTIC_Y)
        ? 3 : ((in.track->trackType() == sim::TrackType::Y_JUNCTION) ? 2 : 1);
    const bool is_y_map = sim::isYMap(in.track->trackType());

    // 1. Left 800x720: 3D Arena + 3D NavBOX Car (or Top-Down mode)
    cv::Mat left_roi = canvas(cv::Rect(0, 0, kLeftW, kTotalH));
    renderer3d_.render(left_roi, kLeftW, kTotalH,
                       *in.track, *in.arena, *in.vehicle,
                       in.wheel_spin_rad,
                       sum.wheel_on_line, sum.wheel_in_box,
                       in.evaluator->trajectory());

    // 2. Top-Right 480x360: Onboard 640x480 Camera View
    cv::Rect cam_rect(kLeftW, 0, kRightW, 360);
    if (in.camera_bgr && !in.camera_bgr->empty()) {
        cv::Mat cam_resized;
        cv::resize(*in.camera_bgr, cam_resized, cv::Size(kRightW, 360), 0, 0, cv::INTER_LINEAR);
        cam_resized.copyTo(canvas(cam_rect));
    }
    cv::Mat hdr = canvas(cv::Rect(kLeftW, 0, kRightW, 26));
    hdr *= 0.45;
    cv::putText(canvas,
                cv::format("Camera (/camera/image_raw) | Map%d | %s:%s",
                           map_num,
                           (map_num == 3) ? "RealVis" : "Noise",
                           (map_num == 3) ? "LOCKED" : (in.noise_enabled ? "ON" : "OFF")),
                cv::Point(kLeftW + 10, 18), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(240, 240, 240), 1);
    if (in.jitter_active) {
        cv::rectangle(canvas, cv::Rect(kLeftW + kRightW - 216, 3, 98, 20), cv::Scalar(0, 130, 255), cv::FILLED);
        cv::putText(canvas, "CAM JITTER", cv::Point(kLeftW + kRightW - 212, 17),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cv::Scalar(15, 15, 15), 2);
    }
    if (in.client_connected) {
        cv::rectangle(canvas, cv::Rect(kLeftW + kRightW - 112, 3, 106, 20), cv::Scalar(50, 175, 80), cv::FILLED);
        cv::putText(canvas, "CONNECTED", cv::Point(kLeftW + kRightW - 104, 17),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cv::Scalar(15, 15, 15), 2);
    } else {
        cv::rectangle(canvas, cv::Rect(kLeftW + kRightW - 112, 3, 106, 20), cv::Scalar(40, 165, 240), cv::FILLED);
        cv::putText(canvas, cv::format("WAIT:%u", in.server_port),
                    cv::Point(kLeftW + kRightW - 104, 17),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cv::Scalar(15, 15, 15), 2);
    }

    // 3. Bottom-Right: Debug Image (304x228) + Score & Wheel Judging Card
    cv::Rect dbg_rect(kLeftW + 8, 368, 304, 228);
    if (in.has_debug_image && in.debug_bgr && !in.debug_bgr->empty()) {
        cv::Mat dbg_resized;
        cv::resize(*in.debug_bgr, dbg_resized, dbg_rect.size(), 0, 0, cv::INTER_LINEAR);
        dbg_resized.copyTo(canvas(dbg_rect));
    } else {
        cv::rectangle(canvas, dbg_rect, cv::Scalar(18, 18, 22), cv::FILLED);
        cv::putText(canvas, "Debug Pane (/debug/image)",
                    cv::Point(dbg_rect.x + 36, dbg_rect.y + 104),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(135, 145, 160), 1);
        cv::putText(canvas, "(Optional - Not Published)",
                    cv::Point(dbg_rect.x + 48, dbg_rect.y + 128),
                    cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(100, 110, 125), 1);
    }
    cv::rectangle(canvas, dbg_rect, cv::Scalar(70, 75, 85), 1);

    const int card_x = kLeftW + 318;
    const int card_y = 368;
    const int card_w = kRightW - 326;
    cv::rectangle(canvas, cv::Rect(card_x, card_y, card_w, 228), cv::Scalar(36, 40, 48), cv::FILLED);
    cv::rectangle(canvas, cv::Rect(card_x, card_y, card_w, 228), cv::Scalar(70, 75, 85), 1);

    cv::Scalar st_color(80, 210, 255);
    if (sum.status == eval::RunStatus::FINISHED) st_color = cv::Scalar(80, 240, 120);
    else if (sum.status == eval::RunStatus::WAITING_ANNOUNCE) st_color = cv::Scalar(0, 220, 255);
    else if (sum.status != eval::RunStatus::RUNNING) st_color = cv::Scalar(80, 90, 255);

    int ty = card_y + 21;
    cv::putText(canvas, in.evaluator->statusString(), cv::Point(card_x + 8, ty),
                cv::FONT_HERSHEY_SIMPLEX, 0.48, st_color, 2);

    ty += 24;
    if (in.manual_intervened || sum.manual_intervened) {
        cv::putText(canvas, "MANUAL_INVALID", cv::Point(card_x + 8, ty),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(70, 90, 255), 2);
    } else {
        cv::Scalar sc_col = (sum.score >= 90) ? cv::Scalar(80, 245, 130)
                           : ((sum.score >= 60) ? cv::Scalar(60, 215, 255) : cv::Scalar(80, 90, 255));
        cv::putText(canvas, cv::format("Score: %d/100", sum.score), cv::Point(card_x + 8, ty),
                    cv::FONT_HERSHEY_SIMPLEX, 0.50, sc_col, 2);
    }

    ty += 19;
    const char* mode_label = in.paused ? "PAUSED"
                           : (in.manual_mode ? "MODE: MANUAL"
                           : (in.waiting_client ? "WAIT CLIENT" : "MODE: AUTO"));
    cv::Scalar mode_col = in.manual_mode ? cv::Scalar(80, 220, 255)
                        : (in.waiting_client ? cv::Scalar(80, 200, 255) : cv::Scalar(160, 235, 175));
    cv::putText(canvas, mode_label, cv::Point(card_x + 8, ty),
                cv::FONT_HERSHEY_SIMPLEX, 0.40, mode_col, 1);

    auto lineText = [&](const std::string& txt, cv::Scalar col = cv::Scalar(225, 228, 232)) {
        ty += 18;
        cv::putText(canvas, txt, cv::Point(card_x + 8, ty),
                    cv::FONT_HERSHEY_SIMPLEX, 0.40, col, 1);
    };

    if (is_y_map) {
        const char* tl_str = (in.arena->trafficLightState() == sim::TrafficLightState::GREEN_RIGHT)
            ? "TL: RIGHT" : "TL: LEFT";
        lineText(tl_str, cv::Scalar(80, 245, 100));
        lineText(sum.arrow_correct ? "Arrow: OK"
                                   : (sum.arrow_announced ? "Arrow: WRONG" : "Arrow: Pending"),
                 sum.arrow_correct ? cv::Scalar(80, 245, 130) : cv::Scalar(210, 210, 215));
    }
    const bool any_pen = (sum.line_violation_count > 0 || sum.collision_count > 0);
    lineText(cv::format("Pen L:%d C:%d (-10)", sum.line_violation_count, sum.collision_count),
             any_pen ? cv::Scalar(90, 110, 255) : cv::Scalar(220, 225, 230));
    lineText(cv::format("BoxWheels: %d/4", sum.wheels_in_box),
             sum.wheels_in_box >= 3 ? cv::Scalar(80, 240, 150) : cv::Scalar(220, 225, 230));
    lineText(cv::format("Time: %.2f s", sum.sim_time));
    lineText(cv::format("Vx:%.2f Wz:%.2f", vs.vx, vs.wz));
    lineText(cv::format("CTE: %+.1f cm", sum.current_cte * 100.0));
    if (sum.announced) {
        lineText(cv::format("Voice: OK(%.1fs)", sum.announce_delay_s), cv::Scalar(80, 245, 130));
    } else if (sum.status == eval::RunStatus::WAITING_ANNOUNCE) {
        lineText(cv::format("Wait: %.1f/10s", sum.stopped_wait_time), cv::Scalar(0, 220, 255));
    } else {
        lineText("Voice: Pending");
    }

    // Bottom telemetry & shortcut bar
    cv::Rect bot_rect(kLeftW + 8, 604, kRightW - 16, 108);
    cv::rectangle(canvas, bot_rect, cv::Scalar(34, 37, 44), cv::FILLED);
    cv::rectangle(canvas, bot_rect, cv::Scalar(70, 75, 85), 1);

    cv::putText(canvas,
                cv::format("%s | State:%s | Mean|CTE|:%.2fcm",
                           in.controller_name.c_str(), in.ctrl_tel.state_text.c_str(),
                           sum.mean_abs_cte * 100.0),
                cv::Point(bot_rect.x + 10, bot_rect.y + 22),
                cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(160, 230, 255), 1);
    const std::string& p_status = in.platform_verify_status.empty() ? std::string("UNCHECKED") : in.platform_verify_status;
    const std::string& p_hash = in.platform_hash_short.empty() ? std::string("00000000") : in.platform_hash_short;
    cv::Scalar hash_col = (p_status == "VERIFIED") ? cv::Scalar(130, 235, 160)
                        : ((p_status == "MODIFIED") ? cv::Scalar(80, 100, 255) : cv::Scalar(180, 200, 220));
    cv::putText(canvas,
                cv::format("Platform:%s[%s] | Cam:%.1fms | Ctrl:%.1fms",
                           p_hash.c_str(), p_status.c_str(), in.render_ms, in.ctrl_tel.compute_ms),
                cv::Point(bot_rect.x + 10, bot_rect.y + 45),
                cv::FONT_HERSHEY_SIMPLEX, 0.40, hash_col, 1);
    cv::putText(canvas,
                "Keys: [Space] Run/Pause  [C]+Drag Cam  [R] Reset",
                cv::Point(bot_rect.x + 10, bot_rect.y + 73),
                cv::FONT_HERSHEY_SIMPLEX, 0.39, cv::Scalar(180, 200, 180), 1);
    cv::putText(canvas,
                "      [M] Manual(Invalidates Score)  [Q] Quit",
                cv::Point(bot_rect.x + 10, bot_rect.y + 95),
                cv::FONT_HERSHEY_SIMPLEX, 0.39, cv::Scalar(180, 200, 180), 1);

    cv::line(canvas, cv::Point(kLeftW, 0), cv::Point(kLeftW, kTotalH), cv::Scalar(80, 85, 95), 2);
    cv::line(canvas, cv::Point(kLeftW, 360), cv::Point(kTotalW, 360), cv::Scalar(80, 85, 95), 2);

    return canvas;
}

}  // namespace ui
