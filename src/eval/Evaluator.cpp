#include "eval/Evaluator.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace eval {

namespace {
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
}  // namespace

void Evaluator::reset() {
    status_ = RunStatus::RUNNING;
    score_ = 100;
    line_violation_count_ = 0;
    collision_count_ = 0;
    wheels_in_box_ = 0;
    parked_box_index_ = -1;
    target_box_index_ = 0;
    wheel_on_line_.fill(false);
    wheel_in_box_.fill(false);
    prev_wheel_on_line_.fill(false);
    off_line_cooldown_.fill(1.0);
    prev_collision_hit_ = false;
    off_collision_cooldown_ = 1.0;

    arrow_announced_ = false;
    arrow_correct_ = false;
    missing_arrow_penalty_ = false;
    wrong_branch_penalty_ = false;
    parking_fail_penalty_ = false;
    manual_intervened_ = false;
    terminal_penalties_applied_ = false;

    sim_time_ = 0.0;
    progress_ = 0.0;
    current_cte_ = 0.0;
    abs_cte_sum_ = 0.0;
    max_abs_cte_ = 0.0;
    abs_yaw_err_sum_ = 0.0;
    violation_time_ = 0.0;
    wz_diff_sq_sum_ = 0.0;
    prev_wz_ = 0.0;
    stopped_wait_time_ = 0.0;
    announced_ = false;
    announce_delay_s_ = 0.0;

    finish_u_ = 0.0;
    finish_v_ = 0.0;
    sample_count_ = 0;
    trajectory_.clear();
    records_.clear();
    has_last_traj_ = false;
}

void Evaluator::applyTerminalPenalties(bool map2, bool parking_failed) {
    if (terminal_penalties_applied_) return;
    terminal_penalties_applied_ = true;

    if (parking_failed) {
        parking_fail_penalty_ = true;
        score_ = std::max(0, score_ - 10);
    }

    if (map2) {
        if (!arrow_correct_) {
            missing_arrow_penalty_ = true;
            score_ = std::max(0, score_ - 5);
        }
        if (parked_box_index_ != target_box_index_) {
            wrong_branch_penalty_ = true;
            score_ = std::max(0, score_ - 15);
        }
    }
}

void Evaluator::onVoiceAnnounce(const std::string& text,
                                double /*sim_time*/,
                                const sim::TrackGenerator& track,
                                const sim::ArenaScene3D& arena) {
    if (isTerminal()) return;

    const bool map2 = sim::isYMap(track.trackType());
    if (map2) {
        target_box_index_ = (arena.trafficLightState() == sim::TrafficLightState::GREEN_RIGHT) ? 1 : 0;
    }

    if (text == "左转" || text == "LEFT" || text == "右转" || text == "RIGHT") {
        if (arrow_announced_) {
            std::cout << "[Voice] Arrow \"" << text
                      << "\" ignored (already locked on first announcement).\n";
            return;
        }
        arrow_announced_ = true;
        bool is_left = (text == "左转" || text == "LEFT");
        if (map2) {
            bool tl_left = (arena.trafficLightState() == sim::TrafficLightState::GREEN_LEFT);
            arrow_correct_ = (is_left == tl_left);
        } else {
            arrow_correct_ = true;
        }
        std::cout << "[Voice] Arrow \"" << text << "\" locked (correct="
                  << (arrow_correct_ ? "YES" : "NO") << ")\n";
        return;
    }

    if (text != "停车完成" && text != "PARKING_COMPLETE") return;

    if (status_ == RunStatus::WAITING_ANNOUNCE && stopped_wait_time_ <= 10.0) {
        announced_ = true;
        announce_delay_s_ = stopped_wait_time_;
        applyTerminalPenalties(map2, false);
        status_ = RunStatus::FINISHED;
        std::cout << "[Voice] \"停车完成\" accepted (delay="
                  << std::fixed << std::setprecision(2) << announce_delay_s_
                  << "s, wheels_in_box=" << wheels_in_box_ << "/4, box=" << parked_box_index_
                  << ", score=" << score_ << ")\n";
    } else {
        std::cout << "[Voice] \"停车完成\" ignored (not stopped with >=3 wheels in box).\n";
    }
}

void Evaluator::update(double sim_time,
                       double dt,
                       const sim::VehicleModel& vehicle,
                       const sim::VehicleParams& v_params,
                       const sim::TrackGenerator& track,
                       const sim::ArenaScene3D& arena,
                       double max_time_s) {
    if (isTerminal()) return;

    sim_time_ = sim_time;
    const auto& state = vehicle.state();
    const sim::TrackQuery q = track.queryTrackPose(state.x, state.y, state.theta);
    const bool map2 = sim::isYMap(track.trackType());
    if (map2) {
        target_box_index_ = (arena.trafficLightState() == sim::TrafficLightState::GREEN_RIGHT) ? 1 : 0;
    } else {
        target_box_index_ = 0;
    }

    progress_ = q.progress;
    current_cte_ = q.signed_cte;
    finish_u_ = q.finish_local_u;
    finish_v_ = q.finish_local_v;

    const double abs_cte = std::abs(q.signed_cte);
    abs_cte_sum_ += abs_cte;
    max_abs_cte_ = std::max(max_abs_cte_, abs_cte);
    abs_yaw_err_sum_ += std::abs(q.yaw_err);

    // 4-wheel exact ground contact check via unified penalty_mask & finish anchors
    const auto wheels = vehicle.getWheelCentersWorld();
    const auto& finish_anchors = track.finishAnchors();
    const double box_len = track.params().finish_box_size;
    const double box_half = 0.5 * box_len;
    const double wx_patch = 0.022;
    const double wy_patch = 0.5 * v_params.wheel_width;

    std::vector<int> box_counts(finish_anchors.size(), 0);
    std::vector<std::array<bool, 4>> box_wheel_flags(finish_anchors.size());
    bool any_wheel_on_line = false;

    for (size_t i = 0; i < 4; ++i) {
        const double wcx = wheels[i].first;
        const double wcy = wheels[i].second;

        for (size_t bi = 0; bi < finish_anchors.size(); ++bi) {
            const auto& fa = finish_anchors[bi];
            const double dx_f = wcx - fa.x;
            const double dy_f = wcy - fa.y;
            const double fc = std::cos(fa.theta);
            const double fs = std::sin(fa.theta);
            double u = dx_f * fc + dy_f * fs;
            double v = -dx_f * fs + dy_f * fc;
            bool in_b = (u >= 0.015 && u <= box_len - 0.015 && std::abs(v) <= box_half - 0.015);
            box_wheel_flags[bi][i] = in_b;
            if (in_b) ++box_counts[bi];
        }

        bool on_line = track.checkWheelPatchOnPenaltyLine(wcx, wcy, state.theta, wx_patch, wy_patch);
        wheel_on_line_[i] = on_line;
        if (on_line) {
            any_wheel_on_line = true;
            if (!prev_wheel_on_line_[i] && off_line_cooldown_[i] >= 0.40) {
                ++line_violation_count_;
                score_ = std::max(0, score_ - 10);
                off_line_cooldown_[i] = 0.0;
            }
        } else {
            off_line_cooldown_[i] += dt;
        }
        prev_wheel_on_line_[i] = on_line;
    }

    int best_box = 0;
    int best_cnt = 0;
    for (size_t bi = 0; bi < box_counts.size(); ++bi) {
        if (box_counts[bi] > best_cnt) {
            best_cnt = box_counts[bi];
            best_box = static_cast<int>(bi);
        }
    }
    wheels_in_box_ = best_cnt;
    if (best_cnt > 0) {
        parked_box_index_ = best_box;
        wheel_in_box_ = box_wheel_flags[best_box];
    } else {
        parked_box_index_ = -1;
        wheel_in_box_.fill(false);
    }

    if (any_wheel_on_line) {
        violation_time_ += dt;
    }

    if (sample_count_ > 0) {
        double dw = state.wz - prev_wz_;
        wz_diff_sq_sum_ += dw * dw;
    }
    prev_wz_ = state.wz;
    ++sample_count_;

    if (!has_last_traj_ || std::hypot(state.x - last_traj_x_, state.y - last_traj_y_) >= 0.015) {
        trajectory_.emplace_back(state.x, state.y);
        last_traj_x_ = state.x;
        last_traj_y_ = state.y;
        has_last_traj_ = true;
    }

    records_.push_back({
        sim_time, state.x, state.y, state.theta,
        state.vx, state.wz, q.signed_cte, q.yaw_err, q.progress,
        score_, wheels_in_box_
    });

    const bool hit_now =
        vehicle.lastCollisionHit() || arena.checkWallCollision(state.x, state.y, state.theta, v_params);
    if (hit_now) {
        if (!prev_collision_hit_ && off_collision_cooldown_ >= 0.50) {
            ++collision_count_;
            score_ = std::max(0, score_ - 10);
            off_collision_cooldown_ = 0.0;
            std::cout << "[Penalty] Collision with wall/traffic-light (-10, count="
                      << collision_count_ << ", score=" << score_ << ")\n";
        }
    } else {
        off_collision_cooldown_ += dt;
    }
    prev_collision_hit_ = hit_now;

    const double speed = std::hypot(state.vx, state.vy);
    const bool is_stopped = (speed < 0.02 && std::abs(state.wz) < 0.03);

    if (wheels_in_box_ >= 3 && is_stopped) {
        status_ = RunStatus::WAITING_ANNOUNCE;
        stopped_wait_time_ += dt;
        if (stopped_wait_time_ > 10.0) {
            applyTerminalPenalties(map2, true);
            status_ = RunStatus::ANNOUNCE_TIMEOUT;
            return;
        }
    } else {
        if (status_ == RunStatus::WAITING_ANNOUNCE) {
            status_ = RunStatus::RUNNING;
        }
        stopped_wait_time_ = 0.0;
    }

    if (!q.inside_finish_box && abs_cte > 0.50) {
        applyTerminalPenalties(map2, true);
        status_ = RunStatus::OFF_TRACK;
        return;
    }

    if (sim_time >= max_time_s) {
        applyTerminalPenalties(map2, true);
        status_ = RunStatus::TIMEOUT;
        return;
    }
}

std::string Evaluator::statusString() const {
    switch (status_) {
        case RunStatus::RUNNING: return "RUNNING";
        case RunStatus::WAITING_ANNOUNCE: return "WAIT_VOICE";
        case RunStatus::FINISHED: return "FINISHED";
        case RunStatus::OFF_TRACK: return "OFF_TRACK";
        case RunStatus::COLLISION: return "COLLISION";
        case RunStatus::ANNOUNCE_TIMEOUT: return "VOICE_TIMEOUT";
        case RunStatus::TIMEOUT: return "TIMEOUT";
    }
    return "UNKNOWN";
}

EvalSummary Evaluator::summary() const {
    EvalSummary s;
    s.status = status_;
    s.score = score_;
    s.line_violation_count = line_violation_count_;
    s.collision_count = collision_count_;
    s.wheels_in_box = wheels_in_box_;
    s.parked_box_index = parked_box_index_;
    s.target_box_index = target_box_index_;
    s.wheel_on_line = wheel_on_line_;
    s.wheel_in_box = wheel_in_box_;
    s.arrow_announced = arrow_announced_;
    s.arrow_correct = arrow_correct_;
    s.missing_arrow_penalty = missing_arrow_penalty_;
    s.wrong_branch_penalty = wrong_branch_penalty_;
    s.parking_fail_penalty = parking_fail_penalty_;
    s.manual_intervened = manual_intervened_;
    s.sim_time = sim_time_;
    s.progress = progress_;
    s.current_cte = current_cte_;
    s.max_abs_cte = max_abs_cte_;
    s.violation_time = violation_time_;
    s.finish_u = finish_u_;
    s.finish_v = finish_v_;
    s.stopped_wait_time = stopped_wait_time_;
    s.announced = announced_;
    s.announce_delay_s = announce_delay_s_;
    if (sample_count_ > 0) {
        s.mean_abs_cte = abs_cte_sum_ / static_cast<double>(sample_count_);
        s.mean_abs_yaw_err_deg = (abs_yaw_err_sum_ / static_cast<double>(sample_count_)) * kRad2Deg;
    }
    if (sample_count_ > 1) {
        s.wz_jitter = std::sqrt(wz_diff_sq_sum_ / static_cast<double>(sample_count_ - 1));
    }
    return s;
}

bool Evaluator::exportCsv(const std::string& path) const {
    std::ofstream ofs(path);
    if (!ofs.is_open()) return false;
    ofs << "t,x,y,theta,vx,wz,cte,yaw_err,progress,score,wheels_in_box\n";
    ofs << std::fixed << std::setprecision(5);
    for (const auto& r : records_) {
        ofs << r.t << ',' << r.x << ',' << r.y << ',' << r.theta << ','
            << r.vx << ',' << r.wz << ',' << r.cte << ',' << r.yaw_err << ','
            << r.progress << ',' << r.score << ',' << r.wheels_in_box << '\n';
    }
    return true;
}

}  // namespace eval
