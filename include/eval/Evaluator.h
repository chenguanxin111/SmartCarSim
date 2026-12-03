#pragma once

#include "sim/ArenaScene3D.h"
#include "sim/TrackGenerator.h"
#include "sim/VehicleModel.h"

#include <opencv2/core.hpp>

#include <array>
#include <string>
#include <vector>

namespace eval {

enum class RunStatus {
    RUNNING,
    WAITING_ANNOUNCE,
    FINISHED,
    OFF_TRACK,
    COLLISION,
    ANNOUNCE_TIMEOUT,
    TIMEOUT
};

struct SampleRecord {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double vx = 0.0;
    double wz = 0.0;
    double cte = 0.0;
    double yaw_err = 0.0;
    double progress = 0.0;
    int score = 100;
    int wheels_in_box = 0;
};

struct EvalSummary {
    RunStatus status = RunStatus::RUNNING;
    int score = 100;
    int line_violation_count = 0;
    int collision_count = 0;
    int wheels_in_box = 0;
    int parked_box_index = -1;
    int target_box_index = 0;
    std::array<bool, 4> wheel_on_line{false, false, false, false};
    std::array<bool, 4> wheel_in_box{false, false, false, false};

    bool arrow_announced = false;
    bool arrow_correct = false;
    bool missing_arrow_penalty = false;
    bool wrong_branch_penalty = false;
    bool parking_fail_penalty = false;
    bool manual_intervened = false;

    double sim_time = 0.0;
    double progress = 0.0;
    double current_cte = 0.0;
    double mean_abs_cte = 0.0;
    double max_abs_cte = 0.0;
    double mean_abs_yaw_err_deg = 0.0;
    double violation_time = 0.0;
    double wz_jitter = 0.0;
    double finish_u = 0.0;
    double finish_v = 0.0;
    double stopped_wait_time = 0.0;
    bool announced = false;
    double announce_delay_s = 0.0;
};

class Evaluator {
public:
    void reset();
    void update(double sim_time,
                double dt,
                const sim::VehicleModel& vehicle,
                const sim::VehicleParams& v_params,
                const sim::TrackGenerator& track,
                const sim::ArenaScene3D& arena,
                double max_time_s);

    void onVoiceAnnounce(const std::string& text,
                         double sim_time,
                         const sim::TrackGenerator& track,
                         const sim::ArenaScene3D& arena);
    void markManualIntervened() { manual_intervened_ = true; }

    bool isTerminal() const {
        return status_ != RunStatus::RUNNING && status_ != RunStatus::WAITING_ANNOUNCE;
    }
    RunStatus status() const { return status_; }
    std::string statusString() const;
    EvalSummary summary() const;
    const std::vector<cv::Point2d>& trajectory() const { return trajectory_; }

    bool exportCsv(const std::string& path) const;

private:
    void applyTerminalPenalties(bool map2, bool parking_failed);

    RunStatus status_ = RunStatus::RUNNING;
    int score_ = 100;
    int line_violation_count_ = 0;
    int collision_count_ = 0;
    int wheels_in_box_ = 0;
    int parked_box_index_ = -1;
    int target_box_index_ = 0;
    std::array<bool, 4> wheel_on_line_{false, false, false, false};
    std::array<bool, 4> wheel_in_box_{false, false, false, false};
    std::array<bool, 4> prev_wheel_on_line_{false, false, false, false};
    std::array<double, 4> off_line_cooldown_{1.0, 1.0, 1.0, 1.0};
    bool prev_collision_hit_ = false;
    double off_collision_cooldown_ = 1.0;

    bool arrow_announced_ = false;
    bool arrow_correct_ = false;
    bool missing_arrow_penalty_ = false;
    bool wrong_branch_penalty_ = false;
    bool parking_fail_penalty_ = false;
    bool manual_intervened_ = false;
    bool terminal_penalties_applied_ = false;

    double sim_time_ = 0.0;
    double progress_ = 0.0;
    double current_cte_ = 0.0;
    double abs_cte_sum_ = 0.0;
    double max_abs_cte_ = 0.0;
    double abs_yaw_err_sum_ = 0.0;
    double violation_time_ = 0.0;
    double wz_diff_sq_sum_ = 0.0;
    double prev_wz_ = 0.0;
    double stopped_wait_time_ = 0.0;
    bool announced_ = false;
    double announce_delay_s_ = 0.0;

    double finish_u_ = 0.0;
    double finish_v_ = 0.0;
    size_t sample_count_ = 0;

    std::vector<cv::Point2d> trajectory_;
    std::vector<SampleRecord> records_;
    double last_traj_x_ = 0.0;
    double last_traj_y_ = 0.0;
    bool has_last_traj_ = false;
};

}  // namespace eval
