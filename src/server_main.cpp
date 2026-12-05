#include "eval/Evaluator.h"
#include "net/TcpTransport.h"
#include "sim/ArenaScene3D.h"
#include "sim/CameraRenderer.h"
#include "sim/SimConfig.h"
#include "sim/TrackGenerator.h"
#include "sim/VehicleModel.h"
#include "ui/OpenCvVisualizer.h"
#include "util/Sha256.h"

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_stop_requested{false};

void onSignal(int) {
    g_stop_requested.store(true, std::memory_order_release);
}

struct CliOptions {
    std::string config_path;
    uint32_t seed = 42;
    bool has_seed = false;
    int map_id = 3;
    std::string light_override;
    std::string host = "127.0.0.1";
    uint16_t port = 9000;
    bool headless = false;
    bool noise = false;
    bool bench = false;
    double wait_client_s = 15.0;
    double max_time = 100.0;
    std::string csv_path;
    std::string snapshot_dir;
};

CliOptions parseArgs(int argc, char** argv) {
    CliOptions opt;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto nextVal = [&](std::string& out) -> bool {
            if (i + 1 < argc) {
                out = argv[++i];
                return true;
            }
            return false;
        };
        if (arg == "--config") {
            nextVal(opt.config_path);
        } else if (arg == "--seed") {
            std::string v;
            if (nextVal(v)) {
                opt.seed = static_cast<uint32_t>(std::stoul(v));
                opt.has_seed = true;
            }
        } else if (arg == "--map") {
            std::string v;
            if (nextVal(v)) opt.map_id = std::stoi(v);
        } else if (arg == "--light") {
            nextVal(opt.light_override);
        } else if (arg == "--host") {
            nextVal(opt.host);
        } else if (arg == "--port") {
            std::string v;
            if (nextVal(v)) opt.port = static_cast<uint16_t>(std::stoul(v));
        } else if (arg == "--wait-client") {
            std::string v;
            if (nextVal(v)) opt.wait_client_s = std::stod(v);
        } else if (arg == "--headless") {
            opt.headless = true;
        } else if (arg == "--noise") {
            opt.noise = true;
        } else if (arg == "--bench") {
            opt.bench = true;
        } else if (arg == "--max-time") {
            std::string v;
            if (nextVal(v)) opt.max_time = std::stod(v);
        } else if (arg == "--csv") {
            nextVal(opt.csv_path);
        } else if (arg == "--save-snapshot") {
            nextVal(opt.snapshot_dir);
        }
    }
    return opt;
}

int runBenchmark(const sim::SimConfig& cfg, uint32_t seed) {
    sim::TrackParams tp = cfg.track;
    tp.seed = seed;
    sim::TrackGenerator track(tp);
    sim::ArenaScene3D arena(track);
    sim::CameraRenderer renderer(cfg.camera);
    sim::VehiclePose2D pose = track.getStartPose();

    cv::Mat frame;
    const int n_lut = 300;
    const int n_naive = 10;

    renderer.render(pose, track, arena, frame, true, false);

    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n_lut; ++i) {
        renderer.render(pose, track, arena, frame, false, false);
    }
    auto t1 = std::chrono::steady_clock::now();
    for (int i = 0; i < n_lut; ++i) {
        renderer.render(pose, track, arena, frame, true, false);
    }
    auto t2 = std::chrono::steady_clock::now();
    for (int i = 0; i < n_naive; ++i) {
        renderer.renderNaive(pose, track, arena, frame);
    }
    auto t3 = std::chrono::steady_clock::now();

    double ms_st = std::chrono::duration<double, std::milli>(t1 - t0).count() / n_lut;
    double ms_mt = std::chrono::duration<double, std::milli>(t2 - t1).count() / n_lut;
    double ms_naive = std::chrono::duration<double, std::milli>(t3 - t2).count() / n_naive;

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "=== SmartCarSim 3D Camera Render Benchmark (640x480) ===\n";
    std::cout << "Naive (uncached per-pixel undistort): " << ms_naive << " ms/frame ("
              << (1000.0 / ms_naive) << " FPS)\n";
    std::cout << "3D LUT Single-Thread:                 " << ms_st << " ms/frame ("
              << (1000.0 / ms_st) << " FPS, " << (ms_naive / ms_st) << "x speedup)\n";
    std::cout << "3D LUT Multi-Thread:                  " << ms_mt << " ms/frame ("
              << (1000.0 / ms_mt) << " FPS, " << (ms_naive / ms_mt) << "x speedup)\n";
    return 0;
}

struct MouseContext {
    ui::OpenCvVisualizer* vis = nullptr;
    bool dragging = false;
    int last_x = 0;
    int last_y = 0;
};

void onMouse(int event, int x, int y, int flags, void* userdata) {
    auto* ctx = static_cast<MouseContext*>(userdata);
    if (!ctx || !ctx->vis) return;
    if (event == cv::EVENT_LBUTTONDOWN) {
        if (x < ui::OpenCvVisualizer::kLeftW) {
            ctx->dragging = true;
            ctx->last_x = x;
            ctx->last_y = y;
        }
    } else if (event == cv::EVENT_MOUSEMOVE) {
        if (ctx->dragging) {
            ctx->vis->renderer3D().orbitDrag(x - ctx->last_x, y - ctx->last_y);
            ctx->last_x = x;
            ctx->last_y = y;
        }
    } else if (event == cv::EVENT_LBUTTONUP) {
        ctx->dragging = false;
    } else if (event == cv::EVENT_MOUSEWHEEL) {
        if (x < ui::OpenCvVisualizer::kLeftW) {
            double delta = (cv::getMouseWheelDelta(flags) > 0) ? 1.0 : -1.0;
            ctx->vis->renderer3D().orbitZoom(delta);
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    CliOptions opt = parseArgs(argc, argv);
    if (!opt.has_seed) {
        std::random_device rd;
        uint64_t t = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
        opt.seed = static_cast<uint32_t>(rd() ^ (t & 0xFFFFFFFFu) ^ (t >> 32));
        if (opt.seed == 0) opt.seed = 1u;
    }

    util::PlatformVerifyResult integrity = util::verifyPlatformIntegrity();
    std::cout << "[Platform] Integrity=" << integrity.status
              << " sha256=" << (integrity.full_hash.empty() ? "NONE" : integrity.full_hash) << "\n";
    if (!integrity.modified_files.empty()) {
        std::cout << "[Platform] Modified files (" << integrity.modified_files.size() << "):";
        for (size_t i = 0; i < std::min<size_t>(integrity.modified_files.size(), 5); ++i) {
            std::cout << " " << integrity.modified_files[i];
        }
        std::cout << "\n";
    }

    std::string cfg_path = sim::resolveConfigPath(opt.config_path);
    sim::SimConfig cfg = sim::loadSimConfig(cfg_path);
    cfg.track.seed = opt.seed;
    if (opt.map_id == 3) cfg.track.track_type = sim::TrackType::REALISTIC_Y;
    else if (opt.map_id == 2) cfg.track.track_type = sim::TrackType::Y_JUNCTION;
    else cfg.track.track_type = sim::TrackType::S_CURVE;

    if (!cfg.loaded_from.empty()) {
        std::cout << "[SmartCarSimServer] Loaded config: " << cfg.loaded_from << "\n";
    } else {
        std::cout << "[SmartCarSimServer] Using built-in default parameters.\n";
    }

    if (opt.bench) {
        return runBenchmark(cfg, opt.seed);
    }

    net::SimTcpServer server;
    if (!server.start(opt.host, opt.port)) {
        return 1;
    }
    std::cout << "[SmartCarSimServer] Listening on " << opt.host << ":" << opt.port
              << " (map=" << opt.map_id << ", seed=" << opt.seed << ", async real-time)\n";

    sim::TrackGenerator track(cfg.track);
    sim::ArenaScene3D arena(track);
    sim::VehicleModel vehicle(cfg.vehicle, cfg.motion);
    sim::CameraRenderer renderer(cfg.camera);
    eval::Evaluator evaluator;
    ui::OpenCvVisualizer visualizer(cfg);

    bool manual_mode = false;
    bool paused = false;
    bool noise_enabled = opt.noise;
    bool realistic_vis_enabled = (cfg.track.track_type == sim::TrackType::REALISTIC_Y);
    bool jitter_active = false;
    bool jitter_snapshot_saved = false;

    const double dt = 1.0 / std::max(50.0, cfg.motion.integration_hz);
    const double cam_period = 1.0 / std::max(1, cfg.camera.fps);
    const double odom_period = 1.0 / std::max(1.0, cfg.motion.odom_rate_hz);

    double sim_time = 0.0;
    double next_cam_time = 0.0;
    double next_odom_time = 0.0;
    uint32_t img_seq = 0;
    uint32_t odom_seq = 0;
    uint32_t reset_seq = 0;
    double last_render_ms = 0.0;
    cv::Mat cam_frame;
    bool mid_snapshot_saved = false;
    double wheel_spin_rad = 0.0;

    auto renderCameraFrame = [&](double t_sec) {
        auto r0 = std::chrono::steady_clock::now();
        bool is_real_map3 = (track.trackType() == sim::TrackType::REALISTIC_Y && realistic_vis_enabled);
        renderer.render(vehicle.pose(), track, arena, cam_frame, true, !is_real_map3 && noise_enabled);
        if (is_real_map3) {
            renderer.applyRealisticCameraEffects(
                cam_frame, t_sec,
                vehicle.state().vx, vehicle.state().wz,
                jitter_active);
        } else {
            jitter_active = false;
        }
        auto r1 = std::chrono::steady_clock::now();
        last_render_ms = std::chrono::duration<double, std::milli>(r1 - r0).count();
    };

    auto resetSim = [&](uint32_t new_seed, sim::TrackType new_type, bool notify_client) {
        if (new_seed != track.seed() || new_type != track.trackType()) {
            track.setTrackType(new_type);
            track.generate(new_seed);
            arena.rebuildFromTrack(track);
        } else {
            arena.rebuildFromTrack(track);
        }
        realistic_vis_enabled = (new_type == sim::TrackType::REALISTIC_Y);
        arena.setRealisticVisuals(realistic_vis_enabled);
        renderer.resetEffects(new_seed);
        jitter_active = false;
        jitter_snapshot_saved = false;
        if (track.hasTrafficLight()) {
            if (opt.light_override == "left") arena.setTrafficLightState(sim::TrafficLightState::GREEN_LEFT);
            else if (opt.light_override == "right") arena.setTrafficLightState(sim::TrafficLightState::GREEN_RIGHT);
        }

        vehicle.reset(track.getStartPose(), new_seed);
        evaluator.reset();
        if (manual_mode) evaluator.markManualIntervened();
        server.clearDebugImage();
        server.popCmdVels();
        server.popVoiceAnnounces();

        sim_time = 0.0;
        next_cam_time = 0.0;
        next_odom_time = 0.0;
        wheel_spin_rad = 0.0;
        mid_snapshot_saved = false;

        if (notify_client && server.isClientConnected()) {
            net::SimResetMsg rmsg;
            rmsg.reset_id = ++reset_seq;
            rmsg.map_id = (new_type == sim::TrackType::REALISTIC_Y) ? 3
                        : ((new_type == sim::TrackType::Y_JUNCTION) ? 2 : 1);
            server.publishSimReset(rmsg);
        }

        renderCameraFrame(0.0);
        if (server.isClientConnected()) {
            server.publishOdom(vehicle.getOdometry(0.0, odom_seq++));
            next_odom_time = odom_period;

            sensor_msgs::Image img_msg;
            img_msg.header.seq = img_seq++;
            img_msg.header.stamp = mini_ros::Time::fromSec(0.0);
            img_msg.header.frame_id = "camera_frame";
            img_msg.width = cam_frame.cols;
            img_msg.height = cam_frame.rows;
            img_msg.encoding = "bgr8";
            img_msg.data = cam_frame;
            server.publishCameraImage(img_msg);
            next_cam_time = cam_period;
        }
    };

    resetSim(opt.seed, cfg.track.track_type, false);

    if (!opt.snapshot_dir.empty()) {
        std::filesystem::create_directories(opt.snapshot_dir);
    }

    if (opt.headless) {
        std::cout << "[SmartCarSimServer] Waiting for controller on "
                  << opt.host << ":" << opt.port << " (timeout=" << opt.wait_client_s << "s)...\n";
        auto wait_start = std::chrono::steady_clock::now();
        while (!server.isClientConnected() && !g_stop_requested.load(std::memory_order_acquire)) {
            double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_start).count();
            if (waited >= opt.wait_client_s) {
                std::cerr << "[SmartCarSimServer] Timed out waiting for controller connection.\n";
                server.stop();
                return 2;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        if (g_stop_requested.load(std::memory_order_acquire)) {
            server.stop();
            return 1;
        }
        server.consumeJustConnected();
        resetSim(opt.seed, cfg.track.track_type, true);
    }

    const std::string win_name = "SmartCarSim 3D - Exam Simulator Server";
    MouseContext mouse_ctx{&visualizer, false, 0, 0};
    if (!opt.headless) {
        cv::namedWindow(win_name, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
        cv::resizeWindow(win_name, 1280, 720);
        cv::setMouseCallback(win_name, onMouse, &mouse_ctx);
    }

    double manual_vx = 0.0;
    double manual_wz = 0.0;
    auto last_wall = std::chrono::steady_clock::now();
    double sim_accum = 0.0;

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        auto now_wall = std::chrono::steady_clock::now();
        double wall_dt = std::chrono::duration<double>(now_wall - last_wall).count();
        last_wall = now_wall;
        wall_dt = std::min(wall_dt, 0.05);

        if (server.consumeJustConnected()) {
            resetSim(track.seed(), track.trackType(), true);
            sim_accum = 0.0;
        }

        const bool client_connected = server.isClientConnected();
        const bool active_sim = !paused && (client_connected || manual_mode) &&
                                (!opt.headless || !evaluator.isTerminal());

        if (active_sim) {
            sim_accum += wall_dt;
            int max_steps = 8;
            while (sim_accum + 1e-9 >= dt && max_steps-- > 0) {
                sim_accum -= dt;

                // Poll incoming client control & voice messages
                auto cmds = server.popCmdVels();
                if (!manual_mode) {
                    for (const auto& c : cmds) {
                        vehicle.onCmdVel(c, sim_time);
                    }
                }
                auto voices = server.popVoiceAnnounces();
                for (const auto& v : voices) {
                    evaluator.onVoiceAnnounce(v, sim_time, track, arena);
                }

                if (sim_time + 1e-9 >= next_odom_time) {
                    if (client_connected) {
                        server.publishOdom(vehicle.getOdometry(sim_time, odom_seq++));
                    }
                    next_odom_time += odom_period;
                }

                if (sim_time + 1e-9 >= next_cam_time) {
                    renderCameraFrame(sim_time);

                    if (!opt.snapshot_dir.empty() && jitter_active && !jitter_snapshot_saved) {
                        cv::imwrite(opt.snapshot_dir + "/camera_jitter.png", cam_frame);
                        jitter_snapshot_saved = true;
                    }

                    if (!manual_mode && client_connected) {
                        sensor_msgs::Image img_msg;
                        img_msg.header.seq = img_seq++;
                        img_msg.header.stamp = mini_ros::Time::fromSec(sim_time);
                        img_msg.header.frame_id = "camera_frame";
                        img_msg.width = cam_frame.cols;
                        img_msg.height = cam_frame.rows;
                        img_msg.encoding = "bgr8";
                        img_msg.data = cam_frame;
                        server.publishCameraImage(img_msg);
                    } else if (manual_mode) {
                        geometry_msgs::Twist mcmd;
                        mcmd.linear.x = manual_vx;
                        mcmd.angular.z = manual_wz;
                        vehicle.onCmdVel(mcmd, sim_time);
                    }
                    next_cam_time += cam_period;
                }

                vehicle.step(dt, sim_time, &arena);
                wheel_spin_rad += (vehicle.state().vx / std::max(0.01, cfg.vehicle.wheel_radius)) * dt;
                evaluator.update(sim_time, dt, vehicle, cfg.vehicle, track, arena, opt.max_time);
                sim_time += dt;

                if (opt.headless && evaluator.isTerminal()) {
                    break;
                }
            }
        } else {
            sim_accum = 0.0;
            // Drain any stale commands while paused/waiting
            server.popCmdVels();
            server.popVoiceAnnounces();
        }

        const auto client_info = server.getClientInfo();
        cv::Mat dbg_bgr;
        bool has_dbg = false;
        server.getLatestDebugImage(dbg_bgr, has_dbg);

        auto buildDashboardInput = [&]() {
            ui::DashboardFrameInput din;
            din.config = &cfg;
            din.track = &track;
            din.arena = &arena;
            din.vehicle = &vehicle;
            din.evaluator = &evaluator;
            din.camera_bgr = &cam_frame;
            din.debug_bgr = &dbg_bgr;
            din.ctrl_tel.compute_ms = client_info.compute_ms;
            din.ctrl_tel.state_text = client_info.connected ? client_info.state_text : "WAITING";
            din.controller_name = client_info.connected
                ? (client_info.lang.empty() ? client_info.name : (client_info.name + " (" + client_info.lang + ")"))
                : "No Controller";
            din.wheel_spin_rad = wheel_spin_rad;
            din.manual_mode = manual_mode;
            din.manual_intervened = evaluator.summary().manual_intervened;
            din.paused = paused;
            din.waiting_client = (!client_connected && !manual_mode);
            din.client_connected = client_connected;
            din.has_debug_image = has_dbg;
            din.noise_enabled = (track.trackType() == sim::TrackType::REALISTIC_Y) ? true : noise_enabled;
            din.jitter_active = jitter_active;
            din.render_ms = last_render_ms;
            din.server_port = opt.port;
            din.platform_hash_short = integrity.short_hash;
            din.platform_verify_status = integrity.status;
            return din;
        };

        const double snap_prog = sim::isYMap(track.trackType()) ? 0.54 : 0.45;
        if (!opt.snapshot_dir.empty() && !mid_snapshot_saved && evaluator.summary().progress >= snap_prog) {
            ui::DashboardFrameInput din = buildDashboardInput();
            cv::imwrite(opt.snapshot_dir + "/dashboard_mid.png", visualizer.renderDashboard(din));
            cv::imwrite(opt.snapshot_dir + "/camera_view.png", cam_frame);
            if (has_dbg && !dbg_bgr.empty()) cv::imwrite(opt.snapshot_dir + "/debug_view.png", dbg_bgr);
            mid_snapshot_saved = true;
        }

        if (opt.headless) {
            if (evaluator.isTerminal()) {
                if (!opt.snapshot_dir.empty()) {
                    ui::DashboardFrameInput din = buildDashboardInput();
                    cv::imwrite(opt.snapshot_dir + "/dashboard.png", visualizer.renderDashboard(din));
                }
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        } else {
            ui::DashboardFrameInput din = buildDashboardInput();
            cv::imshow(win_name, visualizer.renderDashboard(din));

            int wait_ms = 16;
            int key = cv::waitKey(wait_ms);
            if (key >= 0) key &= 0xFF;

            if (key == 'q' || key == 'Q' || key == 27) {
                break;
            } else if (key == ' ') {
                paused = !paused;
            } else if (key == 'c' || key == 'C') {
                visualizer.renderer3D().cycleMode();
            } else if (key == '+' || key == '=') {
                visualizer.renderer3D().orbitZoom(1.0);
            } else if (key == '-' || key == '_') {
                visualizer.renderer3D().orbitZoom(-1.0);
            } else if (key == 'r' || key == 'R') {
                resetSim(track.seed(), track.trackType(), true);
                sim_accum = 0.0;
            } else if (key == 'm' || key == 'M') {
                manual_mode = !manual_mode;
                manual_vx = 0.0;
                manual_wz = 0.0;
                if (manual_mode) {
                    evaluator.markManualIntervened();
                }
            } else if (manual_mode) {
                if (key == 'w' || key == 'W') manual_vx = cfg.motion.max_vx;
                else if (key == 's' || key == 'S') manual_vx = -0.15;
                else if (key == 'a' || key == 'A') manual_wz = 0.55;
                else if (key == 'd' || key == 'D') manual_wz = -0.55;
                else if (key == 'x' || key == 'X') { manual_vx = 0.0; manual_wz = 0.0; }
                else if (key == 'b' || key == 'B') evaluator.onVoiceAnnounce("停车完成", sim_time, track, arena);
                else if (key == 'j' || key == 'J') evaluator.onVoiceAnnounce("左转", sim_time, track, arena);
                else if (key == 'l' || key == 'L') evaluator.onVoiceAnnounce("右转", sim_time, track, arena);
            }

            if (cv::getWindowProperty(win_name, cv::WND_PROP_VISIBLE) < 1) {
                break;
            }
        }
    }

    const auto sum = evaluator.summary();
    const auto client_info = server.getClientInfo();
    std::cout << std::fixed << std::setprecision(4);
    const int map_num = (track.trackType() == sim::TrackType::REALISTIC_Y)
        ? 3 : ((track.trackType() == sim::TrackType::Y_JUNCTION) ? 2 : 1);
    std::cout << "[Result] map=" << map_num
              << " seed=" << track.seed()
              << " controller=" << client_info.name
              << " status=" << evaluator.statusString()
              << " score=" << (sum.manual_intervened ? 0 : sum.score) << "/100"
              << " valid=" << (sum.manual_intervened ? "MANUAL_INVALID" : "OK")
              << " platform=" << integrity.status << ":" << integrity.short_hash
              << " penalties=" << sum.line_violation_count
              << " collisions=" << sum.collision_count
              << " arrow=" << (sum.arrow_correct ? "OK" : (sum.arrow_announced ? "WRONG" : "NONE"))
              << " branch=" << sum.parked_box_index << "/" << sum.target_box_index
              << " wheels_in_box=" << sum.wheels_in_box << "/4"
              << " time=" << sum.sim_time << "s"
              << " progress=" << (sum.progress * 100.0) << "%"
              << " mean_abs_cte=" << (sum.mean_abs_cte * 100.0) << "cm"
              << " max_abs_cte=" << (sum.max_abs_cte * 100.0) << "cm"
              << " voice=" << (sum.announced ? "OK" : "NONE") << "\n";

    if (!opt.csv_path.empty()) {
        if (evaluator.exportCsv(opt.csv_path)) {
            std::cout << "[SmartCarSimServer] Exported CSV: " << opt.csv_path << "\n";
        } else {
            std::cerr << "[SmartCarSimServer] Failed to write CSV: " << opt.csv_path << "\n";
        }
    }

    server.stop();
    if (sum.manual_intervened) return 1;
    return (sum.status == eval::RunStatus::FINISHED) ? 0 : 1;
}
