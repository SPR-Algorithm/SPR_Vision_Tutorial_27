#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <list>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "task/auto_aim/planner/planner.hpp"
#include "task/auto_aim/solver.hpp"
#include "task/auto_aim/tracker.hpp"
#include "task/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"

const std::string keys = "{help h usage ? | | 输出命令行参数说明}"
                         "{@config-path   | | yaml配置文件路径 }";

int main(int argc, char *argv[]) try
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  // ---- Khoi tao ----
  tools::Exiter exiter;
  io::Camera camera(config_path);
  io::Gimbal gimbal(config_path);
  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path);
  auto_aim::Planner planner(config_path);

  // ---- Config (khoa thieu -> mac dinh) ----
  const YAML::Node cfg = YAML::LoadFile(config_path);
  const bool control_enabled = cfg["control"].as<bool>(true);
  const bool fire_enabled = cfg["fire_enabled"].as<bool>(false);
  const bool dry_run = cfg["dry_run"].as<bool>(false);  // true: tinh toan, KHONG gui lenh
  const float ps = cfg["invert_pitch"].as<bool>(true) ? -1.0F : 1.0F;
  const double bullet_speed_fallback = cfg["bullet_speed"].as<double>(25.0);
  const double execution_delay_s = cfg["execution_delay_ms"].as<double>(20.0) / 1000.0;
  const double max_fire_vis_rad = cfg["max_fire_visibility_deg"].as<double>(60.0) * M_PI / 180.0;

  Eigen::Vector3d t_muzzle(0, 0, 0);
  if (cfg["t_gimbal_muzzle"]) {
    const auto v = cfg["t_gimbal_muzzle"].as<std::vector<double>>();
    if (v.size() == 3) t_muzzle = Eigen::Vector3d(v[0], v[1], v[2]);
  }

  bool show_window = false;  // waitKey ton >= 1 ms/vong, chi can khi co cua so
  if (const YAML::Node dd = cfg["debug_display"]) {
    if (dd["window"]) show_window = dd["window"]["enabled"].as<bool>(false);
  }

  tools::logger()->info(
    "task2_real: control={} fire_enabled={} dry_run={} window={}", control_enabled, fire_enabled,
    dry_run, show_window);
  if (!fire_enabled) tools::logger()->warn("task2_real: fire_enabled=false -> KHONG BAN");
  if (dry_run) tools::logger()->warn("task2_real: dry_run=true -> KHONG GUI LENH DIEU KHIEN");

  auto send_hold = [&](const auto & gs) {
    gimbal.send(false, false, gs.yaw, gs.yaw_vel, 0.0F, gs.pitch, gs.pitch_vel, 0.0F);
  };

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  int frame_index = 0;
  int error_count = 0;
  bool last_fire = false;
  auto last_log = std::chrono::steady_clock::now();

  // ---- Vong lap ----
  while (!exiter.exit()) {
    camera.read(img, t);
    if (img.empty()) continue;

    const bool first = frame_index < 3;  // log chi tiet 3 frame dau de biet ket o dau
    if (first) tools::logger()->info("[loop] frame {} received {}x{}", frame_index, img.cols, img.rows);

    // Cua so camera RIENG: hien ngay khi camera co anh, khong phu thuoc gimbal/YOLO.
    // imshow phai di kem waitKey thi cua so moi duoc ve.
    if (show_window) {
      cv::Mat small;
      cv::resize(img, small, {}, 0.5, 0.5);
      cv::imshow("camera", small);
      if (cv::waitKey(1) == 'q') break;
    }

    const auto gs = gimbal.state();
    const auto mode = gimbal.mode();

    try {
      const Eigen::Quaterniond q = gimbal.q(t);  // CHAN neu gimbal ngung gui goi
      if (first) tools::logger()->info("[loop] gimbal.q ok");
      solver.set_R_gimbal2world(q);

      auto armors = yolo.detect(img, frame_index++);
      if (first) tools::logger()->info("[loop] yolo.detect ok, armors={}", armors.size());
      std::list<auto_aim::Armor> observations;
      for (auto & a : armors)
        if (solver.try_solve(a)) observations.push_back(a);

      auto target_opt = tracker.track(observations, t);  // goi moi frame, ke ca khi rong
      const auto now = std::chrono::steady_clock::now();
      const double age_s = std::max(0.0, std::chrono::duration<double>(now - t).count());
      const double bullet_speed = gs.bullet_speed > 1.0 ? gs.bullet_speed : bullet_speed_fallback;

      const std::string state = tracker.state();
      const bool is_tracking = (state == "tracking");
      const bool is_coasting = (state == "temp_lost");

      auto_aim::Plan plan{};
      bool want_fire = false;
      bool sent_fire = false;

      if (target_opt.has_value()) {
        auto & target = target_opt.value();

        auto_aim::PlanningContext ctx;
        ctx.observation_time = t;
        ctx.muzzle_world = solver.R_gimbal2world() * t_muzzle;  // cung he quy chieu voi giap -> world
        ctx.prediction_delay_s = age_s + execution_delay_s;
        plan = planner.plan(target, bullet_speed, ctx);

        const bool ctrl_ok = control_enabled && mode == io::GimbalMode::AUTO_AIM && plan.control &&
                             (is_tracking || is_coasting) && age_s < 0.1;
        const bool angle_ok = std::abs(plan.aim_visibility_angle) < max_fire_vis_rad;
        want_fire = ctrl_ok && fire_enabled && plan.fire && angle_ok && is_tracking && target.stable();

        if (ctrl_ok && !dry_run) {
          sent_fire = want_fire;
          gimbal.send(true, sent_fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, ps * plan.pitch,
                      ps * plan.pitch_vel, ps * plan.pitch_acc);
        } else {
          send_hold(gs);
        }
      } else {
        send_hold(gs);
      }

      if (sent_fire != last_fire) {
        tools::logger()->info(
          "[Fire] fire={} err={:.5f} aim_id={} state={}", sent_fire, plan.tracking_error,
          plan.aim_id, state);
        last_fire = sent_fire;
      }

      // Log tom tat moi 0.5 s thay cho plot
      if (std::chrono::duration<double>(now - last_log).count() > 0.5) {
        last_log = now;
        if (target_opt.has_value()) {
          const auto tel = target_opt->telemetry();
          tools::logger()->info(
            "[Aim] state={} obs={} age={:.0f}ms err={:.4f} omega={:.2f} radius={:.3f} z={:.3f} stable={} want_fire={}",
            state, observations.size(), age_s * 1e3, plan.tracking_error, tel.vyaw, tel.radius, tel.pos.z(),
            target_opt->stable(), want_fire);
        } else {
          tools::logger()->info(
            "[Aim] state={} armors={} solved={} age={:.0f}ms", state, armors.size(),
            observations.size(), age_s * 1e3);
        }
      }

      error_count = 0;
    } catch (const std::exception & e) {
      if (error_count++ % 60 == 0) std::cerr << "task2_real (frame error): " << e.what() << '\n';
      send_hold(gs);
    }
  }

  gimbal.send(false, false, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
  return 0;
}
catch (const std::exception & e)
{
  std::cerr << "task2_real (init error): " << e.what() << '\n';
  return 1;
}
