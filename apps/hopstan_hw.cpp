// Runs the controller on the robot over CAN-FD.
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <memory>

#include "args.hpp"
#include "hopstan/can_robot.hpp"
#include "hopstan/controller.hpp"
#include "hopstan/logger.hpp"
#include "hopstan/realtime.hpp"

using namespace hopstan;

namespace {

void print_frame(const SensorFrame& f, const CanRobot& robot) {
  const BaseState b = robot.boom_state();
  std::printf(
      "t %7.2f  motor % 7.3f % 7.3f % 8.3f rad  i % 5.2f % 5.2f % 5.2f A  %4.1f V  acc % 6.2f % 6.2f  gyro % 6.3f  "
      "boom z %.3f pitch % .3f  collect %3.0f us  missed %d %d %d %d\n",
      f.t, f.motor[0].pos, f.motor[1].pos, f.motor[2].pos, f.motor[0].current, f.motor[1].current,
      f.motor[2].current, f.motor[kKnee].vbus, f.imu.ax, f.imu.az, f.imu.gyro, b.z, b.pitch,
      1e6 * robot.collect_time(), f.motor[0].missed, f.motor[1].missed, f.motor[2].missed, f.imu.missed);
}

int zero(CanRobot& robot, const std::string& path) {
  SensorFrame f;
  for (int i = 0; i < 200; ++i) robot.read(f);
  robot.raw_pose().save(path);
  std::cout << "wrote " << path << "\n";
  return 0;
}

int monitor(CanRobot& robot) {
  SensorFrame f;
  for (int n = 0; !stop_requested() && robot.read(f); ++n) {
    if (n % 200 == 0) print_frame(f, robot);
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const Args args(argc, argv,
                  {{"can", "can0"},
                   {"params", "params/nominal.toml"},
                   {"zero-file", "params/zero.toml"},
                   {"behavior", "monitor"},
                   {"height", "0.05"},
                   {"start-height", "0.05"},
                   {"speed", "0"},
                   {"hops", "20"},
                   {"duration", "600"},
                   {"wheel", "on"},
                   {"state", "ukf"},
                   {"cpu", "3"},
                   {"priority", "80"},
                   {"led", ""},
                   {"note", ""},
                   {"auto-start", "0"},
                   {"log", ""}},
                  "hopstan_hw: run the robot\n"
                  "  --behavior monitor  print the sensors, drives stay off\n"
                  "             zero     record the reference pose (leg folded on its stop, straight down,\n"
                  "                      body level, foot on the ground)\n"
                  "             hold|stand|squat|drop|hop\n"
                  "  --wheel on|locked|absent   --state ukf|ekf\n"
                  "The leg first moves to the touchdown pose. Enter starts the behavior, Enter or Ctrl-C stops.\n"
                  "--auto-start S starts after S seconds instead (for tests against actuator_sim).");
  try {
    ParamFile file = ParamFile::load(args.str("params"));
    for (const auto& s : args.set) file.apply_override(s);
    const Params params = Params::from(file);
    const std::string behavior = args.str("behavior"), wheel = args.str("wheel"), state = args.str("state");
    if (wheel != "on" && wheel != "locked" && wheel != "absent") throw std::runtime_error("--wheel on|locked|absent");
    if (state != "ukf" && state != "ekf") throw std::runtime_error("--state ukf|ekf");

    Behavior mode = Behavior::kHold;
    const bool passive = behavior == "monitor" || behavior == "zero";
    if (behavior == "stand") mode = Behavior::kStand;
    else if (behavior == "squat") mode = Behavior::kSquat;
    else if (behavior == "drop") mode = Behavior::kDrop;
    else if (behavior == "hop") mode = Behavior::kHop;
    else if (behavior != "hold" && !passive) throw std::runtime_error("unknown --behavior");

    CanRobotOptions options;
    options.use_wheel = wheel != "absent";
    options.enable_drives = !passive;
    const ZeroPose pose = behavior == "zero" ? ZeroPose{} : ZeroPose::load(args.str("zero-file"));
    CanRobot robot(CanPort::open(args.str("can")), file, pose, options);
    install_stop_handler();
    robot.connect();
    if (behavior == "zero") return zero(robot, args.str("zero-file"));
    if (behavior == "monitor") return monitor(robot);

    Controller controller(params, wheel == "on" ? WheelMode::kActive : WheelMode::kLocked,
                          state == "ekf" ? EstimatorKind::kEkf : EstimatorKind::kUkf);
    const bool on_ground = mode == Behavior::kStand || mode == Behavior::kSquat;
    controller.start(params.leg.r_touchdown + params.leg.foot_radius + (on_ground ? 0.0 : args.num("start-height")),
                     std::min(0.05, args.num("height")));
    controller.set_targets({args.num("height"), args.num("speed"), 0.0});

    std::unique_ptr<Logger> logger;
    if (!args.str("log").empty()) {
      std::string overrides;
      for (const auto& s : args.set) overrides += " " + s;
      logger = std::make_unique<Logger>(
          args.str("log"),
          std::vector<std::string>{"source: robot", "params: " + args.str("params"), "overrides:" + overrides,
                                   "wheel: " + wheel, "state: " + state, "behavior: " + behavior,
                                   "note: " + args.str("note")});
    }
    SyncLed led(args.str("led"));
    Keyboard keyboard;
    const double auto_start = args.num("auto-start");
    const int hops = static_cast<int>(args.num("hops"));

    // After the threads and files exist: the logger thread keeps the normal
    // scheduling class.
    const std::string warning =
        setup_realtime(static_cast<int>(args.num("cpu")), static_cast<int>(args.num("priority")));
    if (!warning.empty()) std::cerr << "warning, no real-time guarantee: " << warning << "\n";
    std::cout << "holding the touchdown pose; press Enter to start '" << behavior << "'\n" << std::flush;

    LogRow row;
    bool running = false;
    double run_start = 0.0, stop_at = -1.0;
    while (robot.read(row.sensors)) {
      const std::int64_t begin = monotonic_ns();
      const double t = row.sensors.t;
      const bool enter = keyboard.enter_pressed();
      if (!running && stop_at < 0.0 && ((enter && t > 1.0) || (auto_start > 0.0 && t > auto_start))) {
        running = true;
        run_start = t;
        controller.set_behavior(mode);
      } else if (running && (enter || t - run_start > args.num("duration") || row.status.hops >= hops)) {
        running = false;
        controller.stop();
      }
      if (stop_requested()) controller.stop();

      row.command = controller.update(row.sensors);
      robot.write(row.command);
      row.status = controller.status();
      row.truth = robot.boom_state();
      row.loop_dt = robot.period();
      row.collect_time = robot.collect_time();
      row.led = led.update(t);
      row.compute_time = static_cast<double>(monotonic_ns() - begin) * 1e-9;
      if (logger) logger->push(row);
      // Damp the leg for a moment before the drives are switched off.
      if (row.status.trip != Trip::kNone && stop_at < 0.0) stop_at = t + 0.5;
      if (stop_at >= 0.0 && t > stop_at) break;
    }
    robot.shutdown();
    std::printf("hops %d, last apex %.1f cm, stop: %s, late cycles %zu, send errors %zu, log rows dropped %zu\n",
                row.status.hops, 100.0 * row.status.last_apex, to_string(row.status.trip), robot.overruns(),
                robot.send_errors(), logger ? logger->dropped() : 0);
    return row.status.trip == Trip::kOperator ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
