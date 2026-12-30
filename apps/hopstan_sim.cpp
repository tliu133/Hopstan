// Runs the controller against the MuJoCo model and writes a log.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>

#include "args.hpp"
#include "hopstan/controller.hpp"
#include "hopstan/logger.hpp"
#include "mujoco_robot.hpp"

using namespace hopstan;

int main(int argc, char** argv) {
  const Args args(argc, argv,
                  {{"params", "params/nominal.toml"},
                   {"model", "sim/model/hopper.xml"},
                   {"behavior", "hop"},
                   {"height", "0.10"},
                   {"start-height", "0.05"},
                   {"speed", "0"},
                   {"hops", "50"},
                   {"duration", "600"},
                   {"wheel", "on"},
                   {"state", "ukf"},
                   {"seed", "1"},
                   {"log", ""}},
                  "hopstan_sim: hop in simulation\n"
                  "  --behavior hop|drop|stand|squat   --wheel on|locked   --state ukf|ekf|truth");
  try {
    ParamFile file = ParamFile::load(args.str("params"));
    for (const auto& s : args.set) file.apply_override(s);
    ParamFile plant = file;
    for (const auto& s : args.plant) plant.apply_override(s);
    const Params params = Params::from(file);

    const std::string wheel = args.str("wheel"), state = args.str("state"), behavior = args.str("behavior");
    if (wheel != "on" && wheel != "locked") throw std::runtime_error("--wheel on|locked");
    Behavior mode = Behavior::kHop;
    if (behavior == "drop") mode = Behavior::kDrop;
    else if (behavior == "stand") mode = Behavior::kStand;
    else if (behavior == "squat") mode = Behavior::kSquat;
    else if (behavior != "hop") throw std::runtime_error("unknown --behavior");
    const bool on_ground = mode == Behavior::kStand || mode == Behavior::kSquat;

    MujocoRobot robot(args.str("model"), plant, static_cast<unsigned>(args.num("seed")));
    Controller controller(params, wheel == "on" ? WheelMode::kActive : WheelMode::kLocked,
                          state == "ekf" ? EstimatorKind::kEkf : EstimatorKind::kUkf);
    const double touchdown = params.leg.r_touchdown + params.leg.foot_radius;
    const double release = touchdown + (on_ground ? 0.0 : args.num("start-height"));
    robot.place(release, params.leg.r_touchdown);
    robot.hold(true);
    robot.lock_yaw(on_ground);
    robot.set_time_limit(args.num("duration"));
    controller.start(release, std::min(0.05, args.num("height")));
    controller.set_targets({args.num("height"), args.num("speed"), 0.0});

    std::unique_ptr<Logger> logger;
    if (!args.str("log").empty()) {
      std::string overrides;
      for (const auto& s : args.set) overrides += " " + s;
      for (const auto& s : args.plant) overrides += " plant:" + s;
      logger = std::make_unique<Logger>(
          args.str("log"),
          std::vector<std::string>{"source: simulation", "params: " + args.str("params"), "overrides:" + overrides,
                                   "wheel: " + wheel, "state: " + state, "behavior: " + behavior,
                                   "seed: " + args.str("seed")});
    }

    constexpr double kSettle = 1.0;
    bool released = false;
    LogRow row;
    const int hops = static_cast<int>(args.num("hops"));
    while (robot.read(row.sensors)) {
      if (!released && row.sensors.t >= kSettle) {
        released = true;
        robot.hold(false);
        controller.set_behavior(mode);
      }
      const SimTruth truth = robot.truth();
      if (state == "truth") controller.use_external_state(truth.base);
      const auto begin = std::chrono::steady_clock::now();
      row.command = controller.update(row.sensors);
      row.compute_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
      robot.write(row.command);
      row.status = controller.status();
      row.truth = truth.base;
      row.foot_force = truth.foot_force;
      row.foot_slip = truth.foot_slip;
      row.loop_dt = params.dt;
      if (logger) logger->push(row, true);
      if (row.status.trip != Trip::kNone || row.status.hops >= hops) break;
    }
    std::printf("hops %d, last apex %.1f cm, time %.2f s, stop: %s\n", row.status.hops,
                100.0 * row.status.last_apex, row.sensors.t, to_string(row.status.trip));
    return row.status.trip == Trip::kNone ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
