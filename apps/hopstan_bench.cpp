// Excitation programs for the identification of one motor. The logs are
// evaluated by tools/identify.py.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <vector>

#include "args.hpp"
#include "hopstan/can_robot.hpp"
#include "hopstan/realtime.hpp"

using namespace hopstan;

namespace {

struct Program {
  double duration = 0.0;
  // Command of the tested motor at time t; start is its position at t = 0.
  MotorCommand (*command)(double t, double start, double amplitude, double speed) = nullptr;
};

// Free motor: torque pulses in both directions, coasting in between.
MotorCommand coast(double t, double, double amplitude, double) {
  const double u = std::fmod(t, 2.0);
  const double sign = std::fmod(t, 4.0) < 2.0 ? 1.0 : -1.0;
  return {DriveMode::kTorque, u < 0.1 ? sign * amplitude : 0.0, 0.0, 0.0, 0.0};
}

// Square wave for the command-to-current delay.
MotorCommand step(double t, double, double amplitude, double) {
  return {DriveMode::kTorque, std::fmod(t, 0.1) < 0.05 ? amplitude : -amplitude, 0.0, 0.0, 0.0};
}

// Leg attached, foot in the air: slow triangle in position at 1, 2 and 4
// times the given motor speed. The range is amplitude (rad, motor side).
MotorCommand sweep(double t, double start, double amplitude, double speed) {
  double elapsed = 0.0;
  for (const double factor : {1.0, 2.0, 4.0}) {
    const double w = factor * speed, period = 2.0 * amplitude / w;
    const double span = 2.0 * period;
    if (t < elapsed + span || factor == 4.0) {
      const double u = std::fmod(t - elapsed, period);
      const bool up = u < 0.5 * period;
      const double pos = up ? w * u : 2.0 * amplitude - w * u;
      constexpr double kp = 3.0, kd = 0.04;
      return {DriveMode::kImpedance, kd * (up ? w : -w), start + pos, kp, kd};
    }
    elapsed += span;
  }
  return {};
}

// Knee blocked: slow triangle in torque, +-amplitude.
MotorCommand stretch(double t, double, double amplitude, double) {
  const double u = std::fmod(t, 4.0) / 4.0;
  const double tri = u < 0.25 ? 4.0 * u : u < 0.75 ? 2.0 - 4.0 * u : 4.0 * u - 4.0;
  return {DriveMode::kTorque, amplitude * tri, 0.0, 0.0, 0.0};
}

// Lever on a kitchen scale: ten torque levels, three seconds each.
MotorCommand levels(double t, double, double amplitude, double) {
  const double level = std::min(10.0, 1.0 + std::floor(t / 3.0));
  return {DriveMode::kTorque, 0.1 * level * amplitude, 0.0, 0.0, 0.0};
}

}  // namespace

int main(int argc, char** argv) {
  const Args args(argc, argv,
                  {{"can", "can0"},
                   {"params", "params/nominal.toml"},
                   {"zero-file", "params/zero.toml"},
                   {"test", "coast"},
                   {"motor", "knee"},
                   {"amplitude", "0"},
                   {"speed", "1.0"},
                   {"duration", "0"},
                   {"max-speed", "60"},
                   {"cpu", "3"},
                   {"log", "bench.csv"}},
                  "hopstan_bench: identification experiments on one motor\n"
                  "  --motor hip|knee|wheel   --amplitude 0 selects the default of the test\n"
                  "  --test coast    motor alone: torque pulses and coasting (inertia, friction)\n"
                  "         step     motor alone: torque square wave (command delay)\n"
                  "         sweep    knee with the leg, foot free, hip held (capstan friction);\n"
                  "                  --amplitude is the range in rad, --speed in rad/s at the motor\n"
                  "         stretch  knee joint blocked: slow torque triangle (cable stiffness)\n"
                  "         levels   lever on a scale: ten torque steps of 3 s (torque constant)");
  try {
    ParamFile file = ParamFile::load(args.str("params"));
    for (const auto& s : args.set) file.apply_override(s);
    const std::string test = args.str("test"), name = args.str("motor"), log = args.str("log");
    double amplitude = args.num("amplitude");
    const double speed = args.num("speed");
    if (amplitude < 0.0 || speed <= 0.0) throw std::runtime_error("--amplitude and --speed must not be negative");
    const int motor = name == "hip" ? kHip : name == "knee" ? kKnee : name == "wheel" ? kWheel : -1;
    if (motor < 0) throw std::runtime_error("--motor hip|knee|wheel");
    if (amplitude == 0.0) {
      amplitude = test == "coast" ? 0.02 : test == "sweep" ? 4.0 : test == "stretch" ? 0.5 : test == "levels" ? 1.0 : 0.05;
    }
    Program program;
    if (test == "coast") program = {12.0, coast};
    else if (test == "step") program = {5.0, step};
    else if (test == "sweep") program = {2.0 * 2.0 * amplitude / speed * 1.75, sweep};
    else if (test == "stretch") program = {12.0, stretch};
    else if (test == "levels") program = {30.0, levels};
    else throw std::runtime_error("unknown --test");
    if (test == "sweep" && motor != kKnee) throw std::runtime_error("sweep is for the knee");
    if (args.num("duration") > 0.0) program.duration = args.num("duration");

    CanRobotOptions options;
    options.use_wheel = motor == kWheel;
    options.use_sensor = false;
    CanRobot robot(CanPort::open(args.str("can")), file, ZeroPose::load(args.str("zero-file")), options);
    install_stop_handler();
    robot.connect();
    // Written after the test, so that the loop does not touch the disk.
    struct Row {
      SensorFrame frame;
      MotorCommand command;
      double period, collect;
    };
    std::vector<Row> rows;
    rows.reserve(static_cast<std::size_t>(program.duration * 1100.0) + 1000);
    const std::string warning = setup_realtime(static_cast<int>(args.num("cpu")), 80);
    if (!warning.empty()) std::cerr << "warning, no real-time guarantee: " << warning << "\n";

    SensorFrame frame;
    double t0 = 0.0;
    std::array<double, kNumMotors> start{};
    std::string reason = "done";
    for (int n = 0; robot.read(frame); ++n) {
      if (n == 0) {
        t0 = frame.t;
        for (int i = 0; i < kNumMotors; ++i) start[i] = frame.motor[i].pos;
      }
      const double t = frame.t - t0;
      const MotorState& m = frame.motor[motor];
      if (stop_requested()) reason = "stopped by the operator";
      else if (m.fault != 0) reason = "drive fault " + std::to_string(m.fault);
      else if (m.missed > 5) reason = "telemetry lost";
      else if (std::fabs(m.vel) > args.num("max-speed")) reason = "speed limit";
      if (t > program.duration || reason != "done") break;
      CommandFrame cmd{};
      cmd[motor] = program.command(t, start[motor], amplitude, speed);
      if (test == "sweep") cmd[kHip] = {DriveMode::kImpedance, 0.0, start[kHip], 9.0, 0.12};
      robot.write(cmd);
      rows.push_back({frame, cmd[motor], robot.period(), robot.collect_time()});
    }
    robot.shutdown();

    std::ofstream out(log);
    out << "# test: " << test << "\n# motor: " << name << "\n# amplitude: " << amplitude << "\n# params: "
        << args.str("params") << "\nt,mode,tau_cmd,pos_cmd,pos,vel,current,vbus,temp,missed,loop_dt,collect_time\n";
    char line[256];
    for (const Row& r : rows) {
      const MotorState& m = r.frame.motor[motor];
      std::snprintf(line, sizeof(line), "%.6f,%d,%.5f,%.6f,%.6f,%.4f,%.4f,%.2f,%.1f,%d,%.7f,%.7f\n", r.frame.t - t0,
                    static_cast<int>(r.command.mode), r.command.torque, r.command.pos, m.pos, m.vel, m.current,
                    m.vbus, m.temperature, m.missed, r.period, r.collect);
      out << line;
    }
    if (!out) throw std::runtime_error("cannot write " + log);
    std::cout << reason << ", " << rows.size() << " samples in " << log << "\n";
    return reason == "done" ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
