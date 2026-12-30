// Data exchanged between the controller and a robot (MuJoCo or CAN bus).
//
// Planar angles are counter-clockwise positive with x forward and z up:
// a positive leg angle puts the foot in front of the hip, a positive pitch
// raises the nose.
#pragma once

#include <array>
#include <cstdint>

namespace hopstan {

inline constexpr double kGravity = 9.81;

enum MotorIndex : int { kHip = 0, kKnee = 1, kWheel = 2, kNumMotors = 3 };

struct MotorState {
  double pos = 0.0;      // rad, motor side
  double vel = 0.0;      // rad/s
  double current = 0.0;  // A, torque-producing
  double vbus = 0.0;     // V
  double temperature = 0.0;
  std::uint16_t fault = 0;
  int missed = 0;        // consecutive cycles without a fresh frame
};

struct ImuSample {
  double ax = 0.0;    // specific force along the body x axis, m/s^2
  double az = 0.0;    // along the body z axis
  double gyro = 0.0;  // pitch rate, rad/s
  int missed = 0;
};

// Boom encoders. Ground truth for logging only; never used for control.
struct BoomSample {
  double yaw = 0.0, elevation = 0.0, pitch = 0.0;
  bool valid = false;
};

struct SensorFrame {
  double t = 0.0;
  std::array<MotorState, kNumMotors> motor{};
  ImuSample imu;
  BoomSample boom;
};

enum class DriveMode { kOff, kTorque, kImpedance };

// Impedance mode: tau = kp * (pos - q) - kd * dq + torque, evaluated on the
// driver board. Everything is on the motor side.
struct MotorCommand {
  DriveMode mode = DriveMode::kOff;
  double torque = 0.0;
  double pos = 0.0;
  double kp = 0.0;
  double kd = 0.0;
};

using CommandFrame = std::array<MotorCommand, kNumMotors>;

// Planar floating-base state used by the controller.
struct BaseState {
  double z = 0.0;   // hip height, m
  double vx = 0.0;  // m/s
  double vz = 0.0;
  double pitch = 0.0;
  double pitch_rate = 0.0;
};

struct Targets {
  double height = 0.0;  // foot clearance at the apex, leg at touchdown length
  double speed = 0.0;   // m/s
  double pitch = 0.0;
};

// Interface both back ends implement, so that the controller is identical in
// simulation and on the robot.
class RobotIo {
 public:
  virtual ~RobotIo() = default;
  // Starts a control cycle and returns the sensor data. false: stop the loop.
  virtual bool read(SensorFrame& frame) = 0;
  virtual void write(const CommandFrame& command) = 0;
};

}  // namespace hopstan
