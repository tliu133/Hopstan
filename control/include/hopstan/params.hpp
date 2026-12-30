// Parameter file shared by the simulator, the controller and the scripts.
#pragma once

#include <map>
#include <string>
#include <vector>

namespace hopstan {

// Reads the "[section]" / "key = number" subset of TOML used in params/.
class ParamFile {
 public:
  static ParamFile load(const std::string& path);
  static ParamFile parse(const std::string& text);

  // Throws std::out_of_range for unknown keys.
  double get(const std::string& key) const;
  // Applies "section.key=value"; unknown keys are an error, not an addition.
  void apply_override(const std::string& assignment);
  const std::map<std::string, double>& values() const { return values_; }

 private:
  std::map<std::string, double> values_;
};

struct LegParams {
  double l_thigh, l_shank, foot_radius, r_touchdown, r_min, r_max;
};

struct MotorParams {
  double kt, resistance, current_limit, bus_voltage;
  // Torque available at a given speed with field-oriented control: the phase
  // voltage amplitude is limited to Vbus/sqrt(3).
  double torque_limit_at(double speed) const;
};

struct CapstanParams {
  double ratio, cable_sign, stiffness;
};

struct HopperParams {
  double stiffness, damping_ratio;
  double energy_kp, energy_ki, energy_loss_init, energy_max, thrust_max;
  double height_step, speed_step, foot_speed_gain, foot_speed_ki, foot_trim_max, foot_max;
  double pitch_kp, pitch_kd, hip_friction_use;
  double r_retract, hip_kp, hip_kd, knee_kp, knee_kd;
  double touchdown_compression, touchdown_force;
  double min_flight_time, min_compression_time, min_extension_time, max_stance_time;
};

struct ReactionParams {
  double kp, kd, swing_feedforward, desaturation, speed_limit, torque_limit, kt;
};

struct EstimatorParams {
  double q_z, q_v, q_pitch, q_bias, r_z, r_v;
  double touchdown_inflation, touchdown_settle;
};

struct SafetyParams {
  double max_pitch, soft_limit_margin, hip_limit;
  double rms_current_limit, rms_time_constant, max_missed_frames, damping_gain;
};

struct Params {
  LegParams leg;
  MotorParams motor;
  CapstanParams capstan;
  HopperParams hopper;
  ReactionParams reaction;
  EstimatorParams estimator;
  SafetyParams safety;
  double mass;       // whole robot, without the boom
  double boom_mass;  // tube share carried by the leg
  double friction;
  double dt;

  static Params from(const ParamFile& file);
  double supported_mass() const { return mass + boom_mass; }
};

}  // namespace hopstan
