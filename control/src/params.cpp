#include "hopstan/params.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace hopstan {
namespace {

std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r");
  if (a == std::string::npos) return "";
  return s.substr(a, s.find_last_not_of(" \t\r") - a + 1);
}

double to_number(const std::string& text, const std::string& context) {
  std::size_t used = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception&) {
    used = 0;
  }
  if (used == 0 || used != text.size() || !std::isfinite(value)) {
    throw std::runtime_error("not a number: " + context);
  }
  return value;
}

}  // namespace

ParamFile ParamFile::parse(const std::string& text) {
  ParamFile file;
  std::istringstream in(text);
  std::string line;
  std::string section;
  while (std::getline(in, line)) {
    line = trim(line.substr(0, line.find('#')));
    if (line.empty()) continue;
    if (line.front() == '[') {
      if (line.back() != ']') throw std::runtime_error("bad section: " + line);
      section = trim(line.substr(1, line.size() - 2));
      continue;
    }
    const auto eq = line.find('=');
    if (eq == std::string::npos || section.empty()) throw std::runtime_error("bad line: " + line);
    file.values_[section + "." + trim(line.substr(0, eq))] = to_number(trim(line.substr(eq + 1)), line);
  }
  return file;
}

ParamFile ParamFile::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << in.rdbuf();
  return parse(buffer.str());
}

double ParamFile::get(const std::string& key) const {
  const auto it = values_.find(key);
  if (it == values_.end()) throw std::out_of_range("missing parameter " + key);
  return it->second;
}

void ParamFile::apply_override(const std::string& assignment) {
  const auto eq = assignment.find('=');
  if (eq == std::string::npos) throw std::runtime_error("expected section.key=value: " + assignment);
  const auto it = values_.find(trim(assignment.substr(0, eq)));
  if (it == values_.end()) throw std::out_of_range("unknown parameter in " + assignment);
  it->second = to_number(trim(assignment.substr(eq + 1)), assignment);
}

double MotorParams::torque_limit_at(double speed) const {
  // Kt refers to the current amplitude, so the back-EMF amplitude is Kt/1.5*w.
  const double headroom = bus_voltage / std::sqrt(3.0) - kt / 1.5 * std::abs(speed);
  return kt * std::clamp(headroom / resistance, 0.0, current_limit);
}

Params Params::from(const ParamFile& f) {
  const auto g = [&f](const char* key) { return f.get(key); };
  Params p{};
  p.leg = {g("leg.l_thigh"),     g("leg.l_shank"), g("leg.foot_radius"),
           g("leg.r_touchdown"), g("leg.r_min"),   g("leg.r_max")};
  p.motor = {g("leg_motor.kt"), g("leg_motor.resistance"), g("leg_motor.current_limit"),
             g("leg_motor.bus_voltage")};
  p.capstan = {g("capstan.ratio"), g("capstan.cable_sign"), g("capstan.stiffness")};
  p.hopper = {g("hopper.stiffness"),
              g("hopper.damping_ratio"),
              g("hopper.energy_kp"),
              g("hopper.energy_ki"),
              g("hopper.energy_loss_init"),
              g("hopper.energy_max"),
              g("hopper.thrust_max"),
              g("hopper.height_step"),
              g("hopper.speed_step"),
              g("hopper.foot_speed_gain"),
              g("hopper.foot_speed_ki"),
              g("hopper.foot_trim_max"),
              g("hopper.foot_max"),
              g("hopper.pitch_kp"),
              g("hopper.pitch_kd"),
              g("hopper.hip_friction_use"),
              g("hopper.r_retract"),
              g("hopper.hip_kp"),
              g("hopper.hip_kd"),
              g("hopper.knee_kp"),
              g("hopper.knee_kd"),
              g("hopper.touchdown_compression"),
              g("hopper.touchdown_force"),
              g("hopper.min_flight_time"),
              g("hopper.min_compression_time"),
              g("hopper.min_extension_time"),
              g("hopper.max_stance_time")};
  p.reaction = {g("reaction.kp"),           g("reaction.kd"),          g("reaction.swing_feedforward"),
                g("reaction.desaturation"), g("reaction.speed_limit"), g("wheel.torque_limit"),
                g("wheel.kt")};
  p.estimator = {g("estimator.q_z"),    g("estimator.q_v"), g("estimator.q_pitch"),
                 g("estimator.q_bias"), g("estimator.r_z"), g("estimator.r_v"),
                 g("estimator.touchdown_inflation"), g("estimator.touchdown_settle")};
  p.safety = {g("safety.max_pitch"),         g("safety.soft_limit_margin"),
              g("safety.hip_limit"),         g("safety.rms_current_limit"),
              g("safety.rms_time_constant"), g("safety.max_missed_frames"),
              g("safety.damping_gain")};
  p.mass = g("body.mass") + g("wheel.mass") + g("leg.thigh_mass") + g("leg.shank_mass") + g("leg.foot_mass");
  p.boom_mass = g("boom.mass") / 3.0 + g("boom.tip_mass");
  p.friction = g("contact.friction");
  p.dt = g("timing.control_dt");
  return p;
}

}  // namespace hopstan
