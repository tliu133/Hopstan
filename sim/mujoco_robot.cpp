#include "mujoco_robot.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "hopstan/leg.hpp"

namespace hopstan {
namespace {

int find(const mjModel* m, mjtObj type, const char* name) {
  const int id = mj_name2id(m, type, name);
  if (id < 0) throw std::runtime_error(std::string("not in the model: ") + name);
  return id;
}

}  // namespace

MujocoRobot::MujocoRobot(const std::string& xml_path, const ParamFile& p, unsigned seed) : rng_(seed) {
  char error[1024] = {0};
  model_.reset(mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error)));
  if (!model_) throw std::runtime_error(error);
  data_.reset(mj_makeData(model_.get()));

  leg_motor_ = {p.get("leg_motor.kt"), p.get("leg_motor.resistance"), p.get("leg_motor.current_limit"),
                p.get("leg_motor.bus_voltage")};
  wheel_torque_limit_ = p.get("wheel.torque_limit");
  const double kt = p.get("wheel.kt");
  wheel_motor_ = {kt, p.get("wheel.resistance"), wheel_torque_limit_ / kt, p.get("leg_motor.bus_voltage")};
  control_dt_ = p.get("timing.control_dt");
  delay_ = p.get("timing.command_delay");
  drive_dt_ = p.get("timing.drive_dt");
  enc_counts_ = p.get("sensors.encoder_counts");
  boom_counts_ = p.get("sensors.boom_counts");
  vel_noise_ = p.get("sensors.velocity_noise");
  cur_noise_ = p.get("sensors.current_noise");
  acc_noise_ = p.get("sensors.accel_noise");
  gyro_noise_ = p.get("sensors.gyro_noise");
  boom_length_ = p.get("boom.length");
  foot_radius_ = p.get("leg.foot_radius");
  // One draw per run: the filter must not rely on the sign of the bias.
  acc_bias_ = p.get("sensors.accel_bias") * normal_(rng_);
  gyro_bias_ = p.get("sensors.gyro_bias") * normal_(rng_);

  const mjModel* m = model_.get();
  yaw_ = find(m, mjOBJ_JOINT, "boom_yaw");
  elev_ = find(m, mjOBJ_JOINT, "boom_elev");
  pitch_ = find(m, mjOBJ_JOINT, "pitch");
  motor_joint_ = {find(m, mjOBJ_JOINT, "hip"), find(m, mjOBJ_JOINT, "knee_rotor"), find(m, mjOBJ_JOINT, "wheel")};
  foot_geom_ = find(m, mjOBJ_GEOM, "foot");
  foot_body_ = find(m, mjOBJ_BODY, "foot");
  torso_ = find(m, mjOBJ_BODY, "torso");
  accel_ = m->sensor_adr[find(m, mjOBJ_SENSOR, "accel")];
  gyro_ = m->sensor_adr[find(m, mjOBJ_SENSOR, "gyro")];

  Params params = Params::from(p);
  place(params.leg.r_touchdown + params.leg.foot_radius + 0.05, params.leg.r_touchdown);
}

void MujocoRobot::place(double hip_height, double leg_length) {
  mj_resetData(model_.get(), data_.get());
  const double pivot = model_->body_pos[3 * find(model_.get(), mjOBJ_BODY, "boom_base") + 2];
  const double la = -model_->body_pos[3 * find(model_.get(), mjOBJ_BODY, "shank") + 2];
  const double lb = -model_->body_pos[3 * foot_body_ + 2];
  data_->qpos[qpos(elev_)] = std::asin((hip_height - pivot) / boom_length_);
  const double knee = std::acos((leg_length * leg_length - la * la - lb * lb) / (2 * la * lb));
  const double hip = -std::atan2(lb * std::sin(knee), la + lb * std::cos(knee));
  const int cable = find(model_.get(), mjOBJ_TENDON, "cable");
  const int adr = model_->tendon_adr[cable];
  data_->qpos[qpos(motor_joint_[kHip])] = hip;
  data_->qpos[qpos(find(model_.get(), mjOBJ_JOINT, "knee"))] = knee;
  data_->qpos[qpos(motor_joint_[kKnee])] = -model_->wrap_prm[adr + 1] * knee - model_->wrap_prm[adr + 2] * hip;
  hold_z_ = hip_height;
  hold_yaw_ = 0.0;
  mj_forward(model_.get(), data_.get());
}

double MujocoRobot::encoder(double angle, double counts) const {
  const double lsb = 2.0 * M_PI / counts;
  return std::round(angle / lsb) * lsb;
}

void MujocoRobot::step() {
  mjData* d = data_.get();
  while (!queue_.empty() && queue_.front().t <= d->time + 1e-9) {
    active_ = queue_.front().cmd;
    queue_.pop_front();
  }
  const bool drive_tick = d->time + 1e-9 >= next_drive_;
  if (drive_tick) next_drive_ = d->time + drive_dt_;
  for (int i = 0; i < kNumMotors; ++i) {
    const double q = d->qpos[qpos(motor_joint_[i])];
    const double w = d->qvel[dof(motor_joint_[i])];
    const MotorCommand& c = active_[i];
    if (drive_tick) {
      double tau = 0.0;
      if (c.mode == DriveMode::kTorque) tau = c.torque;
      if (c.mode == DriveMode::kImpedance) {
        tau = c.kp * (c.pos - encoder(q, enc_counts_)) - c.kd * w + c.torque;
      }
      torque_[i] = tau;
    }
    const double limit = (i == kWheel ? wheel_motor_ : leg_motor_).torque_limit_at(w);
    // The voltage limit only matters while the motor accelerates; braking adds
    // the back-EMF to the available voltage.
    const double cap = i == kWheel ? wheel_torque_limit_ : leg_motor_.kt * leg_motor_.current_limit;
    const double allowed = torque_[i] * w > 0.0 ? limit : cap;
    d->ctrl[i] = std::clamp(torque_[i], -allowed, allowed);
  }

  mju_zero(d->qfrc_applied, model_->nv);
  d->qfrc_applied[dof(pitch_)] += push_;
  if (hold_ || lock_yaw_) {
    d->qfrc_applied[dof(yaw_)] += -400.0 * (d->qpos[qpos(yaw_)] - hold_yaw_) - 40.0 * d->qvel[dof(yaw_)];
  }
  if (hold_) {
    const double elev = std::asin((hold_z_ - model_->body_pos[3 * find(model_.get(), mjOBJ_BODY, "boom_base") + 2]) /
                                  boom_length_);
    d->qfrc_applied[dof(elev_)] += -2000.0 * (d->qpos[qpos(elev_)] - elev) - 90.0 * d->qvel[dof(elev_)] +
                                   0.93 * kGravity * boom_length_;
    d->qfrc_applied[dof(pitch_)] += -20.0 * d->qpos[qpos(pitch_)] - 0.5 * d->qvel[dof(pitch_)];
  }
  mj_step(model_.get(), d);

  accel_sum_[0] += d->sensordata[accel_];
  accel_sum_[1] += d->sensordata[accel_ + 2];
  gyro_sum_ += -d->sensordata[gyro_ + 1];  // pitch is a rotation about -y
  ++sum_count_;
}

bool MujocoRobot::read(SensorFrame& frame) {
  mjData* d = data_.get();
  if (!first_) {
    const int steps = std::max(1, static_cast<int>(std::lround(control_dt_ / model_->opt.timestep)));
    for (int i = 0; i < steps; ++i) step();
  } else {
    accel_sum_[1] = kGravity;
    sum_count_ = 1;
    first_ = false;
  }

  frame = SensorFrame{};
  frame.t = d->time;
  for (int i = 0; i < kNumMotors; ++i) {
    MotorState& m = frame.motor[i];
    m.pos = encoder(d->qpos[qpos(motor_joint_[i])], enc_counts_);
    m.vel = d->qvel[dof(motor_joint_[i])] + vel_noise_ * normal_(rng_);
    const double kt = i == kWheel ? wheel_motor_.kt : leg_motor_.kt;
    m.current = d->ctrl[i] / kt + cur_noise_ * normal_(rng_);
    m.vbus = leg_motor_.bus_voltage;
    m.temperature = 25.0;
  }
  // Mean over the last period, like the low-pass filter in the sensor.
  frame.imu.ax = accel_sum_[0] / sum_count_ + acc_bias_ + acc_noise_ * normal_(rng_);
  frame.imu.az = accel_sum_[1] / sum_count_ + acc_bias_ + acc_noise_ * normal_(rng_);
  frame.imu.gyro = gyro_sum_ / sum_count_ + gyro_bias_ + gyro_noise_ * normal_(rng_);
  accel_sum_[0] = accel_sum_[1] = gyro_sum_ = 0.0;
  sum_count_ = 0;
  frame.boom.yaw = encoder(d->qpos[qpos(yaw_)], boom_counts_);
  frame.boom.elevation = encoder(d->qpos[qpos(elev_)], boom_counts_);
  frame.boom.pitch = encoder(d->qpos[qpos(pitch_)], boom_counts_);
  frame.boom.valid = true;

  if (drop_) {
    ++missed_;
    const double t = frame.t;
    frame = last_;
    frame.t = t;
    for (MotorState& m : frame.motor) m.missed = missed_;
    frame.imu.missed = missed_;
  } else {
    missed_ = 0;
    last_ = frame;
  }
  return d->time < time_limit_;
}

void MujocoRobot::write(const CommandFrame& command) { queue_.push_back({data_->time + delay_, command}); }

SimTruth MujocoRobot::truth() const {
  const mjData* d = data_.get();
  SimTruth t;
  const double elev = d->qpos[qpos(elev_)], elev_rate = d->qvel[dof(elev_)];
  t.yaw = d->qpos[qpos(yaw_)];
  t.base.z = d->xpos[3 * torso_ + 2];
  t.base.vx = boom_length_ * std::cos(elev) * d->qvel[dof(yaw_)];
  t.base.vz = boom_length_ * std::cos(elev) * elev_rate;
  t.base.pitch = d->qpos[qpos(pitch_)];
  t.base.pitch_rate = d->qvel[dof(pitch_)];
  t.foot_height = d->xpos[3 * foot_body_ + 2] - foot_radius_;
  t.wheel_speed = d->qvel[dof(motor_joint_[kWheel])];
  for (int i = 0; i < d->ncon; ++i) {
    if (d->contact[i].geom[0] != foot_geom_ && d->contact[i].geom[1] != foot_geom_) continue;
    mjtNum force[6];
    mj_contactForce(model_.get(), d, i, force);
    t.foot_force += force[0];
    if (force[0] > 1.0) {
      mjtNum jac[3 * 16], v[3];
      mj_jac(model_.get(), d, jac, nullptr, d->contact[i].pos, foot_body_);
      mju_mulMatVec(v, jac, d->qvel, 3, model_->nv);
      t.foot_slip = std::hypot(v[0], v[1]);
    }
  }
  return t;
}

}  // namespace hopstan
