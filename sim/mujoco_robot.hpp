// MuJoCo back end of the RobotIo interface.
#pragma once

#include <mujoco/mujoco.h>

#include <deque>
#include <memory>
#include <random>
#include <string>

#include "hopstan/params.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

struct SimTruth {
  BaseState base;
  double yaw = 0.0;
  double foot_height = 0.0;   // lowest point of the foot above the floor
  double foot_force = 0.0;    // normal force, N
  double foot_slip = 0.0;     // speed of the contact point along the floor, m/s
  double wheel_speed = 0.0;
};

class MujocoRobot : public RobotIo {
 public:
  // The plant takes its parameters from its own file, so that it can differ
  // from the model the controller was tuned on.
  MujocoRobot(const std::string& xml_path, const ParamFile& plant, unsigned seed);

  bool read(SensorFrame& frame) override;
  void write(const CommandFrame& command) override;

  void place(double hip_height, double leg_length);  // before the first read
  void hold(bool on) { hold_ = on; }                  // a hand on the boom
  void lock_yaw(bool on) { lock_yaw_ = on; }
  void set_time_limit(double t) { time_limit_ = t; }
  void drop_telemetry(bool on) { drop_ = on; }        // fault injection
  void push(double pitch_torque) { push_ = pitch_torque; }

  SimTruth truth() const;
  double time() const { return data_->time; }

 private:
  struct ModelDeleter { void operator()(mjModel* m) const { mj_deleteModel(m); } };
  struct DataDeleter { void operator()(mjData* d) const { mj_deleteData(d); } };
  struct Pending {
    double t;
    CommandFrame cmd;
  };

  void step();
  double encoder(double angle, double counts) const;
  int qpos(int joint) const { return model_->jnt_qposadr[joint]; }
  int dof(int joint) const { return model_->jnt_dofadr[joint]; }

  std::unique_ptr<mjModel, ModelDeleter> model_;
  std::unique_ptr<mjData, DataDeleter> data_;
  MotorParams leg_motor_, wheel_motor_;
  double wheel_torque_limit_;
  double control_dt_, delay_, drive_dt_;
  double enc_counts_, boom_counts_;
  double vel_noise_, cur_noise_, acc_noise_, gyro_noise_, acc_bias_, gyro_bias_;
  double boom_length_, foot_radius_;
  std::array<int, kNumMotors> motor_joint_{};
  int yaw_, elev_, pitch_, foot_geom_, foot_body_, torso_, accel_, gyro_;

  std::deque<Pending> queue_;
  CommandFrame active_{};
  std::array<double, kNumMotors> torque_{};
  double next_drive_ = 0.0;
  double accel_sum_[2] = {0.0, 0.0}, gyro_sum_ = 0.0;
  int sum_count_ = 0;
  bool first_ = true, hold_ = false, lock_yaw_ = false, drop_ = false;
  double hold_z_ = 0.0, hold_yaw_ = 0.0;
  double push_ = 0.0;
  double time_limit_ = 1e9;
  int missed_ = 0;
  SensorFrame last_;
  mutable std::mt19937 rng_;
  mutable std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace hopstan
