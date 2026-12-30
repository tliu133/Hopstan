#include "hopstan/logger.hpp"

#include <chrono>
#include <cstdio>
#include <stdexcept>

namespace hopstan {
namespace {

const char* const kHeader =
    "t,phase,hops,z,vx,vz,pitch,pitch_rate,z_true,vx_true,vz_true,pitch_true,pitch_rate_true,"
    "r,leg_angle,r_dot,axial_force,thrust,height_target,speed_target,last_apex,loss,trip,"
    "q0,q1,q2,dq0,dq1,dq2,i0,i1,i2,vbus,temp0,temp1,temp2,missed,"
    "ax,az,gyro,boom_yaw,boom_elev,boom_pitch,"
    "mode0,mode1,mode2,tau0,tau1,tau2,pos0,pos1,pos2,"
    "foot_force,foot_slip,loop_dt,compute_time,collect_time,led\n";

void print(std::FILE* f, const LogRow& r) {
  const auto& s = r.status;
  const auto& m = r.sensors.motor;
  const auto& c = r.command;
  int missed = r.sensors.imu.missed;
  for (const auto& x : m) missed = missed > x.missed ? missed : x.missed;
  std::fprintf(f, "%.6f,%d,%d,", r.sensors.t, static_cast<int>(s.phase), s.hops);
  for (const BaseState& b : {s.estimate, r.truth}) {
    std::fprintf(f, "%.6f,%.5f,%.5f,%.6f,%.5f,", b.z, b.vx, b.vz, b.pitch, b.pitch_rate);
  }
  std::fprintf(f, "%.6f,%.6f,%.5f,%.3f,%.3f,%.4f,%.3f,%.5f,%.4f,%d,", s.leg.r, s.leg.angle, s.leg.r_dot,
               s.axial_force, s.thrust, s.height_target, s.speed_target, s.last_apex, s.loss_estimate,
               static_cast<int>(s.trip));
  std::fprintf(f, "%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,", m[0].pos, m[1].pos, m[2].pos, m[0].vel,
               m[1].vel, m[2].vel, m[0].current, m[1].current, m[2].current);
  std::fprintf(f, "%.2f,%.1f,%.1f,%.1f,%d,", m[1].vbus, m[0].temperature, m[1].temperature, m[2].temperature, missed);
  std::fprintf(f, "%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,", r.sensors.imu.ax, r.sensors.imu.az, r.sensors.imu.gyro,
               r.sensors.boom.yaw, r.sensors.boom.elevation, r.sensors.boom.pitch);
  std::fprintf(f, "%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,", static_cast<int>(c[0].mode),
               static_cast<int>(c[1].mode), static_cast<int>(c[2].mode), c[0].torque, c[1].torque, c[2].torque,
               c[0].pos, c[1].pos, c[2].pos);
  std::fprintf(f, "%.3f,%.4f,%.7f,%.7f,%.7f,%d\n", r.foot_force, r.foot_slip, r.loop_dt, r.compute_time,
               r.collect_time, r.led);
}

}  // namespace

Logger::Logger(const std::string& path, const std::vector<std::string>& metadata, std::size_t capacity)
    : ring_(capacity) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (f == nullptr) throw std::runtime_error("cannot write " + path);
  std::fclose(f);
  thread_ = std::thread([this, path, metadata] { run(path, metadata); });
}

Logger::~Logger() {
  stop_ = true;
  thread_.join();
}

void Logger::push(const LogRow& row, bool wait) {
  const std::size_t head = head_.load(std::memory_order_relaxed);
  while (head - tail_.load(std::memory_order_acquire) >= ring_.size()) {
    if (!wait) {
      ++dropped_;
      return;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  ring_[head % ring_.size()] = row;
  head_.store(head + 1, std::memory_order_release);
}

void Logger::run(const std::string& path, const std::vector<std::string>& metadata) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  for (const std::string& line : metadata) std::fprintf(f, "# %s\n", line.c_str());
  std::fputs(kHeader, f);
  for (;;) {
    const bool stopping = stop_;
    const std::size_t head = head_.load(std::memory_order_acquire);
    std::size_t tail = tail_.load(std::memory_order_relaxed);
    for (; tail != head; ++tail) {
      print(f, ring_[tail % ring_.size()]);
      tail_.store(tail + 1, std::memory_order_release);
    }
    if (stopping) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  std::fclose(f);
}

}  // namespace hopstan
