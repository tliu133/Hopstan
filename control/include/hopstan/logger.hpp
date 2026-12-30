// CSV log with one row per control cycle. Rows are formatted and written by a
// background thread so that the control loop never touches the disk.
#pragma once

#include <atomic>
#include <cstddef>
#include <string>
#include <thread>
#include <vector>

#include "hopstan/controller.hpp"
#include "hopstan/types.hpp"

namespace hopstan {

struct LogRow {
  SensorFrame sensors;
  CommandFrame command;
  Status status;
  BaseState truth;         // boom encoders on the robot, exact state in simulation
  double foot_force = 0.0;  // simulation only
  double foot_slip = 0.0;
  double loop_dt = 0.0;     // measured period, s
  double compute_time = 0.0;
  double collect_time = 0.0;  // SYNC sent until the last node answered, s
  int led = 0;              // sync LED state, for the video
};

class Logger {
 public:
  // metadata lines are written as "# key: value" before the header.
  Logger(const std::string& path, const std::vector<std::string>& metadata, std::size_t capacity = 8192);
  ~Logger();
  Logger(const Logger&) = delete;
  Logger& operator=(const Logger&) = delete;

  // Lock-free; drops the row and counts it if the writer is too slow. With
  // wait set (simulation) it blocks instead.
  void push(const LogRow& row, bool wait = false);
  std::size_t dropped() const { return dropped_; }

 private:
  void run(const std::string& path, const std::vector<std::string>& metadata);

  std::vector<LogRow> ring_;
  std::atomic<std::size_t> head_{0}, tail_{0};
  std::atomic<bool> stop_{false};
  std::size_t dropped_ = 0;
  std::thread thread_;
};

}  // namespace hopstan
