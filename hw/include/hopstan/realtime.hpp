// Process set-up for the 1 kHz loop, operator input and the sync LED.
#pragma once

#include <string>

namespace hopstan {

// Locks the memory, selects SCHED_FIFO and pins the thread to one CPU
// (cpu < 0: no pinning). Returns a warning, empty if everything worked.
std::string setup_realtime(int cpu, int priority);

// Ctrl-C or SIGTERM requests a stop instead of killing the process.
void install_stop_handler();
bool stop_requested();

// Non-blocking: true once for every line entered on the terminal.
class Keyboard {
 public:
  bool enter_pressed();

 private:
  bool closed_ = false;
};

// LED in the camera picture, driven through a sysfs brightness file such as
// /sys/class/leds/<name>/brightness. An empty path disables it.
class SyncLed {
 public:
  explicit SyncLed(const std::string& path);
  ~SyncLed();
  SyncLed(const SyncLed&) = delete;
  SyncLed& operator=(const SyncLed&) = delete;
  // Pseudo-random on/off pattern with 50 ms steps, so that the time offset
  // found by correlation is unambiguous. Returns the current state.
  int update(double t);
  static int pattern(double t);

 private:
  int fd_ = -1;
  int state_ = 0;
};

}  // namespace hopstan
