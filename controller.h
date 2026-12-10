#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <rpos/robot_platforms/slamware_core_platform.h>

namespace hermes {

struct Status {
  std::uint64_t updates = 0;
  double send_ms = 0;
  double max_send_ms = 0;
  double interval_ms = 0;
  bool stale = true;
  bool closed = false;
  bool stop_confirmed = false;
  std::string error;
};

// One owner per onboard keyboard. Commands expire after 250 ms without a fresh update.
// All SDK operations are serialized on the worker after construction.
class Controller {
 public:
  Controller();
  ~Controller();
  Controller(const Controller&) = delete;
  Controller& operator=(const Controller&) = delete;
  // m/s and rad/s. Positive angular speed means counterclockwise.
  double linear_limit() const { return linear_limit_; }
  double angular_limit() const { return angular_limit_; }
  void set_velocity(double linear, double angular);
  // Publish zero immediately to the worker. Read status() for send/error state.
  void stop();
  Status status() const;
  // Join the worker after its zero/cancel attempt. May wait on SDK I/O.
  void close();

 private:
  void run();
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  std::thread worker_;
  rpos::robot_platforms::SlamwareCorePlatform platform_;
  rpos::actions::VelocityControlMoveAction action_;
  Status status_;
  double linear_limit_ = 0;
  double angular_limit_ = 0;
  double linear_ = 0;
  double angular_ = 0;
  std::chrono::steady_clock::time_point updated_;
  bool closing_ = false;
  bool stop_requested_ = false;
  int lock_fd_ = -1;
};
}  // namespace hermes

