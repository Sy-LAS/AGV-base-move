#include "controller.h"

#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace hermes {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

Controller::Controller()
    : platform_(rpos::robot_platforms::SlamwareCorePlatform::connect(
          "127.0.0.1", 1445, 1200)) {
  lock_fd_ = open("/home/admin/ws_AgvMove/motion.lock", O_RDONLY | O_CLOEXEC);
  if (lock_fd_ < 0) throw std::runtime_error("Cannot open motion lock");
  if (flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
    ::close(lock_fd_);
    lock_fd_ = -1;
    throw std::runtime_error("Another local controller owns the robot");
  }
  try {
    if (platform_.getDeviceInfo().deviceID() != "E6D34718CEC906A9E1E3C1BD43554245")
      throw std::runtime_error("Unexpected chassis identity");
    auto current = platform_.getCurrentAction();
    if (current) {
      const auto state = current.getStatus();
      if (state != rpos::core::ActionStatusFinished && state != rpos::core::ActionStatusStopped &&
          state != rpos::core::ActionStatusError)
        throw std::runtime_error("Chassis already has an active task");
    }
    const auto health = platform_.getRobotHealth();
    if (health.hasError || health.hasFatal)
      throw std::runtime_error("Chassis health blocks motion");
    if (platform_.getBatteryIsCharging() || platform_.getDCIsConnected())
      throw std::runtime_error("Disconnect chassis charging supply");
    linear_limit_ = std::stod(platform_.getSystemParameter("base.max_moving_speed"));
    angular_limit_ = std::stod(platform_.getSystemParameter("base.max_angular_speed"));
    if (!(linear_limit_ > 0 && angular_limit_ > 0 &&
          std::isfinite(linear_limit_) && std::isfinite(angular_limit_)))
      throw std::runtime_error("Cannot read positive speed limits");
    action_ = platform_.velocityControl();
    action_.setVelocity(0, 0, 0);
    for (int i = 0; i < 20; ++i) {
      if (action_.getStatus() == rpos::core::ActionStatusRunning) break;
      std::this_thread::sleep_for(10ms);
    }
    if (action_.getStatus() != rpos::core::ActionStatusRunning)
      throw std::runtime_error("Velocity task rejected: " + action_.getReason());
    updated_ = Clock::now();
    worker_ = std::thread(&Controller::run, this);
  } catch (...) {
    try { if (action_) action_.cancel(); } catch (...) {}
    ::close(lock_fd_);
    lock_fd_ = -1;
    throw;
  }
}

Controller::~Controller() { close(); }

void Controller::set_velocity(double linear, double angular) {
  if (!std::isfinite(linear) || !std::isfinite(angular) ||
      std::abs(linear) > 0.50 || std::abs(angular) > 0.50)
    throw std::invalid_argument("Limits: 0.50 m/s and 0.50 rad/s");
  std::lock_guard<std::mutex> guard(mutex_);
  if (closing_ || status_.closed || !status_.error.empty())
    throw std::runtime_error("Controller stopped: " + status_.error);
  linear_ = std::copysign(std::min(std::abs(linear), linear_limit_), linear);
  angular_ = std::copysign(std::min(std::abs(angular), angular_limit_), angular);
  updated_ = Clock::now();
}

void Controller::stop() {
  std::lock_guard<std::mutex> guard(mutex_);
  linear_ = angular_ = 0;
  updated_ = Clock::now();
  stop_requested_ = true;
  wake_.notify_one();
}

Status Controller::status() const {
  std::lock_guard<std::mutex> guard(mutex_);
  return status_;
}

void Controller::close() {
  {
    std::lock_guard<std::mutex> guard(mutex_);
    closing_ = true;
    wake_.notify_one();
  }
  if (worker_.joinable()) worker_.join();
  if (lock_fd_ >= 0) {
    ::close(lock_fd_);
    lock_fd_ = -1;
  }
}

void Controller::run() {
  try {
    auto next = Clock::now();
    auto previous = next;
    for (;;) {
      double linear, angular;
      bool stale;
      {
        std::unique_lock<std::mutex> guard(mutex_);
        wake_.wait_until(guard, next, [this] { return closing_ || stop_requested_; });
        if (closing_) break;
        stale = Clock::now() - updated_ > 250ms;
        linear = stale ? 0 : linear_;
        angular = stale ? 0 : angular_;
        stop_requested_ = false;
      }
      if (action_.getStatus() != rpos::core::ActionStatusRunning)
        throw std::runtime_error("Velocity task ended: " + action_.getReason());
      const auto begin = Clock::now();
      action_.setVelocity(linear, 0, angular);
      const auto end = Clock::now();
      {
        std::lock_guard<std::mutex> guard(mutex_);
        ++status_.updates;
        status_.send_ms = std::chrono::duration<double, std::milli>(end - begin).count();
        status_.max_send_ms = std::max(status_.max_send_ms, status_.send_ms);
        status_.interval_ms = std::chrono::duration<double, std::milli>(end - previous).count();
        status_.stale = stale;
      }
      previous = end;
      if (next <= end) {
        next += 50ms;
        if (next < end) next = end + 50ms;
      }
    }
  } catch (const std::exception& error) {
    std::lock_guard<std::mutex> guard(mutex_);
    status_.error = error.what();
  }
  std::string cleanup_error;
  try { action_.setVelocity(0, 0, 0); }
  catch (const std::exception& error) { cleanup_error = error.what(); }
  try { action_.cancel(); }
  catch (const std::exception& error) { cleanup_error += std::string(" cancel: ") + error.what(); }
  bool confirmed = false;
  try {
    for (int i = 0; i < 20; ++i) {
      const auto state = action_.getStatus();
      confirmed = state == rpos::core::ActionStatusFinished ||
                  state == rpos::core::ActionStatusStopped ||
                  (state == rpos::core::ActionStatusError && action_.getReason() == "aborted");
      if (confirmed) break;
      std::this_thread::sleep_for(10ms);
    }
  } catch (const std::exception& error) { cleanup_error += error.what(); }
  if (!confirmed) cleanup_error += " Task termination not confirmed";
  std::lock_guard<std::mutex> guard(mutex_);
  if (!cleanup_error.empty()) status_.error += " Stop unconfirmed: " + cleanup_error;
  status_.stop_confirmed = confirmed && cleanup_error.empty();
  status_.closed = true;
}
}  // namespace hermes

