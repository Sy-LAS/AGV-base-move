#pragma once

#include <linux/input.h>
#include <algorithm>
#include <bitset>
#include <cmath>

namespace keyboard {
using Keys = std::bitset<KEY_CNT>;
struct Velocity { double v; double w; };

enum class Mode { asleep, release_keys, ready };

class Input {
 public:
  explicit Input(bool fn) : fn_(fn) {}
  Mode mode() const { return mode_; }
  void reset() { keys_.reset(); mode_ = Mode::asleep; }
  void on_key(unsigned code, int value) {
    if (code >= KEY_CNT || (value != 0 && value != 1)) return;
    keys_.set(code, value == 1);
    if (code == KEY_ESC && value) { reset(); return; }
    bool ctrl = keys_[KEY_LEFTCTRL] || keys_[KEY_RIGHTCTRL];
    bool shift = keys_[KEY_LEFTSHIFT] || keys_[KEY_RIGHTSHIFT];
    bool chord = ctrl && (fn_ ? shift && keys_[KEY_FN] : keys_[KEY_Z] && keys_[KEY_A]);
    if (mode_ == Mode::asleep && chord) mode_ = Mode::release_keys;
    if (mode_ == Mode::release_keys && !keys_.any()) mode_ = Mode::ready;
  }
  Velocity target() const {
    if (mode_ != Mode::ready) return {0, 0};
    return {0.5 * (int(keys_[KEY_W]) - int(keys_[KEY_S])),
            0.5 * (int(keys_[KEY_A]) - int(keys_[KEY_D]))};
  }
 private:
  bool fn_;
  Keys keys_;
  Mode mode_ = Mode::asleep;
};

inline double step(double previous, double target, double rate, double dt) {
  if (previous * target < 0 || target == 0) return 0;
  const double cap = std::min(std::abs(target), previous == 0 ? 0.25 : 0.5);
  const double increment = rate * std::max(0.0, std::min(dt, 0.05));
  return std::copysign(std::min(cap, std::abs(previous) + increment), target);
}
}  // namespace keyboard
