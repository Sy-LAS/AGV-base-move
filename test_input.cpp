#include "keyboard.h"
#include <cassert>
#include <cmath>

int main() {
  keyboard::Input k(false);
  k.on_key(KEY_W, 1); assert(k.target().v == 0);
  k.on_key(KEY_W, 0);
  k.on_key(KEY_LEFTCTRL, 1); k.on_key(KEY_Z, 1); k.on_key(KEY_A, 1);
  assert(k.mode() == keyboard::Mode::release_keys && k.target().w == 0);
  k.on_key(KEY_LEFTCTRL, 0); k.on_key(KEY_Z, 0); k.on_key(KEY_A, 2);
  assert(k.target().w == 0);
  k.on_key(KEY_A, 0); assert(k.mode() == keyboard::Mode::ready);
  k.on_key(KEY_W, 1); k.on_key(KEY_A, 1);
  assert(k.target().v == .5 && k.target().w == .5);
  k.on_key(KEY_A, 0); assert(k.target().v == .5 && k.target().w == 0);
  k.on_key(KEY_S, 1); k.on_key(KEY_D, 1);
  assert(k.target().v == 0 && k.target().w == -.5);
  k.on_key(KEY_W, 0); assert(k.target().v == -.5);
  k.on_key(KEY_ESC, 1); assert(k.mode() == keyboard::Mode::asleep);
  assert(k.target().v == 0 && k.target().w == 0);
  assert(keyboard::step(.3, -.5, .25, .05) == 0);
  assert(keyboard::step(.5, 0, .25, .05) == 0);
  assert(std::abs(keyboard::step(0, .5, .25, .05) - .0125) < 1e-9);
  assert(std::abs(keyboard::step(0, -.5, .5, 1) + .025) < 1e-9);
  assert(keyboard::step(.5, .5, .25, .05) == .5);
  keyboard::ReleaseHold hold;
  using Clock = keyboard::ReleaseHold::Clock;
  const auto t = Clock::time_point{};
  for (double seconds : {1.0, 1.5, 2.0}) {
    double speed = 0;
    const int cycles = static_cast<int>(seconds * 20);
    for (int i = 0; i < cycles - 1; ++i)
      speed = keyboard::step(speed, .5, .5 / seconds, .05);
    assert(speed < .5);
    assert(std::abs(keyboard::step(speed, .5, .5 / seconds, .05) - .5) < 1e-9);
    hold.begin({-.4,.2}, seconds, t);
    assert(hold.velocity().v == -.2 && hold.velocity().w == .1);
    hold.begin({-.2,.1}, seconds, t + std::chrono::milliseconds(50));
    assert(hold.velocity().v == -.2 && hold.velocity().w == .1);
    const auto end = t + std::chrono::milliseconds(static_cast<int>(seconds * 200));
    assert(!hold.expired(end - std::chrono::milliseconds(1)) && hold.expired(end));
    hold.cancel();
    assert(!hold.active());
  }
  keyboard::Input cancel(false);
  cancel.on_key(KEY_W, 1); cancel.on_key(KEY_S, 1);
  assert(cancel.direction_held() && cancel.target().v == 0);
  cancel.on_key(KEY_W, 0); cancel.on_key(KEY_S, 0);
  assert(!cancel.direction_held());
}
