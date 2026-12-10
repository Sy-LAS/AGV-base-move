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
}
