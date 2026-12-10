#include "controller.h"
#include "keyboard.h"

#include <fcntl.h>
#include <fstream>
#include <string>
#include <linux/input.h>
#include <poll.h>
#include <signal.h>
#include <sys/inotify.h>
#include <sys/ioctl.h>
#include <sys/signalfd.h>
#include <unistd.h>


#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>


namespace {
using Clock = std::chrono::steady_clock;
using keyboard::Mode;
const char kDir[] = "/dev/input/by-id";
const char kPath[] = "/dev/input/by-id/usb-XING_WEI_2.4G_USB_USB_Composite_Device-event-kbd";

class Fd {
 public:
  explicit Fd(int n = -1) : n_(n) {}
  ~Fd() { reset(); }
  Fd(const Fd&) = delete;
  Fd& operator=(const Fd&) = delete;
  void reset(int v = -1) { if (n_ >= 0) ::close(n_); n_ = v; }
  int get() const { return n_; }
 private:
  int n_;
};

bool no_keys(int fd) {
  unsigned char bits[(KEY_CNT + 7) / 8] = {};
  if (ioctl(fd, EVIOCGKEY(sizeof(bits)), bits) < 0) return false;
  for (unsigned char v : bits) if (v) return false;
  return true;
}

double read_ramp_seconds() {
  std::ifstream file("/home/admin/ws_AgvMove/control.conf");
  std::string key;
  double seconds = 0;
  std::getline(file >> std::ws, key, '=');
  key.erase(key.find_last_not_of(" \t\r\n") + 1);
  if (!(file >> seconds) || key != "ramp_time_seconds" ||
      !std::isfinite(seconds) || seconds < 0.1 || seconds > 10.0 ||
      (file >> std::ws).peek() != std::char_traits<char>::eof())
    throw std::runtime_error("control.conf: expected ramp_time_seconds = 0.1 to 10 seconds");
  return seconds;
}

class Remote {
 public:
  void reset() {
    if (drive_) {
      drive_->stop();
      drive_->close();
      if (!drive_->status().stop_confirmed)
        std::fprintf(stderr, "SDK stop unconfirmed: %s\n", drive_->status().error.c_str());
      drive_.reset();
    }
    hold_.cancel();
    v_ = w_ = 0;
  }
  bool active() const { return drive_ != nullptr; }
  void begin() {
    ramp_seconds_ = read_ramp_seconds();
    drive_ = std::make_unique<hermes::Controller>();
    last_ = Clock::now();
  }
  bool holding() const { return hold_.active(); }
  Clock::time_point deadline() const { return hold_.deadline(); }
  void tick(keyboard::Velocity target, bool releasing) {
    auto now = Clock::now();
    double dt = std::chrono::duration<double>(now - last_).count();
    if (dt > 0.25) throw std::runtime_error("Input processing stalled");
    if (releasing) {
      hold_.begin({v_, w_}, ramp_seconds_, now);
      if (hold_.expired(now) || (v_ == 0 && w_ == 0)) { reset(); return; }
      v_ = hold_.velocity().v;
      w_ = hold_.velocity().w;
    } else {
      hold_.cancel();
      const double vmax = std::min(0.5, drive_->linear_limit());
      const double wmax = std::min(0.5, drive_->angular_limit());
      target.v = std::max(-vmax, std::min(vmax, target.v));
      target.w = std::max(-wmax, std::min(wmax, target.w));
      v_ = keyboard::step(v_, target.v, vmax / ramp_seconds_, dt);
      w_ = keyboard::step(w_, target.w, wmax / ramp_seconds_, dt);
    }
    drive_->set_velocity(v_, w_);
    last_ = now;
  }
 private:
  keyboard::ReleaseHold hold_;
  double ramp_seconds_ = 0;
  double v_ = 0;
  double w_ = 0;
  Clock::time_point last_;
  std::unique_ptr<hermes::Controller> drive_;
};

int run() {
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGTERM);
  sigaddset(&signals, SIGINT);
  if (sigprocmask(SIG_BLOCK, &signals, nullptr)) return 1;
  Fd quit(signalfd(-1, &signals, SFD_CLOEXEC));
  Fd watch(inotify_init1(IN_CLOEXEC | IN_NONBLOCK));
  if (quit.get() < 0 || watch.get() < 0) return 1;
  constexpr unsigned mask = IN_CREATE | IN_MOVED_TO | IN_DELETE_SELF | IN_MOVE_SELF;
  if (inotify_add_watch(watch.get(), "/dev", mask) < 0) return 1;
  Fd fd;
  keyboard::Input keys(false);  // Neither interface on this keyboard advertises KEY_FN.
  Remote remote;
  bool synchronized = false;
  bool search = true;
  auto next = Clock::now();
  auto disarm = [&]() {
    remote.reset();
    if (fd.get() >= 0) ioctl(fd.get(), EVIOCGRAB, 0);
    keys.reset();
    synchronized = false;
  };

  for (;;) {
    if (search) {
      search = false;
      inotify_add_watch(watch.get(), "/dev/input", mask);
      inotify_add_watch(watch.get(), kDir, mask);
      if (fd.get() < 0) {
        fd.reset(open(kPath, O_RDONLY | O_NONBLOCK | O_CLOEXEC));
        if (fd.get() >= 0) synchronized = no_keys(fd.get());
      }
    }
    pollfd p[] = {{quit.get(), POLLIN, 0}, {watch.get(), POLLIN, 0}, {fd.get(), POLLIN, 0}};
    int timeout = -1;
    if (remote.active()) {
      const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(next - Clock::now());
      timeout = std::max(0, static_cast<int>(ms.count()) + 1);
    }
    if (poll(p, 3, timeout) < 0) {
      if (errno == EINTR) continue;
      disarm();
      return 1;
    }
    if (p[0].revents) { disarm(); return 0; }
    if (p[1].revents) {
      char changes[4096];
      while (read(watch.get(), changes, sizeof(changes)) > 0) {}
      search = true;
    }
    if (p[2].revents & (POLLERR | POLLHUP | POLLNVAL)) {
      disarm(); fd.reset(); search = true; continue;
    }
    if (p[2].revents & POLLIN) {
      input_event events[32];
      ssize_t n;
      while ((n = read(fd.get(), events, sizeof(events))) > 0) {
        for (int i = 0; i < n / static_cast<int>(sizeof(input_event)); ++i) {
          const auto& e = events[i];
          if (e.type == EV_SYN && e.code == SYN_DROPPED) { disarm(); continue; }
          if (!synchronized) {
            if (e.type == EV_SYN && e.code == SYN_REPORT && no_keys(fd.get())) synchronized = true;
            continue;
          }
          if (e.type != EV_KEY) continue;
          auto before = keys.mode();
          keys.on_key(e.code, e.value);
          if (before == Mode::asleep && keys.mode() == Mode::release_keys) {
            if (ioctl(fd.get(), EVIOCGRAB, 1) < 0) disarm();
          } else if (before != Mode::asleep && keys.mode() == Mode::asleep) {
            disarm();
          }
        }
      }
      if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
        disarm(); fd.reset(); search = true; continue;
      }
    }
    const auto target = keys.target();
    try {
      bool neutral = target.v == 0 && target.w == 0;
      bool releasing = neutral && !keys.direction_held() && keys.mode() == Mode::ready;
      if (remote.active() && neutral && !releasing) {
        remote.reset();
      } else if (!remote.active()) {
        if (!neutral) {
          remote.begin();  // Drain events received during the SDK handshake before moving.
          next = Clock::now();
        }
      } else if (Clock::now() >= next || releasing != remote.holding()) {
        remote.tick(target, releasing);
        next = Clock::now() + std::chrono::milliseconds(50);
        if (remote.holding()) next = std::min(next, remote.deadline());
      }
    } catch (const std::exception& e) {
      std::fprintf(stderr, "Control disarmed: %s\n", e.what());
      disarm();
    }
  }
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 1) return run();
  if (argc != 2 || std::strcmp(argv[1], "--check") != 0) return 2;
  try {
    const double ramp = read_ramp_seconds();
    std::printf("ramp_seconds=%.3f release_seconds=%.3f\n", ramp, ramp / 5.0);
    Fd input(open(kPath, O_RDONLY | O_NONBLOCK | O_CLOEXEC));
    if (input.get() < 0) throw std::runtime_error("Cannot open keyboard");
    auto api = rpos::robot_platforms::SlamwareCorePlatform::connect("127.0.0.1", 1445, 1200);
    if (api.getDeviceInfo().deviceID() != "E6D34718CEC906A9E1E3C1BD43554245")
      throw std::runtime_error("Wrong chassis");
    const auto health = api.getRobotHealth();
    std::printf("keyboard=ok sdk_identity=ok v=%s w=%s health_error=%d fatal=%d\n",
      api.getSystemParameter("base.max_moving_speed").c_str(),
      api.getSystemParameter("base.max_angular_speed").c_str(),
      int(health.hasError), int(health.hasFatal));
    return 0;
  } catch (const std::exception& error) { std::fprintf(stderr, "%s\n", error.what()); return 1; }
}
