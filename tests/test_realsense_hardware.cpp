// RealSenseHardware against a fake USB port instead of librealsense: unplugged, plugged in late, another camera, a start that fails, frames that stop
#include <chrono>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "hardware/realsense_link.hpp"
#include "realsense_srf/devices/sensor/realsense_sensor.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "test_framework.hpp"

namespace {

using namespace std::chrono_literals;
using realsense_srf::RealSenseHardware;
using realsense_srf::RealSenseState;

double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }

struct Usb {
  std::mutex mutex;
  std::map<std::string, std::string> cameras;  // serial → USB type
  std::set<std::string> open;
  bool refuse = false, frozen = false;  // the start fails · no frames although it is plugged in
  std::chrono::milliseconds opening{0}, closing{0};
  double clock = 0.0;  // added to the stamps
  double focal = 400.0;
  int opened = 0, busy = 0;  // busy: opened while another worker still had it

  void plug(const std::string& serial, const std::string& usb = "3.2") {
    std::lock_guard<std::mutex> lock(mutex);
    cameras[serial] = usb;
  }
  void unplug(const std::string& serial) {
    std::lock_guard<std::mutex> lock(mutex);
    cameras.erase(serial);
  }
  template <typename Change>
  void set(const Change& change) {
    std::lock_guard<std::mutex> lock(mutex);
    change(*this);
  }
  int opens() {
    std::lock_guard<std::mutex> lock(mutex);
    return opened;
  }
  bool streams(const std::string& serial) {
    std::lock_guard<std::mutex> lock(mutex);
    return open.contains(serial);
  }
};
Usb* usb = nullptr;

class FakeLink final : public realsense_srf::RealSenseLink {
 public:
  ~FakeLink() override {
    std::unique_lock<std::mutex> lock(usb->mutex);
    const auto wait = serial_.empty() ? 0ms : usb->closing;
    lock.unlock();
    std::this_thread::sleep_for(wait);
    lock.lock();
    usb->open.erase(serial_);
  }
  std::vector<realsense_srf::RealSenseInfo> list() override {
    std::lock_guard<std::mutex> lock(usb->mutex);
    std::vector<realsense_srf::RealSenseInfo> out;
    for (const auto& [serial, type] : usb->cameras) out.push_back({serial, "5.1", "Fake", type});
    return out;
  }
  realsense_srf::RealSenseLens open(const std::string& serial) override {
    std::unique_lock<std::mutex> lock(usb->mutex);
    const auto wait = usb->opening;
    lock.unlock();
    std::this_thread::sleep_for(wait);
    lock.lock();
    if (usb->refuse) throw std::runtime_error("cannot start");
    if (!usb->cameras.contains(serial)) throw std::runtime_error("gone");
    if (!usb->open.insert(serial).second) {
      ++usb->busy;
      throw std::runtime_error("busy");
    }
    serial_ = serial;
    ++usb->opened;
    realsense_srf::RealSenseLens lens;
    lens.calibration.emplace();
    lens.calibration->depth.fx = usb->focal;
    return lens;
  }
  std::optional<realsense_srf::RealSenseFrames> poll() override {
    std::lock_guard<std::mutex> lock(usb->mutex);
    if (usb->frozen || !usb->cameras.contains(serial_) || std::chrono::steady_clock::now() - last_ < 10ms) return std::nullopt;
    last_ = std::chrono::steady_clock::now();
    realsense_srf::RealSenseImage image;
    image.width = image.height = 1, image.encoding = "16UC1", image.step = 2, image.data = {1, 0}, image.stamp = wall() + usb->clock;
    return realsense_srf::RealSenseFrames{image, image};
  }
 private:
  std::string serial_;
  std::chrono::steady_clock::time_point last_{};
};

// Every test: its own port and ten times the pace (stop() keeps its real limit)
struct Port : Usb {
  Port() {
    usb = this;
    realsense_srf::realsense_times = {.retry = 100ms, .silent = 200ms, .first_frame = 500ms, .other = 1000ms, .open = 5000ms, .leave = 1500ms};
  }
};

template <typename Ready>
bool wait_for(const Ready& ready, std::chrono::milliseconds limit = 5000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (ready()) return true;
    std::this_thread::sleep_for(2ms);
  }
  return false;
}
bool streaming(const RealSenseHardware& device) { return device.stats().state == RealSenseState::Streaming; }
bool lost(const RealSenseHardware& device) { return device.stats().state == RealSenseState::Lost; }

RealSenseHardware::Options serial(const std::string& number) {
  RealSenseHardware::Options options;
  options.serial = number;
  return options;
}

template <typename Call>
double seconds(const Call& call) {
  const auto begin = std::chrono::steady_clock::now();
  call();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
}

}  // namespace

std::unique_ptr<realsense_srf::RealSenseLink> realsense_srf::make_realsense_link(const RealSenseHardware::Options&) { return std::make_unique<FakeLink>(); }

SRF_TEST(realsense_device_start_returns_with_the_calibration) {
  Port port;
  port.plug("a");
  port.opening = 100ms;
  RealSenseHardware device;
  device.start();
  CHECK(device.is_connected());
  CHECK(device.calibration().has_value());
}

SRF_TEST(realsense_device_finds_a_camera_that_is_plugged_in_late) {
  Port port;
  RealSenseHardware device;
  CHECK(seconds([&] { device.start(); }) < 1.0);
  CHECK(device.stats().state == RealSenseState::Starting && !device.is_connected());
  CHECK(device.stats().trouble.find("no camera on USB") != std::string::npos);
  port.plug("a", "2.1");
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::uint64_t{0}, device.stats().reconnects);  // it was never there before
  CHECK_EQ(std::string("2.1"), device.stats().usb);
}

SRF_TEST(realsense_device_tries_again_when_the_start_fails) {
  Port port;
  port.plug("a");
  port.refuse = true;
  RealSenseHardware device;
  device.start();
  CHECK_EQ(std::string("cannot start"), device.stats().trouble);
  port.set([](Usb& u) { u.refuse = false; });
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK(device.stats().trouble.empty());
}

SRF_TEST(realsense_device_comes_back_after_an_unplug) {
  Port port;
  port.plug("a");
  RealSenseHardware device;
  device.start();
  double last = 0.0;
  CHECK(wait_for([&] {
    const auto image = device.take_depth();
    if (image) last = image->stamp;
    return image && device.stats().depth_frames > 5;
  }));
  CHECK(wait_for([&] { return device.stats().color_frames > 7; }));  // an untaken image waits
  port.unplug("a");
  CHECK(wait_for([&] { return lost(device); }));
  CHECK(!device.is_connected());
  CHECK(!device.take_color() && !device.take_depth());  // nothing old
  CHECK(device.stats().waiting > 0.1);                  // since the last frame, not since it was noticed
  const auto frames = device.stats().depth_frames;
  port.set([](Usb& u) { u.focal = 500.0, u.clock = -0.6; });  // the camera's clock starts anew and lies behind
  port.plug("a");
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::uint64_t{1}, device.stats().reconnects);
  CHECK(device.stats().depth_frames > frames);
  CHECK_EQ(500.0, device.calibration()->depth.fx);
  int images = 0;
  bool forward = true;
  CHECK(wait_for([&] {
    if (const auto image = device.take_depth()) forward = forward && image->stamp > last, last = image->stamp, ++images;
    return images > 5;
  }));
  CHECK(forward);
  port.unplug("a");
  CHECK(wait_for([&] { return lost(device); }));
  port.plug("a");
  CHECK(wait_for([&] { return device.stats().reconnects == 2; }));
}

SRF_TEST(realsense_device_goes_on_when_the_computers_clock_was_set_back) {
  Port port;
  port.plug("a");
  RealSenseHardware device;
  device.start();
  CHECK(wait_for([&] { return device.take_depth().has_value(); }));
  port.set([](Usb& u) { u.clock = -3600.0; });
  CHECK(wait_for([&] {
    const auto image = device.take_depth();
    return image && image->stamp < wall() - 3000.0;
  }));
}

SRF_TEST(realsense_device_opens_a_camera_again_that_stopped_sending) {
  Port port;
  port.plug("a", "2.1");
  RealSenseHardware device;
  device.start();
  CHECK(wait_for([&] { return streaming(device); }));
  port.set([](Usb& u) { u.frozen = true; });
  CHECK(wait_for([&] { return lost(device) && port.opens() > 1; }));
  CHECK(lost(device));  // open, but without frames it is not back
  port.set([](Usb& u) { u.frozen = false; });
  CHECK(device.stats().trouble.find("on USB 2, use a USB 3 port") != std::string::npos);
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::uint64_t{1}, device.stats().reconnects);
}

SRF_TEST(realsense_device_with_a_serial_takes_no_other_camera) {
  Port port;
  port.plug("b");
  RealSenseHardware device(serial("a"));
  device.start();
  std::this_thread::sleep_for(1300ms);  // longer than `other`
  CHECK_EQ(0, port.opens());
  port.plug("a");
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::string("a"), device.stats().serial);
}

SRF_TEST(realsense_device_without_a_serial_waits_for_its_camera_then_takes_another) {
  Port port;
  port.plug("b");
  RealSenseHardware device;
  device.start();
  CHECK(wait_for([&] { return streaming(device); }));
  port.plug("a");  // comes first in the list
  port.unplug("b");
  CHECK(wait_for([&] { return lost(device); }));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(1, port.opens());
  port.plug("b");
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::string("b"), device.stats().serial);
  port.unplug("b");
  CHECK(wait_for([&] { return streaming(device) && device.stats().serial == "a"; }));
}

SRF_TEST(realsense_device_leaves_the_other_camera_alone) {
  Port port;
  port.plug("a");
  port.plug("b");
  RealSenseHardware first, second;  // no serials: they must not fight for one camera
  first.start();
  second.start();
  CHECK(wait_for([&] { return streaming(first) && streaming(second); }));
  const std::string gone = first.stats().serial;
  CHECK(gone != second.stats().serial);
  port.unplug(gone);
  CHECK(wait_for([&] { return lost(first); }));
  const auto frames = second.stats().frames;
  bool steady = true;
  const auto end = std::chrono::steady_clock::now() + 1300ms;  // longer than `other`: the first one looks at every camera
  while (std::chrono::steady_clock::now() < end) steady = steady && streaming(second), std::this_thread::sleep_for(5ms);
  CHECK(steady);
  CHECK(second.stats().frames > frames + 50);
  CHECK_EQ(2, port.opens());
  port.plug(gone);
  CHECK(wait_for([&] { return streaming(first); }));
  CHECK_EQ(std::uint64_t{0}, second.stats().reconnects);
}

SRF_TEST(realsense_device_stays_stopped) {
  Port port;
  port.plug("a");
  RealSenseHardware device;
  device.start();
  CHECK(wait_for([&] { return streaming(device); }));
  device.stop();
  CHECK(device.stats().state == RealSenseState::Stopped);
  CHECK(!port.streams("a"));
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(1, port.opens());
  device.start();
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::uint64_t{0}, device.stats().reconnects);
  port.unplug("a");
  CHECK(wait_for([&] { return lost(device); }));
  device.disconnect();  // is_connected() is false here: it must stop looking all the same
  port.plug("a");
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(2, port.opens());
}

SRF_TEST(realsense_device_stops_within_two_seconds_while_it_opens) {
  Port port;
  RealSenseHardware device;
  device.start();
  port.set([](Usb& u) { u.opening = 3000ms; });
  port.plug("a");
  std::this_thread::sleep_for(300ms);  // it is opening now
  CHECK(seconds([&] { device.stop(); }) < 2.0);
  port.set([](Usb& u) { u.opening = 0ms, u.closing = 500ms; });
  CHECK(seconds([&] { device.start(); }) < 0.5);  // the old worker still has the camera: this one tries until it is free
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK(port.streams("a"));
  CHECK_EQ(0, port.busy);  // never two workers at one camera, also while the old one closes it
  port.set([](Usb& u) { u.closing = 0ms; });
  {
    RealSenseHardware other;  // the destructor while it waits for the next try
    other.start();
    CHECK(seconds([&] { other.stop(); }) < 0.5);
  }
}

SRF_TEST(realsense_device_that_finishes_opening_after_stop_stays_stopped) {
  Port port;
  realsense_srf::realsense_times.leave = 50ms;
  RealSenseHardware device;
  device.start();
  port.set([](Usb& u) { u.opening = 500ms; });
  port.plug("a");
  std::this_thread::sleep_for(200ms);
  device.stop();
  CHECK(wait_for([&] { return port.opens() == 1; }));
  CHECK(wait_for([&] { return !port.streams("a"); }));
  std::this_thread::sleep_for(50ms);
  CHECK(!device.is_connected() && device.stats().frames == 0 && !device.calibration());
}

SRF_TEST(realsense_device_tells_the_loss_before_a_slow_close) {
  Port port;
  port.plug("a");
  RealSenseHardware device;
  device.start();
  CHECK(wait_for([&] { return streaming(device); }));
  port.set([](Usb& u) { u.closing = 3000ms; });
  port.unplug("a");
  CHECK(seconds([&] { CHECK(wait_for([&] { return lost(device); })); }) < 1.0);  // stats() must not wait for the close either
  CHECK(seconds([&] { device.stop(); }) < 2.0);
  port.set([](Usb& u) { u.closing = 0ms; });
  port.plug("a");
  device.start();  // the old worker is still closing the camera
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(0, port.busy);
}

SRF_TEST(realsense_device_survives_an_app_that_restarts_it) {  // as examples/rgbd-slam/real does: stop() and start() while there are no frames
  Port port;
  port.plug("a");
  RealSenseHardware device;
  device.start();
  CHECK(wait_for([&] { return streaming(device); }));
  port.unplug("a");
  CHECK(wait_for([&] { return lost(device); }));
  for (int i = 0; i < 3; ++i) {
    device.stop();
    device.start();
    CHECK(lost(device));
    std::this_thread::sleep_for(150ms);
  }
  CHECK(device.stats().waiting > 0.5);
  port.plug("a");
  CHECK(wait_for([&] { return streaming(device); }));
  CHECK_EQ(std::uint64_t{1}, device.stats().reconnects);
}

SRF_TEST(realsense_sensor_says_what_the_camera_is_doing) {
  Port port;
  srf_engine::Context::Options options;
  options.executor_threads = 0;
  srf_engine::Context context(options);
  srf_engine::msgs::DiagnosticStatus status;
  auto sub = context.topics().subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& m) { status = m.status.at(0); });
  RealSenseHardware device;
  realsense_srf::RealSenseSensor sensor(context, device);
  double time = 0.0;
  const auto says = [&](int level, const std::string& text) {
    return wait_for([&] {
      (void)sensor.read(time += 1.0, 1.0);
      return static_cast<int>(status.level) == level && status.message.find(text) != std::string::npos;
    });
  };
  device.start();
  CHECK(says(1, "starting - looking for it (0 s): no camera on USB"));
  port.plug("a", "2.1");
  CHECK(says(0, "streaming - USB 2"));
  port.unplug("a");
  CHECK(says(2, "disconnected - looking for it (1 s): no camera on USB"));
  port.plug("a");
  CHECK(says(0, "streaming (reconnected: 1)"));
  device.stop();
  CHECK(says(0, "stopped on purpose"));
  CHECK(status.values.at(0).key == "state" && status.values.at(0).value == "stopped");
}
