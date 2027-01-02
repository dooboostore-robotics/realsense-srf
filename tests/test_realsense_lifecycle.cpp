// The state of RealSenseNode follows the camera; a person's choice comes first
#include "test_realsense_hardware.cpp"  // its fake USB port under the real RealSenseHardware; built only as part of this file

#include <atomic>

#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;

namespace {
class Camera final : public realsense_srf::RealSenseBaseHardware {  // a new frame on every take, while plugged in and open
 public:
  std::atomic<bool> plugged{true}, open{false};
  std::atomic<int> starts{0}, stops{0}, taken{0};
  void start() override { open = true, ++starts; }
  void stop() override { open = false, ++stops; }
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return plugged && open; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override { return frame("rgb8", 3); }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override { return frame("16UC1", 2); }
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override {
    realsense_srf::RealSenseStats stats;
    if (!plugged) stats.trouble = "USB unplugged";
    return stats;
  }

 private:
  std::optional<realsense_srf::RealSenseImage> frame(const char* encoding, std::uint32_t bytes) {
    if (!is_connected()) return std::nullopt;
    ++taken;
    realsense_srf::RealSenseImage image;
    image.width = 2, image.height = 2, image.encoding = encoding, image.step = 2 * bytes;
    image.data.assign(4 * bytes, 0);
    return image;
  }
};

struct Bench {
  srf_engine::Context context;
  Camera camera;
  std::atomic<int> colors{0};
  srf_engine::Subscription<srf_engine::msgs::Image> subscription =
      context.topics().subscribe<srf_engine::msgs::Image>("camera/color/image_raw", [this](const srf_engine::msgs::Image&) { ++colors; });
  Bench() { CHECK(context.devices().start()); }
  ~Bench() { context.devices().stop(); }
  bool frames() {
    const int before = colors;
    for (int i = 0; i < 300 && colors < before + 3; ++i) std::this_thread::sleep_for(10ms);
    return colors >= before + 3;
  }
  bool silent() {
    std::this_thread::sleep_for(100ms);  // what was already on its way
    const int before = colors, taken = camera.taken;
    std::this_thread::sleep_for(400ms);
    return colors == before && camera.taken == taken;
  }
  static bool state(const realsense_srf::RealSenseNode& node, const std::string& expected) {
    for (int i = 0; i < 300 && node.get_current_state().label != expected; ++i) std::this_thread::sleep_for(10ms);
    return node.get_current_state().label == expected;
  }
};
}  // namespace

SRF_TEST(realsense_node_is_inactive_while_the_camera_is_away) {
  Bench it;
  realsense_srf::RealSenseNode node(it.context, it.camera);
  CHECK_EQ(std::string("active"), node.get_current_state().label);  // no manager needed
  CHECK(it.frames());
  it.camera.plugged = false;
  CHECK(it.state(node, "inactive"));
  CHECK_EQ(std::string("USB unplugged"), node.state_reason());
  CHECK_EQ(1, static_cast<int>(node.diagnostic_status().level));
  it.camera.plugged = true;
  CHECK(it.state(node, "active"));
  CHECK(it.frames());
  CHECK_EQ(1, it.camera.starts.load());  // the camera comes back by itself: nobody opened it again
}

SRF_TEST(realsense_node_without_a_camera_waits_for_it) {
  Bench it;
  it.camera.plugged = false;
  realsense_srf::RealSenseNode node(it.context, it.camera);
  CHECK_EQ(std::string("inactive"), node.get_current_state().label);
  CHECK_EQ(std::string("USB unplugged"), node.state_reason());
  it.camera.plugged = true;
  CHECK(it.state(node, "active"));
  CHECK(it.frames());
}

SRF_TEST(realsense_node_a_person_switched_off_stays_off) {
  Bench it;
  {
    realsense_srf::RealSenseNode node(it.context, it.camera);
    CHECK(it.frames());
    CHECK(node.deactivate("not needed"));
    CHECK(it.silent());  // and no frame is taken for nobody
    it.camera.plugged = false;
    std::this_thread::sleep_for(300ms);
    it.camera.plugged = true;
    std::this_thread::sleep_for(300ms);
    CHECK_EQ(std::string("inactive"), node.get_current_state().label);
    CHECK_EQ(std::string("not needed"), node.state_reason());
    CHECK(node.activate());
    CHECK(it.frames());
    CHECK(node.deactivate() && node.cleanup());
    CHECK_EQ(1, it.camera.stops.load());  // unconfigured: the camera is closed
    CHECK(node.configure() && node.activate());
    CHECK(it.frames());
    CHECK_EQ(2, it.camera.starts.load());
    node.set_parameter("enable_color", srf_engine::ParamValue{false});  // the switch of the stream, as before
    std::this_thread::sleep_for(100ms);
    const int colors = it.colors;
    std::this_thread::sleep_for(300ms);
    CHECK_EQ(colors, it.colors.load());
  }
  CHECK_EQ(2, it.camera.stops.load());
}

SRF_TEST(realsense_node_follows_the_real_device_through_an_unplug) {
  Port port;
  port.plug("a");
  srf_engine::Context context;
  CHECK(context.devices().start());
  {
    realsense_srf::RealSenseNode node(context, std::make_unique<RealSenseHardware>());
    CHECK(Bench::state(node, "active"));  // with the first frame
    for (int round = 0; round < 2; ++round) {
      port.unplug("a");
      CHECK(Bench::state(node, "inactive"));
      CHECK(!node.state_reason().empty());
      port.plug("a");
      CHECK(Bench::state(node, "active"));
    }
    port.set([](Usb& u) { u.frozen = true; });  // plugged in, but nothing comes
    CHECK(Bench::state(node, "inactive"));
    const int opened = port.opens();
    CHECK(wait_for([&] {  // opened again and again without a frame: never active in between
      CHECK_EQ(std::string("inactive"), node.get_current_state().label);
      return port.opens() >= opened + 2;
    }));
    port.set([](Usb& u) { u.frozen = false; });
    CHECK(Bench::state(node, "active"));
    CHECK(node.deactivate());
    CHECK(port.streams("a"));  // a person's deactivate leaves the camera open
    port.unplug("a");
    CHECK(wait_for([&] { return !port.streams("a"); }));
    port.plug("a");
    CHECK(wait_for([&] { return port.streams("a"); }));
    std::this_thread::sleep_for(300ms);
    CHECK_EQ(std::string("inactive"), node.get_current_state().label);
  }
  CHECK(!port.streams("a"));  // closed with the node
  context.devices().stop();
}
