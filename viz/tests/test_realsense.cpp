// RealSense 화면 시험: 진짜 diagnostics 토픽 → 화면 글, 다른 이름 항목은 무시
#include <chrono>
#include <thread>

#include "core/camera_inbox.hpp"
#include "tui/realsense_plugin.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

SRF_TEST(camera_inbox_keeps_the_newest_of_every_app_and_prefers_processed_depth) {
  using namespace realsense_srf::viz;
  CameraInbox inbox;
  msgs::Image raw, processed;
  raw.width = 1, processed.width = 2;
  inbox.depth("a", raw, false);
  CHECK(inbox.take("a").depth->width == 1);
  inbox.depth("a", processed, true);
  inbox.depth("a", raw, false);  // the raw one of the same moment
  inbox.depth("b", raw, false);  // another App has no processed one
  inbox.color("b", raw), inbox.color("b", processed);
  const auto a = inbox.take("a"), b = inbox.take("b");
  CHECK(a.depth->width == 2 && a.aligned && a.count[1] == 1);
  CHECK(b.depth->width == 1 && !b.aligned && b.color->width == 2 && b.count[0] == 2);
  CHECK(!inbox.take("b").color && !inbox.take("nobody").color);
  CHECK(inbox.senders() == std::vector<std::string>({"a", "b"}));
}

SRF_TEST(realsense_screen_shows_device_values) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<realsense_srf::viz::RealSenseTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 30);

  drive.open_tab("v");
  CHECK(drive.shows("Main › RealSense camera"));
  CHECK(drive.shows("RealSense D435: no data"));

  msgs::DiagnosticArray array;
  msgs::DiagnosticStatus other;  // 다른 장치 — 보이면 안 된다
  other.name = "Other";
  other.message = "SHOULD_NOT_SHOW";
  msgs::DiagnosticStatus status;
  status.name = "RealSense D435";
  status.level = 1;
  status.message = "warming up";
  status.values = {{"color_fps", "30.0"}, {"color_age", "0.03"}, {"depth_fps", "29.8"}, {"depth_age", "0.04"}, {"color_frames", "900"}, {"depth_frames", "897"}, {"serial", "123456"}, {"firmware", "5.13"}, {"color_topic", "camera/color"}, {"depth_topic", "camera/depth"}, {"color_enabled", "true"}, {"depth_enabled", "true"}, {"pointcloud", "false"}};
  array.status = {other, status};
  for (int i = 0; i < 100 && !drive.shows("warming up"); ++i) {
    robot.publish(srf_engine::DIAGNOSTICS_TOPIC_NAME, array);
    std::this_thread::sleep_for(10ms);
    drive.draw();
  }
  CHECK(drive.shows("RealSense D435  warming up"));
  CHECK(drive.shows("color        30.0 fps · age 0.03 s"));
  CHECK(drive.shows("device       serial 123456 · fw 5.13"));
  CHECK(drive.shows("SHOULD_NOT_SHOW") == false);

  array.status[1].message = "disconnected - looking for it (12 s): no camera on USB - plug it in";  // the driver's own words, whole
  for (int i = 0; i < 100 && !drive.shows("disconnected"); ++i) {
    robot.publish(srf_engine::DIAGNOSTICS_TOPIC_NAME, array);
    std::this_thread::sleep_for(10ms);
    drive.draw();
  }
  CHECK(drive.shows("RealSense D435  disconnected - looking for it (12 s): no camera on USB - plug it in"));
}
