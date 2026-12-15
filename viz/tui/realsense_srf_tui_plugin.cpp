#include "realsense_srf_tui_plugin.hpp"

#include <ftxui/component/component.hpp>
#include <ftxui/dom/elements.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"

namespace realsense_srf::viz {

namespace {

using Clock = std::chrono::steady_clock;

// Written by the subscription callback (engine thread), read by the screen.
struct State {
  std::mutex mutex;
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  Clock::time_point at{};
};

ftxui::Color level_color(int level) {
  return level <= 0 ? ftxui::Color(ftxui::Color::Green) : level == 1 ? ftxui::Color(ftxui::Color::Yellow) : ftxui::Color(ftxui::Color::Red);
}

class RealSenseTab final : public ftxui::ComponentBase {
 public:
  RealSenseTab(srf_viz::tui::TuiHost& host, std::string status_name) : name_(std::move(status_name)) {
    host.node().subscribe<srf_engine::msgs::DiagnosticArray>(
        "diagnostics",
        [state = state_, name = name_](const srf_engine::msgs::DiagnosticArray& array) {
          for (const auto& status : array.status) {
            if (status.name != name) continue;
            std::lock_guard<std::mutex> lock(state->mutex);
            state->status = status;
            state->at = Clock::now();
          }
        },
        srf_engine::QOS_DEFAULT);
  }

  ftxui::Element OnRender() override {
    using namespace ftxui;
    std::optional<srf_engine::msgs::DiagnosticStatus> status;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      if (Clock::now() - state_->at <= std::chrono::seconds(3)) status = state_->status;
    }
    if (!status) return text(" " + name_ + ": no data (nothing on diagnostics for 3 s)") | dim;
    std::map<std::string, std::string> values;
    for (const auto& entry : status->values) values[entry.key] = entry.value;
    const auto get = [&](const std::string& key) {
      const auto found = values.find(key);
      return found == values.end() ? std::string("-") : found->second;
    };
    const auto row = [](const std::string& label, Element value) { return hbox({text(" " + label) | size(WIDTH, EQUAL, 10), std::move(value)}); };
    const auto stream = [&](const std::string& fps, const std::string& age) {
      return hbox({text(get(fps) + " fps") | bold, text(" · age " + get(age) + " s")});
    };
    return vbox({
        hbox({text(" " + status->name + " ") | bold, text(status->message.empty() ? "-" : status->message) | color(level_color(status->level))}),
        separator(),
        row("color", stream("color_fps", "color_age")),
        row("depth", stream("depth_fps", "depth_age")),
        row("frames", text("color " + get("color_frames") + " · depth " + get("depth_frames"))),
        row("device", text("serial " + get("serial") + " · fw " + get("firmware")) | dim),
        row("topics", text(get("color_topic") + " · " + get("depth_topic")) | dim),
        // 켜고 끄기는 웹 · Qt 패널에서 (RealSenseNode 파라미터 enable_color · enable_depth · pointcloud)
        row("streams", text("color " + get("color_enabled") + " · depth " + get("depth_enabled") + " · point cloud " + get("pointcloud"))),
    });
  }

 private:
  std::string name_;
  std::shared_ptr<State> state_ = std::make_shared<State>();
};

class RealSenseTuiPlugin final : public srf_viz::tui::TuiPlugin {
 public:
  explicit RealSenseTuiPlugin(std::string status_name)
      : TuiPlugin({"realsense", "RealSense"}), status_name_(std::move(status_name)) {}
  void initialize(srf_viz::tui::TuiHost& host) override {
    host.add_tab("RealSense", std::make_shared<RealSenseTab>(host, status_name_));
  }

 private:
  std::string status_name_;
};

}  // namespace

void register_tui_plugin(srf_viz::tui::TuiPluginRegistry& registry, std::string status_name) {
  registry.add("realsense", [status_name] { return std::make_unique<RealSenseTuiPlugin>(status_name); });
}

}  // namespace realsense_srf::viz
