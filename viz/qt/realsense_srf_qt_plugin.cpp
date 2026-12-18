#include "realsense_srf_qt_plugin.hpp"

#include <QDockWidget>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QStatusBar>
#include <QTimer>
#include <QWidget>

#include <chrono>
#include <map>
#include <mutex>
#include <optional>
#include <tuple>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/qt/viz_model.hpp"

namespace realsense_srf::viz {

namespace {

using Clock = std::chrono::steady_clock;
constexpr auto kNoData = std::chrono::seconds(3);

QString value(const std::map<std::string, std::string>& values, const std::string& key) {
  const auto found = values.find(key);
  return found == values.end() ? QString("-") : QString::fromStdString(found->second);
}

const char* level_color(int level) { return level <= 0 ? "#54d18c" : level == 1 ? "#ffb36b" : "#ff6b6b"; }

}  // namespace

// Written by the subscription callback (engine thread), read by the Qt timer.
struct RealSenseQtPlugin::State {
  std::mutex mutex;
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  Clock::time_point at{};
};

RealSenseQtPlugin::RealSenseQtPlugin(std::string status_name, std::string camera_node)
    : VizPlugin({"realsense", "RealSense", "1.0", {"diagnostics"}}),
      status_name_(std::move(status_name)),
      camera_node_(std::move(camera_node)),
      state_(std::make_shared<State>()) {}

void RealSenseQtPlugin::initialize(srf_viz::qt::VizHost& host) {
  host_ = &host;
  host.model().node().subscribe<srf_engine::msgs::DiagnosticArray>(
      "diagnostics",
      [state = state_, name = status_name_, model = &host.model()](const srf_engine::msgs::DiagnosticArray& array) {
        if (!model->from_focus()) return;  // 로봇 여럿: 창 아래 "보는 로봇" 의 보드 · 장치만
        for (const auto& status : array.status) {
          if (status.name != name) continue;
          std::lock_guard<std::mutex> lock(state->mutex);
          state->status = status;
          state->at = Clock::now();
        }
      },
      srf_engine::QOS_DEFAULT);

  dock_ = new QDockWidget("RealSense", &host.window());
  dock_->setObjectName("realsenseDock");
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable | QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* grid = new QGridLayout(panel);
  grid->setContentsMargins(8, 8, 8, 8);
  grid->setHorizontalSpacing(8);
  grid->setVerticalSpacing(3);
  const auto add_row = [&](const char* label, QLabel*& target) {
    const int row = grid->rowCount();
    grid->addWidget(new QLabel(label, panel), row, 0);
    target = new QLabel("-", panel);
    target->setTextInteractionFlags(Qt::TextSelectableByMouse);
    target->setWordWrap(true);
    grid->addWidget(target, row, 1);
  };
  add_row("status", status_);
  add_row("color", color_);
  add_row("depth", depth_);
  add_row("frames", frames_);
  add_row("device", device_);
  add_row("topics", topics_);
  add_row("streams", streams_);
  // 켜고 끄기: RealSenseNode 파라미터. 상태는 다음 diagnostics (약 1 초) 에 돌아온다
  auto* buttons = new QHBoxLayout;
  for (auto [button, key, parameter, label] : {std::tuple{&color_button_, "color_enabled", "enable_color", "color"},
                                               std::tuple{&depth_button_, "depth_enabled", "enable_depth", "depth"},
                                               std::tuple{&cloud_button_, "pointcloud", "pointcloud", "point cloud"}}) {
    *button = new QPushButton(label, panel);
    (*button)->setToolTip(QString("RealSenseNode (%1) parameter %2").arg(QString::fromStdString(camera_node_), parameter));
    QObject::connect(*button, &QPushButton::clicked, dock_, [this, key, parameter] { toggle(key, parameter); });
    buttons->addWidget(*button);
  }
  grid->addLayout(buttons, grid->rowCount(), 0, 1, 2);
  grid->setColumnStretch(1, 1);
  grid->setRowStretch(grid->rowCount(), 1);
  dock_->setWidget(panel);
  host.add_dock(dock_, Qt::RightDockWidgetArea);

  timer_ = new QTimer(dock_);
  QObject::connect(timer_, &QTimer::timeout, dock_, [this] { refresh(); });
  timer_->start(500);
  refresh();
}

void RealSenseQtPlugin::shutdown() {
  if (timer_ != nullptr) timer_->stop();
}

void RealSenseQtPlugin::toggle(const char* key, const char* parameter) {
  bool on = false;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->status)
      for (const auto& entry : state_->status->values)
        if (entry.key == key) on = entry.value == "on";
  }
  std::string error;
  const bool ok = host_->model().set_parameters(camera_node_, {{parameter, srf_engine::ParamValue{!on}}}, error);
  host_->window().statusBar()->showMessage(
      ok ? QString("%1: %2").arg(parameter, !on ? "on" : "off") : QString("%1: %2").arg(parameter, QString::fromStdString(error)), 4000);
}

void RealSenseQtPlugin::refresh() {
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  bool stale = true;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    status = state_->status;
    stale = !status || Clock::now() - state_->at > kNoData;
  }
  if (stale) {
    status_->setText(QString("<span style='color:#8e9bb0'>no data (%1)</span>").arg(QString::fromStdString(status_name_).toHtmlEscaped()));
    for (QLabel* label : {color_, depth_, frames_, device_, topics_, streams_}) label->setText("-");
    return;
  }
  std::map<std::string, std::string> values;
  for (const auto& entry : status->values) values[entry.key] = entry.value;
  status_->setText(QString("<span style='color:%1'>%2</span>")
                       .arg(level_color(status->level), QString::fromStdString(status->message.empty() ? "-" : status->message).toHtmlEscaped()));
  const auto stream = [&](const char* fps, const char* age) {
    return QString("<b>%1 fps</b> · age %2 s").arg(value(values, fps), value(values, age));
  };
  color_->setText(stream("color_fps", "color_age"));
  depth_->setText(stream("depth_fps", "depth_age"));
  frames_->setText(QString("color %1 · depth %2").arg(value(values, "color_frames"), value(values, "depth_frames")));
  device_->setText(QString("serial %1 · fw %2").arg(value(values, "serial"), value(values, "firmware")));
  topics_->setText(QString("%1\n%2").arg(value(values, "color_topic"), value(values, "depth_topic")));
  streams_->setText(QString("color %1 · depth %2 · point cloud %3")
                        .arg(value(values, "color_enabled"), value(values, "depth_enabled"), value(values, "pointcloud")));
  for (auto [button, key, label] : {std::tuple{color_button_, "color_enabled", "color"}, std::tuple{depth_button_, "depth_enabled", "depth"},
                                    std::tuple{cloud_button_, "pointcloud", "point cloud"}})
    button->setText(QString("%1 %2").arg(label, value(values, key) == "on" ? "off" : "on"));
}

void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name, std::string camera_node) {
  registry.add("realsense", [status_name, camera_node] { return std::make_unique<RealSenseQtPlugin>(status_name, camera_node); });
}

}  // namespace realsense_srf::viz
