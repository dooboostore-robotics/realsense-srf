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
#include <stdexcept>
#include <tuple>

#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "core/depth_processing_view.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/app_overlays.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/point_cloud_view.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/translator.hpp"

namespace realsense_srf::viz {

namespace {

using Clock = std::chrono::steady_clock;
constexpr auto kNoData = std::chrono::seconds(3);
constexpr auto kNoPose = std::chrono::milliseconds(2500);
constexpr std::tuple<const char*, const char*, const char*> kSteps[] = {  // [DepthProcessorNode parameter, label, tooltip] — web 과 같다
    {"mask", srf_viz::i18n::tr_later("realsense-srf.realsense.mask"), srf_viz::i18n::tr_later("realsense-srf.realsense.drop_the_pixels_the_camera")},
    {"range_filter", srf_viz::i18n::tr_later("realsense-srf.realsense.range"), srf_viz::i18n::tr_later("realsense-srf.realsense.drop_depth_beyond_max_range")},
    {"floor_fit", srf_viz::i18n::tr_later("realsense-srf.realsense.floor_fit"), srf_viz::i18n::tr_later("realsense-srf.realsense.fit_the_floor_plane_each")},
    {"body_filter", srf_viz::i18n::tr_later("realsense-srf.realsense.body"), srf_viz::i18n::tr_later("realsense-srf.realsense.drop_points_inside_the_robots")},
    {"fill_holes", srf_viz::i18n::tr_later("realsense-srf.realsense.fill_gaps"), srf_viz::i18n::tr_later("realsense-srf.realsense.join_depth_broken_up_inside")},
};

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
  std::optional<std::string> pose;  // <process>/pose JSON
  Clock::time_point pose_at{};
  std::map<std::string, srf_engine::msgs::PointCloud2> clouds;  // newest color points of each App, not decoded yet
};

RealSenseQtPlugin::RealSenseQtPlugin(std::string status_name, std::string camera_node, std::string depth_processor,
                                     std::string process_topic)
    : VizPlugin({"realsense", "RealSense", "1.0", {"diagnostics"}}),
      status_name_(std::move(status_name)),
      camera_node_(std::move(camera_node)),
      depth_processor_(std::move(depth_processor)),
      pose_topic_(std::move(process_topic) + "/pose"),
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
  host.model().node().subscribe<srf_engine::msgs::String>(
      pose_topic_,
      [state = state_, model = &host.model()](const srf_engine::msgs::String& message) {
        if (!model->from_focus()) return;
        std::lock_guard<std::mutex> lock(state->mutex);
        state->pose = message.data;
        state->pose_at = Clock::now();
      },
      srf_engine::QOS_DEFAULT);

  // Live color points in the 3D view (same as web): of every App, each frame at its camera pose
  if (auto* overlays = host.app_overlays()) overlays->add_column(srf_viz::qt::AppOverlays::kPoints);
  host.model().node().subscribe<srf_engine::msgs::PointCloud2>(
      "camera/depth/color/points",
      [state = state_](const srf_engine::msgs::PointCloud2& cloud) {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->clouds[srf_engine::net::message_origin().name] = cloud;
      },
      srf_engine::QOS_SENSOR_DATA);
  struct Cloud {
    srf_viz::core::ColorPoints points;
    std::string frame;
  };
  host.scene().add_overlay([state = state_, &host, shown = std::map<std::string, Cloud>{}](
                               QPainter& painter, const std::function<std::optional<QPointF>(double, double, double)>& at) mutable {
    std::map<std::string, srf_engine::msgs::PointCloud2> fresh;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      fresh.swap(state->clouds);
    }
    for (const auto& [app, cloud] : fresh) {
      auto parts = srf_viz::core::decode_points(cloud);
      shown[app] = {parts ? std::move((*parts)[0]) : srf_viz::core::ColorPoints{}, cloud.header.frame_id};
    }
    const auto& model = host.model();
    const auto* overlays = host.app_overlays();
    for (const auto& app : model.drawn_apps()) {
      const auto found = shown.find(app);
      if (found == shown.end() || found->second.points.count() == 0 || (overlays != nullptr && !overlays->draws(app, srf_viz::qt::AppOverlays::kPoints))) continue;
      const srf_viz::qt::AppScope scope(app);
      const auto camera = model.transform_in_fixed(found->second.frame);
      const auto map = model.transform_in_fixed("map");  // none = the fixed frame is the map
      if (!camera) continue;
      const auto pose = map ? srf_engine::math::compose(srf_engine::math::inverse(map->transform), camera->transform) : camera->transform;
      srf_viz::qt::draw_points(painter, [&](double x, double y, double z) {
        const auto p = srf_engine::math::apply(pose, srf_engine::msgs::Vector3{x, y, z});
        return at(p.x, p.y, p.z);
      }, found->second.points, host.scene().point_scale());
    }
  });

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
    grid->addWidget(srf_viz::qt::say(new QLabel(panel), label), row, 0);
    target = new QLabel("-", panel);
    target->setTextInteractionFlags(Qt::TextSelectableByMouse);
    target->setWordWrap(true);
    grid->addWidget(target, row, 1);
  };
  add_row(srf_viz::i18n::tr_later("realsense-srf.realsense.status"), status_);
  add_row(srf_viz::i18n::tr_later("realsense-srf.common.color"), color_);
  add_row(srf_viz::i18n::tr_later("realsense-srf.common.depth"), depth_);
  add_row(srf_viz::i18n::tr_later("realsense-srf.common.frames"), frames_);
  add_row(srf_viz::i18n::tr_later("realsense-srf.common.device"), device_);
  add_row(srf_viz::i18n::tr_later("realsense-srf.common.topics"), topics_);
  add_row(srf_viz::i18n::tr_later("realsense-srf.common.streams"), streams_);
  // 켜고 끄기: RealSenseNode 파라미터. 상태는 다음 diagnostics (약 1 초) 에 돌아온다
  auto* buttons = new QHBoxLayout;
  for (auto [button, key, parameter, label] : {std::tuple{&color_button_, "color_enabled", "enable_color", srf_viz::i18n::tr_later("realsense-srf.common.color")},
                                               std::tuple{&depth_button_, "depth_enabled", "enable_depth", srf_viz::i18n::tr_later("realsense-srf.common.depth")},
                                               std::tuple{&cloud_button_, "pointcloud", "pointcloud", srf_viz::i18n::tr_later("realsense-srf.realsense.point_cloud")}}) {
    *button = srf_viz::qt::say(new QPushButton(panel), label);
    srf_viz::qt::on_language(*button, [this, made = *button, parameter = parameter] { made->setToolTip(QObject::tr("realsense-srf.realsense.realsensenode_parameter").arg(QString::fromStdString(camera_node_), parameter)); });
    QObject::connect(*button, &QPushButton::clicked, dock_, [this, key, parameter] { toggle(key, parameter); });
    buttons->addWidget(*button);
  }
  grid->addLayout(buttons, grid->rowCount(), 0, 1, 2);

  // Depth processing (DepthProcessorNode): 단계마다 켜고 끄기 + 이번 장의 바닥 보정
  processing_ = new QWidget(panel);
  processing_->hide();
  auto* steps = new QGridLayout(processing_);
  steps->setContentsMargins(0, 6, 0, 0);
  steps->setHorizontalSpacing(8);
  steps->setVerticalSpacing(3);
  const auto add_step_row = [&](const char* label) {
    const int row = steps->rowCount();
    steps->addWidget(srf_viz::qt::say(new QLabel(processing_), label), row, 0);
    auto* target = new QLabel("-", processing_);
    target->setWordWrap(true);
    steps->addWidget(target, row, 1);
    return target;
  };
  auto* step_buttons = new QHBoxLayout;
  for (const auto& [key, label, tip] : kSteps) {
    auto* button = srf_viz::qt::say(new QPushButton(processing_), label);
    srf_viz::qt::say(button, tip, "toolTip");
    QObject::connect(button, &QPushButton::clicked, dock_, [this, key = key, label = label] { toggle_step(key, label); });
    step_buttons->addWidget(button);
    steps_[key] = {add_step_row(label), button};
  }
  floor_ = add_step_row(srf_viz::i18n::tr_later("realsense-srf.realsense.floor_this_frame"));
  filled_ = add_step_row(srf_viz::i18n::tr_later("realsense-srf.realsense.filled_this_frame"));
  fitted_ = add_step_row(srf_viz::i18n::tr_later("realsense-srf.realsense.camera_fitted"));
  steps->addLayout(step_buttons, steps->rowCount(), 0, 1, 2);
  steps->setColumnStretch(1, 1);
  grid->addWidget(processing_, grid->rowCount(), 0, 1, 2);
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
  set_parameter(camera_node_, parameter, !on, parameter);
}

void RealSenseQtPlugin::toggle_step(const char* key, const char* label) {
  bool on = false;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    const auto view = state_->pose ? parse_processing(*state_->pose) : std::nullopt;
    on = view && view->steps.count(key) != 0 && view->steps.at(key);
  }
  set_parameter(depth_processor_, key, !on, QObject::tr(label));
}

void RealSenseQtPlugin::set_parameter(const std::string& node, const char* parameter, bool on, const QString& label) {
  srf_viz::qt::run_in_background(dock_, [&model = host_->model(), node, parameter = std::string(parameter), on] {
    if (std::string error; !model.set_parameters(node, {{parameter, srf_engine::ParamValue{on}}}, error)) throw std::runtime_error(error);
    return true;
  }, [this, on, label](std::optional<bool> ok, const std::string& error) {
    host_->window().statusBar()->showMessage(
        QString("%1: %2").arg(label, !ok ? QString::fromStdString(error) : on ? QObject::tr("realsense-srf.realsense.on") : QObject::tr("realsense-srf.realsense.off")), 4000);
  });
}

void RealSenseQtPlugin::refresh_processing() {
  std::optional<ProcessingView> view;
  bool live = false;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->pose) view = parse_processing(*state_->pose);
    live = view && Clock::now() - state_->pose_at <= kNoPose;
  }
  processing_->setVisible(view.has_value());  // pose 가 한 번도 안 왔으면 (DepthProcessorNode 없음) 숨긴다
  if (!view) return;
  const auto colored = [](const char* color, const QString& text) { return QString("<span style='color:%1'>%2</span>").arg(color, text.toHtmlEscaped()); };
  for (const auto& [key, label, tip] : kSteps) {
    const bool on = view->steps[key];
    auto [row, button] = steps_[key];
    row->setText(!live ? QString("-") : on ? colored("#54d18c", QObject::tr("realsense-srf.realsense.on")) : colored("#ffb36b", QObject::tr("realsense-srf.realsense.off")));
    button->setText((on ? QObject::tr("realsense-srf.realsense.off_2") : QObject::tr("realsense-srf.realsense.on_2")).arg(QObject::tr(label)));
  }
  if (!live) {
    steps_["mask"].first->setText(QObject::tr("realsense-srf.realsense.no").arg(QString::fromStdString(pose_topic_)));
    floor_->setText("-");
    filled_->setText("-");
    return;
  }
  floor_->setText(view->floor == "-" ? QString("-") : colored(view->floor_ok ? "#54d18c" : "#ffb36b", QString::fromStdString(view->floor)));
  filled_->setText(QString::fromStdString(view->filled));
  fitted_->setText(QString::fromStdString(view->camera));
}

void RealSenseQtPlugin::refresh() {
  refresh_processing();
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  bool stale = true;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    status = state_->status;
    stale = !status || Clock::now() - state_->at > kNoData;
  }
  if (stale) {
    status_->setText("<span style='color:#8e9bb0'>" + QObject::tr("realsense-srf.realsense.no_data").arg(QString::fromStdString(status_name_).toHtmlEscaped()) + "</span>");
    for (QLabel* label : {color_, depth_, frames_, device_, topics_, streams_}) label->setText("-");
    return;
  }
  std::map<std::string, std::string> values;
  for (const auto& entry : status->values) values[entry.key] = entry.value;
  status_->setText(QString("<span style='color:%1'>%2</span>")
                       .arg(level_color(status->level), QString::fromStdString(status->message.empty() ? "-" : status->message).toHtmlEscaped()));
  const auto stream = [&](const char* fps, const char* age) {  // 프레임이 2 초 넘게 늦으면 경고 색 (web 과 같다)
    const QString text = QObject::tr("realsense-srf.realsense.b_fps_b_age_s").arg(value(values, fps), value(values, age));
    return value(values, age).toDouble() > 2 ? QString("<span style='color:#ffb36b'>%1</span>").arg(text) : text;
  };
  color_->setText(stream("color_fps", "color_age"));
  depth_->setText(stream("depth_fps", "depth_age"));
  frames_->setText(QObject::tr("realsense-srf.realsense.color_depth").arg(value(values, "color_frames"), value(values, "depth_frames")));
  device_->setText(QString("serial %1 · fw %2").arg(value(values, "serial"), value(values, "firmware")));
  topics_->setText(QString("%1\n%2").arg(value(values, "color_topic"), value(values, "depth_topic")));
  streams_->setText(QObject::tr("realsense-srf.realsense.color_depth_point_cloud")
                        .arg(QObject::tr(qPrintable(value(values, "color_enabled"))), QObject::tr(qPrintable(value(values, "depth_enabled"))), QObject::tr(qPrintable(value(values, "pointcloud")))));
  for (auto [button, key, label] : {std::tuple{color_button_, "color_enabled", srf_viz::i18n::tr_later("realsense-srf.common.color")}, std::tuple{depth_button_, "depth_enabled", srf_viz::i18n::tr_later("realsense-srf.common.depth")},
                                    std::tuple{cloud_button_, "pointcloud", srf_viz::i18n::tr_later("realsense-srf.realsense.point_cloud")}})
    button->setText((value(values, key) == "on" ? QObject::tr("realsense-srf.realsense.off_2") : QObject::tr("realsense-srf.realsense.on_2")).arg(QObject::tr(label)));
}

void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name, std::string camera_node,
                        std::string depth_processor, std::string process_topic) {
  registry.add("realsense", [status_name, camera_node, depth_processor, process_topic] {
    return std::make_unique<RealSenseQtPlugin>(status_name, camera_node, depth_processor, process_topic);
  });
}

}  // namespace realsense_srf::viz
