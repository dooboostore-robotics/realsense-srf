#include "camera_tab.hpp"

#include <QCheckBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QScrollArea>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <utility>

#include "camera_set.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/translator.hpp"
#include "srf_viz/qt/viz_model.hpp"

namespace realsense_srf::viz {

namespace {

constexpr const char* kStyle = R"(
#cameraTab { background: #0b0f15; }
#cameraBar { background: #121821; border-bottom: 1px solid #263041; }
#cameraTab QLabel, #cameraTab QCheckBox { font-size: 12px; color: #8e9bb0; background: transparent; }
#cameraTab QLabel#cameraTitle, #cameraTab QLabel#cameraPaneName, #cameraTab QCheckBox#cameraSetName { color: #e8eef8; font-weight: 600; }
#cameraTab QLabel#cameraApps { color: #cdd6e4; }
#cameraTab QLabel#cameraPaneLegend { color: #7e8ca3; font-size: 11px; border-top: 1px solid #263041; padding: 4px 10px; }
#cameraPane { background: #121821; border: 1px solid #263041; border-radius: 6px; }
#cameraPaneHead { border-bottom: 1px solid #263041; }
#cameraPane QPushButton { font-size: 11px; padding: 2px 8px; }
#cameraTab QScrollArea, #cameraTab QScrollArea > QWidget > QWidget#cameraSets { background: transparent; border: none; }
)";

}  // namespace

CameraTab::CameraTab(srf_viz::qt::VizModel& model, const std::string& title, CameraTopics topics) : model_(model), topics_(std::move(topics)) {
  setObjectName("cameraTab");
  setAttribute(Qt::WA_StyledBackground);
  setStyleSheet(kStyle);
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  column->setSpacing(0);
  auto* bar = new QFrame(this);
  bar->setObjectName("cameraBar");
  auto* line = new QHBoxLayout(bar);
  line->setContentsMargins(12, 8, 12, 8);
  line->setSpacing(16);
  auto* name = new QLabel(QString::fromStdString(title), bar);
  name->setObjectName("cameraTitle");
  apps_ = new QLabel(bar);
  apps_->setObjectName("cameraApps");
  missing_ = new QLabel(bar);
  particles_ = srf_viz::qt::say(new QCheckBox(bar), "realsense-srf.realsense_camera.particles");
  srf_viz::qt::say(particles_, "realsense-srf.realsense_camera.draws_every_other_depth_pixel", "toolTip");
  particles_->setChecked(true);
  for (auto* part : std::initializer_list<QWidget*>{name, apps_, missing_, particles_}) line->addWidget(part);
  line->addStretch(1);
  column->addWidget(bar);

  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* sets = new QWidget();
  sets->setObjectName("cameraSets");
  column_ = new QVBoxLayout(sets);
  column_->setContentsMargins(0, 0, 0, 8);
  column_->setSpacing(6);
  nothing_ = new QLabel(sets);
  nothing_->setAlignment(Qt::AlignCenter);
  column_->addWidget(nothing_, 1);
  scroll->setWidget(sets);
  column->addWidget(scroll, 1);

  auto* fast = new QTimer(this);
  connect(fast, &QTimer::timeout, this, [this] { refresh(); });
  fast->start(50);
  auto* slow = new QTimer(this);
  connect(slow, &QTimer::timeout, this, [this] { tick(); });
  slow->start(1000);
  srf_viz::qt::on_language(this, [this] { tick(); });
}

void CameraTab::stop() {
  stopped_ = true;
  receive();
}

std::vector<std::string> CameraTab::shown() const {
  auto apps = model_.targets();
  if (apps.empty()) {  // no App is attached: the camera of this process
    apps = inbox_->senders();
    apps.resize(std::min<std::size_t>(apps.size(), 1));
    return apps;
  }
  const std::string reference = model_.focus_robot();
  std::sort(apps.begin(), apps.end());
  std::stable_partition(apps.begin(), apps.end(), [&](const auto& app) { return app == reference; });
  return apps;
}

void CameraTab::place_sets() {
  const auto apps = shown();
  std::vector<CameraSet*> next;
  for (const auto& app : apps) {
    const auto found = std::find_if(sets_.begin(), sets_.end(), [&](const auto* set) { return set->app() == app; });
    if (found != sets_.end()) {
      next.push_back(*found);
      continue;
    }
    auto* set = next.emplace_back(new CameraSet(app, topics_, this));
    connect(set, &CameraSet::changed, this, [this] { receive(), tick(); });
  }
  if (next == sets_) return;
  for (auto* set : sets_)
    if (std::find(next.begin(), next.end(), set) == next.end()) set->hide(), set->deleteLater();
  sets_ = std::move(next);
  for (std::size_t i = 0; i < sets_.size(); ++i) column_->insertWidget(static_cast<int>(i), sets_[i], 1);
  tick();
}

void CameraTab::receive() {
  const bool open = !stopped_ && isVisible();
  const auto wanted = [&](CameraStream stream) { return open && std::any_of(sets_.begin(), sets_.end(), [&](const auto* set) { return set->wants(stream); }); };
  const auto image = [&](const std::string& topic, CameraStream stream, auto&& take) {
    for (const auto* set : sets_) model_.reception().mute(topic, set->app(), !set->wants(stream));
    const auto found = images_.find(topic);
    if (wanted(stream) == (found != images_.end())) return;
    if (found != images_.end()) {
      found->second.cancel();
      images_.erase(found);
      return;
    }
    images_.emplace(topic, model_.node().subscribe<srf_engine::msgs::Image>(topic, take, srf_engine::QOS_SENSOR_DATA));
  };
  using srf_engine::msgs::Image;
  const auto sender = [] { return srf_engine::net::message_origin().name; };
  image(topics_.color, CameraStream::kColor, [inbox = inbox_, sender](const Image& picture) { inbox->color(sender(), picture); });
  image(topics_.depth, CameraStream::kDepth, [inbox = inbox_, sender](const Image& picture) { inbox->depth(sender(), picture, false); });
  image(topics_.process, CameraStream::kDepth, [inbox = inbox_, sender](const Image& picture) { inbox->depth(sender(), picture, true); });
  if (const bool on = wanted(CameraStream::kPoints); std::exchange(points_received_, on) != on) {  // not muted for an App: the 3D view draws them too
    points_.cancel();
    if (on) points_ = model_.node().subscribe<srf_engine::msgs::PointCloud2>(topics_.points, [inbox = inbox_, sender](const srf_engine::msgs::PointCloud2& cloud) { inbox->points(sender(), cloud); }, srf_engine::QOS_SENSOR_DATA);
  }
}

void CameraTab::refresh() {
  if (!stopped_) place_sets();
  receive();
  if (!isVisible()) return;
  for (auto* set : sets_) {
    auto news = inbox_->take(set->app());
    if (!set->wants(CameraStream::kPoints)) news.points.reset(), news.count[static_cast<std::size_t>(CameraStream::kPoints)] = 0;
    set->show_news(news, particles_->isChecked());
  }
}

void CameraTab::tick() {
  const auto senders = inbox_->senders();
  const auto label = [this](const std::string& app) { return app.empty() ? tr("realsense-srf.common.device") : QString::fromStdString(model_.app_label(app)); };
  QStringList apps, missing;
  for (auto* set : sets_) {
    set->show_name(label(set->app()));
    set->tick();
    apps << (set->app() == model_.focus_robot() ? "★ " : "") + label(set->app());
    if (std::find(senders.begin(), senders.end(), set->app()) == senders.end()) missing << label(set->app());
  }
  apps_->setText(apps.isEmpty() ? tr("realsense-srf.realsense_camera.the_targets_send_no_camera") : "→ " + apps.join(", "));
  missing_->setText(QString::fromStdString(srf_viz::i18n::text("realsense-srf.realsense_camera.no_camera", missing.join(", ").toStdString())));
  missing_->setVisible(!missing.isEmpty());
  nothing_->setText(tr("realsense-srf.realsense_camera.no_camera_messages"));
  nothing_->setVisible(sets_.empty());
}

}  // namespace realsense_srf::viz
