#include "camera_set.hpp"

#include <QCheckBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QPushButton>
#include <QSettings>
#include <QVBoxLayout>

#include <algorithm>
#include <utility>

#include "camera_pane.hpp"
#include "orbit_cloud_view.hpp"
#include "picture_view.hpp"
#include "srf_viz/qt/picture.hpp"
#include "srf_viz/qt/translator.hpp"

namespace realsense_srf::viz {

namespace {

using srf_viz::i18n::tr_later;
using srf_viz::qt::on_language;
using srf_viz::qt::say;

constexpr std::array<const char*, kCameraStreams> kNames{tr_later("realsense-srf.realsense_camera.color"), tr_later("realsense-srf.realsense_camera.depth"), tr_later("realsense-srf.realsense_camera.point_cloud")};
constexpr std::array<const char*, kCameraStreams> kKeys{"color", "depth", "points"};
constexpr int kNarrowest = 300, kGap = 8;  // px, a pane
constexpr qint64 kStalled = 2500;          // ms

template <class... Args>
QString text(const char* key, const Args&... args) {
  return QString::fromStdString(srf_viz::i18n::text(key, args...));
}

QString size_of(const srf_engine::msgs::Image& image, std::size_t bytes) { return QString("%1×%2 · %3 KB").arg(image.width).arg(image.height).arg((bytes + 512) / 1024); }

void remember(const QString& key, const QString& value, bool off) {
  QSettings settings("srf", "viz");
  auto list = settings.value(key).toStringList();
  list.removeAll(value);
  if (off) list << value;
  settings.setValue(key, list);
}

}  // namespace

CameraSet::CameraSet(std::string app, const CameraTopics& topics, QWidget* parent) : QWidget(parent), app_(std::move(app)), topics_(topics) {
  const QSettings settings("srf", "viz");
  const QString name = QString::fromStdString(app_), streams_off = "realsense_camera/off." + name;
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  column->setSpacing(0);
  auto* head = new QHBoxLayout();
  head->setContentsMargins(12, 6, 12, 0);
  head->setSpacing(12);
  shown_ = new QCheckBox(this);
  shown_->setObjectName("cameraSetName");
  shown_->setChecked(!settings.value("realsense_camera/off").toStringList().contains(name));
  say(shown_, "realsense-srf.realsense_camera.show_the_camera_of_this", "toolTip");
  state_ = new QLabel(this);
  rates_ = new QLabel(this);
  head->addWidget(shown_);
  head->addWidget(state_);
  head->addWidget(rates_);
  head->addStretch(1);
  column->addLayout(head);

  grid_ = new QWidget(this);
  cells_ = new QGridLayout(grid_);
  cells_->setContentsMargins(kGap, kGap, kGap, kGap);
  cells_->setSpacing(kGap);
  const std::array<QWidget*, kCameraStreams> pictures{color_ = new PictureView(), depth_ = new PictureView(), cloud_ = new OrbitCloudView()};
  const std::array<std::string, kCameraStreams> names{topics_.color, topics_.depth + " · " + topics_.process, topics_.points};
  const auto off = settings.value(streams_off).toStringList();
  for (std::size_t i = 0; i < kCameraStreams; ++i) {
    auto* pane = panes_[i] = new CameraPane(kNames[i], pictures[i], grid_);
    pane->box().setChecked(!off.contains(kKeys[i]));
    on_language(pane, [pane, topic = names[i]] { pane->box().setToolTip(text("realsense-srf.realsense_camera.subscribe_off_not_received_from", topic)); });
    pane->show_info(QObject::tr("realsense-srf.realsense_camera.waiting"));
    connect(pane, &CameraPane::received, this, [this, streams_off, i](bool on) {
      remember(streams_off, kKeys[i], !on);
      emit changed();
    });
  }
  auto* home = say(new QPushButton(), "realsense-srf.realsense_camera.reset_view");
  say(home, "realsense-srf.realsense_camera.back_to_the_cameras_own", "toolTip");
  connect(home, &QPushButton::clicked, this, [this] { cloud_->go_home(); });
  pane(CameraStream::kPoints).add_tool(home);
  column->addWidget(grid_, 1);

  connect(shown_, &QCheckBox::toggled, this, [this, name](bool on) {
    remember("realsense_camera/off", name, !on);
    fold();
    emit changed();
  });
  on_language(this, [this] { write(), tick(); });
  fold();
  place();
}

bool CameraSet::on() const { return shown_->isChecked(); }
bool CameraSet::wants(CameraStream stream) const { return on() && pane(stream).box().isChecked(); }
void CameraSet::show_name(const QString& label) { shown_->setText(label); }

void CameraSet::write() {
  pane(CameraStream::kColor).show_legend(text("realsense-srf.realsense_camera.color_2", topics_.color));
  pane(CameraStream::kDepth).show_legend(aligned_ ? text("realsense-srf.realsense_camera.depth_0_2_m_blue_2", topics_.process) : text("realsense-srf.realsense_camera.depth_0_2_m_blue", topics_.depth));
  pane(CameraStream::kPoints).show_legend(text("realsense-srf.realsense_camera.left_drag_orbit_right_or", topics_.points));
}

void CameraSet::show_news(const CameraNews& news, bool every_other) {
  if (!on()) return;
  for (std::size_t i = 0; i < kCameraStreams; ++i) count_[i] += news.count[i];
  if (news.color || news.depth) picture_at_.start();
  const auto show = [&](CameraStream stream, PictureView& view, const srf_engine::msgs::Image& image, std::size_t bytes) {
    const QImage picture = srf_viz::qt::picture_of(image, every_other);
    if (!picture.isNull()) view.show_picture(picture);
    pane(stream).show_info(!picture.isNull() ? size_of(image, bytes) : image.encoding == "jpeg" ? QObject::tr("realsense-srf.realsense_camera.cannot_read_the_jpeg") : text("realsense-srf.realsense_camera.cannot_show", image.encoding));
  };
  if (news.color) show(CameraStream::kColor, *color_, *news.color, news.color->data.size());
  if (news.depth) {
    if (std::exchange(aligned_, news.aligned) != news.aligned) write();
    show(CameraStream::kDepth, *depth_, *news.depth, std::size_t{news.depth->width} * news.depth->height * 2);
  }
  if (news.points) {
    auto parts = srf_viz::core::decode_points(*news.points);
    auto points = parts ? std::move((*parts)[0]) : srf_viz::core::ColorPoints{};
    pane(CameraStream::kPoints).show_info(text("realsense-srf.realsense_camera.points_2", QLocale(QLocale::English).toString(static_cast<qulonglong>(points.count())).toStdString(), news.points->header.frame_id));
    cloud_->show_points(std::move(points));
  }
}

void CameraSet::tick() {
  const auto rate = [this](CameraStream stream) {
    const int count = std::exchange(count_[static_cast<std::size_t>(stream)], 0);
    return count > 0 ? std::to_string(count) + " fps" : std::string("-");
  };
  const auto color = rate(CameraStream::kColor), depth = rate(CameraStream::kDepth), points = rate(CameraStream::kPoints);
  rates_->setText(text("realsense-srf.realsense_camera.color_depth_points", color, depth, points));
  const auto [key, shade] = !on()                              ? std::pair{tr_later("realsense-srf.realsense_camera.hidden_not_received"), "#ffb36b"}
                            : !picture_at_.isValid()           ? std::pair{tr_later("realsense-srf.realsense_camera.no_camera_messages"), "#ffb36b"}
                            : picture_at_.elapsed() > kStalled ? std::pair{tr_later("realsense-srf.realsense_camera.stalled"), "#ff6b6b"}
                                                               : std::pair{tr_later("realsense-srf.realsense_camera.streaming"), "#54d18c"};
  state_->setText(QObject::tr(key));
  state_->setStyleSheet(QString("color: %1;").arg(shade));
}

void CameraSet::fold() {
  grid_->setVisible(on());
  rates_->setVisible(on());
  setMinimumHeight(on() ? 320 : 0);
  setSizePolicy(QSizePolicy::Preferred, on() ? QSizePolicy::Expanding : QSizePolicy::Maximum);
}

void CameraSet::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  place();
}

void CameraSet::place() {
  const int columns = std::clamp((width() - kGap) / (kNarrowest + kGap), 1, static_cast<int>(kCameraStreams));
  if (std::exchange(columns_, columns) == columns) return;
  for (int i = 0; i < static_cast<int>(kCameraStreams); ++i) {
    cells_->addWidget(panes_[static_cast<std::size_t>(i)], i / columns, i % columns);
    cells_->setColumnStretch(i, i < columns ? 1 : 0);
    cells_->setRowStretch(i, i * columns < static_cast<int>(kCameraStreams) ? 1 : 0);
  }
}

}  // namespace realsense_srf::viz
