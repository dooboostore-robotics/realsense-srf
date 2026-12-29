#include "realsense_simulator_panel.hpp"

#include <QDialog>
#include <QFont>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>

#include "srf_simulator/scene/sim_ui_plugin.hpp"

namespace realsense_srf::simulator {

namespace {

constexpr int kImageWidth = 184;  // small enough for the right-hand column; "large view" opens a bigger window
constexpr int kImageHeight = 138;

QRgb depth_color(std::uint16_t millimeters) {
  if (millimeters == 0) {
    return qRgb(0, 0, 0);
  }
  const double t = std::clamp((static_cast<double>(millimeters) / 1000.0 - 0.2) / 2.8, 0.0, 1.0);
  const double clamp = std::clamp(t, 0.0, 1.0);
  const auto red = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * clamp - 3.0), 0.0, 1.0) * 255.0);
  const auto green = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * clamp - 2.0), 0.0, 1.0) * 255.0);
  const auto blue = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * clamp - 1.0), 0.0, 1.0) * 255.0);
  return qRgb(red, green, blue);
}

}  // namespace

RealSenseSimPanel::RealSenseSimPanel(SimulatedRealSenseHardware& camera, QWidget* parent)
    : QWidget(parent), camera_(camera) {
  setObjectName("camera-panel");
  setMinimumWidth(280);
  setMaximumWidth(360);
  setStyleSheet(
      "#camera-panel { background: #11161f; color: #dbe4f0; }"
      "QLabel { color: #b8c4d6; }"
      "QLabel#camera-image { background: #000; border: 1px solid #2a3648; }");

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->setSpacing(6);

  const std::string serial = camera.stats().serial;
  auto* title = new QLabel(QString::fromStdString("REALSENSE " + camera.model().product + (serial != "sim" ? " " + serial : "") + " (SIM)"), this);
  QFont title_font = title->font();
  title_font.setBold(true);
  title->setFont(title_font);
  layout->addWidget(title);

  stats_ = new QLabel("waiting", this);
  stats_->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(stats_);

  auto* color_title = new QLabel("color", this);
  color_title->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(color_title);
  color_ = new QLabel("no frames", this);
  color_->setObjectName("camera-image");
  color_->setFixedSize(kImageWidth, kImageHeight);
  color_->setAlignment(Qt::AlignCenter);
  color_->setScaledContents(true);
  layout->addWidget(color_);

  // Large view: redraw the latest image from grab() every 50 ms
  const auto open_big = [this](const QString& title, std::function<QImage()> grab) {
    auto* dialog = new QDialog(this, Qt::Window);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(title);
    dialog->resize(1024, 768);
    auto* dialog_layout = new QVBoxLayout(dialog);
    auto* image = new QLabel(dialog);
    image->setAlignment(Qt::AlignCenter);
    image->setMinimumSize(640, 480);
    image->setStyleSheet("background:#000;");
    dialog_layout->addWidget(image);
    auto* timer = new QTimer(dialog);
    timer->setInterval(50);
    connect(timer, &QTimer::timeout, dialog, [image, grab = std::move(grab)] {
      const QImage source = grab();
      if (!source.isNull()) {
        image->setPixmap(QPixmap::fromImage(source).scaled(image->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
      }
    });
    timer->start();
    dialog->show();
  };
  auto* big = new QPushButton(QString::fromStdString(camera.model().product + " large view"), this);
  layout->addWidget(big);
  connect(big, &QPushButton::clicked, this, [this, open_big] {
    open_big(QString::fromStdString(camera_.model().product + " camera (sim)"), [this]() -> QImage {
      if (const auto frame = camera_.snapshot_color()) {
        if (frame->encoding == "rgb8" && frame->width > 0 && frame->height > 0) {
          return QImage(reinterpret_cast<const uchar*>(frame->data.data()), static_cast<int>(frame->width),
                        static_cast<int>(frame->height), static_cast<int>(frame->step), QImage::Format_RGB888).copy();
        }
      }
      return {};
    });
  });

  auto* depth_title = new QLabel("depth  0.2 m (blue) → 3.0 m (red)", this);
  depth_title->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(depth_title);
  depth_ = new QLabel("no frames", this);
  depth_->setObjectName("camera-image");
  depth_->setFixedSize(kImageWidth, kImageHeight);
  depth_->setAlignment(Qt::AlignCenter);
  depth_->setScaledContents(true);
  layout->addWidget(depth_);

  layout->addStretch(1);

  timer_ = new QTimer(this);
  timer_->setInterval(100);
  connect(timer_, &QTimer::timeout, this, [this] { refresh(); });
  timer_->start();
  refresh();
}

void RealSenseSimPanel::refresh() {
  if (const auto frame = camera_.snapshot_color()) {
    if (frame->encoding == "rgb8" && frame->width > 0 && frame->height > 0) {
      const QImage image(reinterpret_cast<const uchar*>(frame->data.data()),
                         static_cast<int>(frame->width), static_cast<int>(frame->height),
                         static_cast<int>(frame->step), QImage::Format_RGB888);
      color_->setPixmap(QPixmap::fromImage(image.copy()));
    }
  }

  if (const auto frame = camera_.snapshot_depth()) {
    if (frame->encoding == "16UC1" && frame->width > 0 && frame->height > 0) {
      QImage image(static_cast<int>(frame->width), static_cast<int>(frame->height),
                   QImage::Format_RGB32);
      image.fill(Qt::black);
      for (std::uint32_t y = 0; y < frame->height; ++y) {
        auto* line = reinterpret_cast<QRgb*>(image.scanLine(static_cast<int>(y)));
        for (std::uint32_t x = 0; x < frame->width; ++x) {
          if ((x & 1u) != 0 || (y & 1u) != 0) {
            continue;  // 2x2 sample = one particle
          }
          const std::size_t offset =
              static_cast<std::size_t>(y) * frame->step + static_cast<std::size_t>(x) * 2;
          const std::uint16_t millimeters =
              static_cast<std::uint16_t>(frame->data[offset]) |
              static_cast<std::uint16_t>(frame->data[offset + 1] << 8);
          const QRgb color = depth_color(millimeters);
          line[x] = color;
        }
      }
      depth_->setPixmap(QPixmap::fromImage(image));
    }
  }

  const realsense_srf::RealSenseStats stats = camera_.stats();
  char text[160];
  std::snprintf(text, sizeof(text), "color %llu · depth %llu · age %.2fs / %.2fs",
                static_cast<unsigned long long>(stats.color_frames),
                static_cast<unsigned long long>(stats.depth_frames),
                stats.color_age, stats.depth_age);
  stats_->setText(QString::fromUtf8(text));
}

}  // namespace realsense_srf::simulator

namespace realsense_srf::simulator {

void RealSenseSimulatorUiPlugin::initialize(srf_simulator::SimWindowHost& host) {
  std::vector<SimulatedRealSenseHardware*> cameras;
  if (camera_ != nullptr) {
    cameras.push_back(camera_);
  } else if (auto* simulation = host.simulation()) {  // every simulated RealSense attached to the simulator
    for (auto* plugin : simulation->plugins()) {
      if (auto* camera = dynamic_cast<SimulatedRealSenseHardware*>(plugin)) cameras.push_back(camera);
    }
  }
  int index = 0;
  for (auto* camera : cameras) {
    // Tab title: product, plus the serial when the app named the unit (several cameras on one robot), else a running number
    const std::string serial = camera->stats().serial;
    const QString title = QString::fromStdString(camera->model().product) +
                          (serial != "sim" ? QString::fromStdString(" " + serial) : cameras.size() > 1 ? QStringLiteral(" %1").arg(++index) : QString());
    host.add_tab(new RealSenseSimPanel(*camera), title, false, camera->robot());  // shown when its robot is chosen
  }
}

}  // namespace realsense_srf::simulator
