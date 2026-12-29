#include "live_points.hpp"

#include <QPainter>

#include <utility>

#include "srf_engine/net/message_origin.hpp"
#include "srf_viz/qt/app_overlays.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

namespace realsense_srf::viz {

void LivePoints::take(const srf_engine::msgs::PointCloud2& cloud) {
  const std::lock_guard<std::mutex> lock(mutex_);
  fresh_[srf_engine::net::message_origin().name] = cloud;
}

void LivePoints::read_new() {
  std::map<std::string, srf_engine::msgs::PointCloud2> fresh;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    fresh.swap(fresh_);
  }
  for (const auto& [app, cloud] : fresh) {
    auto parts = srf_viz::core::decode_points(cloud);
    clouds_[app] = {parts ? std::move((*parts)[0]) : srf_viz::core::ColorPoints{}, cloud.header.frame_id};
  }
  if (!fresh.empty()) canvas_.refresh();
}

void LivePoints::paint(srf_viz::qt::VizHost& host, QPainter& painter, const QMatrix4x4& map_to_clip) {
  if (!host.scene().enabled(kSwitch)) return;
  read_new();
  const auto* overlays = host.app_overlays();
  std::vector<std::string> names;
  std::vector<const srf_viz::core::ColorPoints*> clouds;
  std::vector<QMatrix4x4> to_clip;
  for (const auto& app : host.model().drawn_apps()) {
    const auto found = clouds_.find(app);
    if (found == clouds_.end() || found->second.points.count() == 0 || (overlays != nullptr && !overlays->draws(app, srf_viz::qt::AppOverlays::kPoints))) continue;
    const auto matrix = srf_viz::qt::frame_to_clip(host.model(), map_to_clip, app, found->second.frame);
    if (!matrix) continue;
    names.push_back(app), clouds.push_back(&found->second.points), to_clip.push_back(*matrix);
  }
  if (clouds.empty()) return;
  const double scale = host.scene().point_scale();
  if (std::exchange(painted_, names) != names || std::exchange(scale_, scale) != scale) canvas_.refresh();
  canvas_.paint(painter, to_clip, [&](const auto& screens, auto& canvas, bool) {
    for (std::size_t i = 0; i < clouds.size(); ++i) srf_viz::core::draw_points(*clouds[i], screens[i], canvas, {14.0F, 1.5F, 4.0F}, scale);  // sizes as in the web
    return false;
  });
}

}  // namespace realsense_srf::viz
