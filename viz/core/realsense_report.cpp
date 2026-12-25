#include "core/realsense_report.hpp"

#include <exception>
#include <string>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/core/models/diagnostics/diagnostics_row.hpp"

namespace realsense_srf::viz {

using srf_viz::core::Tone;

namespace {
std::string row(const std::string& label) {
  std::string out = label;
  // 한글 한 자 = 두 칸 (UTF-8 3바이트) — 칸 맞춤
  int width = 0;
  for (std::size_t i = 0; i < label.size(); ++i) {
    const auto c = static_cast<unsigned char>(label[i]);
    if ((c & 0xC0) == 0x80) continue;
    width += c >= 0xE0 ? 2 : 1;
  }
  for (; width < 13; ++width) out += ' ';
  return out;
}
}  // namespace

srf_viz::core::Lines RealSenseReport::lines() const {
  const auto& status = status_;
  srf_viz::core::Lines lines;
  lines.push_back({status.name + "  " + (status.message.empty() ? std::string("-") : status.message),
                   srf_viz::core::DiagnosticsRow::level_tone(status.level), true});
  lines.push_back({""});
  const auto get = [&status](const char* key) { return srf_viz::core::DeviceStatus::value(status, key); };
  const auto stream = [&get](const char* fps, const char* age) { return srf_viz::i18n::text("realsense-srf.common.fps_age_s", get(fps).c_str(), get(age).c_str()); };
  lines.push_back({row(srf_viz::tr("realsense-srf.common.color")) + stream("color_fps", "color_age"), Tone::Normal, true});
  lines.push_back({row(srf_viz::tr("realsense-srf.common.depth")) + stream("depth_fps", "depth_age"), Tone::Normal, true});
  lines.push_back({row(srf_viz::tr("realsense-srf.common.frames")) + srf_viz::i18n::text("realsense-srf.common.color_depth", get("color_frames").c_str(), get("depth_frames").c_str())});
  lines.push_back({row(srf_viz::tr("realsense-srf.common.device")) + "serial " + get("serial") + " · fw " + get("firmware"), Tone::Dim});
  lines.push_back({row(srf_viz::tr("realsense-srf.common.topics")) + get("color_topic") + " · " + get("depth_topic"), Tone::Dim});
  // 켜고 끄기는 웹 · Qt 패널에서 (RealSenseNode 파라미터 enable_color · enable_depth · pointcloud)
  lines.push_back({row(srf_viz::tr("realsense-srf.common.streams")) + srf_viz::i18n::text("realsense-srf.realsense_report.color_depth_point_cloud", srf_viz::tr(get("color_enabled").c_str()), srf_viz::tr(get("depth_enabled").c_str()), srf_viz::tr(get("pointcloud").c_str()))});
  return lines;
}

}  // namespace realsense_srf::viz
