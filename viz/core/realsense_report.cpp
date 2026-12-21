#include "core/realsense_report.hpp"

#include <exception>
#include <string>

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
  const auto stream = [&get](const char* fps, const char* age) { return get(fps) + " fps · 나이 " + get(age) + " s"; };
  lines.push_back({row("색") + stream("color_fps", "color_age"), Tone::Normal, true});
  lines.push_back({row("깊이") + stream("depth_fps", "depth_age"), Tone::Normal, true});
  lines.push_back({row("프레임") + "색 " + get("color_frames") + " · 깊이 " + get("depth_frames")});
  lines.push_back({row("장치") + "serial " + get("serial") + " · fw " + get("firmware"), Tone::Dim});
  lines.push_back({row("토픽") + get("color_topic") + " · " + get("depth_topic"), Tone::Dim});
  // 켜고 끄기는 웹 · Qt 패널에서 (RealSenseNode 파라미터 enable_color · enable_depth · pointcloud)
  lines.push_back({row("스트림") + "색 " + get("color_enabled") + " · 깊이 " + get("depth_enabled") + " · 점구름 " + get("pointcloud")});
  return lines;
}

}  // namespace realsense_srf::viz
