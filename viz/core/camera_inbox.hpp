#pragma once
// 여러 App 의 카메라에서 온 최신 장을 화면이 가져갈 때까지 쥔다 (Qt 의 "RealSense 카메라" 탭)
#include <array>
#include <chrono>
#include <cstddef>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace realsense_srf::viz {

enum class CameraStream : std::size_t { kColor, kDepth, kPoints };
inline constexpr std::size_t kCameraStreams = 3;

// What came from one App since the last look. The newest picture of each kind
struct CameraNews {
  std::optional<srf_engine::msgs::Image> color, depth;
  bool aligned = false;  // depth is the processed one, aligned to the color
  std::optional<srf_engine::msgs::PointCloud2> points;
  std::array<int, kCameraStreams> count{};
};

class CameraInbox {
 public:
  // Inside a subscription. app = who sent it
  void color(const std::string& app, const srf_engine::msgs::Image& image);
  void depth(const std::string& app, const srf_engine::msgs::Image& image, bool aligned);  // while processed depth arrives the raw one is dropped
  void points(const std::string& app, const srf_engine::msgs::PointCloud2& cloud);

  [[nodiscard]] CameraNews take(const std::string& app);
  [[nodiscard]] std::vector<std::string> senders() const;  // the Apps that ever sent something, by name

 private:
  using Clock = std::chrono::steady_clock;
  struct Camera {
    CameraNews news;
    std::optional<Clock::time_point> aligned_at;
  };
  mutable std::mutex mutex_;
  std::map<std::string, Camera> cameras_;  // mutex_
};

}  // namespace realsense_srf::viz
