#include "core/camera_inbox.hpp"

#include <utility>

namespace realsense_srf::viz {

namespace {

constexpr auto kProcessedIsNear = std::chrono::seconds(1);  // so long after a processed picture the raw ones are not wanted

int& count(CameraNews& news, CameraStream stream) { return news.count[static_cast<std::size_t>(stream)]; }

}  // namespace

void CameraInbox::color(const std::string& app, const srf_engine::msgs::Image& image) {
  const std::lock_guard<std::mutex> lock(mutex_);
  auto& news = cameras_[app].news;
  news.color = image;
  ++count(news, CameraStream::kColor);
}

void CameraInbox::depth(const std::string& app, const srf_engine::msgs::Image& image, bool aligned) {
  const std::lock_guard<std::mutex> lock(mutex_);
  auto& camera = cameras_[app];
  if (aligned) camera.aligned_at = Clock::now();
  else if (camera.aligned_at && Clock::now() - *camera.aligned_at < kProcessedIsNear) return;
  camera.news.depth = image;
  camera.news.aligned = aligned;
  ++count(camera.news, CameraStream::kDepth);
}

void CameraInbox::points(const std::string& app, const srf_engine::msgs::PointCloud2& cloud) {
  const std::lock_guard<std::mutex> lock(mutex_);
  auto& news = cameras_[app].news;
  news.points = cloud;
  ++count(news, CameraStream::kPoints);
}

CameraNews CameraInbox::take(const std::string& app) {
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto found = cameras_.find(app);
  return found == cameras_.end() ? CameraNews{} : std::exchange(found->second.news, {});
}

std::vector<std::string> CameraInbox::senders() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> out;
  for (const auto& [app, camera] : cameras_) out.push_back(app);
  return out;
}

}  // namespace realsense_srf::viz
