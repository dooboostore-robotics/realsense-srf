#include "realsense_srf/nodes/realsense_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

#include "realsense_srf/depth_processing.hpp"
#include "realsense_srf/frame_encode.hpp"
#include "realsense_srf/point_cloud.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "realsense_srf/devices/sensor/realsense_sensor.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/device/device_manager.hpp"

namespace realsense_srf {

namespace {

bool positive(double value) { return value > 0.0; }
bool fov(double value) { return value > 1.0 && value < 179.0; }

// Color Image (jpeg, rgb8 or bgr8) → RGB8, stride width * 3. Empty when it can't be read.
std::vector<std::uint8_t> rgb_of(const srf_engine::msgs::Image& image, int& width, int& height) {
  if (image.encoding == "jpeg") return decode_jpeg_rgb(image.data.data(), image.data.size(), width, height);
  if (image.encoding != "rgb8" && image.encoding != "bgr8") return {};
  width = static_cast<int>(image.width), height = static_cast<int>(image.height);
  const std::size_t row = static_cast<std::size_t>(width) * 3, step = image.step > 0 ? image.step : row;
  if (width <= 0 || height <= 0 || step < row || image.data.size() < step * static_cast<std::size_t>(height)) return {};
  std::vector<std::uint8_t> rgb(row * static_cast<std::size_t>(height));
  const bool bgr = image.encoding == "bgr8";
  for (int y = 0; y < height; ++y)
    for (std::size_t x = 0; x < row; x += 3) {
      const std::uint8_t* s = image.data.data() + static_cast<std::size_t>(y) * step + x;
      std::uint8_t* d = rgb.data() + static_cast<std::size_t>(y) * row + x;
      d[0] = bgr ? s[2] : s[0], d[1] = s[1], d[2] = bgr ? s[0] : s[2];
    }
  return rgb;
}

// ROS image_transport: camera_info sits next to the image topic
std::string info_topic(const std::string& image_topic) {
  const auto slash = image_topic.rfind('/');
  return (slash == std::string::npos ? std::string() : image_topic.substr(0, slash + 1)) + "camera_info";
}

srf_engine::msgs::CameraInfo camera_info(const srf_engine::msgs::Image& image, const CameraIntrinsics& k, const LensDistortion& distortion) {
  srf_engine::msgs::CameraInfo info;
  info.header = image.header, info.height = image.height, info.width = image.width;
  // librealsense "Inverse Brown Conrady" maps the other way round: with non-zero coefficients it must not be read as plumb_bob
  const bool inverse = distortion.model == "Inverse Brown Conrady" && std::any_of(std::begin(distortion.coeffs), std::end(distortion.coeffs), [](double c) { return c != 0.0; });
  info.distortion_model = inverse ? "inverse_brown_conrady" : "plumb_bob";
  info.d.assign(std::begin(distortion.coeffs), std::end(distortion.coeffs));
  info.k = {k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {k.fx, 0, k.cx, 0, 0, k.fy, k.cy, 0, 0, 0, 1, 0};
  return info;
}

}  // namespace

RealSenseNode::RealSenseNode(srf_engine::Context& context, std::unique_ptr<RealSenseBaseHardware> camera, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters)
    : RealSenseNode(context, *camera, std::move(name), std::move(parameters)) {
  owned_ = std::move(camera);
}

RealSenseNode::RealSenseNode(srf_engine::Context& context, RealSenseBaseHardware& camera, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters)
    : LifecycleNode(context, std::move(name), std::move(parameters)), camera_(camera) {
  // 토픽 · 프레임은 켤 때 센서와 구독에 박혀 읽기 전용 (ROS 2 read_only). pointcloud_topic 은 발행 때마다 읽어 그대로 둔다
  const srf_engine::msgs::rcl_interfaces::ParameterDescriptor read_only{.read_only = true};
  // camera_name (ROS realsense2_camera): 카메라 여럿을 한 로봇에 달 때 토픽 · 프레임 기본값의 앞머리 — 하나하나 적으면 그것이 이긴다
  const std::string camera_name = declare_parameter<std::string>("camera_name", "camera", read_only);
  const std::string color_topic = declare_parameter<std::string>("color_topic", camera_name + "/color/image_raw", read_only);
  const std::string depth_topic = declare_parameter<std::string>("depth_topic", camera_name + "/depth/image_rect_raw", read_only);
  color_frame_ = declare_parameter<std::string>("color_frame", camera_name + "_color_optical_frame", read_only);
  depth_frame_ = declare_parameter<std::string>("depth_frame", camera_name + "_depth_optical_frame", read_only);
  const std::string diagnostics_topic = declare_parameter<std::string>("diagnostics_topic", "diagnostics", read_only);
  // 바꾸면 센서를 그 주기로 다시 등록 (RealSenseSensor 는 start/stop 이 없어 카메라는 그대로 돈다)
  period_ = declare_parameter<double>("period", 1.0 / 30.0, positive, [this](const double& value) {
    if (!this->context().devices().remove(this->name())) return;  // not configured: on_configure takes the new value
    if (!this->context().devices().add(*sensor_, this->name(), value)) {
      logger().warn("RealSenseNode: could not re-register sensor '%s'", this->name().c_str());
    }
  });
  auto depth_period = declare_parameter<double>("depth_period", 0.2, positive);
  color_on_ = declare_parameter<bool>("enable_color", true);
  depth_on_ = declare_parameter<bool>("enable_depth", true);
  pointcloud_on_ = declare_parameter<bool>("pointcloud", false);
  pointcloud_topic_ = declare_parameter<std::string>("pointcloud_topic", camera_name + "/depth/color/points");
  pointcloud_period_ = declare_parameter<double>("pointcloud_period", 0.0, [](double value) { return value >= 0.0; });
  allow_no_texture_points_ = declare_parameter<bool>("pointcloud.allow_no_texture_points", false);  // ROS realsense2_camera: the whole depth field of view, rgb 0 beyond the color image
  mask_shadow_ = declare_parameter<double>("mask_shadow", 0.0, [](double value) { return value >= 0.0 && value <= 0.5; });
  color_hfov_ = declare_parameter<double>("color_hfov_deg", 70.36, fov);
  depth_hfov_ = declare_parameter<double>("depth_hfov_deg", 89.90, fov);
  depth_vfov_ = declare_parameter<double>("depth_vfov_deg", 58.63, fov);

  // The point cloud reads this node's own image topics, so it sees exactly what every other consumer sees.
  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  const std::string color_info = info_topic(color_topic), depth_info = info_topic(depth_topic);
  switch_topic(color_info, {.parameter = "enable_color_info", .warning = "위치를 영상으로 재는 노드 (visual_odometry) 가 멎는다"});
  if (depth_info != color_info) switch_topic(depth_info, {.parameter = "enable_depth_info"});
  color_subscription_ = subscribe<srf_engine::msgs::Image>(color_topic, [this, color_info](const srf_engine::msgs::Image& m) {
    const auto unit = camera_.calibration();
    const int width = static_cast<int>(m.width), height = static_cast<int>(m.height);
    publish(color_info, camera_info(m, unit ? scaled(unit->color, width, height) : pinhole(width, height, color_hfov_.value(), 0.0), unit ? unit->color_distortion : LensDistortion{}), srf_engine::QOS_SENSOR_DATA);
    if (!pointcloud_on_.value()) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      colors_.push_back(m);
      if (colors_.size() > 8) colors_.pop_front();
      fresh_ = true;
    }
    cv_.notify_one();
  }, srf_engine::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf_engine::msgs::Image>(depth_topic, [this, depth_info](const srf_engine::msgs::Image& m) {
    const auto unit = camera_.calibration();
    const int width = static_cast<int>(m.width), height = static_cast<int>(m.height);
    publish(depth_info, camera_info(m, unit ? scaled(unit->depth, width, height) : pinhole(width, height, depth_hfov_.value(), depth_vfov_.value()), unit ? unit->depth_distortion : LensDistortion{}), srf_engine::QOS_SENSOR_DATA);
    if (!pointcloud_on_.value()) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      depth_ = m;
      fresh_ = true;
    }
    cv_.notify_one();
  }, srf_engine::QOS_SENSOR_DATA);
  worker_ = std::thread([this] { point_cloud_loop(); });

  // 센서는 Context 로 바로 발행한다: 위 구독과 같은 이름이 되게 이름 바꾸기 (remappings) 를 여기서 푼다
  sensor_ = std::make_unique<RealSenseSensor>(context, camera_, resolve_name(color_topic), resolve_name(depth_topic), color_frame_, depth_frame_,
                                              resolve_name(diagnostics_topic), depth_period.value(), this->name());
  sensor_->set_switches(color_on_, depth_on_, pointcloud_on_);
  sensor_->set_depth_period(std::move(depth_period));
  switch_topic(color_topic, {.parameter = "enable_color"});  // the sensor publishes under this node's name
  switch_topic(depth_topic, {.parameter = "enable_depth"});
  create_wall_timer(0.1, [this] {
    const bool there = streaming();
    follow_device(there, there ? "frames come" : trouble());
  });
  autostart();
}

RealSenseNode::CallbackReturn RealSenseNode::on_configure(const State&) {
  camera_.start();
  if (!context().devices().add(*sensor_, name(), period_.value())) {
    logger().warn("RealSenseNode: could not register sensor '%s' (name taken?)", name().c_str());
  }
  return CallbackReturn::SUCCESS;
}

RealSenseNode::CallbackReturn RealSenseNode::on_activate(const State&) {
  if (streaming()) return CallbackReturn::SUCCESS;
  set_reason(trouble());
  return CallbackReturn::FAILURE;  // the timer activates it when the camera comes
}

RealSenseNode::CallbackReturn RealSenseNode::on_cleanup(const State&) {
  context().devices().remove(name());
  camera_.stop();
  return CallbackReturn::SUCCESS;
}

bool RealSenseNode::streaming() const {
  const RealSenseState state = camera_.stats().state;
  return state == RealSenseState::Unknown ? camera_.is_connected() : state == RealSenseState::Streaming;
}

std::string RealSenseNode::trouble() const {
  const std::string why = camera_.stats().trouble;
  return why.empty() ? "waiting for the first frame" : why;
}

RealSenseNode::~RealSenseNode() {
  shutdown();  // 구독 · 타이머 콜백이 아래에서 지우는 멤버를 더 만지지 못하게 (Node::~Node 는 멤버가 사라진 뒤에야 끊는다). 카메라는 on_cleanup 이 닫는다
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void RealSenseNode::set_mask_provider(MaskProvider provider) {
  std::lock_guard<std::mutex> lock(mutex_);
  mask_provider_ = std::move(provider);
}

void RealSenseNode::point_cloud_loop() {
  double last = -1.0;
  while (true) {
    srf_engine::msgs::Image depth, color;
    MaskProvider mask_provider;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::milliseconds(200), [&] { return closing_ || fresh_; });
      if (closing_) return;
      fresh_ = false;
      if (depth_ && depth_->header.stamp < last - 5.0) last = -1.0;  // the clock went back (simulator reset, bag loop): start over
      if (!depth_ || colors_.empty() || depth_->header.stamp <= last) continue;
      if (depth_->header.stamp < last + pointcloud_period_.value()) continue;  // 구름은 덜 자주 (한 장 해상도는 그대로) — 와이파이로 보낼 양을 줄인다
      // The color frame captured with this depth frame: nearest stamp. Pairing with "the latest color" mixed frames
      // from different moments while the arm moved — the gripper's color landed on the floor behind it.
      const double stamp = depth_->header.stamp;
      const auto nearest = std::min_element(colors_.begin(), colors_.end(), [stamp](const auto& a, const auto& b) {
        return std::abs(a.header.stamp - stamp) < std::abs(b.header.stamp - stamp);
      });
      constexpr double kSyncSlop = 0.02;  // s — under half a frame at 30 fps
      if (std::abs(nearest->header.stamp - stamp) > kSyncSlop) {
        if (colors_.back().header.stamp > stamp + kSyncSlop) depth_.reset();  // its color is gone: no match will come
        continue;
      }
      depth = std::move(*depth_);
      color = *nearest;
      depth_.reset();
      mask_provider = mask_provider_;
      last = depth.header.stamp;
    }
    const std::string topic = pointcloud_topic_.value();
    if (!pointcloud_on_.value() || topic.empty()) continue;
    const auto depth_mm = depth_mm_of(depth);
    int color_width = 0, color_height = 0;
    const auto rgb = rgb_of(color, color_width, color_height);
    if (depth_mm.empty() || rgb.empty()) continue;
    CameraExtrinsics color_from_depth;
    try {
      color_from_depth = extrinsics_of(tf_buffer_.lookup_transform(color_frame_, depth_frame_, depth.header.stamp).transform);
    } catch (const std::exception&) {
      continue;  // no TF for that time yet
    }
    std::vector<Polygon> color_mask;
    if (mask_provider) {
      try {
        color_mask = mask_provider(tf_buffer_, depth.header.stamp);
      } catch (const std::exception&) {
        continue;  // the provider needs TF that is not there yet
      }
    }
    const int depth_width = static_cast<int>(depth.width), depth_height = static_cast<int>(depth.height);
    CameraIntrinsics depth_lens = pinhole(depth_width, depth_height, depth_hfov_.value(), depth_vfov_.value());
    CameraIntrinsics color_lens = pinhole(color_width, color_height, color_hfov_.value(), 0.0);
    if (const auto unit = camera_.calibration()) {  // a real unit knows its own lenses and how they sit to each other
      depth_lens = scaled(unit->depth, depth_width, depth_height);
      color_lens = scaled(unit->color, color_width, color_height);
      color_from_depth = unit->color_from_depth;
    }
    auto cloud = make_point_cloud(depth_mm, depth_lens, rgb, color_lens, color_from_depth, color_mask, mask_shadow_.value(), allow_no_texture_points_.value());
    cloud.header = srf_engine::msgs::Header{depth.header.stamp, depth_frame_};
    publish<srf_engine::msgs::PointCloud2>(topic, std::move(cloud), srf_engine::QOS_SENSOR_DATA);
  }
}

}  // namespace realsense_srf
