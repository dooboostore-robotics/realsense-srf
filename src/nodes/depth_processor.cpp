#include "realsense_srf/nodes/depth_processor.hpp"

#include <chrono>
#include <cmath>
#include <cstring>

#include "srf_engine/util/json.hpp"
#include "srf_engine/util/strings.hpp"

namespace realsense_srf {
namespace {

constexpr double kPi = 3.14159265358979323846;

CameraIntrinsics pinhole(int width, int height, double hfov_deg, double vfov_deg) {
  CameraIntrinsics k;
  k.width = width, k.height = height;
  k.fx = (width * 0.5) / std::tan(hfov_deg * kPi / 360.0);
  k.fy = vfov_deg > 0.0 ? (height * 0.5) / std::tan(vfov_deg * kPi / 360.0) : k.fx;
  k.cx = width * 0.5, k.cy = height * 0.5;
  return k;
}

std::vector<std::uint16_t> depth_mm_of(const srf_engine::msgs::Image& image) {
  const int w = static_cast<int>(image.width), h = static_cast<int>(image.height);
  const std::size_t step = image.step > 0 ? image.step : static_cast<std::size_t>(w) * 2;
  if (image.encoding != "16UC1" || w <= 0 || h <= 0 || image.data.size() < step * static_cast<std::size_t>(h)) return {};
  std::vector<std::uint16_t> mm(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const std::size_t at = static_cast<std::size_t>(y) * step + static_cast<std::size_t>(x) * 2;
      mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] =
          static_cast<std::uint16_t>(image.data[at] | (image.data[at + 1] << 8));
    }
  return mm;
}

double wall_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

DepthProcessorNode::DepthProcessorNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  const auto positive = [](const double& v) { return v > 0.0; };
  const auto fov = [](const double& v) { return v > 1.0 && v < 179.0; };
  color_topic_ = declare_parameter<std::string>("color_topic", "camera/color/image_raw");
  depth_topic_ = declare_parameter<std::string>("depth_topic", "camera/depth/image_rect_raw");
  output_topic_ = declare_parameter<std::string>("output_topic", "camera/depth/image_rect_raw/process");
  output_frame_ = declare_parameter<std::string>("output_frame", "camera_color_optical_frame_fitted");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  color_frame_ = declare_parameter<std::string>("color_frame", "camera_color_optical_frame");
  depth_frame_ = declare_parameter<std::string>("depth_frame", "camera_depth_optical_frame");
  color_hfov_ = declare_parameter<double>("color_hfov_deg", 70.36, fov);
  depth_hfov_ = declare_parameter<double>("depth_hfov_deg", 89.90, fov);
  depth_vfov_ = declare_parameter<double>("depth_vfov_deg", 58.63, fov);
  mask_on_ = declare_parameter<bool>("mask", true);
  range_on_ = declare_parameter<bool>("range_filter", true);
  max_range_m_ = declare_parameter<double>("max_range_m", 3.0, [](const double& v) { return v > 0.1; });
  floor_fit_on_ = declare_parameter<bool>("floor_fit", false);
  floor_z_ = declare_parameter<double>("floor_z", -0.01);
  body_on_ = declare_parameter<bool>("body_filter", false);
  body_box_ = declare_parameter<std::vector<double>>("body_box", std::vector<double>{},
                                                     [](const std::vector<double>& b) { return b.empty() || (b.size() == 3 && b[0] < b[1] && b[2] > 0.0); });
  fill_on_ = declare_parameter<bool>("fill_holes", true);
  fill_gap_ = declare_parameter<std::int64_t>("fill_max_gap_px", 4, [](const std::int64_t& v) { return v >= 0 && v <= 64; });
  fill_diff_m_ = declare_parameter<double>("fill_max_depth_diff_m", 0.03, [](const double& v) { return v > 0.0 && v < 1.0; });
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, positive);
  data_timeout_ = declare_parameter<double>("data_timeout", 2.0, positive);

  tf_listener_ = std::make_unique<srf_engine::TransformListener>(tf_buffer_, *this);
  tf_broadcaster_ = std::make_unique<srf_engine::TransformBroadcaster>(*this);
  color_subscription_ = subscribe<srf_engine::msgs::Image>(color_topic_, [this](const srf_engine::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = m;
  }, srf_engine::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf_engine::msgs::Image>(depth_topic_, [this](const srf_engine::msgs::Image& m) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      depth_ = m;
    }
    cv_.notify_one();
  }, srf_engine::QOS_SENSOR_DATA);
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
  worker_ = std::thread([this] { loop(); });
  logger().info("DepthProcessorNode: %s → %s (TF %s)", depth_topic_.c_str(), output_topic_.c_str(), output_frame_.c_str());
}

DepthProcessorNode::~DepthProcessorNode() {
  diagnostics_timer_.cancel();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void DepthProcessorNode::set_mask_provider(MaskProvider provider) {
  std::lock_guard<std::mutex> lock(mutex_);
  mask_provider_ = std::move(provider);
}

void DepthProcessorNode::loop() {
  double last = -1.0;
  while (true) {
    srf_engine::msgs::Image depth, color;
    MaskProvider mask_provider;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::milliseconds(200), [&] { return closing_ || (depth_ && color_ && depth_->header.stamp > last); });
      if (closing_) return;
      if (!depth_ || !color_ || depth_->header.stamp <= last) continue;
      depth = *depth_;
      color = *color_;  // only its size and the color camera's pose are used
      mask_provider = mask_provider_;
      last = depth.header.stamp;
    }
    const double stamp = depth.header.stamp;
    DepthInput input;
    input.depth_mm = depth_mm_of(depth);
    if (input.depth_mm.empty()) continue;
    input.depth = pinhole(static_cast<int>(depth.width), static_cast<int>(depth.height), depth_hfov_.value(), depth_vfov_.value());
    input.color = pinhole(static_cast<int>(color.width), static_cast<int>(color.height), color_hfov_.value(), 0.0);
    try {
      input.base_from_color = tf_buffer_.lookup_transform(base_frame_, color_frame_, stamp).transform;
      input.base_from_depth = tf_buffer_.lookup_transform(base_frame_, depth_frame_, stamp).transform;
    } catch (const std::exception&) {
      continue;  // no TF for that time yet
    }
    DepthProcessingOptions options;
    const bool mask_on = mask_on_.value(), range_on = range_on_.value(), fit_on = floor_fit_on_.value();
    const auto box = body_box_.value();
    const bool body_on = body_on_.value() && box.size() == 3;
    if (mask_on && mask_provider) {
      try {
        options.mask = mask_provider(tf_buffer_, stamp);
      } catch (const std::exception&) {
        continue;  // the provider needs TF that is not there yet
      }
    }
    options.max_range_m = range_on ? max_range_m_.value() : 0.0;
    options.floor_fit = fit_on;
    options.floor_z = floor_z_.value();
    if (body_on) options.body = {box[0], box[1], box[2]};
    options.fill = {fill_on_.value(), static_cast<int>(fill_gap_.value()), fill_diff_m_.value() * 1000.0};
    const auto out = process_depth(std::move(input), options);
    if (!out) continue;

    srf_engine::msgs::Image image;
    image.header.stamp = stamp;
    image.header.frame_id = output_frame_;
    image.width = static_cast<std::uint32_t>(out->width), image.height = static_cast<std::uint32_t>(out->height);
    image.encoding = "16UC1";
    image.step = image.width * 2;
    image.data.resize(out->mm.size() * 2);
    std::memcpy(image.data.data(), out->mm.data(), image.data.size());
    srf_engine::msgs::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = base_frame_;
    tf.child_frame_id = output_frame_;
    tf.transform = out->base_from_color;
    tf_broadcaster_->send_transform(tf);  // before the image: consumers look up the TF at the image's time
    publish<srf_engine::msgs::Image>(output_topic_, image, srf_engine::QOS_SENSOR_DATA);

    srf_engine::Json pose = srf_engine::Json::object();
    pose["stamp"] = stamp;
    pose["frame"] = output_frame_;
    srf_engine::Json steps = srf_engine::Json::object();
    steps["mask"] = mask_on;
    steps["range_filter"] = range_on;
    steps["floor_fit"] = fit_on;
    steps["body_filter"] = body_on;
    steps["fill_holes"] = options.fill.enabled;
    pose["steps"] = std::move(steps);
    pose["floor_fit"] = fit_on;
    pose["fitted"] = out->fitted;
    pose["angle_deg"] = std::round(out->angle_deg * 100.0) / 100.0;
    pose["dz_cm"] = std::round(out->dz_m * 1000.0) / 10.0;
    pose["fill"] = options.fill.enabled;
    pose["filled"] = static_cast<double>(out->filled);
    const auto& t = out->base_from_color.translation;
    const auto& q = out->base_from_color.rotation;
    srf_engine::Json bfc = srf_engine::Json::object();
    bfc["t"] = srf_engine::Json::array();
    for (const double v : {t.x, t.y, t.z}) bfc["t"].push(v);
    bfc["q"] = srf_engine::Json::array();
    for (const double v : {q.x, q.y, q.z, q.w}) bfc["q"].push(v);
    pose["base_from_camera"] = std::move(bfc);
    publish<srf_engine::msgs::String>(output_topic_ + "/pose", srf_engine::msgs::String{pose.dump()});

    std::lock_guard<std::mutex> lock(mutex_);
    ++processed_;
    last_stamp_ = stamp;
    last_wall_ = wall_seconds();
    last_fitted_ = out->fitted;
    last_angle_deg_ = out->angle_deg;
    last_dz_m_ = out->dz_m;
  }
}

void DepthProcessorNode::publish_diagnostics() {
  srf_engine::msgs::DiagnosticStatus status;
  status.name = "RealSense depth processing";
  status.hardware_id = name();
  std::size_t processed = 0;
  double age = -1.0;
  bool fitted = false;
  double angle = 0.0, dz = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    processed = processed_;
    if (last_wall_ >= 0.0) age = wall_seconds() - last_wall_;
    fitted = last_fitted_, angle = last_angle_deg_, dz = last_dz_m_;
  }
  if (age < 0.0) {
    status.level = 1;
    status.message = "no processed frame yet";
  } else if (age > data_timeout_.value()) {
    status.level = 1;
    status.message = "processed depth is stale";
  } else {
    status.level = 0;
    status.message = "ok";
  }
  const auto add = [&](std::string key, std::string value) { status.values.push_back(srf_engine::msgs::KeyValue{std::move(key), std::move(value)}); };
  add("frames", std::to_string(processed));
  add("frame_age", age < 0.0 ? "-" : srf_engine::strings::fixed(age));
  add("floor_fit", floor_fit_on_.value() ? (fitted ? "fitted" : "not fitted") : "off");
  add("floor_angle_deg", srf_engine::strings::fixed(angle));
  add("floor_dz_cm", srf_engine::strings::fixed(dz * 100.0));
  add("fill_holes", fill_on_.value() ? "on" : "off");
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(std::move(status));
  publish("diagnostics", std::move(array));
}

}  // namespace realsense_srf
