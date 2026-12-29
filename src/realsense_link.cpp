#include "realsense_link.hpp"

#include <librealsense2/rs.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <numbers>
#include <utility>

#include "realsense_srf/frame_encode.hpp"

namespace realsense_srf {

namespace {

std::string camera_info(const rs2::device& device, rs2_camera_info info) {
  try {
    return device.supports(info) ? std::string(device.get_info(info)) : std::string{};
  } catch (...) {
    return {};
  }
}

// Frame capture time (system time, s). librealsense's system-synced time (global time) if given, else receive time.
double frame_seconds(const rs2::frame& frame, double arrived) {
  if (frame.get_frame_timestamp_domain() == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME) return frame.get_timestamp() / 1000.0;
  return arrived;
}

std::optional<RealSenseImage> make_color_image(const rs2::frame& stored, int decimation,
                                               const std::string& encoding, int quality) {
  if (!stored) {
    return std::nullopt;
  }
  const rs2::video_frame frame(stored);
  const int width = frame.get_width();
  const int height = frame.get_height();
  const int stride = frame.get_stride_in_bytes();
  const auto format = frame.get_profile().as<rs2::video_stream_profile>().format();
  if (format != RS2_FORMAT_RGB8 && format != RS2_FORMAT_BGR8) {
    return std::nullopt;
  }
  const auto* bytes = static_cast<const std::uint8_t*>(frame.get_data());
  const int factor = std::max(1, decimation);
  const int output_width = width / factor;
  const int output_height = height / factor;
  if (output_width <= 0 || output_height <= 0) {
    return std::nullopt;
  }
  const bool bgr = format == RS2_FORMAT_BGR8;
  if (encoding == "rgb8") {
    RealSenseImage image;
    image.width = static_cast<std::uint32_t>(output_width);
    image.height = static_cast<std::uint32_t>(output_height);
    image.encoding = "rgb8";
    image.step = image.width * 3;
    image.data.resize(static_cast<std::size_t>(image.step) * image.height);
    decimate_rgb(bytes, width, height, stride, factor, bgr, image.data.data());
    return image;
  }
  std::vector<std::uint8_t> jpeg;
  if (factor == 1 && !bgr) {
    jpeg = encode_jpeg_rgb(bytes, width, height, stride, quality);  // no decimation needed: encode directly without a copy
  } else {
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(output_width) * static_cast<std::size_t>(output_height) * 3);
    decimate_rgb(bytes, width, height, stride, factor, bgr, rgb.data());
    jpeg = encode_jpeg_rgb(rgb.data(), output_width, output_height, output_width * 3, quality);
  }
  if (jpeg.empty()) {
    return std::nullopt;
  }
  RealSenseImage image;
  image.width = static_cast<std::uint32_t>(output_width);
  image.height = static_cast<std::uint32_t>(output_height);
  image.encoding = "jpeg";
  image.step = 0;
  image.data = std::move(jpeg);
  return image;
}

std::optional<RealSenseImage> make_depth_image(const rs2::frame& stored, int decimation) {
  if (!stored) {
    return std::nullopt;
  }
  const rs2::depth_frame frame(stored);
  const auto format = frame.get_profile().as<rs2::video_stream_profile>().format();
  if (format != RS2_FORMAT_Z16) {
    return std::nullopt;
  }
  const int width = frame.get_width();
  const int height = frame.get_height();
  const int stride = frame.get_stride_in_bytes();
  const auto* bytes = static_cast<const std::uint8_t*>(frame.get_data());
  const int factor = std::max(1, decimation);
  const int output_width = width / factor;
  const int output_height = height / factor;
  if (output_width <= 0 || output_height <= 0) {
    return std::nullopt;
  }
  const std::size_t output_row_bytes = static_cast<std::size_t>(output_width) * 2;
  RealSenseImage image;
  image.width = static_cast<std::uint32_t>(output_width);
  image.height = static_cast<std::uint32_t>(output_height);
  image.encoding = "16UC1";
  image.step = static_cast<std::uint32_t>(output_row_bytes);
  image.data.resize(output_row_bytes * static_cast<std::size_t>(output_height));
  decimate_z16(bytes, width, height, stride, factor, image.data.data());
  return image;
}

CameraIntrinsics pinhole_of(const rs2_intrinsics& k) { return {k.width, k.height, k.fx, k.fy, k.ppx, k.ppy}; }

LensDistortion distortion_of(const rs2_intrinsics& k) {
  LensDistortion distortion{rs2_distortion_to_string(k.model)};
  std::copy(std::begin(k.coeffs), std::end(k.coeffs), std::begin(distortion.coeffs));
  return distortion;
}

RealSenseLens lens_of(const rs2::pipeline_profile& profile, const RealSenseHardware::Options& options) {
  const auto degrees = [](int pixels, float focal) { return 2.0 * std::atan(pixels / 2.0 / focal) * 180.0 / std::numbers::pi; };
  const auto intrinsics = [&profile](rs2_stream stream) { return profile.get_stream(stream).as<rs2::video_stream_profile>().get_intrinsics(); };
  RealSenseLens lens;
  if (options.enable_color) {
    const auto k = intrinsics(RS2_STREAM_COLOR);
    lens.fov.color_h = degrees(k.width, k.fx);
  }
  if (options.enable_depth) {
    const auto k = intrinsics(RS2_STREAM_DEPTH);
    lens.fov.depth_h = degrees(k.width, k.fx), lens.fov.depth_v = degrees(k.height, k.fy);
  }
  if (options.enable_color && options.enable_depth) {
    const auto depth = intrinsics(RS2_STREAM_DEPTH), color = intrinsics(RS2_STREAM_COLOR);
    CameraCalibration calibration{pinhole_of(depth), pinhole_of(color), {}};
    const auto e = profile.get_stream(RS2_STREAM_DEPTH).get_extrinsics_to(profile.get_stream(RS2_STREAM_COLOR));  // rotation is column-major
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) calibration.color_from_depth.r[row * 3 + column] = e.rotation[column * 3 + row];
      calibration.color_from_depth.t[row] = e.translation[row];
    }
    calibration.depth_distortion = distortion_of(depth), calibration.color_distortion = distortion_of(color);
    lens.calibration = calibration;
  }
  return lens;
}

class Librealsense final : public RealSenseLink {
 public:
  explicit Librealsense(RealSenseHardware::Options options) : options_(std::move(options)) {
    context_.set_devices_changed_callback([changed = changed_](rs2::event_information&) { *changed = true; });
  }
  ~Librealsense() override {
    if (!pipeline_) return;
    try {
      pipeline_->stop();
    } catch (const rs2::error&) {  // it was unplugged
    }
  }

  // Reading a serial opens the camera and talks to it, also to one that streams for somebody else: only when something was plugged or unplugged
  std::vector<RealSenseInfo> list() override {
    const rs2::device_list devices = context_.query_devices();
    if (!changed_->exchange(false) && devices.size() == count_) return seen_;
    count_ = devices.size();
    seen_.clear();
    for (std::uint32_t i = 0; i < count_; ++i) {
      try {
        const rs2::device device = devices[i];
        seen_.push_back({camera_info(device, RS2_CAMERA_INFO_SERIAL_NUMBER), camera_info(device, RS2_CAMERA_INFO_FIRMWARE_VERSION),
                         camera_info(device, RS2_CAMERA_INFO_NAME), camera_info(device, RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR)});
      } catch (const rs2::error&) {  // just plugged in, or busy: the others still count
        *changed_ = true;            // look again next time
      }
    }
    return seen_;
  }

  RealSenseLens open(const std::string& serial) override {
    rs2::config config;
    if (!serial.empty()) config.enable_device(serial);
    if (options_.enable_color) config.enable_stream(RS2_STREAM_COLOR, options_.color_width, options_.color_height, RS2_FORMAT_RGB8, options_.fps);
    if (options_.enable_depth) config.enable_stream(RS2_STREAM_DEPTH, options_.width, options_.height, RS2_FORMAT_Z16, options_.fps);
    rs2::pipeline pipeline(context_);  // a new one each time: nothing of the old connection is left in it
    (void)config.resolve(pipeline);    // fails at once when the camera is gone again; start() alone would wait 3 x 5 s for it
    const rs2::pipeline_profile profile = pipeline.start(config);
    if (options_.enable_color) {
      for (const rs2::sensor& sensor : profile.get_device().query_sensors()) {
        if (sensor.supports(RS2_OPTION_AUTO_EXPOSURE_PRIORITY)) sensor.set_option(RS2_OPTION_AUTO_EXPOSURE_PRIORITY, options_.auto_exposure_priority ? 1.0F : 0.0F);
      }
    }
    auto lens = lens_of(profile, options_);
    pipeline_ = pipeline;
    return lens;
  }

  // Not (try_)wait_for_frames: when the camera is gone they reconnect by themselves, which blocks for up to 15 s and tells nobody
  std::optional<RealSenseFrames> poll() override {
    rs2::frameset set;
    if (!pipeline_ || !pipeline_->poll_for_frames(&set)) return std::nullopt;
    const double arrived = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    RealSenseFrames frames;
    if (options_.enable_color) {
      const rs2::frame color = set.get_color_frame();
      if ((frames.color = make_color_image(color, options_.color_decimation, options_.color_encoding, options_.jpeg_quality))) frames.color->stamp = frame_seconds(color, arrived);
    }
    if (options_.enable_depth) {
      const rs2::frame depth = set.get_depth_frame();
      if ((frames.depth = make_depth_image(depth, options_.depth_decimation))) frames.depth->stamp = frame_seconds(depth, arrived);
    }
    return frames;
  }

 private:
  const RealSenseHardware::Options options_;
  std::shared_ptr<std::atomic<bool>> changed_ = std::make_shared<std::atomic<bool>>(true);  // librealsense's thread sets it
  std::uint32_t count_ = 0;
  std::vector<RealSenseInfo> seen_;
  rs2::context context_;
  std::optional<rs2::pipeline> pipeline_;
};

}  // namespace

std::unique_ptr<RealSenseLink> make_realsense_link(const RealSenseHardware::Options& options) { return std::make_unique<Librealsense>(options); }

}  // namespace realsense_srf
