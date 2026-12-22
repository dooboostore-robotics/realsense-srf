#include "realsense_srf/realsense_device.hpp"

#include "realsense_srf/frame_encode.hpp"

#include <librealsense2/rs.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csetjmp>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace realsense_srf {

namespace {

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point time) {
  if (time.time_since_epoch().count() == 0) {
    return 0.0;
  }
  return std::chrono::duration<double>(Clock::now() - time).count();
}

std::string camera_info(const rs2::device& device, rs2_camera_info info) {
  try {
    return device.supports(info) ? std::string(device.get_info(info)) : std::string{};
  } catch (...) {
    return {};
  }
}

// Called only on the RealSense worker thread. When SensorManager takes frames via take_*,
// it only copies the latest image, already decimated/JPEG-encoded.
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

}  // namespace

struct RealSenseDevice::Impl {
  explicit Impl(Options value) : options(std::move(value)) {}

  Options options;
  rs2::pipeline pipeline;
  std::thread worker;
  std::atomic<bool> running{false};

  mutable std::mutex mutex;
  RealSenseImage color_image;
  RealSenseImage depth_image;
  std::uint64_t color_seq = 0;
  std::uint64_t depth_seq = 0;
  std::uint64_t color_taken = 0;
  std::uint64_t depth_taken = 0;
  std::uint64_t frames = 0;
  std::uint64_t color_frames = 0;
  std::uint64_t depth_frames = 0;
  Clock::time_point color_time{};
  Clock::time_point depth_time{};
  std::string serial;
  std::string firmware;
  std::string product;
  std::string usb;
  FieldsOfView fov;
  std::optional<CameraCalibration> calibration;
};

RealSenseDevice::RealSenseDevice() : RealSenseDevice(Options{}) {}

RealSenseDevice::RealSenseDevice(Options options) : impl_(std::make_unique<Impl>(std::move(options))) {
  const std::string& encoding = impl_->options.color_encoding;
  if (encoding != "jpeg" && encoding != "rgb8") throw std::invalid_argument("RealSenseDevice: color_encoding must be jpeg or rgb8, not " + encoding);
}

RealSenseDevice::~RealSenseDevice() { stop(); }

void RealSenseDevice::start() {
  if (impl_->running.load()) {
    return;
  }
  // If the worker ends with an exception, running=false but the std::thread stays joinable.
  // Assigning a new thread in that state calls std::terminate, so clean up first.
  if (impl_->worker.joinable()) {
    impl_->worker.join();
    try {
      impl_->pipeline.stop();
    } catch (...) {
      // Already stopped, or the device was unplugged.
    }
  }
  try {
    rs2::context context;
    const rs2::device_list devices = context.query_devices();
    if (devices.size() == 0) {
      std::fprintf(stderr, "[realsense_srf] RealSense: no device — continuing without camera\n");
      std::fflush(stderr);
      return;
    }
    rs2::device device = devices[0];
    if (!impl_->options.serial.empty()) {
      bool found = false;
      for (std::size_t index = 0; index < devices.size(); ++index) {
        const rs2::device candidate = devices[index];
        if (camera_info(candidate, RS2_CAMERA_INFO_SERIAL_NUMBER) == impl_->options.serial) {
          device = candidate;
          found = true;
          break;
        }
      }
      if (!found) {
        std::fprintf(stderr, "[realsense_srf] RealSense: device serial=%s not found\n",
                     impl_->options.serial.c_str());
        std::fflush(stderr);
        return;
      }
    }
    impl_->serial = camera_info(device, RS2_CAMERA_INFO_SERIAL_NUMBER);
    impl_->firmware = camera_info(device, RS2_CAMERA_INFO_FIRMWARE_VERSION);
    impl_->product = camera_info(device, RS2_CAMERA_INFO_NAME);
    impl_->usb = camera_info(device, RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR);

    rs2::config config;
    if (!impl_->serial.empty()) {
      config.enable_device(impl_->serial);
    }
    if (impl_->options.enable_color) {
      config.enable_stream(RS2_STREAM_COLOR, impl_->options.color_width, impl_->options.color_height,
                           RS2_FORMAT_RGB8, impl_->options.fps);
    }
    if (impl_->options.enable_depth) {
      config.enable_stream(RS2_STREAM_DEPTH, impl_->options.width, impl_->options.height,
                           RS2_FORMAT_Z16, impl_->options.fps);
    }
    const rs2::pipeline_profile profile = impl_->pipeline.start(config);
    if (impl_->options.enable_color) {
      for (const rs2::sensor& sensor : profile.get_device().query_sensors()) {
        if (sensor.supports(RS2_OPTION_AUTO_EXPOSURE_PRIORITY)) {
          sensor.set_option(RS2_OPTION_AUTO_EXPOSURE_PRIORITY, impl_->options.auto_exposure_priority ? 1.0F : 0.0F);
        }
      }
    }
    {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      const auto degrees = [](int pixels, float focal) { return 2.0 * std::atan(pixels / 2.0 / focal) * 180.0 / std::numbers::pi; };
      impl_->fov = {};
      impl_->calibration.reset();
      if (impl_->options.enable_color && impl_->options.enable_depth) {
        const auto depth = profile.get_stream(RS2_STREAM_DEPTH), color = profile.get_stream(RS2_STREAM_COLOR);
        const auto pinhole_of = [](const rs2::stream_profile& stream) {
          const auto k = stream.as<rs2::video_stream_profile>().get_intrinsics();
          return CameraIntrinsics{k.width, k.height, k.fx, k.fy, k.ppx, k.ppy};
        };
        CameraCalibration calibration{pinhole_of(depth), pinhole_of(color), {}};
        const auto e = depth.get_extrinsics_to(color);  // rotation is column-major
        for (int row = 0; row < 3; ++row) {
          for (int column = 0; column < 3; ++column) calibration.color_from_depth.r[row * 3 + column] = e.rotation[column * 3 + row];
          calibration.color_from_depth.t[row] = e.translation[row];
        }
        const auto distortion_of = [](const rs2::stream_profile& stream) {
          const auto k = stream.as<rs2::video_stream_profile>().get_intrinsics();
          LensDistortion distortion{rs2_distortion_to_string(k.model)};
          std::copy(std::begin(k.coeffs), std::end(k.coeffs), std::begin(distortion.coeffs));
          return distortion;
        };
        calibration.depth_distortion = distortion_of(depth), calibration.color_distortion = distortion_of(color);
        impl_->calibration = calibration;
      }
      if (impl_->options.enable_color) {
        const auto k = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>().get_intrinsics();
        impl_->fov.color_h = degrees(k.width, k.fx);
      }
      if (impl_->options.enable_depth) {
        const auto k = profile.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>().get_intrinsics();
        impl_->fov.depth_h = degrees(k.width, k.fx), impl_->fov.depth_v = degrees(k.height, k.fy);
      }
      impl_->color_image = {};
      impl_->depth_image = {};
      impl_->color_seq = 0;
      impl_->depth_seq = 0;
      impl_->color_taken = 0;
      impl_->depth_taken = 0;
    }
    impl_->running.store(true);
    impl_->worker = std::thread([this] {
      try {
        while (impl_->running.load()) {
          rs2::frameset frames;  // wait_for_frames 는 늦으면 던진다: USB 가 1 초 끊겼다고 카메라 스레드가 영영 끝나면 안 된다
          if (!impl_->pipeline.try_wait_for_frames(&frames, 1000)) {
            continue;
          }
          const double arrived = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
          bool received = false;
          if (impl_->options.enable_color) {
            if (const rs2::frame color = frames.get_color_frame()) {
              // Always the newest frame, taken or not: keeping an untaken one handed out an old scene first
              // when a stream was switched back on (enable_color/enable_depth) or the node came later than start().
              // Encoding/decimation is done by this worker, not by the consumer (SensorManager).
              auto image = make_color_image(color, impl_->options.color_decimation, impl_->options.color_encoding, impl_->options.jpeg_quality);
              std::lock_guard<std::mutex> lock(impl_->mutex);
              ++impl_->color_frames;
              impl_->color_time = Clock::now();
              if (image) {
                image->stamp = frame_seconds(color, arrived);
                impl_->color_image = std::move(*image);
                ++impl_->color_seq;
              }
              received = true;
            }
          }
          if (impl_->options.enable_depth) {
            if (const rs2::frame depth = frames.get_depth_frame()) {
              auto image = make_depth_image(depth, impl_->options.depth_decimation);
              std::lock_guard<std::mutex> lock(impl_->mutex);
              ++impl_->depth_frames;
              impl_->depth_time = Clock::now();
              if (image) {
                image->stamp = frame_seconds(depth, arrived);
                impl_->depth_image = std::move(*image);
                ++impl_->depth_seq;
              }
              received = true;
            }
          }
          if (received) {
            std::lock_guard<std::mutex> lock(impl_->mutex);
            ++impl_->frames;
          }
        }
      } catch (const rs2::error& error) {
        if (impl_->running.load()) {
          std::fprintf(stderr, "[realsense_srf] RealSense: %s\n", error.what());
          std::fflush(stderr);
        }
        impl_->running.store(false);
      }
    });

    std::printf(
        "[realsense_srf] RealSense: %s serial=%s fw=%s stream color=%dx%d@%d depth=%dx%d@%d "
        "-> publish color=%dx%d depth=%dx%d\n",
        impl_->product.empty() ? "D400" : impl_->product.c_str(), impl_->serial.c_str(),
        impl_->firmware.c_str(), impl_->options.color_width, impl_->options.color_height,
        impl_->options.fps, impl_->options.width, impl_->options.height, impl_->options.fps,
        impl_->options.color_width / std::max(1, impl_->options.color_decimation),
        impl_->options.color_height / std::max(1, impl_->options.color_decimation),
        impl_->options.width / std::max(1, impl_->options.depth_decimation),
        impl_->options.height / std::max(1, impl_->options.depth_decimation));
    std::fflush(stdout);
  } catch (const rs2::error& error) {
    std::fprintf(stderr, "[realsense_srf] RealSense start failed: %s\n", error.what());
    std::fflush(stderr);
    impl_->running.store(false);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[realsense_srf] RealSense start failed: %s\n", error.what());
    std::fflush(stderr);
    impl_->running.store(false);
  }
}

void RealSenseDevice::stop() {
  if (!impl_) {
    return;
  }
  impl_->running.store(false);
  if (impl_->worker.joinable()) {
    try {
      impl_->pipeline.stop();
    } catch (...) {
      // Already stopped, or the device was unplugged.
    }
    impl_->worker.join();
  }
  // Even if take_* is called late after a disconnect, don't hand out stale frames.
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->color_image = {};
  impl_->depth_image = {};
}

void RealSenseDevice::connect() {
  if (!is_connected()) {
    start();
  }
}

void RealSenseDevice::disconnect() {
  if (is_connected()) {
    stop();
  }
}

bool RealSenseDevice::is_connected() const {
  return impl_ && impl_->running.load();
}

std::optional<RealSenseImage> RealSenseDevice::take_color() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->color_image.data.empty() || impl_->color_seq == impl_->color_taken) {
    return std::nullopt;
  }
  impl_->color_taken = impl_->color_seq;
  return std::exchange(impl_->color_image, RealSenseImage{});
}

std::optional<RealSenseImage> RealSenseDevice::take_depth() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->depth_image.data.empty() || impl_->depth_seq == impl_->depth_taken) {
    return std::nullopt;
  }
  impl_->depth_taken = impl_->depth_seq;
  return std::exchange(impl_->depth_image, RealSenseImage{});
}

RealSenseDevice::FieldsOfView RealSenseDevice::fields_of_view() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->fov;
}

std::optional<CameraCalibration> RealSenseDevice::calibration() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->calibration;
}

RealSenseStats RealSenseDevice::stats() const {
  RealSenseStats result;
  if (!impl_) {
    return result;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  result.running = impl_->running.load();
  result.frames = impl_->frames;
  result.color_frames = impl_->color_frames;
  result.depth_frames = impl_->depth_frames;
  result.color_age = seconds_since(impl_->color_time);
  result.depth_age = seconds_since(impl_->depth_time);
  result.serial = impl_->serial;
  result.firmware = impl_->firmware;
  result.product = impl_->product;
  result.usb = impl_->usb;
  return result;
}

}  // namespace realsense_srf
