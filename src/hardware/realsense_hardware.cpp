#include "realsense_srf/hardware/realsense_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

#include "realsense_link.hpp"

namespace realsense_srf {

namespace {

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point time) {
  if (time.time_since_epoch().count() == 0) {
    return 0.0;
  }
  return std::chrono::duration<double>(Clock::now() - time).count();
}

void say(const std::string& text) {
  std::fprintf(stderr, "[realsense_srf] RealSense: %s\n", text.c_str());
  std::fflush(stderr);
}

// The cameras that the RealSenseDevices of this process stream from: one without a serial does not take another's
class Claim {
 public:
  ~Claim() { release(); }
  void release() {
    std::lock_guard<std::mutex> lock(mutex());
    if (!serial_.empty()) taken().erase(serial_);
    serial_.clear();
  }
  bool take(const std::string& serial) {
    std::lock_guard<std::mutex> lock(mutex());
    if (!serial.empty() && !taken().insert(serial).second) return false;
    serial_ = serial;
    return true;
  }

 private:
  static std::mutex& mutex() {
    static std::mutex& m = *new std::mutex;  // never destroyed: a worker that stop() gave up on may outlive main()
    return m;
  }
  static std::set<std::string>& taken() {
    static auto& serials = *new std::set<std::string>;
    return serials;
  }
  std::string serial_;
};

}  // namespace

struct RealSenseHardware::Impl {
  explicit Impl(Options value) : options(std::move(value)) {}

  // One start() … stop()
  struct Session {
    std::thread worker;
    bool stop = false, tried = false, done = false;  // (mutex)
  };

  const Options options;
  mutable std::mutex mutex;  // guards everything below
  std::condition_variable changed;
  std::shared_ptr<Session> session;  // empty = stopped on purpose
  bool running = false;              // the camera is open
  bool lost = false;                 // frames came, then stopped
  std::uint64_t reconnects = 0;
  Clock::time_point waiting_since{};  // no frames since then; zero = they come
  std::string trouble;                // why there are none
  RealSenseImage color_image, depth_image;
  double color_stamp = 0.0, depth_stamp = 0.0;  // of the last one kept
  std::uint64_t frames = 0, color_frames = 0, depth_frames = 0;
  Clock::time_point color_time{}, depth_time{};
  RealSenseInfo info;  // of the last camera that opened
  RealSenseLens lens;

  void work(Session& me);
  std::string stream(Session& me, RealSenseLink& link, Claim& claim);
  std::string choose(const std::vector<RealSenseInfo>& cameras, Claim& claim, RealSenseInfo& chosen);
  void keep(RealSenseFrames frames);
};

RealSenseHardware::RealSenseHardware() : RealSenseHardware(Options{}) {}

RealSenseHardware::RealSenseHardware(Options options) : impl_(std::make_shared<Impl>(std::move(options))) {
  const std::string& encoding = impl_->options.color_encoding;
  if (encoding != "jpeg" && encoding != "rgb8") throw std::invalid_argument("RealSenseHardware: color_encoding must be jpeg or rgb8, not " + encoding);
}

RealSenseHardware::~RealSenseHardware() { stop(); }

void RealSenseHardware::start() {
  std::unique_lock<std::mutex> lock(impl_->mutex);
  if (impl_->session) return;
  const auto session = std::make_shared<Impl::Session>();
  session->worker = std::thread([impl = impl_, session] { impl->work(*session); });
  impl_->session = session;
  if (impl_->waiting_since == Clock::time_point{}) impl_->waiting_since = Clock::now();
  // The caller may ask for the calibration right away
  impl_->changed.wait_for(lock, realsense_times.open, [&] { return session->tried || session->stop; });
}

void RealSenseHardware::stop() {
  std::unique_lock<std::mutex> lock(impl_->mutex);
  const auto session = std::exchange(impl_->session, nullptr);
  if (!session) return;
  session->stop = true;
  impl_->running = false;
  impl_->color_image = {}, impl_->depth_image = {};  // no old frame after a later start()
  impl_->changed.notify_all();
  const bool done = impl_->changed.wait_for(lock, realsense_times.leave, [&] { return session->done; });
  lock.unlock();
  if (done) {
    session->worker.join();
  } else {
    session->worker.detach();  // still inside librealsense: it closes the camera when it comes back; until then its Claim keeps the next start() away from it
  }
}

void RealSenseHardware::Impl::work(Session& me) {
  Claim claim;  // held until the camera is closed
  std::unique_ptr<RealSenseLink> link;
  std::unique_lock<std::mutex> lock(mutex);
  while (!me.stop) {
    lock.unlock();
    std::string why;
    bool failed = false;
    try {
      if (!link) link = make_realsense_link(options);
      why = stream(me, *link, claim);
    } catch (const std::exception& error) {
      why = error.what();
      failed = true;
    }
    lock.lock();
    if (me.stop) break;
    running = false;
    color_image = {}, depth_image = {};
    if (waiting_since == Clock::time_point{}) {
      lost = true;
      waiting_since = std::max(color_time, depth_time);
    }
    if (why != trouble) say(why + (lost ? " - looking for the camera every second" : " - trying again every second"));
    trouble = std::move(why);
    me.tried = true;
    changed.notify_all();
    if (failed) {  // start over with everything new; closing may take long, so not under the lock and not before the loss is told
      lock.unlock();
      link.reset();
      claim.release();
      lock.lock();
    }
    changed.wait_for(lock, realsense_times.retry, [&] { return me.stop; });
  }
  lock.unlock();
  link.reset();
  claim.release();
  lock.lock();
  me.done = true;
  changed.notify_all();
}

// Finds the camera, opens it and reads it until stop(). Returns why there is no camera to open; throws when it fails or stops sending
std::string RealSenseHardware::Impl::stream(Session& me, RealSenseLink& link, Claim& claim) {
  RealSenseInfo chosen;
  if (std::string why = choose(link.list(), claim, chosen); !why.empty()) return why;
  RealSenseLens opened = link.open(chosen.serial);
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (me.stop) return {};
    if (lens.calibration && lens.calibration != opened.calibration) say("the calibration is another one than before - using the new one");
    lens = std::move(opened);
    info = chosen;
    running = true;
    me.tried = true;
    changed.notify_all();
  }
  const auto size = [this](int width, int height) { return std::to_string(width) + "x" + std::to_string(height) + "@" + std::to_string(options.fps); };
  say((chosen.product.empty() ? "D400" : chosen.product) + " fw=" + chosen.firmware + " open, color " + size(options.color_width, options.color_height) +
      " depth " + size(options.width, options.height) + ", USB " + (chosen.usb.empty() ? "?" : chosen.usb) +
      (chosen.usb.starts_with("2") ? " - USB 2: depth may not arrive, use a USB 3 port and cable" : ""));
  auto last = Clock::now();
  auto patience = realsense_times.first_frame;
  for (;;) {
    auto frames = link.poll();
    std::unique_lock<std::mutex> lock(mutex);
    if (me.stop) return {};
    if (frames && (frames->color || frames->depth)) {
      keep(std::move(*frames));
      last = Clock::now();
      patience = realsense_times.silent;
    } else if (Clock::now() - last > patience) {
      throw std::runtime_error(std::string("the camera sends no frames") + (chosen.usb.starts_with("2") ? " - it is on USB 2, use a USB 3 port and cable" : ""));
    } else {
      changed.wait_for(lock, std::chrono::milliseconds(5), [&] { return me.stop; });
    }
  }
}

// (its own lock) Claims the camera to open; returns why there is none
std::string RealSenseHardware::Impl::choose(const std::vector<RealSenseInfo>& cameras, Claim& claim, RealSenseInfo& chosen) {
  std::string wanted = options.serial;
  bool only = !wanted.empty();
  if (!only) {
    std::lock_guard<std::mutex> lock(mutex);
    wanted = info.serial;
    only = !wanted.empty() && Clock::now() - waiting_since < realsense_times.other;
  }
  const auto same = std::find_if(cameras.begin(), cameras.end(), [&](const RealSenseInfo& camera) { return camera.serial == wanted; });
  if (!wanted.empty() && same != cameras.end()) {
    if (claim.take(same->serial)) {
      chosen = *same;
      return {};
    }
    if (only) return "this camera is in use by another RealSenseHardware";
  }
  for (const RealSenseInfo& camera : cameras) {
    if (only || !claim.take(camera.serial)) continue;
    chosen = camera;
    return {};
  }
  return cameras.empty() ? "no camera on USB - plug it in" : only ? "this camera is not on USB (another one is) - plug it in" : "every camera on USB is in use";
}

// (mutex)
void RealSenseHardware::Impl::keep(RealSenseFrames set) {
  // Always the newest frame, taken or not: keeping an untaken one handed out an old scene first
  // when a stream was switched back on (enable_color/enable_depth) or the node came later than start().
  const auto store = [](std::optional<RealSenseImage>& from, RealSenseImage& to, double& stamp, std::uint64_t& count, Clock::time_point& time) {
    if (!from) return;
    ++count;
    time = Clock::now();
    // A camera that was opened again measures its clock anew: its first stamps may lie before the last ones. More than 5 s = the computer's clock was set back
    if (from->stamp <= stamp && stamp - from->stamp < 5.0) return;
    stamp = from->stamp;
    to = std::move(*from);
  };
  store(set.color, color_image, color_stamp, color_frames, color_time);
  store(set.depth, depth_image, depth_stamp, depth_frames, depth_time);
  ++frames;
  if (waiting_since == Clock::time_point{}) return;
  if (lost) say("the camera is back (reconnected: " + std::to_string(++reconnects) + ")");
  lost = false;
  waiting_since = {};
  trouble.clear();
}

void RealSenseHardware::connect() { start(); }

void RealSenseHardware::disconnect() { stop(); }  // also while it looks for the camera

bool RealSenseHardware::is_connected() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->running;
}

std::optional<RealSenseImage> RealSenseHardware::take_color() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->color_image.data.empty()) return std::nullopt;
  return std::exchange(impl_->color_image, RealSenseImage{});
}

std::optional<RealSenseImage> RealSenseHardware::take_depth() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->depth_image.data.empty()) return std::nullopt;
  return std::exchange(impl_->depth_image, RealSenseImage{});
}

RealSenseHardware::FieldsOfView RealSenseHardware::fields_of_view() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->lens.fov;
}

std::optional<CameraCalibration> RealSenseHardware::calibration() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->lens.calibration;
}

RealSenseStats RealSenseHardware::stats() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const Impl& s = *impl_;
  RealSenseStats result;
  const bool waiting = s.waiting_since != Clock::time_point{};
  result.running = s.running;
  result.state = !s.session ? RealSenseState::Stopped : !waiting ? RealSenseState::Streaming : s.lost ? RealSenseState::Lost : RealSenseState::Starting;
  if (s.session) result.waiting = seconds_since(s.waiting_since);
  result.reconnects = s.reconnects;
  result.trouble = s.trouble;
  result.frames = s.frames;
  result.color_frames = s.color_frames;
  result.depth_frames = s.depth_frames;
  result.color_age = seconds_since(s.color_time);
  result.depth_age = seconds_since(s.depth_time);
  result.serial = s.info.serial;
  result.firmware = s.info.firmware;
  result.product = s.info.product;
  result.usb = s.info.usb;
  return result;
}

}  // namespace realsense_srf
