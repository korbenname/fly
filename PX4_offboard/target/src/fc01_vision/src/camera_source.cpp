#include "fc01_vision/camera_source.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <sstream>

#include <opencv2/videoio.hpp>

namespace fc01_vision {
namespace {

int64_t nowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

} // namespace

CameraSource::CameraSource(CameraConfig config, LogFn log) : config_(config), log_(std::move(log)) {
}

CameraSource::~CameraSource() {
  stop();
}

void CameraSource::log(const std::string& message) const {
  if (log_) {
    log_(message);
  } else {
    std::cerr << "[camera] " << message << std::endl;
  }
}

bool CameraSource::start() {
  std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_)
      return true;
  }
  if (thread_.joinable())
    thread_.join();

  std::lock_guard<std::mutex> lock(mutex_);
  running_ = true;
  try {
    thread_ = std::thread(&CameraSource::threadLoop, this);
  } catch (...) {
    running_ = false;
    throw;
  }
  return true;
}

void CameraSource::stop() {
  std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
  }
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

bool CameraSource::running() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_;
}

int CameraSource::actualWidth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return actual_width_;
}

int CameraSource::actualHeight() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return actual_height_;
}

double CameraSource::lastReadSeconds() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_read_seconds_;
}
bool CameraSource::connected(std::uint32_t generation) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return connected_ && generation == reset_counter_;
}

bool CameraSource::openCapture(cv::VideoCapture& cap, const std::string& device) {
  if (config_.device_path.empty())
    cap.open(config_.device_index, cv::CAP_V4L2);
  else
    cap.open(device, cv::CAP_V4L2);
  if (!cap.isOpened())
    return false;

  if (config_.use_mjpg) {
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  }
  cap.set(cv::CAP_PROP_FRAME_WIDTH, config_.width);
  cap.set(cv::CAP_PROP_FRAME_HEIGHT, config_.height);
  cap.set(cv::CAP_PROP_FPS, config_.fps);
  cap.set(cv::CAP_PROP_BUFFERSIZE, config_.buffer_size);

  const int w = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
  const int h = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
  const double fps = cap.get(cv::CAP_PROP_FPS);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    actual_width_ = w;
    actual_height_ = h;
  }

  std::ostringstream oss;
  oss << "opened " << device << " " << w << "x" << h << " @" << fps << " fps";
  if (w != config_.width || h != config_.height) {
    oss << " (requested " << config_.width << "x" << config_.height << "; check camera intrinsics)";
  }
  log(oss.str());
  return true;
}

void CameraSource::threadLoop() {
  using namespace std::chrono_literals;
  cv::VideoCapture cap;
  const std::string device = config_.device_path.empty()
                                 ? "/dev/video" + std::to_string(config_.device_index)
                                 : config_.device_path;
  constexpr auto initial_retry_delay = 200ms;
  constexpr auto max_retry_delay = 2s;
  auto retry_delay = initial_retry_delay;
  bool opened = false;

  try {
    while (running()) {
      cv::Mat frame;
      std::string failure;
      int64_t stamp_ns = 0;
      double read_seconds = 0;
      try {
        if (!opened && (opened = openCapture(cap, device))) {
          std::lock_guard<std::mutex> lock(mutex_);
          ++reset_counter_;
        }
        if (!opened) {
          failure = "camera device unavailable";
        } else {
          const auto read_started = std::chrono::steady_clock::now();
          if (!cap.read(frame) || frame.empty()) {
            failure = "frame read failed";
          } else {
            stamp_ns = nowNs();
            read_seconds =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - read_started)
                    .count();
            if (config_.flip_horizontal)
              cv::flip(frame, frame, 1);
          }
        }
      } catch (const cv::Exception& error) {
        failure = std::string("OpenCV capture error: ") + error.what();
      }

      if (!failure.empty()) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          connected_ = false;
          have_frame_ = false;
          latest_.release();
          actual_width_ = actual_height_ = 0;
          last_read_seconds_ = 0;
        }
        if (retry_delay == initial_retry_delay || retry_delay == max_retry_delay)
          log("camera " + device + ": " + failure + "; reopening");
        cap.release();
        opened = false;
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, retry_delay, [this] { return !running_; });
        retry_delay = std::min(retry_delay * 2, std::chrono::milliseconds(max_retry_delay));
        continue;
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_)
          break;
        connected_ = true;
        last_read_seconds_ = read_seconds;
        latest_ = frame;
        latest_stamp_ns_ = stamp_ns;
        have_frame_ = true;
        ++seq_;
      }
      retry_delay = initial_retry_delay;
      cv_.notify_all();
    }

  } catch (const std::exception& error) {
    log(std::string("CAMERA_CAPTURE_FAILED: ") + error.what());
  }
  cap.release();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = false;
    have_frame_ = false;
    latest_.release();
    actual_width_ = actual_height_ = 0;
    last_read_seconds_ = 0;
    running_ = false;
  }
  cv_.notify_all();
}

bool CameraSource::waitNext(cv::Mat& frame, int64_t& stamp_ns, uint64_t& seq, int timeout_ms,
                            std::uint32_t* generation) {
  std::unique_lock<std::mutex> lock(mutex_);
  const bool got = cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] {
    return !running_ || (have_frame_ && seq_ != delivered_seq_);
  });
  if (!got) {
    return false;
  }
  if (!running_) {
    return false;
  }

  frame = latest_.clone();
  stamp_ns = latest_stamp_ns_;
  seq = seq_;
  if (generation != nullptr)
    *generation = reset_counter_;
  delivered_seq_ = seq_;
  return true;
}

bool CameraSource::lastFrame(cv::Mat& frame, int64_t& stamp_ns, uint64_t& seq) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_frame_) {
    return false;
  }
  frame = latest_.clone();
  stamp_ns = latest_stamp_ns_;
  seq = seq_;
  return true;
}

} // namespace fc01_vision
