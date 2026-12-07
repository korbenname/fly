#pragma once

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include "fc01_vision/types.hpp"

namespace fc01_vision {

// Threaded V4L2 capture. Frames are kept in a single "latest" slot so a slow
// consumer never builds up latency. Reopens the device automatically.
class CameraSource {
public:
  using LogFn = std::function<void(const std::string&)>;

  explicit CameraSource(CameraConfig config, LogFn log = nullptr);
  ~CameraSource();

  CameraSource(const CameraSource&) = delete;
  CameraSource& operator=(const CameraSource&) = delete;

  bool start();
  void stop();

  // Blocks until a frame newer than the previous delivered one arrives.
  // Returns false on timeout or when the source has stopped.
  bool waitNext(cv::Mat& frame, int64_t& stamp_ns, uint64_t& seq, int timeout_ms = 1000,
                std::uint32_t* generation = nullptr);

  // Non-blocking copy of the latest frame.
  bool lastFrame(cv::Mat& frame, int64_t& stamp_ns, uint64_t& seq) const;

  bool running() const;
  int actualWidth() const;
  int actualHeight() const;
  double lastReadSeconds() const;
  bool connected(std::uint32_t generation) const;

private:
  void threadLoop();
  bool openCapture(cv::VideoCapture& cap, const std::string& device);
  void log(const std::string& message) const;

  CameraConfig config_;
  LogFn log_;

  std::mutex lifecycle_mutex_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  cv::Mat latest_;
  int64_t latest_stamp_ns_{0};
  uint64_t seq_{0};
  uint64_t delivered_seq_{0};
  bool have_frame_{false};
  bool running_{false};
  int actual_width_{0};
  int actual_height_{0};
  std::uint32_t reset_counter_{0};
  double last_read_seconds_{0.0};
  bool connected_{false};

  std::thread thread_;
};

} // namespace fc01_vision
