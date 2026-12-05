#ifndef FCB_TRACKING_RUN_STATE_H_
#define FCB_TRACKING_RUN_STATE_H_

#include <cstdint>
#include <mutex>

#include "../de_common/de_databus/messages.hpp"

namespace de {
namespace fcb {
namespace tracking {

class CTrackingRunState {
public:
  // how long a LOST report must hold before getTrackingStatus publishes
  // it (MV-0035): longer than a frame flicker, shorter than the de_pilot
  // tracking timeout, so a real loss still reaches the safety fallback
  static constexpr uint64_t LOST_HOLD_US = 1000000;

  template <typename Callback>
  void runExclusive(Callback &&callback) {
    std::lock_guard<std::mutex> lock(m_mutex);
    callback();
  }

  template <typename PrepareCallback, typename LostDebounceCallback,
            typename TrackerCallback>
  void applyStatusChanged(const int status, const uint64_t now_us,
                          PrepareCallback &&prepare,
                          LostDebounceCallback &&lost_debounce_applies,
                          TrackerCallback &&tracker_callback) {
    std::lock_guard<std::mutex> lock(m_mutex);

    prepare();

    switch (status) {
    case TrackingTarget_STATUS_TRACKING_LOST:
      m_object_detected = false;
      tracker_callback();
      if (lost_debounce_applies()) {
        if (m_tracking_lost_since_us == 0) {
          m_tracking_lost_since_us = now_us;
        }
        return;
      }
      break;

    case TrackingTarget_STATUS_TRACKING_DETECTED:
      m_tracking_running = true;
      m_object_detected = true;
      tracker_callback();
      break;

    case TrackingTarget_STATUS_TRACKING_ENABLED:
      m_tracking_running = true;
      tracker_callback();
      break;

    case TrackingTarget_STATUS_TRACKING_STOPPED:
      m_object_detected = false;
      m_tracking_running = false;
      tracker_callback();
      break;

    default:
      break;
    }

    m_tracking_lost_since_us = 0;
    m_tracking_status = status;
  }

  template <typename PrepareCallback, typename TrackCallback>
  bool applyTrack(PrepareCallback &&prepare, TrackCallback &&track_callback) {
    std::lock_guard<std::mutex> lock(m_mutex);

    prepare();
    if (!m_tracking_running || !m_object_detected) {
      return false;
    }

    track_callback();
    return true;
  }

  int trackingStatus(const uint64_t now_us) {
    std::lock_guard<std::mutex> lock(m_mutex);

    if ((m_tracking_lost_since_us != 0) &&
        (now_us - m_tracking_lost_since_us >= LOST_HOLD_US)) {
      m_tracking_status = TrackingTarget_STATUS_TRACKING_LOST;
    }
    return m_tracking_status;
  }

  bool trackingRunning() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_tracking_running;
  }

  bool objectDetected() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_object_detected;
  }

private:
  std::mutex m_mutex;
  bool m_tracking_running = false;
  bool m_object_detected = false;
  int m_tracking_status = TrackingTarget_STATUS_TRACKING_STOPPED;
  uint64_t m_tracking_lost_since_us = 0;
};

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
