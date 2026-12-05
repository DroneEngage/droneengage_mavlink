#ifndef FCB_TRACKER_QUAD_LOGIC_H_
#define FCB_TRACKER_QUAD_LOGIC_H_

#include "fcb_tracker_logic.hpp"
#include "fcb_tracking_down_logic.hpp"
#include "fcb_tracking_front_logic.hpp"
#include "fcb_tracking_up_logic.hpp"
#include <cstdint>

namespace de {
namespace fcb {
namespace tracking {

class CTrackerQuadLogic : public CTrackerLogic {
public:
  static CTrackerQuadLogic &getInstance() {
    static CTrackerQuadLogic instance;

    return instance;
  }

  CTrackerQuadLogic(CTrackerQuadLogic const &) = delete;
  void operator=(CTrackerQuadLogic const &) = delete;

private:
  CTrackerQuadLogic() {}

public:
  ~CTrackerQuadLogic() {}

public:
  void onStatusChanged(const int status, const uint8_t tracking_camera_direction = 0, const bool ai_priority = false) override;
  
  void onTrack(const double x, const double yz) override;

  /// the operator's aim/setpoint command on the DE-Pilot control
  /// message (MV-0036/MV-0037): aim code on `am`, KEEP setpoint steps
  /// on `sd`; the active mount receives it
  void onTrackingAimCommand(const int aim, const int setpoint_steps) override;

  /// a camera/mount change drops all controller and rate-tracking state
  void resetControllers() override { resetTrackerCopterStatus(); }

  
public:
  void readConfigParameters() override;

  void trackingDroneFront(const TrackingBearing &bearing,
                          const double box_w, const double box_h);
  void trackingDroneDown(const TrackingBearing &bearing);
  void trackingDroneUp(const TrackingBearing &bearing,
                       const double box_w, const double box_h);

  inline void resetTrackerCopterStatus() {
    m_tracker_copter_status = 0;

    // Reset down-camera behaviour state (MV-0035)
    downTrackReset(m_down_track_state);
    m_down_last_update_us = 0;

    // Reset the front-camera loop (MV-0036): the aim and its setpoint
    // survive a camera change - the loop restarts and the KEEP
    // setpoint recaptures on the new mount's first box
    frontTrackCameraReset(m_front_track_state);
    m_front_last_update_us = 0;

    // Reset the up-camera loop (MV-0037) on the same contract
    upTrackCameraReset(m_up_track_state);
    m_up_last_update_us = 0;
  }

  inline void setTrackerCopterStatus(uint8_t status)
  {
    m_tracker_copter_status = status;
  }

  inline void addTrackerCopterStatus(uint8_t status)
  {
    m_tracker_copter_status |= status;
  }

  inline bool isTrackerCopterStatus(uint8_t status)
  {
    return m_tracker_copter_status & status;
  }

private:
  // one ALT_HOLD stick mapping for the behaviour output: velocity
  // demands -> lean angles -> tracking channels (neutral = all zero)
  void sendDownTrackSticks(const DownTrackDemand &demand);
  // the same mapping for the front behaviour: yaw rate, climb rate,
  // forward lean - roll always neutral
  void sendFrontTrackSticks(const FrontTrackDemand &demand);
  // the same mapping for the up behaviour: roll/pitch from the
  // horizontal demand, throttle from the climb demand, yaw neutral
  void sendUpTrackSticks(const UpTrackDemand &demand);

private:
  uint8_t m_tracker_copter_status = 0;

  // Down-camera behaviour (MV-0035): config from
  // de_pilot.tracking.quad.down, controller memory, and the timestamp
  // of the last update for the measured dt
  DownTrackParams m_down_track_params;
  DownTrackState m_down_track_state;
  uint64_t m_down_last_update_us = 0;

  // Front-camera behaviour (MV-0036): config from
  // de_pilot.tracking.quad.front, the session aim + loop state, and
  // the timestamp of the last update for the measured dt
  FrontTrackParams m_front_track_params;
  FrontTrackState m_front_track_state;
  uint64_t m_front_last_update_us = 0;

  // Up-camera behaviour (MV-0037): config from
  // de_pilot.tracking.quad.up, the session aim + loop state, and the
  // timestamp of the last update for the measured dt
  UpTrackParams m_up_track_params;
  UpTrackState m_up_track_state;
  uint64_t m_up_last_update_us = 0;

};
} // namespace tracking
} // namespace fcb
} // namespace de

#endif
