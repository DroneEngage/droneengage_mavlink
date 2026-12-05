#ifndef FCB_TRACKER_LOGIC_HPP
#define FCB_TRACKER_LOGIC_HPP

#include <cstdint>

#include "../fcb_main.hpp"
#include "../de_common/de_databus/messages.hpp"

#include "fcb_tracking_camera.hpp"
#include "fcb_tracking_geometry.hpp"

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de {
namespace fcb {
namespace tracking {
typedef enum TRACKING_TYPE {
  TRACKING_TARGET = 0,
  TRACKING_FOLLOW_ME = 1,
  // MV-0037: the up-camera behaviour was historically called "standing";
  // it is the camera looking vertically up from a drone, not at the ground
  TRACKING_STANDING = 2
} TRACKING_TYPE;

class CTrackerLogic {
public:
  CTrackerLogic();
  virtual ~CTrackerLogic();

  virtual void init();
  virtual void onTrack(const double x, const double yz) = 0;
  virtual void onStatusChanged(const int status, const uint8_t tracking_camera_direction = 0, const bool ai_priority = false);
  virtual void reloadParametersIfConfigChanged();

  /**
   * New tracking entry point (MV-0033): the target bearing in the level
   * body frame plus the tracked box size, resolved through the camera
   * registry or the direction preset. The base implementation stores
   * the latest values so the active behaviour can consume them on the
   * legacy onTrack(x, yz) dispatch.
   */
  virtual void onTrackBearing(const TrackingBearing &bearing, const double box_width, const double box_height);

  /**
   * The operator's tracking aim + setpoint command (MV-0036): `am` aim
   * code and `sd` KEEP-setpoint steps from DEPilot_Control 1081. The
   * base implementation is a no-op - logics without an aimable
   * behaviour ignore it.
   */
  virtual void onTrackingAimCommand(const int aim, const int setpoint_steps);

  /// the resolved camera+mount changed (registry cam or direction
  /// preset): stores the new source and resets the controllers - stale
  /// PID state must not carry across a mount switch
  virtual void onTrackingCameraChanged(const TrackingCameraSource &camera);

  /// reset the controller state of this logic (PIDs, rate tracking)
  virtual void resetControllers();

  /// the camera+mount the current stream resolves to
  inline const TrackingCameraSource &getTrackingCamera() const { return m_tracking_camera; }

protected:
  virtual void readConfigParameters() = 0;

  // True when smart-RC channel mapping is configured and valid, i.e. it is
  // safe to feed shaped control output into the RC channels.
  bool isTrackingActive() const;

protected:
  TRACKING_TYPE m_tracking_type = TRACKING_TARGET;

  uint8_t m_tracking_camera_direction = TRACKING_CAMERA_DIRECTION_FRONT;

  // resolved camera+mount and the latest bearing/box of the new path
  TrackingCameraSource m_tracking_camera;
  TrackingBearing m_last_bearing;
  double m_last_box_width = 0.0;
  double m_last_box_height = 0.0;

  de::fcb::CFCBMain &m_fcbMain = de::fcb::CFCBMain::getInstance();
};
} // namespace tracking
} // namespace fcb
} // namespace de
#endif // FCB_TRACKER_LOGIC_HPP
