#ifndef FCB_TRACKING_MANAGER_H_
#define FCB_TRACKING_MANAGER_H_

#include <string>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_libs/camera_registry.hpp"

#include "fcb_tracker_logic_null.hpp"
#include "fcb_tracker_logic_plan.hpp"
#include "fcb_tracker_logic_quad.hpp"
#include "fcb_tracking_camera.hpp"
#include "fcb_tracking_camera_store.hpp"
#include "fcb_tracking_run_state.hpp"

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de {
namespace fcb {
namespace tracking {

class CTrackingManager {
public:
  static CTrackingManager &getInstance() {
    static CTrackingManager instance;

    return instance;
  }

  CTrackingManager(CTrackingManager const &) = delete;
  void operator=(CTrackingManager const &) = delete;

private:
  CTrackingManager() {}

public:
  ~CTrackingManager() {}

public:
  void init();
  void onTrack(const double x, const double yz);
  /**
   * New entry point for 1043 (MV-0033): resolves `cam`/`box` from the
   * wire message, updates the mount on a cam change and feeds the
   * level-frame bearing plus box size to the tracker logic. Runs beside
   * the legacy onTrack(x, yz) path.
   */
  void onTrackMessage(const Json_de &cmd, const double x, const double yz);
  /// cam_id is the `cam` field of 1044 ("" when absent - the direction
  /// preset applies then, which keeps old trackers working)
  void onStatusChanged(const int status, const uint8_t tracking_camera_direction, const bool ai_priority, const std::string &cam_id = "");
  /**
   * The operator's tracking aim + setpoint command on DEPilot_Control
   * 1081 (MV-0036): aim code on `am` (<0 = no aim field), KEEP
   * setpoint steps on `sd`. Forwarded to the active tracker logic.
   */
  void onTrackingAimCommand(const int aim, const int setpoint_steps);
  void reloadParametersIfConfigChanged();

public:
  int getTrackingStatus();

private:
  void readConfigParameters();

  /// resolve cam_id -> registry mount or direction preset; on a key
  /// change the tracker logic gets the new source and its controllers
  /// reset
  void updateTrackingCamera(const std::string &cam_id);

  CTrackerLogic &getTracker();

private:
  TRACKING_TYPE m_tracking_type = TRACKING_STANDING;

  // MV-0033: camera resolution state. The registry path and the default
  // FOV come from de_pilot.tracking (camera_registry,
  // default_hfov_deg/default_vfov_deg; the geo_projection block supplies
  // the fallback values). MV-0052: the store serializes access - the
  // scheduler-thread config reload rewrites the registry/active key
  // while the bus thread resolves cameras from them.
  CTrackingCameraStore m_camera_state;

  // first tick of a still-unconfirmed LOST (0 = none pending); the
  // tracker itself sees every loss at once - only the published status
  // waits for CTrackingRunState::LOST_HOLD_US, so a one-frame flicker cannot end
  // the tracking session
  CTrackingRunState m_run_state;
  CTrackerPlanLogic &m_tracker_plan_logic = CTrackerPlanLogic::getInstance();
  CTrackerQuadLogic &m_tracker_quad_logic = CTrackerQuadLogic::getInstance();
  // MV-0031: inert logic for vehicle types with no tracker behaviour
  CTrackerNullLogic &m_tracker_null_logic = CTrackerNullLogic::getInstance();
};
} // namespace tracking
} // namespace fcb
} // namespace de

#endif