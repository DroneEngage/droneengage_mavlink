#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"

#include "fcb_tracking_manager.hpp"

#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../defines.hpp"

#include "fcb_tracker_logic_null.hpp"
#include "fcb_tracker_logic_plan.hpp"
#include "fcb_tracker_logic_quad.hpp"
#include "fcb_tracking_camera.hpp"
#include "fcb_tracking_geometry.hpp"
#include "fcb_tracking_input_logic.hpp"
#include "../fcb_main.hpp"
#include "../de_pilot/fcb_de_pilot_manager.hpp"
#include "../de_pilot/fcb_de_pilot_tracking.hpp"
#include <cmath>
#include <string>
#include <mavlink_sdk.h>
#include <vehicle.h>

using Json_de = nlohmann::json;
using namespace de::fcb::tracking;

// how long a LOST report must hold before getTrackingStatus publishes
// it (MV-0035): longer than a frame flicker, shorter than the de_pilot
// tracking timeout, so a real loss still reaches the safety fallback
#define TRACKING_LOST_HOLD_US 1000000

void CTrackingManager::init() {
  readConfigParameters();
  m_tracker_plan_logic.init();
  m_tracker_quad_logic.init();
}

void CTrackingManager::reloadParametersIfConfigChanged() {
  readConfigParameters();
  m_tracker_plan_logic.reloadParametersIfConfigChanged();
  m_tracker_quad_logic.reloadParametersIfConfigChanged();
}

/**
 * de_pilot.tracking keys:
 *   camera_registry    per-unit cam_id table (same file
 *                      geo_projection.camera_registry uses); when absent
 *                      the geo_projection block supplies the fallback.
 *   default_hfov_deg / default_vfov_deg  FOV of the preset camera used
 *                      when no registry entry resolves.
 * The registry file is reloaded on every (re)read so a config refresh
 * picks up a new table; a missing/corrupt file only drops the registry
 * lookup - the direction preset keeps tracking working.
 */
void CTrackingManager::readConfigParameters() {
  de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
  const Json_de &jsonConfig = cConfigFile.GetConfigJSON();

  std::string err;
  const bool camera_registry_loaded =
      m_camera_state.reloadFromConfig(jsonConfig, err);
  if (!camera_registry_loaded && !err.empty()) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
              << "tracking: " << err
              << " - direction presets apply" << _NORMAL_CONSOLE_TEXT_ << std::endl;
  } else if (!err.empty()) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "tracking camera registry: " << err
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
}

void CTrackingManager::updateTrackingCamera(const std::string &cam_id) {
  // resolve + key-compare + key-adopt under the store lock (MV-0052):
  // a scheduler-thread config reload cannot interleave and leave the
  // key marked current while the resolved mount came from the old table
  bool key_changed = false;
  const TrackingCameraSource source =
      m_camera_state.resolveForPush(cam_id, key_changed);

  if (!source.ok) {
    return;
  }

  // push when the resolved source changed, or when the active tracker
  // logic holds a different source (a vehicle-type switch picked the
  // other logic, which starts with no camera)
  if (!key_changed &&
      (source.key == getTracker().getTrackingCamera().key)) {
    return;
  }

  getTracker().onTrackingCameraChanged(source);

  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "tracking camera: " << _LOG_CONSOLE_BOLD_TEXT << source.key
            << _INFO_CONSOLE_BOLD_TEXT
            << " mount pitch:" << _LOG_CONSOLE_BOLD_TEXT << source.mount.pitch_deg
            << _INFO_CONSOLE_BOLD_TEXT
            << " yaw:" << _LOG_CONSOLE_BOLD_TEXT << source.mount.yaw_deg
            << _INFO_CONSOLE_BOLD_TEXT
            << " roll:" << _LOG_CONSOLE_BOLD_TEXT << source.mount.roll_deg
            << _INFO_CONSOLE_BOLD_TEXT
            << " hfov:" << _LOG_CONSOLE_BOLD_TEXT << source.camera.hfov_deg
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

CTrackerLogic &CTrackingManager::getTracker() {
  // MV-0031: the DE-Pilot vehicle family decides - every multirotor
  // drives the copter (quad) logic, the plane family the plane logic,
  // and a vehicle with no tracker behaviour (rover, boat, ...) gets the
  // inert null logic instead of the old plane fallback
  switch (trackerLogicForVehicle(
      de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().vehicle_type)) {
  case TRACKING_LOGIC_QUAD:
    return m_tracker_quad_logic;
  case TRACKING_LOGIC_PLANE:
    return m_tracker_plan_logic;
  case TRACKING_LOGIC_NONE:
  default:
    return m_tracker_null_logic;
  }
}

void CTrackingManager::onStatusChanged(const int status, const uint8_t tracking_camera_direction, const bool ai_priority, const std::string &cam_id) {
#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "onTrackStatusChanged:" << _LOG_CONSOLE_BOLD_TEXT
            << std::to_string(status) << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  // the status message carries the camera selection too (1044 `cam`);
  // resolve it before the status fans out so the mount is current on
  // the next track. MV-0031: a stop carries a placeholder direction -
  // the stored direction and the mount it resolves must survive it
  if (trackingStatusStoresCameraDirection(status)) {
    m_camera_state.setDirection(tracking_camera_direction);
    updateTrackingCamera(cam_id);
  }

  switch (status) {
  case TrackingTarget_STATUS_TRACKING_LOST:
    m_object_detected = false;
    getTracker().onStatusChanged(status, tracking_camera_direction, ai_priority);
    // MV-0035: the tracker reports LOST on every frame the target
    // leaves the image - a single flickering frame (an attitude
    // excursion pushing the mount's FOV past the target) must not end
    // the session. The cues stop at once (m_object_detected) and the
    // tracker's own LOST handler still puts the output on neutral in
    // one cycle; the published status turns LOST only when the loss
    // holds past TRACKING_LOST_HOLD_US - a DETECTED inside the window
    // cancels it, a real loss falls back to `tracking safety`.
    // MV-0035 review: the hold exists only for the down camera on a
    // copter - every other mount and vehicle publishes LOST at once,
    // so e.g. the precision-landing gate never reads DETECTED past a
    // real loss
    if (trackingLostDebounceApplies(
            de::fcb::CFCBMain::getInstance()
                .getAndruavVehicleInfo().vehicle_type,
            m_camera_state.direction())) {
      if (m_tracking_lost_since_us == 0) {
        m_tracking_lost_since_us = get_time_usec_monotonic();
      }
      return;
    }
    break;

  case TrackingTarget_STATUS_TRACKING_DETECTED:
    m_tracking_running = true;
    m_object_detected = true;
    getTracker().onStatusChanged(status, tracking_camera_direction, ai_priority);
    break;

  case TrackingTarget_STATUS_TRACKING_ENABLED:
    m_tracking_running = true;
    getTracker().onStatusChanged(status, tracking_camera_direction, ai_priority);
    break;

  case TrackingTarget_STATUS_TRACKING_STOPPED:
    m_object_detected = false;
    m_tracking_running = false;
    getTracker().onStatusChanged(status, tracking_camera_direction, ai_priority);
    break;

  default:
    break;
  }

  m_tracking_lost_since_us = 0;
  m_tracking_status = status;
}

int CTrackingManager::getTrackingStatus() {
  if ((m_tracking_lost_since_us != 0) &&
      (get_time_usec_monotonic() - m_tracking_lost_since_us >=
       TRACKING_LOST_HOLD_US)) {
    m_tracking_status = TrackingTarget_STATUS_TRACKING_LOST;
  }
  return m_tracking_status;
}

void CTrackingManager::onTrack(const double x, const double yz) {

  if (!m_tracking_running || !m_object_detected) {
    return;
  }

  // Check if DEPILOT_OP_TRACKING is the current active mode - only work when tracking is the primary mode
  if (de::fcb::depilot::CDEPilotManager::getInstance().getCurrentOperation() != DEPILOT_OP_TRACKING) {
    return;
  }

  // Update tracking timestamp in the pilot tracking operation
  de::fcb::depilot::CDEPilotTracking::getInstance().updateTrackingTimestamp();

  getTracker().onTrack(x, yz);
}

void CTrackingManager::onTrackMessage(const Json_de &cmd, const double x, const double yz) {
  // resolve the camera first - a cam change between two messages takes
  // effect on this message and resets the controllers, even while the
  // tracking gates below would drop the cue itself
  std::string cam_id;
  if (cmd.contains("cam") && cmd["cam"].is_string()) {
    cam_id = cmd["cam"].get<std::string>();
  }
  updateTrackingCamera(cam_id);

  if (!m_tracking_running || !m_object_detected) {
    return;
  }

  if (de::fcb::depilot::CDEPilotManager::getInstance().getCurrentOperation() != DEPILOT_OP_TRACKING) {
    return;
  }

  // image offset for the geometry (MV-0050 frame rule): the `box` is the
  // raw sensor rectangle while the deltas in `t` were already corrected
  // by de_tracker for camera_orientation / camera_flipped / direction.
  // A registry mount owns the whole attitude incl. roll - the raw box
  // centre is the right input and no second rotation may be applied; a
  // direction preset cannot express sensor rotation, so the position
  // comes from the deltas and the box supplies only the size.
  // MV-0035 review: the cue is stored in every case - an unresolvable
  // message lands an invalid bearing so a stale value cannot keep
  // driving the behaviour
  TrackingBearing bearing;
  double box_w = 0.0, box_h = 0.0;
  const TrackingCameraSource &camera = getTracker().getTrackingCamera();
  if (camera.ok) {
    double offset_x = 0.0, offset_y = 0.0;
    bool fov_axes_swapped = false;
    if (trackingImageOffsetFromMessage(cmd, x, yz, m_camera_state.direction(),
                                       camera.from_registry,
                                       offset_x, offset_y, box_w, box_h,
                                       fov_axes_swapped)) {
      // vehicle roll/pitch out of the latest ATTITUDE (aerospace,
      // radians); yaw stays in the level frame by convention of
      // offsetToBearing
      const mavlink_attitude_t &att =
          mavlinksdk::CVehicle::getInstance().getMsgAttitude();

      // MV-0057: a corrected-frame offset from a 90/270 deg camera
      // measures x along the raw image height - the sensor vfov spans
      // it, not the hfov
      de::geo::GeoCameraParams cam = camera.camera;
      if (fov_axes_swapped) {
        std::swap(cam.hfov_deg, cam.vfov_deg);
      }

      bearing = offsetToBearing(
          offset_x, offset_y, cam, camera.mount, att.roll, att.pitch);
    }
  }

  getTracker().onTrackBearing(bearing, box_w, box_h);
}
