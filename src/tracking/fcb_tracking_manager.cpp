#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"

#include "fcb_tracking_manager.hpp"

#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../defines.hpp"

#include "fcb_tracker_logic_plan.hpp"
#include "fcb_tracker_logic_quad.hpp"
#include "fcb_tracking_camera.hpp"
#include "fcb_tracking_geometry.hpp"
#include "../fcb_main.hpp"
#include "../de_pilot/fcb_de_pilot_manager.hpp"
#include "../de_pilot/fcb_de_pilot_tracking.hpp"
#include <cmath>
#include <string>
#include <mavlink_sdk.h>
#include <vehicle.h>

using Json_de = nlohmann::json;
using namespace de::fcb::tracking;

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

  std::string registry_path;
  Json_de geo_projection;
  if (jsonConfig.contains("geo_projection") && jsonConfig["geo_projection"].is_object()) {
    geo_projection = jsonConfig["geo_projection"];
    if (geo_projection.contains("camera_registry") && geo_projection["camera_registry"].is_string()) {
      registry_path = geo_projection["camera_registry"].get<std::string>();
    }
  }

  m_default_camera.hfov_deg = geo_projection.value("hfov_deg", m_default_camera.hfov_deg);
  m_default_camera.vfov_deg = geo_projection.value("vfov_deg", m_default_camera.vfov_deg);

  if (jsonConfig.contains("de_pilot") && jsonConfig["de_pilot"].is_object()) {
    const Json_de &de_pilot_root = jsonConfig["de_pilot"];
    if (de_pilot_root.contains("tracking") && de_pilot_root["tracking"].is_object()) {
      const Json_de &tracking_root = de_pilot_root["tracking"];

      if (tracking_root.contains("camera_registry") && tracking_root["camera_registry"].is_string()) {
        registry_path = tracking_root["camera_registry"].get<std::string>();
      }
      m_default_camera.hfov_deg = tracking_root.value("default_hfov_deg", m_default_camera.hfov_deg);
      m_default_camera.vfov_deg = tracking_root.value("default_vfov_deg", m_default_camera.vfov_deg);
    }
  }

  if (registry_path.empty()) {
    m_camera_registry_loaded = false;
    m_camera_registry_path.clear();
    return;
  }

  m_camera_registry_path = registry_path;
  std::string err;
  m_camera_registry_loaded = m_camera_registry.load(registry_path, err);
  if (!m_camera_registry_loaded) {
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
  const TrackingCameraSource source = resolveTrackingCamera(
      cam_id, m_tracking_camera_direction,
      m_camera_registry_loaded ? &m_camera_registry.cameras() : nullptr,
      m_default_camera);

  if (!source.ok) {
    return;
  }

  // push when the resolved source changed, or when the active tracker
  // logic holds a different source (a vehicle-type switch picked the
  // other logic, which starts with no camera)
  if ((source.key == m_active_camera_key) &&
      (source.key == getTracker().getTrackingCamera().key)) {
    return;
  }

  m_active_camera_key = source.key;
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
  switch (
      de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().vehicle_type) {
  case ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_TRI:
  case ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_QUAD:
    return m_tracker_quad_logic;
  case ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_PLANE:
    return m_tracker_plan_logic;
  default:
    return m_tracker_plan_logic;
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
  // the next track
  m_tracking_camera_direction = tracking_camera_direction;
  updateTrackingCamera(cam_id);

  switch (status) {
  case TrackingTarget_STATUS_TRACKING_LOST:
    m_object_detected = false;
    getTracker().onStatusChanged(status, tracking_camera_direction, ai_priority);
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

  m_tracking_status = status;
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

  // image offset for the geometry: the `box` centre is the true image
  // position; without it the wire deltas are inverted by direction (old
  // trackers send neither box nor cam)
  double offset_x, offset_y, box_w = 0.0, box_h = 0.0;
  if (!trackingBoxFromMessage(cmd, offset_x, offset_y, box_w, box_h)) {
    if (!trackingImageOffsetFromDeltas(x, yz, m_tracking_camera_direction,
                                       offset_x, offset_y)) {
      return;
    }
  }

  const TrackingCameraSource &camera = getTracker().getTrackingCamera();
  if (!camera.ok) {
    return;
  }

  // vehicle roll/pitch out of the latest ATTITUDE (aerospace, radians);
  // yaw stays in the level frame by convention of offsetToBearing
  const mavlink_attitude_t &att =
      mavlinksdk::CVehicle::getInstance().getMsgAttitude();

  const TrackingBearing bearing = offsetToBearing(
      offset_x, offset_y, camera.camera, camera.mount, att.roll, att.pitch);
  if (!bearing.ok) {
    return;
  }

  getTracker().onTrackBearing(bearing, box_w, box_h);
}
