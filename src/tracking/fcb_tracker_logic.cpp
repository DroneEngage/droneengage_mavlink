#include "fcb_tracker_logic.hpp"
#include "fcb_tracking_input_logic.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../fcb_main.hpp"

using namespace de::fcb::tracking;

CTrackerLogic::CTrackerLogic() {}

CTrackerLogic::~CTrackerLogic() {}

void CTrackerLogic::init() {
  readConfigParameters();
}

void CTrackerLogic::reloadParametersIfConfigChanged() {
  readConfigParameters();
}

bool CTrackerLogic::isTrackingActive() const {
  const RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map =
      de::fcb::CFCBMain::getInstance().getRCChannelsMapInfo();

  return rc_map.use_smart_rc && rc_map.is_valid;
}

void CTrackerLogic::onStatusChanged(const int status, const uint8_t tracking_camera_direction, const bool ai_priority) {
#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "onTrackStatusChanged:" << _LOG_CONSOLE_BOLD_TEXT
            << std::to_string(status) << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  // MV-0031: a stop carries a placeholder direction - keep the stored one
  if (trackingStatusStoresCameraDirection(status)) {
    m_tracking_camera_direction = tracking_camera_direction;
  }

  // a loss or a stop ends the cue's validity: the stored bearing can no
  // longer describe where the target is, and a behaviour that consumes
  // it next must go neutral instead of flying the old value
  // (MV-0035 review)
  if (status == TrackingTarget_STATUS_TRACKING_LOST ||
      status == TrackingTarget_STATUS_TRACKING_STOPPED) {
    m_last_bearing.ok = false;
  }
}

void CTrackerLogic::onTrackBearing(const TrackingBearing &bearing, const double box_width, const double box_height) {
  // base behaviour: store the latest cue - the concrete behaviours that
  // consume it land in the follow-up tasks (down/front/up mounts)
  m_last_bearing = bearing;
  m_last_box_width = box_width;
  m_last_box_height = box_height;
}

void CTrackerLogic::onTrackingAimCommand(const int aim, const int setpoint_steps) {
  // base behaviour: no aimable mounts - the quad logic overrides this
  // for the front camera (MV-0036)
  (void)aim;
  (void)setpoint_steps;
}

void CTrackerLogic::onTrackingCameraChanged(const TrackingCameraSource &camera) {
#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "onTrackingCameraChanged:" << _LOG_CONSOLE_BOLD_TEXT
            << camera.key << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  m_tracking_camera = camera;
  resetControllers();
}

void CTrackerLogic::resetControllers() {
  // base class owns no controllers
}
