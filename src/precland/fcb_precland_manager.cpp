#include "../de_common/helpers/colors.hpp"
#include "../de_common/de_platform/de_clock.hpp"
#include "../de_common/helpers/helpers.hpp"

#include "fcb_precland_manager.hpp"
#include "fcb_precland_gate_logic.hpp"

#include "../de_common/de_databus/configFile.hpp"
#include "../defines.hpp"
#include "../fcb_main.hpp"
#include "../mission/mission_manager.hpp"
#include "../tracking/fcb_tracking_manager.hpp"

#include <chrono>
#include <cmath>
#include <iostream>

#include <mavlink_command.h>

// keep the gate-logic literals synced with the real enums
static_assert(de::fcb::precland::PRECLAND_GATE_MODE_AUTO        == VEHICLE_MODE_AUTO);
static_assert(de::fcb::precland::PRECLAND_GATE_MAV_CMD_NAV_LAND == MAV_CMD_NAV_LAND);

using Json_de = nlohmann::json;
using namespace de::fcb::precland;

// PRECLAND_TARGET.t is a CLOCK_MONOTONIC microseconds stamp taken at frame
// grab by de_precland - compare ages against the same clock, NOT epoch-based
// get_time_usec().
static int64_t monotonicUsec()
{
  // GL-0202: precland send pacing rides the sim clock
  return (int64_t) de::clock::simNowUsec();
}

void CPreclandManager::init() { readConfigParameters(); }

void CPreclandManager::reloadParametersIfConfigChanged() {
  readConfigParameters();
}

void CPreclandManager::readConfigParameters() {
  const Json_de &jsonConfig =
      de::CConfigFile::getInstance().GetConfigJSON();

  // defaults
  m_allowed_modes = {VEHICLE_MODE_LAND, VEHICLE_MODE_RTL};
  m_allow_auto_land = true;
  m_max_target_age_us = 300000;
  m_min_send_interval_us = 100000;
  m_min_tags = 1;
  m_frame = MAV_FRAME_BODY_FRD;

  if (!jsonConfig.contains("precland") || !jsonConfig["precland"].is_object()) {
    m_enabled = false;
    return;
  }

  const Json_de &cfg = jsonConfig["precland"];

  if (cfg.contains("enabled") && cfg["enabled"].is_boolean()) {
    m_enabled = cfg["enabled"].get<bool>();
  }

  if (cfg.contains("allowed_modes") && cfg["allowed_modes"].is_array()) {
    m_allowed_modes.clear();
    for (const auto &m : cfg["allowed_modes"]) {
      if (m.is_number_integer())
        m_allowed_modes.push_back(m.get<int>());
    }
    if (m_allowed_modes.empty())
      m_allowed_modes = {VEHICLE_MODE_LAND, VEHICLE_MODE_RTL};
  }

  if (cfg.contains("allow_auto_land") && cfg["allow_auto_land"].is_boolean()) {
    m_allow_auto_land = cfg["allow_auto_land"].get<bool>();
  }

  if (cfg.contains("max_target_age_ms") &&
      cfg["max_target_age_ms"].is_number()) {
    m_max_target_age_us =
        (int64_t)cfg["max_target_age_ms"].get<double>() * 1000;
  }

  if (cfg.contains("max_send_hz") && cfg["max_send_hz"].is_number()) {
    const double hz = cfg["max_send_hz"].get<double>();
    if (hz > 0)
      m_min_send_interval_us = (int64_t)(1000000.0 / hz);
  }

  if (cfg.contains("min_tags") && cfg["min_tags"].is_number_integer()) {
    m_min_tags = cfg["min_tags"].get<int>();
  }

  // ArduPilot (AC_PrecLand_MAVLink) rejects every frame except BODY_FRD(12)
  // and LOCAL_FRD(20) with "Plnd: Frame not supported". de_precland's vector
  // is body-relative (attitude included), so BODY_FRD is the only correct
  // choice; LOCAL_FRD would make the FC skip attitude de-rotation.
  if (cfg.contains("frame") && cfg["frame"].is_number_integer() &&
      cfg["frame"].get<int>() != MAV_FRAME_BODY_FRD) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "PRECLAND:" << _INFO_CONSOLE_TEXT
              << " config frame=" << cfg["frame"].get<int>()
              << " ignored - only MAV_FRAME_BODY_FRD (12) is valid."
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
  m_frame = MAV_FRAME_BODY_FRD;
}

void CPreclandManager::onPreclandStatus(const int state) {
  m_state = state;
}

bool CPreclandManager::fn_isGateOpen(const int64_t capture_time_us,
                                     const int n_tags, const bool valid) {
  // A rejection is a real reason the FC is not being fed. Report it once per
  // transition so an aborted approach is diagnosable, instead of either
  // staying silent or spamming the console every frame. T11: the same
  // transition goes to the GCS - an operator mid-landing sees why the
  // precision-landing feed stopped, not just a console line.
  auto reject = [this](const char *reason) {
    if (m_gate_reason != reason) {
      m_gate_reason = reason;
      std::cout << _INFO_CONSOLE_BOLD_TEXT << "PRECLAND gate closed: "
                << _ERROR_CONSOLE_BOLD_TEXT_ << reason << _INFO_CONSOLE_TEXT
                << " (rejects=" << (m_gate_reject_count + 1)
                << " sent=" << m_sent_count << ")" << _NORMAL_CONSOLE_TEXT_
                << std::endl;
      de::fcb::CFCBFacade::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
          ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_WARNING,
          std::string("PRECLAND gate closed: ") + reason);
    }
    ++m_gate_reject_count;
    return false;
  };

  const ANDRUAV_VEHICLE_INFO &info =
      de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo();

  const int tracking_status =
      de::fcb::tracking::CTrackingManager::getInstance().getTrackingStatus();

  de::fcb::mission::CMissionManager &mission_manager =
      de::fcb::mission::CMissionManager::getInstance();

  const int64_t now = monotonicUsec();

  const PreclandGateInputs inputs = {
      m_enabled,
      info.is_armed,
      (int)info.flying_mode,
      m_allowed_modes,
      m_allow_auto_land,
      mission_manager.isCurrentItemLand(),
      (tracking_status == TrackingTarget_STATUS_TRACKING_ENABLED) ||
          (tracking_status == TrackingTarget_STATUS_TRACKING_DETECTED),
      valid,
      n_tags,
      m_min_tags,
      now - capture_time_us,
      m_max_target_age_us,
      now - m_last_send_time_us,
      m_min_send_interval_us};

  const PreclandGateDecision decision = preclandGateDecision(inputs);

  if (!decision.open) {
    if (decision.counted_reject)
      return reject(decision.reason);
    return false; // send-rate backstop: silent, never counted
  }

  if (decision.auto_land) {
    // announced once per land seq - it is the only record that
    // LANDING_TARGET flows because the FC mission sits on a NAV_LAND item
    const int current_seq = mission_manager.getCurrentMissionSeq();
    if (m_auto_land_gate_log_seq != current_seq) {
      m_auto_land_gate_log_seq = current_seq;
      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                << "PRECLAND gate open (auto land seq " << current_seq << ")"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      de::fcb::CFCBFacade::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
          ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_INFO,
          std::string("PRECLAND gate open (auto land seq ") +
              std::to_string(current_seq) + ")");
    }
    m_gate_reason.clear();
  } else if (!m_gate_reason.empty()) {
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "PRECLAND gate open"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::fcb::CFCBFacade::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
        ERROR_TYPE_ERROR_MODULE, NOTIFICATION_TYPE_INFO,
        "PRECLAND gate open");
    m_gate_reason.clear();
  }
  return true;
}

void CPreclandManager::onPreclandTarget(
    const double x, const double y, const double z, const double ax,
    const double ay, const int n_tags, const double rmse,
    const int64_t capture_time_us, const bool valid, const int target_num) {
  if (!fn_isGateOpen(capture_time_us, n_tags, valid))
    return;

  mavlink_message_t mavlink_message;
  const float q[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // unused for position target

  // Identity: de_mavlink owns the FC link, so it stamps the vehicle's own
  // sysid and the companion-computer compid. A hardcoded 255/190 is the
  // Mission Planner GCS identity and would collide with a real GCS on the
  // same link.
  const uint8_t src_sysid =
      (uint8_t)mavlinksdk::CVehicle::getInstance().getSysId();
  const uint8_t src_compid = (uint8_t)MAV_COMP_ID_ONBOARD_COMPUTER;

  // ArduPilot AC_PrecLand_MAVLink::handle_msg() (position_valid == 1) divides
  // (x,y,z) by `distance` to form the line-of-sight unit vector and silently
  // DROPS the packet when distance <= 0. There is no rangefinder in the
  // de_precland design, so distance must be the slant range |(x,y,z)|.
  const double distance = std::sqrt(x * x + y * y + z * z);
  if (!(distance > 0.0))
    return; // degenerate pose - the FC would discard it anyway

  // Angles in ArduPilot's convention, derived from the same vector so the
  // packet is self-consistent: the FC rebuilds (-tan(angle_y), tan(angle_x), 1)
  // when position_valid == 0. The ax/ay carried on PRECLAND_TARGET are
  // forward/right-based and do not match that convention, so they are not
  // forwarded.
  (void)ax;
  (void)ay;
  const float angle_x = (float)std::atan2(y, z);
  const float angle_y = (float)std::atan2(-x, z);

  mavlink_msg_landing_target_pack(
      src_sysid, src_compid,
      &mavlink_message, (uint64_t)capture_time_us, (uint8_t)target_num,
      m_frame, angle_x, angle_y,
      (float)distance, // slant range, REQUIRED by ArduPilot when position_valid=1
      0.0f, 0.0f, // size_x, size_y
      (float)x, (float)y, (float)z, q, LANDING_TARGET_TYPE_VISION_FIDUCIAL,
      1);   // position_valid

  mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);

  m_last_send_time_us = monotonicUsec();
  ++m_sent_count;

#ifdef DEBUG
  std::cout << _INFO_CONSOLE_TEXT << "PRECLAND LANDING_TARGET x=" << x
            << " y=" << y << " z=" << z << " n=" << n_tags << " rmse=" << rmse
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
}
