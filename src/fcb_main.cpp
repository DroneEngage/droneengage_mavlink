#include <csignal>
#include <cstdlib>
#include <iostream>

#include <mavlink_ftp_manager.h>
#include <mavlink_parameter_manager.h>
#include <mavlink_waypoint_manager.h>

#include "global.hpp"
#include "plog/Initializers/RollingFileInitializer.h"
#include <plog/Log.h>

#include "./de_common/helpers/colors.hpp"
#include "./de_common/helpers/helpers.hpp"
#include "./de_common/de_databus/sync_fire_events.hpp"
#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"
#include "./de_common/de_databus/sync_fire_events.hpp"

#include "fcb_modes.hpp"
#include "fcb_state_logic.hpp"

#include "fcb_main.hpp"

#include "./geofence/fcb_geo_fence_base.hpp"
#include "./geofence/fcb_geo_fence_manager.hpp"
#include "./swarm/fcb_swarm_leader.hpp"

#include "./geofence/fcb_geo_fence_base.hpp"
#include "./geofence/fcb_geo_fence_manager.hpp"
#include "./mission/mission_manager.hpp"
#include "./mission/nav_adapter.hpp"
#include "./tracking/fcb_tracking_manager.hpp"
#include "./precland/fcb_precland_manager.hpp"
#include "./geo/fcb_geo_projector.hpp"
#include "./payload/fcb_gripper.hpp"
#include "./fc_io/fcb_fc_io.hpp"
#include "./gnss/fcb_gnss_inject.hpp"
#include "./gnss/gnss_nmea.hpp"
#include "./gnss/ntrip_client.hpp"
#include "./gnss/rtcm_injector.hpp"
#include "./de_pilot/fcb_de_pilot_manager.hpp"
#include "./de_pilot/fcb_de_pilot_ap_adapter.hpp"
#include "./de_pilot/fcb_de_pilot_bf_adapter.hpp"
#include "./de_pilot/fcb_de_pilot_fc_adapter.hpp"
#ifdef DE_BETAFLIGHT
#include "./betaflight/fcb_betaflight_control.hpp"
#include "./betaflight/fcb_betaflight_msp_link.hpp"
#include "./de_pilot/fcb_de_pilot_bf_adapter.hpp"
#endif

using Json_de = nlohmann::json;
using namespace de::fcb;

#define UDP_PROXY_TIMEOUT 5000000

/**
 * @brief C4g/F6: comm-loss failsafe mode name -> ANDRUAV_UNIT_MODE.
 *  An unknown name falls back to RTL - a mis-typed config key must not
 *  silently disarm the failsafe.
 */
static int commLostFailsafeModeFromName (const std::string &mode_name) {
  if (mode_name == "rtl")        return VEHICLE_MODE_RTL;
  if (mode_name == "smart_rtl")  return VEHICLE_MODE_SMART_RTL;
  if (mode_name == "land")       return VEHICLE_MODE_LAND;
  if (mode_name == "loiter")     return VEHICLE_MODE_LOITER;
  if (mode_name == "pos_hold")   return VEHICLE_MODE_POS_HOLD;
  if (mode_name == "brake")      return VEHICLE_MODE_BRAKE;
  if (mode_name == "circle")     return VEHICLE_MODE_CIRCLE;
  if (mode_name == "auto")       return VEHICLE_MODE_AUTO;
  if (mode_name == "guided")     return VEHICLE_MODE_GUIDED;
  if (mode_name == "stabilize")  return VEHICLE_MODE_STABILIZE;
  if (mode_name == "alt_hold")   return VEHICLE_MODE_ALT_HOLD;
  if (mode_name == "fbwa")       return VEHICLE_MODE_FBWA;
  if (mode_name == "fbwb")       return VEHICLE_MODE_FBWB;
  if (mode_name == "cruise")     return VEHICLE_MODE_CRUISE;
  if (mode_name == "qrtl")       return VEHICLE_MODE_QRTL;
  if (mode_name == "qland")      return VEHICLE_MODE_QLAND;
  if (mode_name == "qloiter")    return VEHICLE_MODE_QLOITER;
  if (mode_name == "qstabilize") return VEHICLE_MODE_QSTABILIZE;
  return VEHICLE_MODE_RTL;
}

/**
 * @brief asks one Betaflight board for AUTOPILOT_VERSION. The version is
 *  the positive evidence for the position timestamp unit correction.
 */
static void requestBetaflightAutopilotVersion() {
  mavlink_command_long_t command_long = {};
  command_long.target_system =
      static_cast<uint8_t>(mavlinksdk::CVehicle::getInstance().getSysId());
  command_long.target_component =
      static_cast<uint8_t>(mavlinksdk::CVehicle::getInstance().getCompId());
  command_long.command = MAV_CMD_REQUEST_MESSAGE;
  command_long.confirmation = 0;
  command_long.param1 = static_cast<float>(MAVLINK_MSG_ID_AUTOPILOT_VERSION);
  command_long.param2 = 0.0f;
  command_long.param3 = 0.0f;
  command_long.param4 = 0.0f;
  command_long.param5 = 0.0f;
  command_long.param6 = 0.0f;
  command_long.param7 = 0.0f;

  mavlink_message_t mavlink_message;
  mavlink_msg_command_long_encode(255, MAV_COMP_ID_MISSIONPLANNER,
                                  &mavlink_message, &command_long);
  mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);
}

/**
 * @brief MV-0026: the GGA sentence the NTRIP client uploads to the
 *  caster - built from the FC's own GPS_RAW_INT (the RTK receiver
 *  position). Empty string when the FC has no 3D fix.
 */
static std::string ntripGgaFromFc() {
  const mavlinksdk::CVehicle &vehicle =
      mavlinksdk::CVehicle::getInstance();
  if (!vehicle.isFCBConnected()) return std::string();

  const mavlink_gps_raw_int_t &gps = vehicle.getMSGGPSRaw();
  if (gps.fix_type < 3) return std::string();

  const double hdop =
      (gps.eph == UINT16_MAX) ? 99.99 : static_cast<double>(gps.eph) / 100.0;
  return de::fcb::gnss::buildGgaSentence(
      gps.lat * 1e-7, gps.lon * 1e-7, gps.alt * 1e-3,
      static_cast<int>(gps.fix_type),
      static_cast<int>(gps.satellites_visible), hdop);
}

/**
 * @brief Message received from UDP Proxy
 *
 * @param udp_proxy
 * @param message
 * @param len
 */
void CFCBMain::OnMessageReceived(const de::comm::CUDPProxy *udp_proxy,
                                 const char *message, int len) {
  // Execute messages received by MP or QGC by forwarding it to FCB.

  if (!isUdpProxyMavlinkAvailable() || getAndruavVehicleInfo().is_gcs_blocked)
    return;

  const u_int64_t now = get_time_usec_monotonic();
  m_last_access_telemetry = now;

  mavlink_status_t status;
  mavlink_message_t mavlink_message;
  for (int i = 0; i < len; ++i) {
    // frame_char (not parse_char) keeps MAVLINK_FRAMING_BAD_SIGNATURE
    // distinguishable from an incomplete frame.
    const uint8_t msgReceived = mavlink_frame_char(
        MAVLINK_CHANNEL_TELEMETRY, message[i], &mavlink_message, &status);
    if (msgReceived != MAVLINK_FRAMING_OK) {
      if (m_udp_proxy_signing_required &&
          (msgReceived != MAVLINK_FRAMING_INCOMPLETE)) {
        m_udp_proxy_signer.countRejected();
      }
      continue;
    }
    if (m_udp_proxy_signing_required && !m_udp_proxy_signer.isReady()) {
      // require_signing without a valid key fails closed.
      m_udp_proxy_signer.countRejected();
      continue;
    }
    noteProxyMissionWrite(mavlink_message, now);
    if (m_fc_signer.isReady()) {
      // FC-leg signing: the parsed GCS frame is not repacked on send, so
      // it is re-stamped here - an unsigned or GCS-keyed frame would be
      // dropped by the FC.
      m_fc_signer.signMessage(mavlink_message);
    }
    mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);
  }
}

/**
 * @brief remember when the proxied GCS writes the FC mission (upload or
 *  clear), so the FC's ACK to it can be told apart from the ACK of a guided
 *  "Fly To Here" (a MISSION_ITEM with current=2, ACKed the same way).
 */
void CFCBMain::noteProxyMissionWrite(const mavlink_message_t &mavlink_message,
                                     const uint64_t now_us) {
  switch (mavlink_message.msgid) {
  case MAVLINK_MSG_ID_MISSION_COUNT:
    if (mavlink_msg_mission_count_get_mission_type(&mavlink_message) !=
        MAV_MISSION_TYPE_MISSION)
      return;
    break;
  case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
    const uint8_t type =
        mavlink_msg_mission_clear_all_get_mission_type(&mavlink_message);
    if (type != MAV_MISSION_TYPE_MISSION && type != MAV_MISSION_TYPE_ALL)
      return;
  } break;
  case MAVLINK_MSG_ID_MISSION_ITEM_INT:
    if (mavlink_msg_mission_item_int_get_current(&mavlink_message) == 2 ||
        mavlink_msg_mission_item_int_get_mission_type(&mavlink_message) !=
            MAV_MISSION_TYPE_MISSION)
      return;
    break;
  case MAVLINK_MSG_ID_MISSION_ITEM:
    if (mavlink_msg_mission_item_get_current(&mavlink_message) == 2 ||
        mavlink_msg_mission_item_get_mission_type(&mavlink_message) !=
            MAV_MISSION_TYPE_MISSION)
      return;
    break;
  default:
    return;
  }
  m_proxy_mission_write_us = now_us;
}

/**
 * @brief get connection type UDP or serial based on config file.
 *
 * @return int
 */
int CFCBMain::getConnectionType() const {
  std::string connection =
      trim(m_jsonConfig["fcb_connection_uri"]["type"].get<std::string>());

  connection = str_tolower(connection);

  std::size_t found = connection.find("serial");
  if (found != std::string::npos)
    return CONNECTION_TYPE_SERIAL;

  found = connection.find("udp");
  if (found != std::string::npos)
    return CONNECTION_TYPE_UDP;

  found = connection.find("tcp");
  if (found != std::string::npos)
    return CONNECTION_TYPE_TCP;

  return CONNECTION_TYPE_UNKNOWN;
}

/**
 * @brief MP-0460: install/remove the FC-leg signing context.
 * @details mavlink channel-status storage is per translation unit, so the
 *  gate cannot live on mavlink_get_channel_status(). The communicator
 *  applies the installed context at its send/receive choke points: every
 *  outbound frame is signed in place and every inbound frame is
 *  signature-checked before dispatch. A zeroed context (invalid key)
 *  fails closed - unsigned frames are rejected, signed frames never match
 *  the zero key, and outbound frames are dropped because
 *  MAVLINK_SIGNING_FLAG_SIGN_OUTGOING is clear.
 */
void CFCBMain::applyFCSigning() {
  if (m_fc_signing_wanted && m_fc_signer.isReady()) {
    mavlinksdk::comm::CMavlinkCommunicator::installLinkSigning(
        m_fc_signer.signing(), m_fc_signer.streams());
  } else if (m_fc_signing_blocked) {
    mavlinksdk::comm::CMavlinkCommunicator::installLinkSigning(
        &m_fc_signing_drop, &m_fc_signing_drop_streams);
  } else {
    mavlinksdk::comm::CMavlinkCommunicator::installLinkSigning(nullptr,
                                                             nullptr);
  }
}

/**
 * @brief sends SETUP_SIGNING so the FC loads our key and starts signing.
 * @details With the signer installed the communicator signs the frame at
 *  send; a FC without signing configured ignores the signature block, so
 *  this is safe to send in both cases. The FC persists the key, so
 *  resends only matter while the link is down (fresh FC boot).
 */
void CFCBMain::sendFCSetupSigning() {
  if (!m_fc_signing_wanted || !m_fc_signer.isReady()) return;

  // the FC may have restarted; relearn its stream so the first signed
  // frame after reboot is not rejected as a replay.
  m_fc_signer.resetStreams();

  mavlink_message_t mavlink_message;
  // sender sysid/compid match the GCS identity used by CMavlinkCommand
  // (255/190); target 0/0 = broadcast so the FC applies it on any sysid.
  mavlink_msg_setup_signing_pack(255, MAV_COMP_ID_MISSIONPLANNER,
                                 &mavlink_message, 0, 0,
                                 m_fc_signer.secretKey(),
                                 m_fc_signer.signingTimestamp());
  m_mavlink_sdk.sendMavlinkMessage(mavlink_message);
  m_fc_last_setup_signing_us = get_time_usec_monotonic();
}

/**
 * @brief per-second maintenance for the FC-leg signing: resend
 *  SETUP_SIGNING while no heartbeat is seen and report how many frames
 *  the signature check dropped.
 */
void CFCBMain::updateFCSigning() {
  if (!m_fc_signing_wanted && !m_fc_signing_blocked) return;

  if (m_fc_signing_wanted &&
      !mavlinksdk::CVehicle::getInstance().isFCBConnected()) {
    sendFCSetupSigning();
  }

  const uint32_t dropped_total =
      mavlinksdk::comm::CMavlinkCommunicator::linkSigningDroppedCount();
  if (dropped_total != m_fc_last_parse_errors) {
    const uint32_t dropped = dropped_total - m_fc_last_parse_errors;
    m_fc_last_parse_errors = dropped_total;
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
              << "FC link signing: dropped " << dropped
              << " unsigned/bad-signature frame(s)"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::warning)
        << "FC link signing: dropped " << dropped
        << " unsigned/bad-signature frame(s)";
  }
}

#ifdef DE_BETAFLIGHT
/**
 * @brief applies the separate standard MSP link configuration.
 * @details MSP stays independent of the MAVLink connection in
 *  fcb_connection_uri. A disabled or absent betaflight_msp block stops the
 *  link; an enabled block restarts it on the configured serial or TCP
 *  endpoint. The link worker owns polling, timeout and reconnect.
 */
void CFCBMain::applyBetaflightMspLinkConfig() {
  betaflight::CBetaflightMspLink &msp_link =
      betaflight::CBetaflightMspLink::getInstance();
  const betaflight::BetaflightMspLinkConfig msp_config =
      betaflight::betaflightMspLinkConfigFromJson(m_jsonConfig);

  if (!msp_config.enabled) {
    msp_link.stop();
    return;
  }

  if (!msp_link.start(msp_config)) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
              << "Betaflight MSP link configuration is invalid"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::error) << "Betaflight MSP link configuration is invalid";
    return;
  }

  std::cout << _INFO_CONSOLE_TEXT << "Betaflight MSP link initializing on "
            << msp_link.transportDescription() << _NORMAL_CONSOLE_TEXT_
            << std::endl;
  PLOG(plog::info) << "Betaflight MSP link initializing on "
                   << msp_link.transportDescription();
}
#else
void CFCBMain::applyBetaflightMspLinkConfig() {
}
#endif

/**
 * @brief actual connect to the board in UDP or serial.
 *
 * @return true
 * @return false
 */
bool CFCBMain::connectToFCB() {
  
  
  de::CConfigFile &cConfigFile = CConfigFile::getInstance();
  m_jsonConfig = cConfigFile.GetConfigJSON();
  
  // Stop any existing connection before creating a new one
  // This allows safe re-calling of connectToFCB without corrupting the connection
  m_mavlink_sdk.stop();

  m_connection_type = getConnectionType();

  switch (m_connection_type) {
  // TODO Add Checks here for JSON fields.
  case CONNECTION_TYPE_SERIAL: {
    bool dynamic = false;
    if (m_jsonConfig["fcb_connection_uri"].contains("dynamic")) {
      dynamic = m_jsonConfig["fcb_connection_uri"]["dynamic"].get<bool>();
    }
    std::cout << _INFO_CONSOLE_TEXT << "Serial Connection Initializing"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    m_mavlink_sdk.connectSerial(
        trim((m_jsonConfig["fcb_connection_uri"])["port"].get<std::string>()).c_str(),
        (m_jsonConfig["fcb_connection_uri"])["baudrate"].get<int>(), dynamic);
  }
    return true;

  case CONNECTION_TYPE_UDP:
    std::cout << _INFO_CONSOLE_TEXT << "UDP FCB-Connection Initializing"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    m_mavlink_sdk.connectUDP(
        (m_jsonConfig["fcb_connection_uri"])["ip"].get<std::string>().c_str(),
        (m_jsonConfig["fcb_connection_uri"])["port"].get<int>());
    return true;

  case CONNECTION_TYPE_TCP:
    std::cout << _INFO_CONSOLE_TEXT << "TCP FCB-Connection Initializing"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    m_mavlink_sdk.connectTCP(
        (m_jsonConfig["fcb_connection_uri"])["ip"].get<std::string>().c_str(),
        (m_jsonConfig["fcb_connection_uri"])["port"].get<int>());
    return true;

  default:
    throw "Connection to FCB is not in (serial, udp, tcp) ";
    break;
  }

  return false;
}

bool CFCBMain::init() {

  m_exit_thread = false;

#ifdef DE_ARDUPILOT
  de::fcb::depilot::setFCPilotAdapter(
      &de::fcb::depilot::ardupilotPilotAdapter());
#endif
#ifdef DE_BETAFLIGHT
  de::fcb::depilot::setFCPilotAdapter(
      &de::fcb::depilot::betaflightPilotAdapter());
#endif

  // Define module features

  de::CConfigFile &cConfigFile = CConfigFile::getInstance();
  m_jsonConfig = cConfigFile.GetConfigJSON();

  initVehicleChannelLimits();

  m_mavlink_optimizer.init(m_jsonConfig["message_timeouts"]);

  if (m_jsonConfig.contains("auto_optimization")) {
    m_mavlink_optimizer.initAuto(m_jsonConfig["auto_optimization"]);
  }

  if (m_jsonConfig.contains(
          "default_optimization_level")) { // TODO: convert this to inline as
                                           // validatefield
    m_mavlink_optimizer.setOptimizationLevel(
        m_jsonConfig["default_optimization_level"].get<int>());
    m_mavlink_optimizer.reset_timestamps();
  }

  if (m_jsonConfig.contains("udp_proxy_enabled")) { // TODO: convert this to
                                                    // inline as validatefield
    m_enable_udp_telemetry_in_config =
        m_jsonConfig["udp_proxy_enabled"].get<bool>();
  }

  if (m_jsonConfig.contains("udp_proxy_require_signing") &&
      m_jsonConfig["udp_proxy_require_signing"].is_boolean()) {
    m_udp_proxy_signing_required =
        m_jsonConfig["udp_proxy_require_signing"].get<bool>();
  }

  if (m_udp_proxy_signing_required) {
    std::string signing_key;
    if (validateField(m_jsonConfig, "udp_proxy_signing_key",
                      Json_de::value_t::string)) {
      signing_key = m_jsonConfig["udp_proxy_signing_key"].get<std::string>();
    }
    if (m_udp_proxy_signer.init(signing_key)) {
      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                << "UdpProxy: MAVLink2 signing REQUIRED - unsigned frames "
                   "will be dropped" << _NORMAL_CONSOLE_TEXT_ << std::endl;
      PLOG(plog::info) << "UdpProxy: MAVLink2 signing required";
    } else {
      // fail closed: with no valid key every inbound proxy frame is dropped.
      std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                << "UdpProxy: udp_proxy_require_signing is set but "
                   "udp_proxy_signing_key is missing or invalid (need 64 hex "
                   "chars) - ALL inbound proxy frames will be dropped"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      PLOG(plog::error) << "UdpProxy: signing required but key missing/invalid";
    }
  }

  // attach signing state to the channel the proxy parses on; nullptr when
  // signing is off or the key is invalid so parsing behaves as before.
  {
    mavlink_status_t *proxy_status =
        mavlink_get_channel_status(MAVLINK_CHANNEL_TELEMETRY);
    proxy_status->signing = m_udp_proxy_signer.signing();
    proxy_status->signing_streams = m_udp_proxy_signer.streams();
  }

  // MP-0460: MAVLink2 signing on the FC link. fc_signing_key: 64 hex chars
  // enables it; absent/empty keeps the unsigned link. A malformed key fails
  // closed (all inbound FC-link frames dropped).
  m_fc_signing_wanted = false;
  m_fc_signing_blocked = false;
  {
    std::string fc_signing_key;
    if (validateField(m_jsonConfig, "fc_signing_key",
                      Json_de::value_t::string)) {
      fc_signing_key = m_jsonConfig["fc_signing_key"].get<std::string>();
    }
    if (!fc_signing_key.empty()) {
      if (m_fc_signer.init(fc_signing_key, MAVLINK_CHANNEL_SERIAL)) {
        m_fc_signing_wanted = true;
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                  << "FC link: MAVLink2 signing enabled"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "FC link: MAVLink2 signing enabled";
      } else {
        m_fc_signing_blocked = true;
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "FC link: fc_signing_key is invalid (need 64 hex chars) "
                     "- ALL FC link frames will be dropped"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::error)
            << "FC link: fc_signing_key invalid; link dropped (fail closed)";
      }
    }
  }
  applyFCSigning();

  if (m_jsonConfig.contains("reload_tasks_on_every_reconnect") &&
      m_jsonConfig["reload_tasks_on_every_reconnect"].is_boolean()) {
    m_reload_tasks_on_every_reconnect =
        m_jsonConfig["reload_tasks_on_every_reconnect"].get<bool>();
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
              << _INFO_CONSOLE_BOLD_TEXT << " reload_tasks_on_every_reconnect "
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
              << _INFO_CONSOLE_BOLD_TEXT
              << (m_reload_tasks_on_every_reconnect ? "true" : "false")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  applyCommLostFailsafeConfig();
  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
            << _INFO_CONSOLE_BOLD_TEXT << " failsafe_on_comm_lost "
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
            << _INFO_CONSOLE_BOLD_TEXT
            << (m_failsafe_on_comm_lost ? "true" : "false")
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << " (mode "
            << _INFO_CONSOLE_BOLD_TEXT << m_failsafe_on_comm_lost_mode_name
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << ")"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  m_udp_proxy_requested_enabled = m_enable_udp_telemetry_in_config;

  if (m_jsonConfig.contains("tlog_enabled") && m_jsonConfig["tlog_enabled"].is_boolean()) {
    auto& tlog_enabled = m_jsonConfig["tlog_enabled"];
    m_vehicle.enableLog(tlog_enabled);
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
              << _INFO_CONSOLE_BOLD_TEXT << " tlog_enabled "
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
              << _INFO_CONSOLE_BOLD_TEXT << (tlog_enabled ? "true" : "false") 
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  if (m_jsonConfig.contains("mavlink_ids") && m_jsonConfig["mavlink_ids"].is_object()) {
    auto& mavlink_ids = m_jsonConfig["mavlink_ids"];
    
    if (mavlink_ids.contains("only_allow_ardupilot_sysid") &&
        mavlink_ids["only_allow_ardupilot_sysid"].is_number()) {
      const uint32_t sys_id = mavlink_ids["only_allow_ardupilot_sysid"].get<int>();
      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
                << _INFO_CONSOLE_BOLD_TEXT << " only_allow_ardupilot_sysid "
                << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
                << _INFO_CONSOLE_BOLD_TEXT << sys_id << _NORMAL_CONSOLE_TEXT_
                << std::endl;
      std::cout << _INFO_CONSOLE_BOLD_TEXT << "NOTE OTHER SYS-IDs will be"
                << _ERROR_CONSOLE_BOLD_TEXT_ << " IGNORED"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;

      m_vehicle.restrictMessageToSysID(sys_id);
    }

    if (mavlink_ids.contains("only_allow_ardupilot_compid") &&
        mavlink_ids["only_allow_ardupilot_compid"].is_number()) {
      const uint32_t comp_id = mavlink_ids["only_allow_ardupilot_compid"].get<int>();
      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
                << _ERROR_CONSOLE_BOLD_TEXT_ << " only_allow_ardupilot_compid "
                << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
                << _INFO_CONSOLE_BOLD_TEXT << comp_id << _NORMAL_CONSOLE_TEXT_
                << std::endl;
      std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "NOTE OTHER SYS-IDs will be"
                << _ERROR_CONSOLE_BOLD_TEXT_ << " IGNORED"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;

      m_vehicle.restrictMessageToCompID(comp_id);
    }

    if (mavlink_ids.contains("de_mavlink_gcs_id") &&
        mavlink_ids["de_mavlink_gcs_id"].is_number()) {
      const int32_t gcs_id = mavlink_ids["de_mavlink_gcs_id"].get<int>();
      std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
                << _INFO_CONSOLE_BOLD_TEXT << " de_mavlink_gcs_id "
                << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
                << _INFO_CONSOLE_BOLD_TEXT << gcs_id << _NORMAL_CONSOLE_TEXT_
                << std::endl;
      
      // Set GCS ID in vehicle, handle special cases
      m_vehicle.setGcsId(gcs_id);
    }
  }

  if (m_jsonConfig.contains("use_mavlink_ftp_mission") &&
      m_jsonConfig["use_mavlink_ftp_mission"].is_boolean()) {
    const bool use_mavlink_ftp_mission =
        m_jsonConfig["use_mavlink_ftp_mission"].get<bool>();
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Variable "
              << _INFO_CONSOLE_BOLD_TEXT << " use_mavlink_ftp_mission "
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << " is set to "
              << _INFO_CONSOLE_BOLD_TEXT << use_mavlink_ftp_mission
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    mavlinksdk::CMavlinkWayPointManager::getInstance()
        .setMissionFTPReadEnabled(use_mavlink_ftp_mission);
  }

  m_udp_telemetry_fixed_port = 0;

  if (m_enable_udp_telemetry_in_config == true) {
    de::CLocalConfigFile &cLocalConfigFile =
        de::CLocalConfigFile::getInstance();

    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "Udp Proxy: " << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Enabled"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::info) << "Udp Proxy Enabled";

    u_int16_t udp_proxy_fixed_port =
        cLocalConfigFile.getNumericField("udp_proxy_fixed_port");
    if (udp_proxy_fixed_port ==
        0xffff) { // not found in local config ... not that local config has
                  // higher priority than the user config.

      if (validateField(
              m_jsonConfig, "udp_proxy_fixed_port",
              Json_de::value_t::number_unsigned)) { // TODO: convert this to
                                                    // inline as validatefield
        udp_proxy_fixed_port = m_jsonConfig["udp_proxy_fixed_port"].get<int>();
        cLocalConfigFile.addNumericField("udp_proxy_fixed_port",
                                         udp_proxy_fixed_port);
        cLocalConfigFile.apply();
        m_udp_telemetry_fixed_port = udp_proxy_fixed_port;
      }
    } else {
      m_udp_telemetry_fixed_port = udp_proxy_fixed_port;
    }

    if (m_udp_telemetry_fixed_port != 0) {
      std::cout << _LOG_CONSOLE_BOLD_TEXT
                << "Udp Proxy fixed port is:" << _INFO_CONSOLE_TEXT
                << m_udp_telemetry_fixed_port << _NORMAL_CONSOLE_TEXT_
                << std::endl;
      PLOG(plog::info) << "Udp Proxy fixed port is:"
                       << m_udp_telemetry_fixed_port;
    } else {
      m_udp_telemetry_fixed_port = 0;
    }
  } else {
    std::cout << _LOG_CONSOLE_BOLD_TEXT
              << "Udp Proxy:" << _ERROR_CONSOLE_BOLD_TEXT_ << "Disabled"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::info) << "Udp Proxy Disabled";
  }

  if (connectToFCB() == true) {
    m_mavlink_sdk.start(this);
    sendFCSetupSigning();
  }
  applyBetaflightMspLinkConfig();

  de::fcb::mission::CMissionManager::getInstance().getAndruavMission().clear();

  // Initialize DE Pilot Manager
  de::fcb::depilot::CDEPilotManager::getInstance().init();

  // NTRIP client (MV-0026): caster RTCM bytes feed the same injector
  // the 6548 bus path uses; the client runs on its own thread so the
  // main loop never blocks on it.
  gnss::CNtripClient &ntrip_client = gnss::CNtripClient::getInstance();
  ntrip_client.setDataSink([](const uint8_t *data, const int length) {
    gnss::CRtcmInjector::getInstance().onBusData(data, length);
  });
  ntrip_client.setGgaProvider(&ntripGgaFromFc);
  ntrip_client.setReadyProbe([]() {
    return mavlinksdk::CVehicle::getInstance().isFCBConnected();
  });
  ntrip_client.apply(
      gnss::CNtripClient::settingsFromConfig(m_jsonConfig));
  
  m_andruav_vehicle_info.rc_sub_action = RC_SUB_ACTION::RC_SUB_ACTION_RELEASED;

  m_scheduler_thread = std::thread{[&]() { loopScheduler(); }};

  return true;
}

bool CFCBMain::uninit() {
  // exit thread.
  if (m_exit_thread == true) {
    std::cout << "m_exit_thread == true" << std::endl;
    return true;
  }

  m_exit_thread = true;

  m_scheduler_thread.join();

  // Stop the NTRIP client before the MAVLink SDK: its worker feeds the
  // RTCM injector which sends on the FC link.
  gnss::CNtripClient::getInstance().stop();

  // Stop the GCS UDP proxy before the MAVLink SDK: its receiver thread
  // forwards QGC/MP packets to the FCB via sendMavlinkMessage.
  m_udp_proxy.udp_client.stop();

#ifdef DE_BETAFLIGHT
  betaflight::CBetaflightMspLink::getInstance().stop();
#endif

  // Stop the MAVLink read thread (must be after the scheduler join and the
  // proxy stop so nothing calls sendMavlinkMessage on the reset communicator).
  m_mavlink_sdk.stop();

#ifdef DEBUG
  std::cout << __FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: ~CFCBMain  Scheduler Thread Off"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  return true;
}

void CFCBMain::initVehicleChannelLimits() { readConfigParameters(); }

void CFCBMain::readConfigParameters() {
  de::CConfigFile &cConfigFile = CConfigFile::getInstance();
  m_jsonConfig = cConfigFile.GetConfigJSON();

  if (m_jsonConfig.contains("rc_block_channel")) {
    m_andruav_vehicle_info.rc_block_channel =
        m_jsonConfig["rc_block_channel"].get<int>();

    if (m_andruav_vehicle_info.rc_block_channel >= 0) {
      std::cout << _LOG_CONSOLE_BOLD_TEXT << "RC Blocking is "
                << _ERROR_CONSOLE_BOLD_TEXT_ << "enabled "
                << _INFO_CONSOLE_BOLD_TEXT
                << "at channel: " << _INFO_CONSOLE_BOLD_TEXT
                << std::to_string(m_andruav_vehicle_info.rc_block_channel)
                << _ERROR_CONSOLE_BOLD_TEXT_ << " - IMPORTANT"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
  } else {
    m_andruav_vehicle_info.rc_block_channel = -1;
  }

  if (!m_jsonConfig.contains("rc_channels") ||
      !m_jsonConfig["rc_channels"].contains("rc_channel_enabled") ||
      !m_jsonConfig["rc_channels"].contains("rc_channel_reverse") ||
      !m_jsonConfig["rc_channels"].contains("rc_channel_limits_max") ||
      !m_jsonConfig["rc_channels"].contains("rc_channel_limits_min")) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "RC Channels are not defined."
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _INFO_CONSOLE_TEXT << "..... Assuming default values."
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _INFO_CONSOLE_TEXT << "..... Please define values for safety."
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    m_rcmap_channels_info.use_smart_rc = true;
    memset(m_andruav_vehicle_info.rc_channels_enabled, true,
           RC_CHANNELS_MAX * sizeof(bool));
    memset(m_andruav_vehicle_info.rc_channels_reverse, false,
           RC_CHANNELS_MAX * sizeof(bool));
    memset(m_andruav_vehicle_info.rc_channels_min, (int16_t)1000,
           RC_CHANNELS_MAX * sizeof(int16_t));
    memset(m_andruav_vehicle_info.rc_channels_max, (int16_t)2000,
           RC_CHANNELS_MAX * sizeof(int16_t));

    return;
  }

  // Apply RC Channels settings - non smart rc section.
  int index = 0;
  const Json_de rc_channels = m_jsonConfig["rc_channels"];
  Json_de values;

  values = rc_channels["rc_channel_enabled"];
  for (auto it = values.begin(); it != values.end(); ++it) {
    m_andruav_vehicle_info.rc_channels_enabled[index] = *it == 1 ? true : false;
    index++;
  }

  index = 0;
  values = rc_channels["rc_channel_reverse"];
  for (auto it = values.begin(); it != values.end(); ++it) {
    m_andruav_vehicle_info.rc_channels_reverse[index] = *it == 1 ? true : false;
    index++;
  }

  index = 0;
  values = rc_channels["rc_channel_limits_max"];
  for (auto it = values.begin(); it != values.end(); ++it) {
    m_andruav_vehicle_info.rc_channels_max[index] = *it;
    index++;
  }

  index = 0;
  values = rc_channels["rc_channel_limits_min"];
  for (auto it = values.begin(); it != values.end(); ++it) {
    m_andruav_vehicle_info.rc_channels_min[index] = *it;
    index++;
  }

  if (rc_channels.contains("rc_smart_channels")) {
    if (rc_channels["rc_smart_channels"].contains("active")) {
      m_rcmap_channels_info.use_smart_rc =
          rc_channels["rc_smart_channels"]["active"].get<bool>();
    } else {
      m_rcmap_channels_info.use_smart_rc = true;
    }

    if ((m_rcmap_channels_info.use_smart_rc == true) &&
        (m_rcmap_channels_info.is_valid)) {
#ifdef DDEBUG
      std::cout << _LOG_CONSOLE_BOLD_TEXT << "RC Smart Channels are"
                << _SUCCESS_CONSOLE_BOLD_TEXT_ << " enabled."
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

      // re-adjust rcmapped channels
      if (rc_channels["rc_smart_channels"].contains("rc_channel_limits_max")) {
        values = rc_channels["rc_smart_channels"]["rc_channel_limits_max"];
        auto it = values.begin();
        m_andruav_vehicle_info
            .rc_channels_max[m_rcmap_channels_info.rcmap_roll] = *it++;
        m_andruav_vehicle_info
            .rc_channels_max[m_rcmap_channels_info.rcmap_pitch] = *it++;
        m_andruav_vehicle_info
            .rc_channels_max[m_rcmap_channels_info.rcmap_throttle] = *it++;
        m_andruav_vehicle_info
            .rc_channels_max[m_rcmap_channels_info.rcmap_yaw] = *it;
      }

      if (rc_channels["rc_smart_channels"].contains("rc_channel_limits_min")) {
        values = rc_channels["rc_smart_channels"]["rc_channel_limits_min"];
        auto it = values.begin();
        m_andruav_vehicle_info
            .rc_channels_min[m_rcmap_channels_info.rcmap_roll] = *it++;
        m_andruav_vehicle_info
            .rc_channels_min[m_rcmap_channels_info.rcmap_pitch] = *it++;
        m_andruav_vehicle_info
            .rc_channels_min[m_rcmap_channels_info.rcmap_throttle] = *it++;
        m_andruav_vehicle_info
            .rc_channels_min[m_rcmap_channels_info.rcmap_yaw] = *it;
      }

      if (rc_channels["rc_smart_channels"].contains("rc_channel_enabled")) {
        values = rc_channels["rc_smart_channels"]["rc_channel_enabled"];
        auto it = values.begin();
        m_andruav_vehicle_info
            .rc_channels_enabled[m_rcmap_channels_info.rcmap_roll] =
            *it++ == 1 ? true : false;
        m_andruav_vehicle_info
            .rc_channels_enabled[m_rcmap_channels_info.rcmap_pitch] =
            *it++ == 1 ? true : false;
        m_andruav_vehicle_info
            .rc_channels_enabled[m_rcmap_channels_info.rcmap_throttle] =
            *it++ == 1 ? true : false;
        m_andruav_vehicle_info
            .rc_channels_enabled[m_rcmap_channels_info.rcmap_yaw] =
            *it == 1 ? true : false;
      }
    }
  }

  if (m_rcmap_channels_info.use_smart_rc == false) {
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "RC Smart Channels is "
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << "DISABLED"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  } else {
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "RC Smart Channels is "
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ENABLED"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
}

betaflight::ModuleFlightControllerFamily CFCBMain::getModuleFlightControllerFamily() const
{
#ifdef DE_BETAFLIGHT
  return betaflight::ModuleFlightControllerFamily::BETAFLIGHT;
#else
  return betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4;
#endif
}

betaflight::ControlAuthorization CFCBMain::getControlAuthorization() const
{
  return betaflight::authorizeControl(
      getModuleFlightControllerFamily(),
      m_vehicle.getAutopilotType(),
      m_vehicle.hasVehicleIdentity());
}

bool CFCBMain::isFlightControllerCommandSupported(
    const betaflight::CommandCapability capability,
    std::string *refusal_reason) const
{
  const betaflight::ControlAuthorization authorization = getControlAuthorization();

  if (authorization == betaflight::ControlAuthorization::LEGACY_ALLOWED)
  {
    return true;
  }

  if (authorization == betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY)
  {
    if (refusal_reason != nullptr)
    {
      *refusal_reason = "flight controller identity is ambiguous";
    }
    return false;
  }

  if (authorization == betaflight::ControlAuthorization::INCOMPATIBLE_CONTROLLER)
  {
    if (refusal_reason != nullptr)
    {
      *refusal_reason = "flight controller is incompatible with this module";
    }
    return false;
  }

#ifdef DE_BETAFLIGHT
  if (capability == betaflight::CommandCapability::DE_PILOT)
  {
    const betaflight::BetaflightControlConfig control_config =
        betaflight::betaflightControlConfigFromJson(m_jsonConfig);
    const betaflight::BetaflightMspLinkConfig msp_config =
        betaflight::betaflightMspLinkConfigFromJson(m_jsonConfig);
    if (control_config.enabled && control_config.valid && msp_config.enabled)
    {
      return true;
    }

    if (refusal_reason != nullptr)
    {
      if (!control_config.enabled)
      {
        *refusal_reason = "Betaflight DE-Pilot control is disabled in betaflight_control";
      }
      else if (!control_config.valid)
      {
        *refusal_reason = "Betaflight DE-Pilot control configuration is invalid: "
            + control_config.invalid_reason;
      }
      else
      {
        *refusal_reason = "Betaflight MSP control link is disabled";
      }
    }
    return false;
  }
#endif

  if (!betaflight::betaflightCommandSupported(capability))
  {
    if (refusal_reason != nullptr)
    {
      *refusal_reason = std::string("Betaflight does not support ")
          + betaflight::commandCapabilityName(capability);
    }
    return false;
  }

  return true;
}

bool CFCBMain::isMissionControlAllowed(std::string *refusal_reason) const
{
  if (betaflight::missionControlAllowed(
          getModuleFlightControllerFamily(),
          m_vehicle.getAutopilotType(),
          m_vehicle.hasVehicleIdentity()))
  {
    return true;
  }

  if (refusal_reason != nullptr)
  {
    *refusal_reason = "mission control is available only for ArduPilot or a generic ArduPilot-compatible identity";
  }
  return false;
}

bool CFCBMain::isRawMavlinkCommandSupported(
    const mavlink_message_t& mavlink_message,
    std::string *refusal_reason) const
{
  uint16_t mavlink_command = 0;
  float param1 = 0.0f;
  float param2 = 0.0f;

  if (mavlink_message.msgid == MAVLINK_MSG_ID_COMMAND_LONG)
  {
    mavlink_command_long_t command_long {};
    mavlink_msg_command_long_decode(&mavlink_message, &command_long);
    mavlink_command = command_long.command;
    param1 = command_long.param1;
    param2 = command_long.param2;
  }
  else if (mavlink_message.msgid == MAVLINK_MSG_ID_COMMAND_INT)
  {
    mavlink_command_int_t command_int {};
    mavlink_msg_command_int_decode(&mavlink_message, &command_int);
    mavlink_command = command_int.command;
    param1 = command_int.param1;
    param2 = command_int.param2;
  }
  else
  {
    return true;
  }

  const betaflight::ControlAuthorization authorization = getControlAuthorization();
  if (authorization == betaflight::ControlAuthorization::LEGACY_ALLOWED)
  {
    return true;
  }

  if (authorization != betaflight::ControlAuthorization::BETAFLIGHT_ALLOWED)
  {
    if (refusal_reason != nullptr)
    {
      *refusal_reason =
          (authorization == betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY)
              ? "flight controller identity is ambiguous"
              : "flight controller is incompatible with this module";
    }
    return false;
  }

  if (!betaflight::betaflightMavlinkCommandSupported(mavlink_command, param1, param2))
  {
    if (refusal_reason != nullptr)
    {
      *refusal_reason = "Betaflight does not support MAVLink command "
          + std::to_string(mavlink_command);
    }
    return false;
  }

  return true;
}

void CFCBMain::reportBetaflightModeCommandTerminal()
{
  const betaflight::ModeCommandStatus terminal_status =
      m_betaflight_mode_tracker.consumeTerminalStatus();

  if ((terminal_status == betaflight::ModeCommandStatus::IDLE) ||
      (terminal_status == betaflight::ModeCommandStatus::SUCCEEDED))
  {
    return;
  }

  const std::string error_text = betaflight::modeCommandStatusText(terminal_status);
  PLOG(plog::error) << error_text;
  std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  m_fcb_facade.sendErrorMessage(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
      0,
      ERROR_TYPE_LO7ETTA7AKOM,
      NOTIFICATION_TYPE_ERROR,
      error_text);
}

bool CFCBMain::requestFlightMode(const int& andruav_unit_mode,
                                 const std::string& command_source)
{
  const betaflight::ControlAuthorization authorization = getControlAuthorization();

  if ((authorization == betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY) ||
      (authorization == betaflight::ControlAuthorization::INCOMPATIBLE_CONTROLLER))
  {
    const std::string error_text =
        (authorization == betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY)
            ? "Mode change refused: flight controller identity is ambiguous"
            : "Mode change refused: flight controller is incompatible with this module";
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text << " ["
              << command_source << "]" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    m_fcb_facade.sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
        0,
        ERROR_TYPE_LO7ETTA7AKOM,
        NOTIFICATION_TYPE_ERROR,
        error_text);
    return false;
  }

  if (authorization == betaflight::ControlAuthorization::BETAFLIGHT_ALLOWED)
  {
    const betaflight::ModeCommandStart start_result =
        m_betaflight_mode_tracker.start(
            m_vehicle.getAutopilotType(),
            andruav_unit_mode,
            get_time_usec_monotonic());

    if (start_result.status != betaflight::ModeCommandStatus::WAITING_ACK)
    {
      reportBetaflightModeCommandTerminal();
      return false;
    }

    mavlinksdk::CMavlinkCommand::getInstance().doSetMode(
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        start_result.betaflight_mode,
        0);
    return true;
  }

  uint32_t flight_controller_mode = 0;
  uint32_t flight_controller_custom_mode = E_UNDEFINED_MODE;
  uint32_t flight_controller_custom_sub_mode = 0;
  CFCBModes::getFlightControllerMode(
      andruav_unit_mode,
      m_andruav_vehicle_info.vehicle_type,
      static_cast<MAV_AUTOPILOT>(m_vehicle.getAutopilotType()),
      flight_controller_mode,
      flight_controller_custom_mode,
      flight_controller_custom_sub_mode);

  if (flight_controller_custom_mode == E_UNDEFINED_MODE)
  {
    const std::string error_text = "Mode change refused: mode is not supported for this vehicle";
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text << " ["
              << command_source << "]" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    m_fcb_facade.sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
        0,
        ERROR_TYPE_LO7ETTA7AKOM,
        NOTIFICATION_TYPE_ERROR,
        error_text);
    return false;
  }

  mavlinksdk::CMavlinkCommand::getInstance().doSetMode(
      flight_controller_mode,
      flight_controller_custom_mode,
      flight_controller_custom_sub_mode);
  return true;
}

/**
 * @brief Send periodic RCControl values to FCB board to avoid timeout.
 *
 *
 */
void CFCBMain::remoteControlSignal() {
  if (!m_andruav_vehicle_info.rc_command_active)
    return;
    
  // Disable RC command sending during DEPilot operations to prevent interference
  if (!de::fcb::depilot::CDEPilotManager::getInstance().getAllowRCControl()) {
    return;
  }
  
  const u_int64_t now = get_time_usec_monotonic();

  switch (m_andruav_vehicle_info.rc_sub_action) {
  case RC_SUB_ACTION::RC_SUB_ACTION_RELEASED: {
    // should ignore these values.
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_CENTER_CHANNELS: {
    // should ignore these values.
    mavlinksdk::CMavlinkCommand::getInstance().sendRCChannels(
        m_andruav_vehicle_info.rc_channels, RC_CHANNELS_MAX);
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_FREEZE_CHANNELS: {
    // should ignore these values.
    mavlinksdk::CMavlinkCommand::getInstance().sendRCChannels(
        m_andruav_vehicle_info.rc_channels, RC_CHANNELS_MAX);
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS: {
    // if no RC message has been received since a while change to BreakMode.
    // unless you are in LANDED mode.
    if (now - m_andruav_vehicle_info.rc_command_last_update_time >
        m_rcmap_channels_info.rc_override_time) {
      if (m_andruav_vehicle_info.flying_mode != VEHICLE_MODE_LAND) {
        m_andruav_vehicle_info.rc_command_active = false;

        releaseRemoteControl();

        requestFlightMode(VEHICLE_MODE_BRAKE, "rc timeout");
      }
      return;
    }
    mavlinksdk::CMavlinkCommand::getInstance().sendRCChannels(
        m_andruav_vehicle_info.rc_channels, RC_CHANNELS_MAX);
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS_GUIDED: {
    if (now - m_andruav_vehicle_info.rc_command_last_update_time >
        m_rcmap_channels_info.rc_override_time) {
      releaseRemoteControl();

      requestFlightMode(VEHICLE_MODE_BRAKE, "guided rc timeout");
      return;
    }
  } break;
  }
}

#ifdef DEBUG
/**
 * @brief DEBUG self-check for the MAVLink FTP client: when the env var
 * DE_FTP_TEST_FILE names an FC file (e.g. "@MISSION/mission.dat"), one
 * FTP read runs on each FCB connect and progress/result are logged.
 */
static void ftpReadSelfTest() {
  static int s_ftp_test_runs = 0;
  const char *path = getenv("DE_FTP_TEST_FILE");
  if (path == nullptr || path[0] == 0) return;
  if (s_ftp_test_runs++ > 0) return;  // once per process is enough

  const std::string file_path(path);
  std::cout << _INFO_CONSOLE_TEXT << "FTP self-test: reading "
            << file_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
  mavlinksdk::CMavlinkFTPManager::getInstance().readFile(
      file_path,
      [](uint32_t received, uint32_t total) {
        std::cout << _INFO_CONSOLE_TEXT << "FTP self-test: progress "
                  << received << "/" << total << _NORMAL_CONSOLE_TEXT_
                  << std::endl;
      },
      [file_path](const std::vector<uint8_t> &data,
                  mavlinksdk::FTP_ERROR error) {
        uint32_t crc = 0;
        for (uint8_t byte : data) crc = (crc + byte) & 0xFFFFFF;
        std::cout << _INFO_CONSOLE_TEXT << "FTP self-test: done "
                  << file_path << " error=" << (int)error << " bytes="
                  << data.size() << " sum24=0x" << std::hex << crc << std::dec
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "FTP self-test done path=" << file_path
                         << " error=" << (int)error << " bytes=" << data.size();
      });
}
#endif

/**
 * @brief A separate thread schedular for calling recurring tasks.
 *
 */
void CFCBMain::loopScheduler() {
  swarm::CSwarmLeader &fcb_swarm_leader = swarm::CSwarmLeader::getInstance();

  while (!m_exit_thread) {
    // timer each 10m sec.
    wait_time_nsec(0, 10000000);

    m_counter++;

#ifdef DE_BETAFLIGHT
    if (m_counter % 5 == 0) { // each 50 msec
      // Stock MSP override freshness is 300 ms. A 20 Hz DE-Pilot update
      // leaves timing margin; every cycle computes a fresh demand.
      if (de::fcb::depilot::CDEPilotManager::getInstance().getActive()) {
        updateDEPilotOperations();
      }
    }
#endif

    if (m_counter % 10 == 0) { // each 100 msec
      fcb_swarm_leader.handleSwarmsAsLeader();

      // P2-04: nav adapter action deadlines / resend / mode-status diff
      mission::CNavAdapter::getInstance().onTick();

      // MAVLink FTP request timeouts / retries
      mavlinksdk::CMavlinkFTPManager::getInstance().onTick();

      m_betaflight_mode_tracker.tick(get_time_usec_monotonic());
      reportBetaflightModeCommandTerminal();

      // P3-07: geo projector housekeeping (state refresh, ~1 Hz inside)
      geo::CGeoProjector::getInstance().tick();

      // MV-0024: GPS_INPUT resend at 10 Hz (the FC GPS goes unhealthy
      // below ~5 Hz, so the newest fix is re-sent, not sent once)
      gnss::CGnssInjectManager::getInstance().onTick();

#ifndef DE_BETAFLIGHT
      // Update DRONEENGAGE_PILOT operations
      if (de::fcb::depilot::CDEPilotManager::getInstance().getActive()) {
        updateDEPilotOperations();
      }
#endif
    }

    if (m_counter % 20 == 0) { // each 200 msec
      remoteControlSignal();
      
      
    }

    if (m_counter % 30 == 0) { // each 300 msec
      m_fcb_facade.sendLocationInfo();
    }

    if (m_counter % 50 == 0) {
      m_fcb_facade.sendNavInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      geofence::CGeoFenceManager::getInstance().updateGeoFenceHitStatus();

      // called each second group #1
      m_fcb_facade.sendGPSInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      checkBlockedStatus();

      heartbeatCamera();

      if (m_vehicle.hasLidarAltitude()) {
        m_fcb_facade.sendDistanceSensorInfo(
            std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
            m_vehicle.getLidarAltitude());
      }
    }

    // .................
    if (m_counter % 100 == 0) { // 1 sec
#ifdef DE_BETAFLIGHT
      betaflight::MspIdentity betaflight_identity;
      if (betaflight::CBetaflightMspLink::getInstance().readIdentity(betaflight_identity) &&
          betaflight_identity.variant_valid &&
          (betaflight_identity.variant == "BTFL") &&
          betaflight_identity.fc_version_valid) {
        m_vehicle.setBetaflightMspFirmwareVersion(
            betaflight_identity.fc_major,
            betaflight_identity.fc_minor,
            betaflight_identity.fc_patch);
      }
#endif

      updateFCSigning();
      m_fcb_facade.sendWindInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      m_fcb_facade.sendTerrainReport(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));

      // MV-0024: 6549 injection status at 1 Hz while a source is recent
      gnss::CGnssInjectManager::getInstance().onStatusTick();
    }

    if (m_counter % 500 == 0) { // 5 sec

      // DE-0200: de_comm consumes module registrations, so no rejoin
      // broadcast exists - replay the armed/flying state on this slow
      // cadence and a module that restarts with the FC link up relearns
      // it within one period (release gate reopens).
      if (de::fcb::vehicleStateReplayDue(m_counter) &&
          m_andruav_vehicle_info.use_fcb) {
        sendVehicleStateReplay();
      }

      // no need to send it faster as it is sent by an event  if there is an
      // important change in the values.
      m_fcb_facade.sendEKFInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      m_fcb_facade.sendVibrationInfo(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      m_fcb_facade.sendPowerInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      const bool fcb_connected =
          mavlinksdk::CVehicle::getInstance().isFCBConnected();

      if (fcb_connected != m_fcb_connected) {
        m_fcb_connected = fcb_connected;
        m_fcb_facade.API_IC_sendID(std::string());

        #ifdef DEBUG
        if (m_fcb_connected) ftpReadSelfTest();
        #endif
      }

      de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
      const bool updated = cConfigFile.fileUpdated();
      if (updated) {
        cConfigFile.reloadFile();
        applyRuntimeConfig();

        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ "Config file updated"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;

        // call modules needs to reload parameters

        if (connectToFCB() == true) {
          m_mavlink_sdk.start(this);
          sendFCSetupSigning();
        }
        applyBetaflightMspLinkConfig();

        initVehicleChannelLimits();

        de::fcb::tracking::CTrackingManager &cTracking_manager =
            de::fcb::tracking::CTrackingManager::getInstance();
        cTracking_manager.reloadParametersIfConfigChanged();

        de::fcb::precland::CPreclandManager &cPrecland_manager =
            de::fcb::precland::CPreclandManager::getInstance();
        cPrecland_manager.reloadParametersIfConfigChanged();

        de::fcb::depilot::CDEPilotManager &cDepilot_manager =
            de::fcb::depilot::CDEPilotManager::getInstance();
        cDepilot_manager.reloadParametersIfConfigChanged();
      }
    }

    if (m_counter % 1000 == 0) { // 10 sec
      m_fcb_facade.API_IC_sendID(std::string());
      m_fcb_facade.sendDistanceSensorInfo(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
      m_fcb_facade.sendMissionCurrent(std::string());
    }

    if (m_counter % 1500 == 0) { // 15 sec

      
    }
  }

  return;
}

/**
 * @brief Message received from FCB
 *
 * @param mavlink_message
 */
void CFCBMain::OnMessageReceived(const mavlink_message_t &mavlink_message, const bool& processed_by_vehicle) {

  // P3-07: feed the geo projector's pose ring buffer
  geo::CGeoProjector::getInstance().onMavlinkMessage(mavlink_message);

  // B9: feed rc_<ch> inputs of the fc_io surface
  fcio::CFCIOProvider::getInstance().onMavlinkMessage(mavlink_message);

  switch (mavlink_message.msgid) {
  case MAVLINK_MSG_ID_HEARTBEAT:
    // only process heartbeat if it was validated by vehicle layer
    if (processed_by_vehicle) {
      // this mavlink_message can be from internal components such as camera or
      // ADSB check msg_heartbeat.type  before parsing or rely on the vehicle
      // stored heartbeat message.
      OnHeartBeat();
    }
    break;

  case MAVLINK_MSG_ID_COMMAND_LONG:
    // only process command_long if it was validated by vehicle layer
    if (processed_by_vehicle) {
      mavlink_command_long_t command_long;
      mavlink_msg_command_long_decode(&mavlink_message, &(command_long));

      OnCommandLong(command_long);
    }
    break;
  }

  if (isUdpProxyMavlinkAvailable()) {
    // if streaming active check each message to forward. Messages are forwarded regardless of the processed_by_vehicle flag.
    // of being processed by vehicle or not.
    if (m_mavlink_optimizer.shouldForwardThisMessage(mavlink_message)) {
      // UdpProxy
      const u_int64_t now = get_time_usec_monotonic();
      const u_int64_t last_access_duration = (now - m_last_access_telemetry);

      // stop sending mavlink if no one is sending back. except heartbeat
      // messages.
      if ((last_access_duration < UDP_PROXY_TIMEOUT) ||
          (mavlink_message.msgid == MAVLINK_MSG_ID_HEARTBEAT)) {
        const std::int64_t send_result =
            m_fcb_facade.sendUdpProxyMavlink(
                mavlink_message, m_udp_proxy.udp_client,
                m_udp_proxy_signing_required ? &m_udp_proxy_signer
                                             : nullptr);
        // feeds the AUTO optimization-level controller (no-op otherwise).
        if (m_mavlink_optimizer.recordSendFeedback(send_result)) {
          // AUTO changed the effective level: push it to GCS so the
          // webclient speed-line reflects it without waiting for a poll.
          sendUdpProxyStatus(std::string());
        }
      }
    }
  }

  return;
}

void CFCBMain::OnConnected(const bool &connected) {
  if (m_andruav_vehicle_info.use_fcb != connected) {
    m_andruav_vehicle_info.use_fcb = connected;
    
    Json_de mavlink_event_message = Json_de::object();
    if (connected) {
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_CONNECTED, mavlink_event_message, false);
      // DE-0187: armed/flying only fire on a state change, so a listener
      // that failed closed on DRONE_DISCONNECTED (or restarted while the
      // link stayed up) never re-learns the state - replay both now
      sendVehicleStateReplay();
    } else {
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_DISCONNECTED, mavlink_event_message, false);
    }
  }

  return;
}

/**
 * @brief replays the current armed/flying state as DRONE_* events.
 * Covers DE-0187 (FC link reconnect) and DE-0200 (slow periodic replay
 * so a module that rejoins the bus relearns the state - de_comm
 * consumes module registrations, no rejoin broadcast exists).
 *
 */
void CFCBMain::sendVehicleStateReplay() {
  const auto event_names = de::fcb::vehicleStateEventNames(
      m_andruav_vehicle_info.is_armed, m_andruav_vehicle_info.is_flying);

  Json_de mavlink_event_message = Json_de::object();
  mavlink_event_message["r"] = m_andruav_vehicle_info.is_ready_to_arm;
  m_fcb_facade.sendSyncFireEvent(std::string(), event_names.first,
                                 mavlink_event_message, false);
  mavlink_event_message.erase("r");
  m_fcb_facade.sendSyncFireEvent(std::string(), event_names.second,
                                 mavlink_event_message, false);
}

/**
 * @brief called locally used for ticking.
 *
 */
void CFCBMain::OnHeartBeat() {
  if (m_andruav_vehicle_info.is_flying) {
    m_andruav_vehicle_info.flying_last_start_time =
        (get_time_usec_monotonic() - m_last_start_flying);
  }

  return;
}

void CFCBMain::OnCommandLong(const mavlink_command_long_t &command_long) {
  switch (command_long.command) {
  case MAV_CMD_DO_DIGICAM_CONTROL:
    m_fcb_facade.internalCommand_takeImage();
    break;

  default:
    break;
  }
}

/**
 * @brief Called when HearBeat is received for the first time.
 *
 * @param heartbeat
 */
void CFCBMain::OnHeartBeat_First(const mavlink_heartbeat_t &heartbeat) {
  m_andruav_vehicle_info.vehicle_type =
      CFCBModes::getAndruavVehicleType(heartbeat.type);
  m_andruav_vehicle_info.autopilot = heartbeat.autopilot;

  m_andruav_vehicle_info.gps_mode = GPS_MODE_FCB;

  m_fcb_facade.API_IC_sendID(std::string());

  // request home location
  mavlinksdk::CMavlinkCommand::getInstance().requestHomeLocation();

  if (heartbeat.autopilot == betaflight::AUTOPILOT_BETAFLIGHT_ID) {
    requestBetaflightAutopilotVersion();
  }

  return;
}

void CFCBMain::OnHeartBeat_Resumed(const mavlink_heartbeat_t &heartbeat) {
  m_andruav_vehicle_info.vehicle_type =
      CFCBModes::getAndruavVehicleType(heartbeat.type);
  m_andruav_vehicle_info.autopilot = heartbeat.autopilot;

  m_fcb_facade.API_IC_sendID(std::string());

  if (heartbeat.autopilot == betaflight::AUTOPILOT_BETAFLIGHT_ID) {
    requestBetaflightAutopilotVersion();
  }

  return;
}

void CFCBMain::OnBoardRestarted() {
  std::cout << std::endl
            << _ERROR_CONSOLE_BOLD_TEXT_ << "Flight Controller Restarted"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  Json_de mavlink_event_message = Json_de::object();
  m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_FCB_RESTARTED, mavlink_event_message, false);
            
  m_fcb_facade.sendErrorMessage(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_TYPE_LO7ETTA7AKOM,
      NOTIFICATION_TYPE_ERROR, "FCB board has been restarted");

  return;
}

void CFCBMain::OnArmed(const bool &armed, const bool &ready_to_arm) {
  std::cout << std::endl
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << "OnArmed/ReadyToArm"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  m_andruav_vehicle_info.is_armed = armed;
  
  Json_de mavlink_event_message = Json_de::object();
  if (armed) {
    mavlink_event_message["r"] = ready_to_arm;
    m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_ARMED, mavlink_event_message, false);
  } else {
    m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_DISARMED, mavlink_event_message, false);
  }
  m_andruav_vehicle_info.is_ready_to_arm = ready_to_arm;

  m_fcb_facade.API_IC_sendID(std::string());

  return;
}

void CFCBMain::OnFlying(const bool &is_flying) {
  std::cout << std::endl
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << "OnFlying"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  if (m_andruav_vehicle_info.is_flying != is_flying) {
    if (is_flying == true) {
      m_last_start_flying = get_time_usec_monotonic();
      // start capture a flying
      m_andruav_vehicle_info.flying_last_start_time = 0;
    } else {
      // add duration to total
      // m_andruav_vehicle_info.flying_last_start_time is updated in onheartbeat
      m_andruav_vehicle_info.flying_total_duration +=
          m_andruav_vehicle_info.flying_last_start_time;
      m_last_start_flying = 0;
    }

    m_andruav_vehicle_info.is_flying = is_flying;
    
    Json_de mavlink_event_message = Json_de::object();
    if (is_flying) {
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_FLYING, mavlink_event_message, false);
    } else {
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_LANDED, mavlink_event_message, false);
    }
    
    m_fcb_facade.API_IC_sendID(std::string());
  }

  return;
}

void CFCBMain::OnHighLatencyModeChanged(const int &latency_mode) {
  // TODO: TO BE Done
  if (latency_mode == 0) {
    std::cout << std::endl
              << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "Latency Mode: " << _NORMAL_CONSOLE_TEXT_ << "Exit"
              << std::endl;
  } else {
    std::cout << std::endl
              << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "Latency Mode: " << _NORMAL_CONSOLE_TEXT_ << "Enter"
              << std::endl;
  }
  return;
}

void CFCBMain::OnHighLatencyMessageReceived(const int &latency_mode) {
  // TODO: BE Done
  m_fcb_facade.sendHighLatencyInfo(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
  return;
}

void CFCBMain::OnEKFStatusReportChanged(
    const mavlink_ekf_status_report_t &ekf_status_report) {
  m_fcb_facade.sendEKFInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
  return;
}

void CFCBMain::OnVibrationChanged(const mavlink_vibration_t &vibration) {
  m_fcb_facade.sendVibrationInfo(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
  return;
}

void CFCBMain::OnADSBVechileReceived(
    const mavlink_adsb_vehicle_t &adsb_vehicle) {
  m_fcb_facade.sendADSBVehicleInfo(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
  return;
}

void CFCBMain::OnDistanceSensorChanged(
    const mavlink_distance_sensor_t &distance_sensor) {
  m_fcb_facade.sendDistanceSensorInfo(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), distance_sensor);
  return;
}

void CFCBMain::OnStatusText(const std::uint8_t &severity,
                            const std::string &status) {
  try {
    if (!is_ascii((const signed char *)status.c_str(), status.length())) {
      std::cout << std::endl
                << _ERROR_CONSOLE_BOLD_TEXT_ << " -- OnStatusText -bad format-"
                << _NORMAL_CONSOLE_TEXT_ << status << std::endl;
      PLOG(plog::error)
          << " -- OnStatusText received a non UTF-8 message format:" << status;
      return;
    }

    std::cout << std::endl
              << _SUCCESS_CONSOLE_BOLD_TEXT_ << " -- OnStatusText "
              << _NORMAL_CONSOLE_TEXT_ << status << std::endl;

    m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
                                  0, ERROR_3DR, severity, status);
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
  }

  return;
}

/**
 * @brief a MISSION_ACK no transfer of ours asked for: another GCS (Mission
 *  Planner through the telemetry proxy) uploaded or cleared the FC mission.
 */
void CFCBMain::OnMissionAckUnsolicited(const int &result, const int &mission_type) {
  if (mission_type != MAV_MISSION_TYPE_MISSION) return;
  if (result != MAV_MISSION_ACCEPTED) return;
  // only an ACK closing a mission write the proxy just carried; anything
  // else (a guided "Fly To Here", a GCS sharing the link) is left to the
  // MISSION_CURRENT.total watch in the nav adapter
  const uint64_t last_write = m_proxy_mission_write_us.exchange(0);
  if (last_write == 0 ||
      get_time_usec_monotonic() - last_write > 10000000ULL) return;
  mission::CNavAdapter::getInstance().onExternalMissionChange("ack");
}

void CFCBMain::OnMissionACK(const int &result, const int &mission_type,
                            const std::string &result_msg) {
  int sevirity;

  switch (result) {
  case MAV_MISSION_ACCEPTED:
  case MAV_MISSION_OPERATION_CANCELLED:
    sevirity = NOTIFICATION_TYPE_INFO;
    break;

  case MAV_MISSION_UNSUPPORTED:
  case MAV_MISSION_UNSUPPORTED_FRAME:
    sevirity = NOTIFICATION_TYPE_WARNING;
    break;

  case MAV_MISSION_ERROR:
  case MAV_MISSION_NO_SPACE:
  case MAV_MISSION_INVALID:
  case MAV_MISSION_INVALID_PARAM1:
  case MAV_MISSION_INVALID_PARAM2:
  case MAV_MISSION_INVALID_PARAM3:
  case MAV_MISSION_INVALID_PARAM4:
  case MAV_MISSION_INVALID_PARAM5_X:
  case MAV_MISSION_INVALID_PARAM6_Y:
  case MAV_MISSION_INVALID_PARAM7:
  case MAV_MISSION_INVALID_SEQUENCE:
  case MAV_MISSION_DENIED:
    sevirity = NOTIFICATION_TYPE_ERROR;
    break;

  default:
    sevirity = NOTIFICATION_TYPE_WARNING;
    break;
  }

  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_3DR, sevirity, result_msg);
  return;
}

void CFCBMain::OnWaypointReached(const int &seq) {
  m_andruav_vehicle_info.current_waypoint = seq;
  m_fcb_facade.sendWayPointReached(std::string(), seq);

  // P2-04: supervisor status stream (only emits while a v2 package is active)
  mission::CNavAdapter::getInstance().onWaypointReached(seq);
  
  Json_de mavlink_event_message = Json_de::object();
  mavlink_event_message["sequence"] = seq;
  m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MISSION_STARTED, mavlink_event_message, false);

  return;
}

void CFCBMain::OnWayPointReceived(
    const mavlink_mission_item_int_t &mission_item_int) {
  // P2-04: nav adapter collects items during its own read-back; the local
  // mission cache below is fed either way
  mission::CNavAdapter::getInstance().onWayPointReceived(mission_item_int);

  if (mission_item_int.mission_type == MAV_MISSION_TYPE_MISSION) {
    mission::CMissionItem *mission_item =
        mission::CMissionItemBuilder::getClassByMavlinkCMD(mission_item_int);
    mission_item->decodeMavlink(mission_item_int);
    de::fcb::mission::CMissionManager::getInstance()
        .getAndruavMission()
        .mission_items.insert(std::make_pair(
            mission_item_int.seq,
            std::unique_ptr<mission::CMissionItem>(mission_item)));
  }

  return;
}

void CFCBMain::OnWayPointsLoadingProgress(const int &items_read,
                                          const int &items_total) {
  // always send the first 0/total, then throttle to ~1 frame per second;
  // the final item needs no progress frame - the 1027 chunk burst covers it
  const u_int64_t now = get_time_usec_monotonic();
  if ((items_read != 0) && (now - m_last_wp_progress_us < 1000000ULL))
    return;
  m_last_wp_progress_us = now;
  m_fcb_facade.sendWayPointsProgress(std::string(), "read", items_read,
                                     items_total);
}

void CFCBMain::OnWayPointsLoadingAborted() {
  m_last_wp_progress_us = 0;
  m_fcb_facade.sendWayPointsProgress(std::string(), "abort", 0, 0);
}

void CFCBMain::OnWayPointsLoadingCompleted() {
  // P2-04: a v2 read-back is consumed by the adapter (its result carries
  // the compare verdict); the GCS waypoint view is refreshed either way
  mission::CNavAdapter::getInstance().onWayPointsLoadingCompleted();

  // ?Please check if we need to notify GCS.
  // notify that mission has been updated
  m_fcb_facade.sendWayPoints(std::string());
}

/**
 * @brief called when ACK receivied while writing messages.
 * if result is MAV_MISSION_RESULT::MAV_MISSION_ACCEPTED then mission has been
 * successfully uploaded
 *
 * @param result
 * @param mission_type
 * @param result_msg
 */
void CFCBMain::OnMissionSaveFinished(const int &result, const int &mission_type,
                                     const std::string &result_msg) {
  // P2-04: a v2 load owns this ACK - result goes to de_comm via 6541 and
  // no GCS broadcast is emitted
  if (mission::CNavAdapter::getInstance().onMissionSaveFinished(result,
                                                              result_msg)) {
    return;
  }

  if (result == MAV_MISSION_RESULT::MAV_MISSION_ACCEPTED) {
    m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
                                  0, ERROR_TYPE_LO7ETTA7AKOM,
                                  NOTIFICATION_TYPE_INFO,
                                  "mission saved successfully");
    // reloadWayPoints();
  } else {
    // broadcast error.
    OnMissionACK(result, mission_type, result_msg);
  }
}

void CFCBMain::OnMissionCurrentChanged(
    const mavlink_mission_current_t &mission_current) {
  m_fcb_facade.sendMissionCurrent(std::string());

  // IMPORTANT: This is an internal only event and cannot be broadcasted to
  // communication-server. if you want to broadcast ato communication-server you
  // need to fire event from servo channels.

  // IMPORTANT: here we sent a local event of every mission item. this mission
  // item can be ANYTHING it is just a SYNC with other modules that has waiting
  // events linked to waypoints mission-items using. so instead of Filtering
  // message I have chosen to sent.

  // P2-04: nav adapter (goto confirm + "current" status while v2 is active)
  mission::CNavAdapter::getInstance().onMissionCurrentChanged(mission_current);

  // IMPORTANT: Ardupilot sends seq of mission items not mission commands.
  de::fcb::mission::CMissionManager::getInstance().handleMissionCurrentCount(
      mission_current);
}

void CFCBMain::OnACK(const int &acknowledged_cmd, const int &result,
                     const std::string &result_msg) {
  // P3-05: payload.release waits for the DO_GRIPPER ack
  payload::CGripperProvider::getInstance().onAck(acknowledged_cmd, result);

  m_betaflight_mode_tracker.onAck(
      acknowledged_cmd,
      result,
      get_time_usec_monotonic());
  if ((m_betaflight_mode_tracker.status() == betaflight::ModeCommandStatus::WAITING_READBACK) &&
      (m_vehicle.getAutopilotType() == betaflight::AUTOPILOT_BETAFLIGHT_ID))
  {
    m_betaflight_mode_tracker.onModeReadback(
        m_vehicle.getMsgHeartBeat().custom_mode);
  }
  reportBetaflightModeCommandTerminal();

  int sevirity;

  switch (result) {
  case MAV_RESULT_ACCEPTED:
  case MAV_RESULT_IN_PROGRESS:
    sevirity = NOTIFICATION_TYPE_INFO;
    break;

  case MAV_RESULT_TEMPORARILY_REJECTED:
  case MAV_RESULT_UNSUPPORTED:
    sevirity = NOTIFICATION_TYPE_WARNING;
    break;

  case MAV_RESULT_DENIED:
  case MAV_RESULT_FAILED:
    sevirity = NOTIFICATION_TYPE_ERROR;
    break;

  default:
    sevirity = NOTIFICATION_TYPE_WARNING;
    break;
  }

  if (result != MAV_RESULT_ACCEPTED) {
    // dont annoy the user if everything is OK.
    m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
                                  0, ERROR_3DR, sevirity, result_msg);
  }

  return;
}

/**
 * MAV_RESULT_IN_PROGRESS is not terminal - the command is still executing.
 * Only the progress percentage reaches the GCS (as a raw COMMAND_ACK mavlink
 * frame); a terminal ACK arrives later through OnACK.
 */
void CFCBMain::OnCommandProgress(const int &command, const int &progress) {
  m_fcb_facade.sendCommandAckProgress(command, progress);
}

/**
 * Called when ardupilot flying mode changes.
 */
void CFCBMain::OnModeChanges(const uint32_t &custom_mode,
                             const int &firmware_type,
                             const MAV_AUTOPILOT &autopilot) {
  // vehicle type is determined here
  m_andruav_vehicle_info.vehicle_type =
      CFCBModes::getAndruavVehicleType(firmware_type);
  m_andruav_vehicle_info.autopilot = autopilot;

  // vehicle mode is mapped here to andruav mode.
  m_andruav_vehicle_info.flying_mode = CFCBModes::getAndruavMode(
      custom_mode, CFCBModes::getAndruavVehicleType(firmware_type), autopilot);

  if (static_cast<int>(autopilot) == betaflight::AUTOPILOT_BETAFLIGHT_ID)
  {
    m_betaflight_mode_tracker.onModeReadback(custom_mode);
    reportBetaflightModeCommandTerminal();
  }
  
  // Send sync fire event for mode change
  Json_de mavlink_event_message = Json_de::object();
  mavlink_event_message["mode"] = m_andruav_vehicle_info.flying_mode;
  mavlink_event_message["custom_mode"] = custom_mode;
  
  switch (m_andruav_vehicle_info.flying_mode) {
    case VEHICLE_MODE_ALT_HOLD:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_ALT_HOLD, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_GUIDED:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_GUIDED, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_GUIDED_NO_GPS:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_GUIDED_NO_GPS, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_AUTO:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_AUTO, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_RTL:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_RTL, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_STABILIZE:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_STABILIZE, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_LOITER:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_LOITER, mavlink_event_message, false);
      break;
    case VEHICLE_MODE_POS_HOLD:
      m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_MODE_POSHOLD, mavlink_event_message, false);
      break;
    default:
      // For other modes, we can send a generic mode change event if needed
      break;
  }
  depilot::CDEPilotManager::getInstance().OnFlightModeChanged();
  adjustRemoteJoystickByMode(m_andruav_vehicle_info.rc_sub_action);
  m_fcb_facade.API_IC_sendID(std::string());

  return;
}

void CFCBMain::OnHomePositionUpdated(
    const mavlink_home_position_t &home_position) {
  m_fcb_facade.sendHomeLocation(std::string());
  
  Json_de mavlink_event_message = Json_de::object();
  mavlink_event_message["lat"] = home_position.latitude;
  mavlink_event_message["lng"] = home_position.longitude;
  mavlink_event_message["alt"] = home_position.altitude;
  m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_HOME_SET, mavlink_event_message, false);

  return;
}

void CFCBMain::OnServoOutputRaw(
    const mavlink_servo_output_raw_t &servo_output_raw, const bool& changed) {

  if (changed)
  {
    m_fcb_facade.sendServoReadings(std::string());
  }
  return;
}

/**
 * @brief Called when parameter is recieved for first time or its value has
 * changed.
 * @details Forward parameters only when changed = true. As parameters are sent
 * in chunks to save bandwidth.
 * @param param_name parameter name
 * @param param_message parameter mavlink message
 * @param changed true if changed & false if new
 * @param bool load_parameters_1st_iteration
 */
void CFCBMain::OnParamReceived(const std::string &param_name,
                               const mavlink_param_value_t &param_message,
                               const bool &changed,
                               const bool &load_parameters_1st_iteration) {
#ifdef DDEBUG
  std::cout << __FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: " << std::string(param_name)
            << " : " << "count: " << std::to_string(param_message.param_index)
            << " of " << std::to_string(param_message.param_count)
            << " type: " << std::to_string(param_message.param_type)
            << " value: " << std::to_string(param_message.param_value)
            << " changed: " << std::to_string(changed) << _NORMAL_CONSOLE_TEXT_
            << std::endl;
#endif

  if (changed && !load_parameters_1st_iteration)
    m_fcb_facade.sendParameterValue(std::string(), param_message);
}

void CFCBMain::OnParamReceivedCompleted() {
  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_INFO,
                                std::string("Parameters Loaded Successfully"));

  update_rcmap_info();
}

/**
 * @brief called when websocket connection changed state
 * @details called when connection between communication_pro and andruav server
 * changes.
 *
 * @param status
 */
void CFCBMain::OnConnectionStatusChangedWithAndruavServer(const int status) {

  switch (status) {
  case SOCKET_STATUS_FREASH: {
  } break;

  case SOCKET_STATUS_CONNECTING: {
    PLOG(plog::info)
        << "Communicator Server Connection Status: SOCKET_STATUS_CONNECTING";
  } break;

  case SOCKET_STATUS_REGISTERED: {
    PLOG(plog::info)
        << "Communicator Server Connection Status: SOCKET_STATUS_REGISTERED";

    // comm line back up: a later offline edge may fire the failsafe again
    resetCommLostFailsafe();

    // TASK-P1F-03: saved tasks are meant for units that were offline when
    // they came up; a link flap in flight must not replay a stale cloud
    // mission. Reload once per boot unless the config flag restores the
    // old behaviour.
    if ((m_saved_tasks_reloaded == false) ||
        (m_reload_tasks_on_every_reconnect == true)) {
      m_saved_tasks_reloaded = true;
      m_fcb_facade.callModule_reloadSavedTasks(TYPE_AndruavSystem_LoadTasks);
    }

    // open or close -if open- udpProxy once connection with communication
    // server is established.
    m_fcb_facade.requestUdpProxyTelemetry(m_udp_proxy_requested_enabled,
                                          "0.0.0.0", 0, "0.0.0.0",
                                          m_udp_telemetry_fixed_port);
    // Json_de json_msg = sendMREMSG(TYPE_AndruavSystem_LoadTasks);
    // const std::string msg = json_msg.dump();
    // CUDPProxy.sendMSG(msg.c_str(), msg.length());
  } break;

  case SOCKET_STATUS_UNREGISTERED: {
    PLOG(plog::warning)
        << "Communicator Server Connection Status: SOCKET_STATUS_UNREGISTERED";
  } break;

  case SOCKET_STATUS_ERROR: {
    PLOG(plog::error)
        << "Communicator Server Connection Status: SOCKET_STATUS_ERROR";
    alertDroneEngageOffline();
  } break;

  case SOCKET_STATUS_DISCONNECTING: {
    PLOG(plog::warning)
        << "Communicator Server Connection Status: SOCKET_STATUS_DISCONNECTING";
  } break;

  case SOCKET_STATUS_DISCONNECTED: {
    PLOG(plog::warning)
        << "Communicator Server Connection Status: SOCKET_STATUS_DISCONNECTED";
    alertDroneEngageOffline();
  } break;

  default: {
    PLOG(plog::warning)
        << "Communicator Server Connection Status: Unknonwn State "
        << std::to_string(status);
    alertDroneEngageOffline();
  } break;
  }
}

void CFCBMain::alertDroneEngageOffline() {

  PLOG(plog::error) << "Alert: DroneEngage is Offline";

  applyCommLostFailsafe();

  return;
}

/**
 * @brief C4g/F6: comm-loss flight failsafe - drives the configured mode
 *  on the FC link once per comm-offline edge. It must fire with no GCS
 *  and no app process alive, so it runs here on the FC-side module, not
 *  on a bus client. Gated by the failsafe_on_comm_lost runtime config
 *  key; the latch is re-armed by resetCommLostFailsafe() when the comm
 *  line comes back.
 */
void CFCBMain::applyCommLostFailsafe() {
  if (m_failsafe_on_comm_lost == false)
    return;
  if (m_comm_lost_failsafe_fired == true)
    return;
  m_comm_lost_failsafe_fired = true;

  if (m_fcb_connected == false) {
    PLOG(plog::error)
        << "comm-loss failsafe: no FC link - mode not sent";
    return;
  }

  PLOG(plog::error) << "comm-loss failsafe: setting FC mode '"
                    << m_failsafe_on_comm_lost_mode_name << "'";
  std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "comm-loss failsafe: "
            << _INFO_CONSOLE_BOLD_TEXT << "setting FC mode '"
            << m_failsafe_on_comm_lost_mode_name << "'"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  if (!requestFlightMode(m_failsafe_on_comm_lost_mode, "comm-loss failsafe"))
  {
    PLOG(plog::error)
        << "comm-loss failsafe: mode '" << m_failsafe_on_comm_lost_mode_name
        << "' was not sent";
  }
}

void CFCBMain::resetCommLostFailsafe() { m_comm_lost_failsafe_fired = false; }

/**
 * @brief This function get PWM signal from Andruav [0,1000] value and after
 * applying reverse, deadband & limites.
 * @param scaled_channels [0,1000]
 * @param ignode_dead_band
 * @callgraph
 * @return int16_t [1000,2000]
 */
void CFCBMain::calculateChannels(const int16_t scaled_channels[MAX_RC_CHANNELS],
                                 const bool ignode_dead_band, uint16_t *output) {

  for (int i = 0; i < MAX_RC_CHANNELS; ++i) {
    int scaled_channel = scaled_channels[i];

    // --- Stage 1: Handle Ignored/Disabled Channels ---
    if ((scaled_channel == SKIP_RC_CHANNEL) ||
        (!m_andruav_vehicle_info.rc_channels_enabled[i])) {
      // https://mavlink.io/en/messages/common.html#RC_CHANNELS_OVERRIDE
      if (i < 8) {
        output[i] = 0; // release RC Channel
      } else {
        output[i] = UINT16_MAX - 1; // release RC Channel
      }
      continue;
    }

    // --- Stage 2: Convert Range, Apply Deadband, Apply Reverse ---
    // convert range to [-500,500]
    scaled_channel = scaled_channel - 500;
    // apply deadband
    if ((!ignode_dead_band) && (abs(scaled_channel) < 20)) {
      // https://mavlink.io/en/messages/common.html#RC_CHANNELS_OVERRIDE
      if (i < 8) {
        scaled_channel = 0; // release RC Channel
      } else {
        scaled_channel = UINT16_MAX - 1; // release RC Channel
      }
    }

    // Apply Reverse
    if (m_andruav_vehicle_info.rc_channels_reverse[i]) {
      scaled_channel = -scaled_channel;
    }

    // --- Stage 3: Limit Min Max and Scale ---
    if (scaled_channel <= 0) {
      const int min_value = 1500 - m_andruav_vehicle_info.rc_channels_min[i];
      output[i] = int(min_value / 500.0f * scaled_channel);
    } else {
      const int max_value = m_andruav_vehicle_info.rc_channels_max[i] - 1500;
      output[i] = int(max_value / 500.0f * scaled_channel);
    }

    output[i] += 1500;
  }
}

/**
 * @brief disable rcchennel override and sends zero to all RC_CHANNELS_MAX
 * channels of ardupilot.
 * @callgraph
 */
void CFCBMain::releaseRemoteControl() {
  #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: RELEASE RC" << std::string() << _NORMAL_CONSOLE_TEXT_ << std::endl;  
  #endif

  memset(m_andruav_vehicle_info.rc_channels, 0,
         RC_CHANNELS_MAX * sizeof(int16_t));
  m_andruav_vehicle_info.rc_sub_action = RC_SUB_ACTION::RC_SUB_ACTION_RELEASED;
  m_andruav_vehicle_info.rc_command_active = false;

  mavlinksdk::CMavlinkCommand::getInstance().releaseRCChannels();

  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_RCCONTROL, NOTIFICATION_TYPE_WARNING,
                                std::string("RX Released."));
}

/**
 * @brief Set first 4 FOUR channels or user smart Channels based on RCMAP to
 * 1500 and release others.
 *
 */
void CFCBMain::centerRemoteControl() {
  #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG:RC:" << std::string() << _NORMAL_CONSOLE_TEXT_ << std::endl;  
  #endif

  if (m_andruav_vehicle_info.rc_sub_action ==
      RC_SUB_ACTION::RC_SUB_ACTION_CENTER_CHANNELS)
    return;

  if ((m_rcmap_channels_info.use_smart_rc) &&
      (!m_rcmap_channels_info.is_valid)) {
    m_fcb_facade.sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
        ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_ERROR,
        std::string("Error: RCMAP Channels not Ready."));
    return;
  }

  memset(m_andruav_vehicle_info.rc_channels, 0,
         RC_CHANNELS_MAX * sizeof(int16_t));
  if ((m_rcmap_channels_info.use_smart_rc) &&
      (m_rcmap_channels_info.is_valid)) {
    m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_pitch] =
        1500;
    m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_roll] = 1500;
    m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_throttle] =
        1500;
    m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_yaw] = 1500;
  } else {
    memset(m_andruav_vehicle_info.rc_channels, 1500, 4 * sizeof(int16_t));
  }

  m_andruav_vehicle_info.rc_sub_action =
      RC_SUB_ACTION::RC_SUB_ACTION_CENTER_CHANNELS;
  m_andruav_vehicle_info.rc_command_active = true;
  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_RCCONTROL, NOTIFICATION_TYPE_WARNING,
                                std::string("RX Centered and Locked"));
}

/**
 * @brief Read the current 8 EIGHT channels of RC and save them.
 * Other channels are released.
 *
 */
void CFCBMain::freezeRemoteControl() {

  if (m_andruav_vehicle_info.rc_sub_action ==
      RC_SUB_ACTION::RC_SUB_ACTION_FREEZE_CHANNELS)
    return;

  if ((m_rcmap_channels_info.use_smart_rc) &&
      (!m_rcmap_channels_info.is_valid)) {
    m_fcb_facade.sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
        ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_ERROR,
        std::string("Error: RCMAP Channels not Ready."));
    return;
  }

  const mavlink_rc_channels_t &mavlink_rc_channels =
      mavlinksdk::CVehicle::getInstance().getRCChannels();

  m_andruav_vehicle_info.rc_channels[0] = mavlink_rc_channels.chan1_raw;
  m_andruav_vehicle_info.rc_channels[1] = mavlink_rc_channels.chan2_raw;
  m_andruav_vehicle_info.rc_channels[2] = mavlink_rc_channels.chan3_raw;
  m_andruav_vehicle_info.rc_channels[3] = mavlink_rc_channels.chan4_raw;
  m_andruav_vehicle_info.rc_channels[4] = mavlink_rc_channels.chan5_raw;
  m_andruav_vehicle_info.rc_channels[5] = mavlink_rc_channels.chan6_raw;
  m_andruav_vehicle_info.rc_channels[6] = mavlink_rc_channels.chan7_raw;
  m_andruav_vehicle_info.rc_channels[7] = mavlink_rc_channels.chan8_raw;
  m_andruav_vehicle_info.rc_channels[8] = mavlink_rc_channels.chan9_raw;
  m_andruav_vehicle_info.rc_channels[9] = mavlink_rc_channels.chan10_raw;
  m_andruav_vehicle_info.rc_channels[10] = mavlink_rc_channels.chan11_raw;
  m_andruav_vehicle_info.rc_channels[11] = mavlink_rc_channels.chan12_raw;
  m_andruav_vehicle_info.rc_channels[12] = mavlink_rc_channels.chan13_raw;
  m_andruav_vehicle_info.rc_channels[13] = mavlink_rc_channels.chan14_raw;
  m_andruav_vehicle_info.rc_channels[14] = mavlink_rc_channels.chan15_raw;
  m_andruav_vehicle_info.rc_channels[15] = mavlink_rc_channels.chan16_raw;
  m_andruav_vehicle_info.rc_channels[16] = mavlink_rc_channels.chan17_raw;
  m_andruav_vehicle_info.rc_channels[17] = mavlink_rc_channels.chan18_raw;

  m_andruav_vehicle_info.rc_sub_action =
      RC_SUB_ACTION::RC_SUB_ACTION_FREEZE_CHANNELS;
  m_andruav_vehicle_info.rc_command_active = true;

  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_RCCONTROL, NOTIFICATION_TYPE_WARNING,
                                std::string("RX Freeze Mode"));
}

/**
 * @brief Override channels. Overridden channels are determined dynamically.
 *
 */
void CFCBMain::enableRemoteControl() {
  if ((m_rcmap_channels_info.use_smart_rc) &&
      (!m_rcmap_channels_info.is_valid)) {
    m_fcb_facade.sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
        ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_ERROR,
        std::string("Error: RCMAP Channels not Ready."));
    return;
  }

  #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG:RC:" << std::string() << _NORMAL_CONSOLE_TEXT_ << std::endl;  
  #endif

  m_andruav_vehicle_info.rc_command_last_update_time = get_time_usec_monotonic();
  m_andruav_vehicle_info.rc_command_active =
      false; // remote control data will enable it
  m_andruav_vehicle_info.rc_sub_action =
      RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS;
  memset(m_andruav_vehicle_info.rc_channels, 0,
         RC_CHANNELS_MAX *
             sizeof(int16_t)); // zero values. RC channels will be sent later

  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_RCCONTROL, NOTIFICATION_TYPE_WARNING,
                                std::string("RX Joystick Mode"));
}

void CFCBMain::enableRemoteControlGuided() {

  if ((m_rcmap_channels_info.use_smart_rc) &&
      (!m_rcmap_channels_info.is_valid)) {
    m_fcb_facade.sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
        ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_ERROR,
        std::string("Error: RCMAP Channels not Ready."));
    return;
  }

  #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG:RC:" << std::string() << _NORMAL_CONSOLE_TEXT_ << std::endl;  
  #endif

  m_andruav_vehicle_info.rc_command_last_update_time = get_time_usec_monotonic();
  m_andruav_vehicle_info.rc_command_active =
      false; // remote control data will enable it

  // release channels
  std::fill_n(m_andruav_vehicle_info.rc_channels, RC_CHANNELS_MAX, SKIP_RC_CHANNEL);
  mavlinksdk::CMavlinkCommand::getInstance().releaseRCChannels();

  m_andruav_vehicle_info.rc_sub_action =
      RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS_GUIDED;

  m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
                                ERROR_RCCONTROL, NOTIFICATION_TYPE_WARNING,
                                std::string("RX Joystick Guided Mode"));

  return;
}

/**
 * Change channel values based on rc_sub_action and flying modes.
 */
void CFCBMain::adjustRemoteJoystickByMode(RC_SUB_ACTION rc_sub_action) {
  switch (rc_sub_action) {
  case RC_SUB_ACTION::RC_SUB_ACTION_RELEASED: {
    releaseRemoteControl();
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_CENTER_CHANNELS: {
    centerRemoteControl();
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_FREEZE_CHANNELS: {
    freezeRemoteControl();
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS:
  case RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS_GUIDED: {
    if (m_andruav_vehicle_info.flying_mode ==
        VEHICLE_MODE_GUIDED) { // TODO CHECK FOR PLANES HERE
      // remote control in guided mode uses ctrlGuidedVelocityInLocalFrame for
      // control.
      enableRemoteControlGuided();
    } else {
      // for non guided mode uses sendRCChannels()
      enableRemoteControl();
    }
  } break;
  }

  #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG:RC: END OF FUNCTION" << std::string() << _NORMAL_CONSOLE_TEXT_ << std::endl;  
  #endif
}

void CFCBMain::updateTrackingControlChannels(
    const int16_t rc_channels_tracker[RC_CHANNEL_TRACKING_COUNT]) {
  // In GUIDED mode send values via ctrlGuidedVelocityInLocalFrame
  // In ALT-HOLD mode send values via sendRCChannels

  int16_t de_rc_chammels_input[RC_CHANNELS_MAX];
  std::fill_n(de_rc_chammels_input, RC_CHANNELS_MAX, SKIP_RC_CHANNEL);

  de_rc_chammels_input[m_rcmap_channels_info.rcmap_pitch] =
      rc_channels_tracker[RC_CHANNEL_TRACKING_PITCH];
  de_rc_chammels_input[m_rcmap_channels_info.rcmap_roll] =
      rc_channels_tracker[RC_CHANNEL_TRACKING_ROLL];
  de_rc_chammels_input[m_rcmap_channels_info.rcmap_throttle] =
      rc_channels_tracker[RC_CHANNEL_TRACKING_THROTTLE];
  de_rc_chammels_input[m_rcmap_channels_info.rcmap_yaw] =
      rc_channels_tracker[RC_CHANNEL_TRACKING_YAW];

  // m_andruav_vehicle_info.rc_command_last_update_time = get_time_usec_monotonic();
  // m_andruav_vehicle_info.rc_command_active = true;

  uint16_t rc_chammels_pwm[RC_CHANNELS_MAX] = {0,0,0,0,0,0,0,0,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX};

  calculateChannels(de_rc_chammels_input, true, rc_chammels_pwm);
  if ((m_rcmap_channels_info.use_smart_rc) &&
      (m_rcmap_channels_info.is_valid)) {
    
    // Check flight mode to determine command type
    if (m_andruav_vehicle_info.flying_mode == VEHICLE_MODE_GUIDED) {
      // GUIDED mode: use velocity commands
      mavlinksdk::CMavlinkCommand::getInstance().ctrlGuidedVelocityInLocalFrame(
          !m_andruav_vehicle_info
                  .rc_channels_enabled[m_rcmap_channels_info.rcmap_pitch]
              ? 0
              : (1500 - rc_chammels_pwm[m_rcmap_channels_info.rcmap_pitch]) /
                    100.0f,
          !m_andruav_vehicle_info
                  .rc_channels_enabled[m_rcmap_channels_info.rcmap_roll]
              ? 0
              : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_roll] - 1500) /
                    100.0f,
          !m_andruav_vehicle_info
                  .rc_channels_enabled[m_rcmap_channels_info.rcmap_throttle]
              ? 0
              : (1500 - rc_chammels_pwm[m_rcmap_channels_info.rcmap_throttle]) /
                    100.0f,
          !m_andruav_vehicle_info
                  .rc_channels_enabled[m_rcmap_channels_info.rcmap_yaw]
              ? 0
              : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_yaw] - 1500) /
                    1000.0f,
          MAV_FRAME_BODY_OFFSET_NED);
    } else {
      // ALT-HOLD and other modes: use RC channel overrides like stabilization
      uint16_t rc_channels_out[RC_CHANNELS_MAX];
      std::fill_n(rc_channels_out, RC_CHANNELS_MAX, UINT16_MAX);
        
      
      rc_channels_out[m_rcmap_channels_info.rcmap_pitch] = rc_chammels_pwm[m_rcmap_channels_info.rcmap_pitch];
      rc_channels_out[m_rcmap_channels_info.rcmap_roll] = rc_chammels_pwm[m_rcmap_channels_info.rcmap_roll];
      rc_channels_out[m_rcmap_channels_info.rcmap_throttle] = rc_chammels_pwm[m_rcmap_channels_info.rcmap_throttle];
      rc_channels_out[m_rcmap_channels_info.rcmap_yaw] = rc_chammels_pwm[m_rcmap_channels_info.rcmap_yaw];
      
      mavlinksdk::CMavlinkCommand::getInstance().sendRCChannels2(rc_channels_out, RC_CHANNELS_MAX, UINT16_MAX);
    }
  } else {
    // SKIP TRACKING
  }
}

/**
 * @brief called by external gcs to apply channel values.
 *
 * @param rc_channels values from [-500,500] ... -1 meanse release channel.
 */
void CFCBMain::updateRemoteControlChannels(
    const int16_t rc_channels[RC_CHANNELS_MAX]) {

  switch (m_andruav_vehicle_info.rc_sub_action) {
  case RC_SUB_ACTION::RC_SUB_ACTION_RELEASED: {
    // should ignore these values.
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_CENTER_CHANNELS: {
    // should ignore these values...already predefined
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_FREEZE_CHANNELS: {
    // should ignore these values...already predefined
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS: {
    // In this mode send values via sendRCChannels

    m_andruav_vehicle_info.rc_command_last_update_time = get_time_usec_monotonic();
    m_andruav_vehicle_info.rc_command_active = true;

    uint16_t rc_chammels_pwm[RC_CHANNELS_MAX] = {0,0,0,0,0,0,0,0,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX};

    calculateChannels(rc_channels, true, rc_chammels_pwm);

    if (m_rcmap_channels_info.use_smart_rc == true) {

      // memset(m_andruav_vehicle_info.rc_channels, 0, 18 * sizeof(int16_t));
      m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_pitch] =
          rc_chammels_pwm[m_rcmap_channels_info.rcmap_pitch];
      m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_roll] =
          rc_chammels_pwm[m_rcmap_channels_info.rcmap_roll];
      m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_throttle] =
          rc_chammels_pwm[m_rcmap_channels_info.rcmap_throttle];
      m_andruav_vehicle_info.rc_channels[m_rcmap_channels_info.rcmap_yaw] =
          rc_chammels_pwm[m_rcmap_channels_info.rcmap_yaw];
    } else {
      // just copy channels.
      for (int i = 0; i < RC_CHANNELS_MAX; ++i) {
        m_andruav_vehicle_info.rc_channels[i] = rc_chammels_pwm[i];
      }
    }
    mavlinksdk::CMavlinkCommand::getInstance().sendRCChannels(
        m_andruav_vehicle_info.rc_channels, RC_CHANNELS_MAX);
  } break;

  case RC_SUB_ACTION::RC_SUB_ACTION_JOYSTICK_CHANNELS_GUIDED: {
    // In this mode send values via ctrlGuidedVelocityInLocalFrame

    m_andruav_vehicle_info.rc_command_last_update_time = get_time_usec_monotonic();
    m_andruav_vehicle_info.rc_command_active = true;

    uint16_t rc_chammels_pwm[RC_CHANNELS_MAX] = {0,0,0,0,0,0,0,0,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX,UINT16_MAX};

    calculateChannels(rc_channels, true, rc_chammels_pwm);
    if ((m_rcmap_channels_info.use_smart_rc) &&
        (m_rcmap_channels_info.is_valid)) {

      switch (m_andruav_vehicle_info.vehicle_type)
      {
        case ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_ROVER:
        case ANDRUAV_UNIT_TYPE::VEHICLE_TYPE_BOAT:
          mavlinksdk::CMavlinkCommand::getInstance().ctrlGuidedVelocityInLocalFrame(
              !m_andruav_vehicle_info
                      .rc_channels_enabled[m_rcmap_channels_info.rcmap_throttle]
                  ? 0
                  : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_throttle]-1500) /
                      100.0f,
            !m_andruav_vehicle_info
                    .rc_channels_enabled[m_rcmap_channels_info.rcmap_yaw]
                ? 0
                : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_yaw] - 1500) /
                      100.0f,
            !m_andruav_vehicle_info
                    .rc_channels_enabled[m_rcmap_channels_info.rcmap_pitch]
                ? 0
                : (1500 - rc_chammels_pwm[m_rcmap_channels_info.rcmap_pitch]) /
                      100.0f,
            !m_andruav_vehicle_info
                    .rc_channels_enabled[m_rcmap_channels_info.rcmap_roll] // steering here
                ? 0
                : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_roll] - 1500) /
                      1000.0f,
            MAV_FRAME_BODY_OFFSET_NED);
        break;
        default:
          mavlinksdk::CMavlinkCommand::getInstance().ctrlGuidedVelocityInLocalFrame(
              !m_andruav_vehicle_info
                      .rc_channels_enabled[m_rcmap_channels_info.rcmap_pitch]
                  ? 0
                  : (1500 - rc_chammels_pwm[m_rcmap_channels_info.rcmap_pitch]) /
                      100.0f,
            !m_andruav_vehicle_info
                    .rc_channels_enabled[m_rcmap_channels_info.rcmap_roll]
                ? 0
                : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_roll] - 1500) /
                      100.0f,
            !m_andruav_vehicle_info
                    .rc_channels_enabled[m_rcmap_channels_info.rcmap_throttle]
                ? 0
                : (1500 - rc_chammels_pwm[m_rcmap_channels_info.rcmap_throttle]) /
                      100.0f,
            !m_andruav_vehicle_info
                    .rc_channels_enabled[m_rcmap_channels_info.rcmap_yaw]
                ? 0
                : (rc_chammels_pwm[m_rcmap_channels_info.rcmap_yaw] - 1500) /
                      1000.0f,
            MAV_FRAME_BODY_OFFSET_NED);
        break;
      }
        
    } else {
      mavlinksdk::CMavlinkCommand::getInstance().ctrlGuidedVelocityInLocalFrame(
          (1500 - rc_chammels_pwm[1]) / 100.0f,
          (1500 - rc_chammels_pwm[0]) / 100.0f,
          (1500 - rc_chammels_pwm[2]) / 100.0f,
          (1500 - rc_chammels_pwm[3]) / 100.0f, MAV_FRAME_BODY_OFFSET_NED);
    }
  } break;
  }
}

void CFCBMain::setStreamingLevel(const int &streaming_level) {
  if (streaming_level != -1) {
    // update streaming level globally.
    m_mavlink_optimizer.setOptimizationLevel(streaming_level);
    m_mavlink_optimizer.reset_timestamps();
  }
}

void CFCBMain::applyRuntimeConfig() {
  // m_jsonConfig was copied at init(); refresh it so runtime reads
  // (e.g. read_only_mode) see the updated values too.
  m_jsonConfig = de::CConfigFile::getInstance().GetConfigJSON();

  // gnss_source block may have changed: re-arm the GNSS source (MV-0027)
  gnss::CGnssInjectManager::getInstance().init(m_jsonConfig);

  // ntrip keys may have changed: re-apply without a module restart
  // (the client restarts itself only when the settings differ)
  gnss::CNtripClient::getInstance().apply(
      gnss::CNtripClient::settingsFromConfig(m_jsonConfig));

  if (m_jsonConfig.contains("message_timeouts") &&
      m_jsonConfig["message_timeouts"].is_object()) {
    m_mavlink_optimizer.init(m_jsonConfig["message_timeouts"]);
  }

  if (m_jsonConfig.contains("auto_optimization") &&
      m_jsonConfig["auto_optimization"].is_object()) {
    m_mavlink_optimizer.initAuto(m_jsonConfig["auto_optimization"]);
  }

  if (m_jsonConfig.contains("default_optimization_level")) {
    m_mavlink_optimizer.setOptimizationLevel(
        m_jsonConfig["default_optimization_level"].get<int>());
  }

  if (m_jsonConfig.contains("reload_tasks_on_every_reconnect") &&
      m_jsonConfig["reload_tasks_on_every_reconnect"].is_boolean()) {
    m_reload_tasks_on_every_reconnect =
        m_jsonConfig["reload_tasks_on_every_reconnect"].get<bool>();
  }

  applyCommLostFailsafeConfig();
}

void CFCBMain::applyCommLostFailsafeConfig() {
  // C4g/F6: runtime config keys, not a build flag - the same protection
  // applies on Linux units and Android native units.
  if (m_jsonConfig.contains("failsafe_on_comm_lost") &&
      m_jsonConfig["failsafe_on_comm_lost"].is_boolean()) {
    m_failsafe_on_comm_lost =
        m_jsonConfig["failsafe_on_comm_lost"].get<bool>();
  }

  if (m_jsonConfig.contains("failsafe_on_comm_lost_mode") &&
      m_jsonConfig["failsafe_on_comm_lost_mode"].is_string()) {
    const std::string mode_name =
        m_jsonConfig["failsafe_on_comm_lost_mode"].get<std::string>();
    const int mode = commLostFailsafeModeFromName(mode_name);
    if ((mode == VEHICLE_MODE_RTL) && (mode_name != "rtl")) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "failsafe_on_comm_lost_mode: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "unknown mode '" << mode_name << "' - using rtl"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      m_failsafe_on_comm_lost_mode = VEHICLE_MODE_RTL;
      m_failsafe_on_comm_lost_mode_name = "rtl";
    } else {
      m_failsafe_on_comm_lost_mode = mode;
      m_failsafe_on_comm_lost_mode_name = mode_name;
    }
  }
}

/**
 * @brief updates RCMAP_CHANNELS_MAP_INFO_STRUCT with valid values.
 * @details should be called after parmaters are all uploaded and available.
 *
 * @callgraph
 */
void CFCBMain::update_rcmap_info() {
  mavlinksdk::CMavlinkParameterManager &parameter_manager =
      mavlinksdk::CMavlinkParameterManager::getInstance();
  if (!parameter_manager.isParametersListAvailable()) {
    return;
  }

  switch (m_andruav_vehicle_info.autopilot) {
  case MAV_AUTOPILOT::MAV_AUTOPILOT_ARDUPILOTMEGA:
  case MAV_AUTOPILOT::MAV_AUTOPILOT_GENERIC: {
    m_rcmap_channels_info.is_valid = false;

    // converts RCMAP channels to 0 based instead of 1 based.

    mavlink_param_value_t rcmap =
        parameter_manager.getParameterByName("RCMAP_PITCH");
    m_rcmap_channels_info.rcmap_pitch = (uint16_t)rcmap.param_value - 1;

    rcmap = parameter_manager.getParameterByName("RCMAP_ROLL");
    m_rcmap_channels_info.rcmap_roll = (uint16_t)rcmap.param_value - 1;

    rcmap = parameter_manager.getParameterByName("RCMAP_THROTTLE");
    m_rcmap_channels_info.rcmap_throttle = (uint16_t)rcmap.param_value - 1;

    rcmap = parameter_manager.getParameterByName("RCMAP_YAW");
    m_rcmap_channels_info.rcmap_yaw = (uint16_t)rcmap.param_value - 1;

    if (parameter_manager.isParameterExistsByName("RC_OVERRIDE_TIME"))
    {
      rcmap = parameter_manager.getParameterByName("RC_OVERRIDE_TIME");
      if (rcmap.param_value == -1)
      {
        m_rcmap_channels_info.rc_override_time = UINT32_MAX; /// wait forever
      }
      else
      {
        m_rcmap_channels_info.rc_override_time = (uint32_t)(rcmap.param_value * 1000000);
      }
    }

    m_rcmap_channels_info.is_valid = true;


    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "RCMAP_CHANNELS_MAP_INFO_STRUCT: " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "rcmap_pitch: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.rcmap_pitch << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "rcmap_roll: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.rcmap_roll << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "rcmap_throttle: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.rcmap_throttle << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "rcmap_yaw: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.rcmap_yaw << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "rc_override_time: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.rc_override_time << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "is_valid: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.is_valid  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "use_smart_rc: " << _INFO_CONSOLE_BOLD_TEXT << m_rcmap_channels_info.use_smart_rc << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << "--------------------------------" << std::endl;
  } break;

  case MAV_AUTOPILOT::MAV_AUTOPILOT_PX4: {
    m_rcmap_channels_info.is_valid = false;

    mavlink_param_value_t rcmap =
        parameter_manager.getParameterByName("RC_MAP_PITCH");
    m_rcmap_channels_info.rcmap_pitch =
        (uint16_t)rcmap.param_value == 0 ? 2 : (uint16_t)rcmap.param_value - 1;

    rcmap = parameter_manager.getParameterByName("RC_MAP_ROLL");
    m_rcmap_channels_info.rcmap_roll =
        (uint16_t)rcmap.param_value == 0 ? 0 : (uint16_t)rcmap.param_value - 1;

    rcmap = parameter_manager.getParameterByName("RC_MAP_THROTTLE");
    m_rcmap_channels_info.rcmap_throttle =
        (uint16_t)rcmap.param_value == 0 ? 1 : (uint16_t)rcmap.param_value - 1;

    rcmap = parameter_manager.getParameterByName("RC_MAP_YAW");
    m_rcmap_channels_info.rcmap_yaw =
        (uint16_t)rcmap.param_value == 0 ? 3 : (uint16_t)rcmap.param_value - 1;

    m_rcmap_channels_info.is_valid = true;
  }
  default:
    break;
  };
}

void CFCBMain::checkBlockedStatus() {
  // check if blocking channel is defined.
  if (m_andruav_vehicle_info.rc_block_channel == -1)
    return;

  const mavlink_rc_channels_t &mavlink_rc_channels =
      mavlinksdk::CVehicle::getInstance().getRCChannels();

  uint16_t *channel = (uint16_t *)&mavlink_rc_channels;

  // move channel pointer to defined channel
  channel +=
      (1 + m_andruav_vehicle_info.rc_block_channel); //+1 skip time stamp.

  const bool is_gcs_blocked = (*channel > BLOCKING_CHANNEL_HIGH_ACTIVE_PWM);

  if (m_jsonConfig.contains("read_only_mode")) {
    if (m_jsonConfig["read_only_mode"] ==
        true) { // if read only true the it is always read_only_mode = true
      m_andruav_vehicle_info.is_gcs_blocked = true;
      return;
    }
  }

  if (m_andruav_vehicle_info.is_gcs_blocked != is_gcs_blocked) {
    m_andruav_vehicle_info.is_gcs_blocked = is_gcs_blocked;

    std::string msg = "GCS is in Control.";
    if (is_gcs_blocked) {
      releaseRemoteControl();
      // TODO: release from swarm.
      msg = "GCS is Blocked.";
    }

    m_fcb_facade.API_IC_sendID(std::string());

    m_fcb_facade.sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
                                  0, ERROR_TYPE_LO7ETTA7AKOM,
                                  NOTIFICATION_TYPE_WARNING, msg);
  }
}

void CFCBMain::heartbeatCamera() {
  /**
   * This is used to tell Ardupilot that there is a camera in the system
   * acccessible from this mavlink module. so when clicking on Camera from
   * Mission Planner the command generated by Ardupilot it sent to mavlink
   * module that forwards it to DE_Camera. see: internalCommand_takeImage
   */
  mavlinksdk::CMavlinkCommand::getInstance().sendHeartBeatOfComponent(
      MAV_COMP_ID_CAMERA);
}

void CFCBMain::updateUDPProxy(const bool &enabled, const std::string &udp_ip1,
                              const int &udp_port1, const std::string &udp_ip2,
                              const int &udp_port2,
                              const std::string &token_base64url) {

  if (enabled) {
    m_udp_proxy_requested_enabled = true;
  }

  // DE-0065: the relay's 'changed' push (peer_change_port) carries the new
  // socket2 only - socket1 and the unit token stay valid, but the push has no
  // token. A restart with an empty token would drop the DEU1 hello and the
  // relay would reject every datagram (unit_unpinned), so telemetry never
  // resumed. Keep the running client when only the other side moved.
  if (enabled == true && token_base64url.empty() &&
      m_udp_proxy.enabled && m_udp_proxy.udp_client.isStarted() &&
      udp_ip1 == m_udp_proxy.udp_ip1 && udp_port1 == m_udp_proxy.udp_port1) {
    m_udp_proxy.udp_ip2 = udp_ip2;
    m_udp_proxy.udp_port2 = udp_port2;
    sendUdpProxyStatus(std::string());
    return;
  }

  if (enabled == true) {
    if (m_udp_proxy.udp_client.isStarted()) {
      m_udp_proxy.udp_client.stop();
    }
    // after stop() joined the receiver thread - it reads m_token
    m_udp_proxy.udp_client.setToken(token_base64url);
    m_udp_proxy.udp_client.setCallback(this);
    if (m_udp_proxy.udp_client.init(udp_ip1.c_str(), udp_port1, "0.0.0.0", 0)) {
      m_udp_proxy.udp_client.start();
      m_udp_proxy.enabled = true;
    } else {
      m_udp_proxy.enabled = false;
    }
  } else {
    m_udp_proxy.udp_client.stop();
    m_udp_proxy.udp_client.setToken(token_base64url);
    m_udp_proxy.enabled = false;
  }
  
  m_udp_proxy.udp_ip1 = udp_ip1;
  m_udp_proxy.udp_port1 = udp_port1;
  m_udp_proxy.udp_ip2 = udp_ip2;
  m_udp_proxy.udp_port2 = udp_port2;

  sendUdpProxyStatus(std::string());
  return;
}

void CFCBMain::sendUdpProxyStatus(const std::string &target_party_id) {

  m_fcb_facade.sendUdpProxyStatus(std::string(), m_udp_proxy.enabled,
                                  m_udp_proxy.paused, m_udp_proxy.udp_ip2,
                                  m_udp_proxy.udp_port2,
                                  m_mavlink_optimizer.getOptimizationLevel(),
                                  m_mavlink_optimizer.getEffectiveLevel());
  ;
}

bool CFCBMain::isUdpProxyMavlinkAvailable() const {
  return (m_udp_proxy.enabled && (!m_udp_proxy.paused));
}

void CFCBMain::pauseUDPProxy(const bool paused) { m_udp_proxy.paused = paused; }

void CFCBMain::requestChangeUDPProxyClientPort(
    const uint16_t udp_proxy_fixed_port) {

  /**
   * @brief Requests a change to the UDP proxy client port. Uses the cached
   * m_udp_proxy_requested_enabled state to preserve the user's desired
   * proxy enabled/disabled status across port changes and reconnects.
   */

  m_udp_telemetry_fixed_port = udp_proxy_fixed_port;

  m_fcb_facade.requestUdpProxyTelemetry(
      m_udp_proxy_requested_enabled, m_udp_proxy.udp_ip1, m_udp_proxy.udp_port1,
      m_udp_proxy.udp_ip2, udp_proxy_fixed_port);
}

void CFCBMain::updateDEPilotOperations() {
    // Delegate to the pilot manager
    de::fcb::depilot::CDEPilotManager::getInstance().updateOperations();
}
