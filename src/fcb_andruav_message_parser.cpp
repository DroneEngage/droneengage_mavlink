#include "fcb_andruav_message_parser.hpp"
#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"
#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/de_module.hpp"
#include "./de_common/de_databus/sync_fire_events.hpp"
#include "./de_common/helpers/colors.hpp"
#include "./de_common/de_platform/de_clock.hpp"
#include "./de_common/helpers/helpers.hpp"
#include "./de_pilot/fcb_de_pilot_change_altitude.hpp"
#include "./de_pilot/fcb_de_pilot_manager.hpp"
#include "./de_pilot/fcb_de_pilot_tracking.hpp"
#include "./geofence/fcb_geo_fence_base.hpp"
#include "./geofence/fcb_geo_fence_manager.hpp"
#include "./mission/nav_adapter.hpp"
#include "./geo/fcb_geo_projector.hpp"
#include "./fc_io/fcb_fc_io.hpp"
#include "./gnss/rtcm_injector.hpp"
#include "./gnss/fcb_gnss_inject.hpp"
#include "./tracking/fcb_tracking_input_logic.hpp"
#include "defines.hpp"
#include "fcb_modes.hpp"
#include "plog/Initializers/RollingFileInitializer.h"
#include <algorithm>
#include <fstream>
#include <functional>
#include <iostream>
#include <plog/Log.h>

using namespace de::fcb;

static bool refuseUnsupportedCommand(
    CFCBMain &fcb_main,
    const betaflight::CommandCapability capability)
{
  std::string refusal_reason;
  if (fcb_main.isFlightControllerCommandSupported(capability, &refusal_reason))
  {
    return false;
  }

  const std::string error_text = std::string("Command refused: ") + refusal_reason;
  std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  CFCBFacade::getInstance().sendErrorMessage(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
      0,
      ERROR_TYPE_LO7ETTA7AKOM,
      NOTIFICATION_TYPE_ERROR,
      error_text);
  return true;
}

namespace de {
namespace fcb {
namespace parser_detail {

using CommandRefusal = std::function<bool()>;

void executeChangeAltitudeCommand(const Json_de &cmd,
                                  const CommandRefusal &refuse_unsupported)
{
  if ((!validateField(cmd, "a", Json_de::value_t::number_float)) &&
      (!validateField(cmd, "a", Json_de::value_t::number_unsigned)))
    return;
  const double altitude = cmd["a"].get<double>();

  if (depilot::CDEPilotManager::getInstance().getActive()) {
    // Use DRONEENGAGE_PILOT control
    // Not flying - execute takeoff
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPILOT: Initiating takeoff to "
              << altitude << "m" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    depilot::CDEPilotManager::getInstance().do_ChangeAltitude(altitude);
    return;
  }

  if (refuse_unsupported()) {
    return;
  }

  // Use existing MAVLink commands
  if (mavlinksdk::CVehicle::getInstance().isFlying() == true) {
    mavlinksdk::CMavlinkCommand::getInstance().changeAltitude(altitude);
  } else {
    mavlinksdk::CMavlinkCommand::getInstance().takeOff(altitude);
  }
}

void executeDoYawCommand(const Json_de &cmd,
                         const CommandRefusal &refuse_unsupported)
{
  // A : target_angle
  // R : turn_rate
  // C : is_clock_wise
  // L : is_relative
  if ((!validateField(cmd, "A", Json_de::value_t::number_unsigned)) &&
      (!validateField(cmd, "A", Json_de::value_t::number_integer)))
    return;
  if ((!validateField(cmd, "R", Json_de::value_t::number_unsigned)) &&
      (!validateField(cmd, "R", Json_de::value_t::number_integer)))
    return;
  if (!validateField(cmd, "C", Json_de::value_t::boolean))
    return;
  if (!validateField(cmd, "L", Json_de::value_t::boolean))
    return;

  const double target_angle = cmd["A"].get<double>();
  const double turn_rate = cmd["R"].get<double>();
  const bool is_clock_wise = cmd["C"].get<bool>();
  const bool is_relative = cmd["L"].get<bool>();

  // Check if DE-PILOT is active
  if (de::fcb::depilot::CDEPilotManager::getInstance().getActive()) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DoYAW: Using DE-PILOT for yaw control"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::fcb::depilot::CDEPilotManager::getInstance().do_SetYaw(
        target_angle, turn_rate, is_clock_wise, is_relative);
    return;
  }

  if (refuse_unsupported()) {
    return;
  }

  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "DoYAW: Using direct MAVLink command (DE-PILOT not active)"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  mavlinksdk::CMavlinkCommand::getInstance().setYawCondition(
      target_angle, turn_rate, is_clock_wise, is_relative);
}

} // namespace parser_detail
} // namespace fcb
} // namespace de

static void sendRemoteExecuteRefusal(
    const Json_de &andruav_message,
    const Json_de &cmd,
    const int remote_command,
    const std::string &refusal_reason)
{
  Json_de result_message = Json_de::object();
  result_message["C"] = remote_command;
  result_message["er"] = REMOTE_EXECUTE_RESULT_NO_CAPABILITY;
  result_message["DS"] = refusal_reason;
  if (cmd.contains("rq") == true)
  {
    result_message["rq"] = cmd["rq"];
  }

  std::string target_party_id;
  if (andruav_message.contains(ANDRUAV_PROTOCOL_SENDER) &&
      andruav_message[ANDRUAV_PROTOCOL_SENDER].is_string())
  {
    target_party_id = andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>();
  }

  de::comm::CModule::getInstance().sendJMSG(
      target_party_id,
      result_message,
      TYPE_AndruavMessage_RemoteExecute_Result,
      false);

  const std::string error_text = std::string("Remote command refused: ") + refusal_reason;
  std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  CFCBFacade::getInstance().sendErrorMessage(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
      0,
      ERROR_TYPE_LO7ETTA7AKOM,
      NOTIFICATION_TYPE_ERROR,
      error_text);
}

static bool refuseMissionCommandIfNotAllowed(
    CFCBMain &fcb_main,
    const Json_de &andruav_message,
    const Json_de &cmd,
    const int remote_command)
{
  std::string refusal_reason;
  if (fcb_main.isMissionControlAllowed(&refusal_reason))
  {
    return false;
  }

  sendRemoteExecuteRefusal(andruav_message, cmd, remote_command, refusal_reason);
  return true;
}

void CFCBAndruavMessageParser::parseCommand(Json_de &andruav_message,
                                            const char *full_message,
                                            const int &full_message_length,
                                            int messageType,
                                            uint32_t permission) {
  const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

  switch (messageType) {

  case TYPE_AndruavMessage_Arm: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "Arm: " << _ERROR_CONSOLE_BOLD_TEXT_ << "Permission Denied."
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (!validateField(cmd, "A", Json_de::value_t::boolean))
      return;
    bool arm = cmd["A"].get<bool>();
    bool force = false;
    if (cmd.contains("D") == true) {
      if (!validateField(cmd, "D", Json_de::value_t::boolean))
        return;
      force = cmd["D"].get<bool>();
    }
    if (refuseUnsupportedCommand(
            m_fcbMain,
            arm ? betaflight::CommandCapability::ARM
                : betaflight::CommandCapability::DISARM))
    {
      break;
    }
    mavlinksdk::CMavlinkCommand::getInstance().doArmDisarm(arm, force);
  } break;

  case TYPE_AndruavMessage_FlightControl: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "FlightControl: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    if (!validateField(cmd, "F", Json_de::value_t::number_unsigned))
      return;

    const int andruav_mode = cmd["F"].get<int>();
    m_fcbMain.requestFlightMode(andruav_mode, "flight control");
  } break;

  case TYPE_AndruavMessage_ChangeAltitude: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "ChangeAltitude: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    parser_detail::executeChangeAltitudeCommand(cmd, [this]() {
      return refuseUnsupportedCommand(
          m_fcbMain, betaflight::CommandCapability::ALTITUDE_CHANGE);
    });
  } break;

  case TYPE_AndruavMessage_Land: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "Land: " << _ERROR_CONSOLE_BOLD_TEXT_ << "Permission Denied."
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    m_fcbMain.requestFlightMode(VEHICLE_MODE_LAND, "land command");
  } break;

  case TYPE_AndruavMessage_GuidedPoint: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "GuidedPoint: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::GUIDED_POINT))
    {
      break;
    }
    //  a : latitude
    //  g : longitude
    // [l]: altitude
    // other fields are obscelete.
    if (!validateField(cmd, "a", Json_de::value_t::number_float))
      return;
    if (!validateField(cmd, "g", Json_de::value_t::number_float))
      return;

    // P4B-11: a GCS guided point ends a mission hold first - the
    // supervisor then pauses the run (operator authority wins)
    if (!m_is_system)
      mission::CNavAdapter::getInstance().onGcsTakeover();

    mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();

    const double latitude = cmd["a"].get<double>();
    const double longitude = cmd["g"].get<double>();
    double altitude = vehicle.getMsgGlobalPositionInt().relative_alt;
    if (cmd.contains("l") == true) {
      if ((!validateField(cmd, "l", Json_de::value_t::number_float)) &&
          (!validateField(cmd, "l", Json_de::value_t::number_unsigned)))
        return;
      double alt = cmd["l"].get<double>();
      if (alt != 0.0) {
        altitude = alt * 1000.0;
      }
    }
    mavlinksdk::CMavlinkCommand::getInstance().gotoGuidedPoint(
        latitude, longitude, altitude / 1000.0);
    vehicle.setGuidedPoint(latitude, longitude, altitude);
    CFCBFacade::getInstance().sendFCBTargetLocation(
        andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>(), latitude,
        longitude, altitude, DESTINATION_GUIDED_POINT);
  } break;

  case TYPE_AndruavMessage_SET_HOME_LOCATION: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_WP_CONTROL) !=
                           PERMISSION_ALLOW_GCS_WP_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "SET_HOME_LOCATION: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::SET_HOME))
    {
      break;
    }
    // T: latitude
    // O: longitude
    // A: altitude
    if (!validateField(cmd, "T", Json_de::value_t::number_float))
      return;
    if (!validateField(cmd, "O", Json_de::value_t::number_float))
      return;
    double latitude = cmd["T"].get<double>();
    double longitude = cmd["O"].get<double>();
    double altitude = cmd["A"].get<double>();
    if (altitude == 0) {
      altitude =
          mavlinksdk::CVehicle::getInstance().getMsgHomePosition().altitude /
          1000.0f;
    }
    mavlinksdk::CMavlinkCommand::getInstance().setHome(0, latitude, longitude,
                                                       altitude);
  } break;

  case TYPE_AndruavMessage_DoYAW: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "DoYAW: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    parser_detail::executeDoYawCommand(cmd, [this]() {
      return refuseUnsupportedCommand(m_fcbMain,
                                      betaflight::CommandCapability::YAW);
    });
  } break;

  case TYPE_AndruavMessage_ChangeSpeed: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "ChangeSpeed: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::NAVIGATION_SPEED))
    {
      break;
    }
    // a : speed
    // b : is_ground_speed
    // c : throttle
    // d : is_relative
    if ((!validateField(cmd, "a", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "a", Json_de::value_t::number_unsigned)))
      return;
    if (!validateField(cmd, "b", Json_de::value_t::boolean))
      return;
    if ((!validateField(cmd, "c", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "c", Json_de::value_t::number_integer)))
      return;
    if (!validateField(cmd, "d", Json_de::value_t::boolean))
      return;

    double speed = cmd["a"].get<double>();
    bool is_ground_speed = cmd["b"].get<bool>();
    double throttle = cmd["c"].get<double>();
    bool is_relative = cmd["d"].get<bool>();

    const int speed_type = is_ground_speed ? 1 : 0;

    mavlinksdk::CMavlinkCommand::getInstance().setNavigationSpeed(
        speed_type, speed, throttle, is_relative);
  } break;

  // P2-04: mission supervisor actions are intermodule-only; de_comm blocks
  // server-sourced 6540 before it is forwarded, and the routing type is
  // checked again here (a GCS can never drive the nav adapter).
  case TYPE_AndruavMessage_NAV_ADAPTER_ACTION: {
    if (m_is_inter_module == false)
      break;
    std::string mission_refusal_reason;
    if (!m_fcbMain.isMissionControlAllowed(&mission_refusal_reason))
    {
      const std::string error_text = std::string("Mission action refused: ")
          + mission_refusal_reason;
      std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      CFCBFacade::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
          0,
          ERROR_TYPE_LO7ETTA7AKOM,
          NOTIFICATION_TYPE_ERROR,
          error_text);
      break;
    }

    mission::CNavAdapter::getInstance().handleActionMessage(cmd);
  } break;

  // P3-07: the perception traffic feeds the geo projector (AI status,
  // observation frames)
  case TYPE_AndruavMessage_AI_Recognition_STATUS: {
    geo::CGeoProjector::getInstance().onAIStatus(cmd);
  } break;

  case TYPE_AndruavMessage_AI_OBSERVATIONS: {
    geo::CGeoProjector::getInstance().onObservations(cmd);
  } break;

  case TYPE_AndruavMessage_GeoFence: {
    // receive GeoFence info from drones.
    std::cout << "I AM HERE" << std::endl;
  } break;

  case TYPE_AndruavMessage_ExternalGeoFence: {
    // I am a drone and I need to update my fence info.
    // This could be the _SYS_ in this case it is my own fences.

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::GEOFENCE_CONTROL))
    {
      break;
    }
    // if (!validateField(message, "t", Json_de::value_t::number_unsigned))
    // return ;
    std::unique_ptr<geofence::CGeoFenceBase> fence =
        geofence::CGeoFenceFactory::getInstance().getGeoFenceObject(cmd);
    geofence::CGeoFenceManager::getInstance().addFence(std::move(fence));
    geofence::CGeoFenceManager::getInstance().attachToGeoFence(
        m_fcbMain.getAndruavVehicleInfo().party_id,
        cmd["n"].get<std::string>());
    // geofence::GEO_FENCE_STRUCT * fence_struct =
    // geofence::CGeoFenceManager::getInstance().getFenceByName(message["n"].get<std::string>());
    // std::vector<geofence::GEO_FENCE_STRUCT*> fence_struct_vect =
    // geofence::CGeoFenceManager::getInstance().getFencesOfParty
    // (m_fcbMain.getAndruavVehicleInfo().party_id); if (fence_struct!=NULL)
    // {
    //     geofence::CGeoFenceManager::getInstance().detachFromGeoFence
    //     (m_fcbMain.getAndruavVehicleInfo().party_id, fence_struct);
    // }
    // fence_struct_vect =
    // geofence::CGeoFenceManager::getInstance().getFencesOfParty
    // (m_fcbMain.getAndruavVehicleInfo().party_id);
  } break;

  case TYPE_AndruavMessage_ServoChannel: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_SERVOS) !=
                           PERMISSION_ALLOW_GCS_MODES_SERVOS)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "ServoChannel: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::SERVO))
    {
      break;
    }
    // n : servo_channel
    // v : servo_value

    if (!validateField(cmd, "n", Json_de::value_t::number_unsigned))
      return;
    if (!validateField(cmd, "v", Json_de::value_t::number_unsigned))
      return;

    int servo_channel = cmd["n"].get<int>();
    int servo_value = cmd["v"].get<int>();
    if (servo_value == 9999)
      servo_value = 2000;
    if (servo_value == 0)
      servo_value = 1000;
    mavlinksdk::CMavlinkCommand::getInstance().setServo(servo_channel,
                                                        servo_value);

    // Send update back
    std::thread([&]() { // Use a lambda function for the thread
      de::clock::sleepSimUsec(1000000); // servo readback delay rides the sim clock
      CFCBFacade::getInstance().sendServoReadings(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS));
    })
        .detach(); // Use detach() if you don't need to join the thread later
  } break;

  case TYPE_AndruavMessage_RemoteControlSettings: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "RemoteControlSettings: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    // b: remote control setting

    if (!validateField(cmd, "b", Json_de::value_t::number_unsigned))
      return;

    int rc_sub_action = cmd["b"].get<int>();

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::REMOTE_CONTROL))
    {
      break;
    }

    // P4B-11: a joystick engage (b != released) from a GCS ends a mission
    // hold first - the supervisor then pauses the run
    if ((!m_is_system) && (rc_sub_action != RC_SUB_ACTION_RELEASED))
      mission::CNavAdapter::getInstance().onGcsTakeover();

    m_fcbMain.adjustRemoteJoystickByMode((RC_SUB_ACTION)rc_sub_action);

    // update status
    CFCBFacade::getInstance().API_IC_sendID(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
  } break;

  case TYPE_AndruavMessage_Sync_EventFire: { 
    
    // This can be an event from remote
    // unit or from anothe module.

    if (validateField(cmd, "d", Json_de::value_t::string)) {
      // string droneengage event format.
      const std::string nonce = validateField(cmd, "n", Json_de::value_t::string) ? cmd["n"].get<std::string>() : "";
      const std::string event_name = cmd["d"].get<std::string>();
      // B9: fc_io.<key>.<verb> command surface - payload from "ed" then "m"
      if (event_name.rfind("fc_io.", 0) == 0)
      {
        const Json_de event_payload = validateField(cmd, "ed", Json_de::value_t::object)
            ? cmd["ed"]
            : (validateField(cmd, "m", Json_de::value_t::object) ? cmd["m"] : Json_de::object());
        de::fcb::fcio::CFCIOProvider::getInstance().onEvent(event_name, event_payload, nonce);
      }
      // C4g/F6: comm-line events also drive the config-gated failsafe -
      // the same edge arrives earlier via the Module_ID socket-status
      // broadcast (alertDroneEngageOffline), the fired latch de-dupes.
      if ((event_name == DRONE_COMM_LINE_OFFLINE_REQUEST) ||
          (event_name == DRONE_COMM_LINE_OFFLINE_ERROR))
      {
        m_fcbMain.applyCommLostFailsafe();
      }
      else if (event_name == DRONE_COMM_LINE_ONLINE)
      {
        m_fcbMain.resetCommLostFailsafe();
      }
    }
  } break;

  case TYPE_AndruavMessage_DEPilot_Control: {
    /*
        e: enable/disable DEPILOT 

        m: switch to one of the following mode if ([e]!=true)
     */
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "DEPilot_Control: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::DE_PILOT))
    {
      break;
    }
    const bool enqueue = (validateField(cmd, "q", Json_de::value_t::boolean))? cmd["q"].get<bool>():false;
    const int time_duration_ms = (validateField(cmd, "d", Json_de::value_t::number_unsigned))? cmd["d"].get<int>():0;
    const int de_mode = (validateField(cmd, "m", Json_de::value_t::number_unsigned))? cmd["m"].get<int>():static_cast<int>(DEPILOT_OP_DISABLED);
    // B7: a yaw applies only when the "y" field was received - a yaw of
    // 0 is a valid target, so field presence decides, not the value.
    const bool de_yaw_received = (validateField(cmd, "y", Json_de::value_t::number_float)|| validateField(cmd, "y", Json_de::value_t::number_unsigned));
    const double de_yaw_deg = de_yaw_received ? cmd["y"].get<double>() : 0.0f;
    const double target_altitude_m = (validateField(cmd, "l", Json_de::value_t::number_float) || validateField(cmd, "l", Json_de::value_t::number_unsigned))? cmd["l"].get<double>():0.0f;

    if (validateField(cmd, "e", Json_de::value_t::boolean))
    {

      bool enabled = cmd["e"].get<bool>();
      de::fcb::depilot::CDEPilotManager::getInstance().setActive(enabled);
      std::cout << _SUCCESS_CONSOLE_TEXT_
                << "DRONEENGAGE_PILOT: " << (enabled ? "Enabled" : "Disabled")
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      
      if (!enabled) break;
    }

    if (de_mode!= DEPILOT_OP_DISABLED)
    {
      DRONEENGAGE_PILOT_OPERATION mode = static_cast<DRONEENGAGE_PILOT_OPERATION>(de_mode);
        switch (mode) {
          case DRONEENGAGE_PILOT_OPERATION::DEPILOT_OP_STABILIZATION:
          {
            de::fcb::depilot::CDEPilotManager::getInstance().do_Stabilize(time_duration_ms, enqueue);
          }
          break;

          case DRONEENGAGE_PILOT_OPERATION::DEPILOT_OP_CHANGE_ALTITUDE:
          {
            de::fcb::depilot::CDEPilotManager::getInstance().do_ChangeAltitude(target_altitude_m, enqueue);
          }
          break;

          case DRONEENGAGE_PILOT_OPERATION::DEPILOT_OP_TRACKING:
          {
            de::fcb::depilot::CDEPilotManager::getInstance().do_Tracking(enqueue);
          }
          break;
        }
    }

    // MV-0036: the tracking aim + KEEP-setpoint steps are accepted with
    // or without a mode "m" - the operator can command FLY_TO /
    // FLY_AWAY / KEEP or step the held distance while tracking runs.
    // Only this operator path carries an aim; a detection never does,
    // so FLY_TO engages only from the GCS.
    {
      const bool de_aim_received = validateField(cmd, "am", Json_de::value_t::number_integer) ||
                                   validateField(cmd, "am", Json_de::value_t::number_unsigned);
      const int de_aim = de_aim_received ? cmd["am"].get<int>() : -1;
      const int de_setpoint_steps =
          (validateField(cmd, "sd", Json_de::value_t::number_integer) ||
           validateField(cmd, "sd", Json_de::value_t::number_unsigned))
              ? cmd["sd"].get<int>() : 0;
      if (de_aim_received || (de_setpoint_steps != 0))
      {
        m_tracking_manager.onTrackingAimCommand(de_aim, de_setpoint_steps);
      }
    }

    // B7: a yaw is accepted with or without a mode "m" in the message
    if (de_yaw_received)
    {
        de::fcb::depilot::CDEPilotManager::getInstance().do_SetYaw(
          de_yaw_deg, 30.0, false, false);
    }


  } break;

  case TYPE_AndruavMessage_RemoteControl2: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_MODES_CONTROL) !=
                           PERMISSION_ALLOW_GCS_MODES_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "RemoteControl2: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::REMOTE_CONTROL))
    {
      break;
    }
    // P4B-11: channel frames under a mission hold (op 5) are dropped - a
    // joystick engage arrives via RemoteControlSettings and ends the
    // hold there first, so by then the op is gone
    {
      de::fcb::depilot::CDEPilotManager &dp =
          de::fcb::depilot::CDEPilotManager::getInstance();
      if (dp.getActive() &&
          dp.getCurrentOperation() == DEPILOT_OP_MISSION_HOLD)
        break;
    }

    // value: [0,1000] IMPORTANT: SKIP_RC_CHANNEL (-999) means channel release
    // 'R': Rudder
    // 'T': Throttle
    // 'A': Aileron
    // 'E': Elevator
    // ['w']: Aux-1 optional
    // ['x']: Aux-2 optional
    // ['y']: Aux-3 optional
    // ['z']: Aux-4 optional
    if (!validateField(cmd, "R", Json_de::value_t::number_unsigned))
      return;
    if (!validateField(cmd, "T", Json_de::value_t::number_unsigned))
      return;
    if (!validateField(cmd, "A", Json_de::value_t::number_unsigned))
      return;
    if (!validateField(cmd, "E", Json_de::value_t::number_unsigned))
      return;

    int16_t de_rc_channels[18];
    std::fill_n(de_rc_channels, 18, SKIP_RC_CHANNEL);
    const RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map =
        m_fcbMain.getRCChannelsMapInfo();
    if ((rc_map.use_smart_rc) && (rc_map.is_valid)) {
      de_rc_channels[rc_map.rcmap_yaw] =
          1000 -
          cmd["R"].get<int>(); // to be aligned with default settings of Ardu
      de_rc_channels[rc_map.rcmap_throttle] = 1000 - cmd["T"].get<int>();
      de_rc_channels[rc_map.rcmap_roll] =
          1000 -
          cmd["A"].get<int>(); // to be aligned with default settings of Ardu
      de_rc_channels[rc_map.rcmap_pitch] = 1000 - cmd["E"].get<int>();
    } 
    else {
      de_rc_channels[3] =
          1000 -
          cmd["R"].get<int>(); // to be aligned with default settings of Ardu
      de_rc_channels[2] = 1000 - cmd["T"].get<int>();
      de_rc_channels[0] =
          1000 -
          cmd["A"].get<int>(); // to be aligned with default settings of Ardu
      de_rc_channels[1] = 1000 - cmd["E"].get<int>();
      de_rc_channels[4] = validateField(cmd, "w", Json_de::value_t::number_integer)
                           ? cmd["w"].get<int>()
                           : SKIP_RC_CHANNEL;
      de_rc_channels[5] = validateField(cmd, "x", Json_de::value_t::number_integer)
                           ? cmd["x"].get<int>()
                           : SKIP_RC_CHANNEL;
      de_rc_channels[6] = validateField(cmd, "y", Json_de::value_t::number_integer)
                           ? cmd["y"].get<int>()
                           : SKIP_RC_CHANNEL;
      de_rc_channels[7] = validateField(cmd, "z", Json_de::value_t::number_integer)
                           ? cmd["z"].get<int>()
                           : SKIP_RC_CHANNEL;
    }

    m_fcbMain.updateRemoteControlChannels(de_rc_channels);
  } break;

  // This message was using for Telemetry. It has been replaced with UDPProxy
  // However the message itself is still valid and can be used to send mavlink
  // Again there is a message called TYPE_AndruavMessage_MAVLINK for exchanging
  // mavlink. So this is considered a redundant none used function.
  case TYPE_AndruavMessage_LightTelemetry: {

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_FULL_CONTROL) !=
                           PERMISSION_ALLOW_GCS_FULL_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "LightTelemetry: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    // this is a binary message
    // search for char '0' and then binary message is the next byte after it.
    if (!m_is_binary) {
      // corrupted message.
      break;
    }
    const char *binary_message =
        (char *)(memchr(full_message, 0x0, full_message_length));
    int binary_length =
        binary_message == 0
            ? 0
            : (full_message_length - (binary_message - full_message + 1));

    mavlink_status_t status;
    mavlink_message_t mavlink_message;
    for (int i = 0; i < binary_length; ++i) {
      uint8_t msgReceived =
          mavlink_parse_char(MAVLINK_CHANNEL_INTERMODULE, binary_message[i + 1],
                             &mavlink_message, &status);
      if (msgReceived != 0) {
        // TODO: you can add logging or warning
        // mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);
      }
    }
  } break;

  case TYPE_AndruavMessage_MAVLINK: {
    /**
     * @brief  DANGER: Sending messages that is outpout of other agent's fcb can
     *lead to unpredicted issues such as the MAVLINK_MSG_ID_MISSION_COUNT BUG.
     * DE-SERVER reject agents from broadcasting messages to agents unless agent
     *id is mention explicitly or target is _AGN_.
     *
     * GCS uses this command to send mavlink command such as parameters.
     * This command can be replaced by TYPE_AndruavMessage_LightTelemetry
     **/

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    // this is a binary message
    // search for char '0' and then binary message is the next byte after it.
    const char *binary_message =
        (char *)(memchr(full_message, 0x0, full_message_length));
    int binary_length =
        binary_message == 0
            ? 0
            : (full_message_length - (binary_message - full_message + 1));

    mavlink_status_t status;
    mavlink_message_t mavlink_message;
    for (int i = 0; i < binary_length; ++i) {
      uint8_t msgReceived =
          mavlink_parse_char(MAVLINK_CHANNEL_INTERMODULE, binary_message[i + 1],
                             &mavlink_message, &status);
      if (msgReceived != 0) {
#ifdef DEBUG
        std::cout << _INFO_CONSOLE_TEXT
                  << "RX MAVLINK: " << std::to_string(mavlink_message.msgid)
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
        switch (mavlink_message.msgid) {
        case MAVLINK_MSG_ID_MISSION_COUNT:
        case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
        case MAVLINK_MSG_ID_STATUSTEXT:
        case MAVLINK_MSG_ID_CAMERA_IMAGE_CAPTURED:
          // internal processing not to be forwarded to FCB.
          break;

        default:
          if ((!m_is_system) &&
              ((permission & PERMISSION_ALLOW_GCS_FULL_CONTROL) !=
               PERMISSION_ALLOW_GCS_FULL_CONTROL)) {
            std::cout << _INFO_CONSOLE_BOLD_TEXT
                      << "MAVLINK: " << _ERROR_CONSOLE_BOLD_TEXT_
                      << "Permission Denied " << _INFO_CONSOLE_TEXT << " - "
                      << _ERROR_CONSOLE_BOLD_TEXT_ << permission
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return;
          }
          if (betaflight::betaflightMavlinkMissionMessage(mavlink_message.msgid))
          {
            std::string mission_refusal_reason;
            if (!m_fcbMain.isMissionControlAllowed(&mission_refusal_reason))
            {
              const std::string error_text =
                  std::string("MAVLINK mission message refused: ")
                  + mission_refusal_reason;
              std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text
                        << _NORMAL_CONSOLE_TEXT_ << std::endl;
              CFCBFacade::getInstance().sendErrorMessage(
                  std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
                  0,
                  ERROR_TYPE_LO7ETTA7AKOM,
                  NOTIFICATION_TYPE_ERROR,
                  error_text);
              break;
            }
          }

          std::string raw_command_refusal_reason;
          if (!m_fcbMain.isRawMavlinkCommandSupported(
                  mavlink_message,
                  &raw_command_refusal_reason))
          {
            const std::string error_text =
                std::string("MAVLINK command refused: ")
                + raw_command_refusal_reason;
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << error_text
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            CFCBFacade::getInstance().sendErrorMessage(
                std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS),
                0,
                ERROR_TYPE_LO7ETTA7AKOM,
                NOTIFICATION_TYPE_ERROR,
                error_text);
            break;
          }

          mavlinksdk::CMavlinkCommand::getInstance().sendNative(
              mavlink_message);
          break;
        }
      }
    }
  } break;

  case TYPE_AndruavMessage_RTCM_DATA: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    const char *binary_message =
        (char *)(memchr(full_message, 0x0, full_message_length));
    const int binary_length =
        binary_message == 0
            ? 0
            : (full_message_length - (binary_message - full_message + 1));

    if ((binary_message == 0) || (binary_length <= 0)) break;

    if ((!m_is_system) && (!m_is_inter_module) &&
        ((permission & PERMISSION_ALLOW_GCS_FULL_CONTROL) !=
         PERMISSION_ALLOW_GCS_FULL_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "RTCM: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }

    gnss::CRtcmInjector::getInstance().onBusData(
        reinterpret_cast<const uint8_t *>(binary_message + 1), binary_length);
  } break;

    /**
     * @brief P2P SECTION
     * This should be a generic P2P as much as possible.
     * For now we will focus on ESP32-Mesh
     *
     * We have two messages here:
     *
     * 1- TYPE_AndruavMessage_P2P_ACTION:
     *  This message contains requests to connect/disconnect/search ...etc.
     *
     *
     *
     * 2- TYPE_AndruavMessage_P2P_STATUS:
     *  This message contains information about P2P status.
     *
     *
     */

  case TYPE_AndruavMessage_P2P_ACTION: {
    /**
     * @brief This is a general purpose message
     *
     * a: P2P_ACTION_ ... commands
     * b: mac address
     * p: wifi_password
     * c: channel
     *
     */

    if (!cmd.contains("a") || !cmd["a"].is_number_integer())
      return;
    if (!cmd.contains("b") || !cmd["b"].is_string())
      return;
  } break;

  case TYPE_AndruavMessage_P2P_STATUS: {
    /**
     * @brief This is a general purpose message
     *
     * a: P2P_STATUS_ ... commands
     * b: mac address
     * p: wifi_password
     * c: channel
     *
     */

    if (!cmd.contains("a") || !cmd["a"].is_number_integer())
      return;
    if (!cmd.contains("b") || !cmd["b"].is_string())
      return;
  } break;

  case TYPE_AndruavMessage_SWARM_MAVLINK: {
    /**
     * @brief This message is mainly the TYPE_AndruavMessage_MAVLINK message.
     * It is just used as a separate channel to avoid routing messages wrongly
     * between units. Sender of this messages should have permission
     * PERMISSION_ALLOW_SWARM
     */

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if ((!m_is_system) &&
        ((permission & PERMISSION_ALLOW_SWARM) != PERMISSION_ALLOW_SWARM)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "SWARM MAVLINK: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::SWARM_CONTROL))
    {
      break;
    }
    m_fcb_swarm_manager.handleSwarmMavlink(andruav_message, full_message,
                                           full_message_length);
  } break;

    /**
     * @brief SWARM SECTION
     * We have three messages here:
     *
     * 1- TYPE_AndruavMessage_Make_Swarm:
     *  sent from gcs to a drone to promote/demote a drone to leader
     *
     * 2- TYPE_AndruavMessage_FollowHim_Request:
     *  this is a message sent to a drone to make it follow a leader.
     *  IMPORTANT concept here is that a leader can follow a leader.
     *
     * 3- TYPE_AndruavMessage_UpdateSwarm:
     * follower drone sends this message to a leader to request adding
     * it as a follower.
     *
     */
  case TYPE_AndruavMessage_Make_Swarm: {
    /**
     * @brief This message is received by Leader Units to activate or deactivate
     *swarm formation. Leader needs to inform followers if it is not a leader
     *anymore.
     **/

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::SWARM_CONTROL))
    {
      break;
    }
    m_fcb_swarm_manager.handleMakeSwarm(andruav_message, full_message,
                                        full_message_length);
  } break;

  case TYPE_AndruavMessage_FollowHim_Request: {
    /**
     * @brief Tell a drone to become a follower of a leader.
     * @details
     * This message can be sent from GCS or another Drone either a leader or
     * not. This message requests from the receiver "Drone" to send @ref
     * TYPE_AndruavMessage_UpdateSwarm to a third drone that is a LEADER
     * requesting to join its swarm. The receiver can refuse to send @ref
     * TYPE_AndruavMessage_UpdateSwarm and the third drone can also refuse the
     * request to be followed by the receiver.
     *
     * @note receiver should not assume it is a follower. It only should forward
     * this request to the leader.
     */

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::SWARM_CONTROL))
    {
      break;
    }
    m_fcb_swarm_manager.handleFollowHimRequest(andruav_message, full_message,
                                               full_message_length);
  } break;

  case TYPE_AndruavMessage_UpdateSwarm: { /**
                                           * @brief This message should be
                                           * processed by leader to add or
                                           * remove followers. This message is
                                           * sent from a follower. Leader will
                                           * send
                                           * TYPE_AndruavMessage_FollowHim_Request
                                           * to the follower in order to
                                           * aknowledge adding it to the swarm
                                           * and updating it with formation and
                                           * its index.
                                           * TYPE_AndruavMessage_FollowHim_Request
                                           * messages also is sent to release a
                                           * follower but with different
                                           * parameters [f] = SWARM_UNFOLLOW
                                           */

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::SWARM_CONTROL))
    {
      break;
    }
    m_fcb_swarm_manager.handleUpdateSwarm(andruav_message, full_message,
                                          full_message_length);
  } break;

    // SWARM-SECTION END

  case TYPE_AndruavMessage_UDPProxy_Info: {
    if (!validateField(cmd, "a", Json_de::value_t::string))
      return;
    if (!validateField(cmd, "p", Json_de::value_t::number_integer))
      return;
    if (!validateField(cmd, "o", Json_de::value_t::number_integer))
      return;
    if (!validateField(cmd, "en", Json_de::value_t::boolean))
      return;
  } break;

  case TYPE_AndruavSystem_UDPProxy: {
    /*
            Received from communication_server that created a udp socket me.
            In future version this can be received from a udp Server.

            socket1: a udp socket that can be used.
            socket2: a udp socket that can be used.
            any socket can be used by this drone and the other by other parties.
            the drone can determine this when sending
       TYPE_AndruavMessage_UDPProxy_Info to other parties. normally socket 1 is
       drone's socket and socket 2 for external parties.
    */
    if (!m_is_system) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "UdpProxy: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      return;
    }
    if (!validateField(cmd, "socket1", Json_de::value_t::object))
      return;
    if (!validateField(cmd, "socket2", Json_de::value_t::object))
      return;
    const Json_de &socket1 = cmd["socket1"];
    const Json_de &socket2 = cmd["socket2"];
    if (!validateField(socket1, "address", Json_de::value_t::string))
      return;
    if (!validateField(socket1, "port", Json_de::value_t::number_unsigned))
      return;
    if (!validateField(socket2, "address", Json_de::value_t::string))
      return;
    if (!validateField(socket2, "port", Json_de::value_t::number_unsigned))
      return;
    if (!validateField(cmd, "en", Json_de::value_t::boolean))
      return;
    /*
     * my address & other adress are arbitrary.
     * you can switch between them
     */
    const bool enable = cmd["en"].is_null() ? false : cmd["en"].get<bool>();
    const std::string my_address = socket1["address"].get<std::string>();
    const int my_port = socket1["port"].get<int>();
    const std::string others_address = socket2["address"].get<std::string>();
    const int others_port = socket2["port"].get<int>();
    // relay-issued unit token (base64url); absent on the built-in proxy
    const std::string token =
        (cmd.contains("tk") && cmd["tk"].is_string())
            ? cmd["tk"].get<std::string>() : std::string();
    m_fcbMain.updateUDPProxy(enable, my_address, my_port, others_address,
                             others_port, token);
  } break;

  case TYPE_AndruavMessage_TrackingTargetLocation: {

    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::TRACKING_CONTROL))
    {
      break;
    }
    if (!cmd.contains("t") || !cmd["t"].is_array())
      break;

    // MV-0031: only a t[] item with numeric x and y feeds the tracker -
    // an empty array or a malformed item sends nothing instead of
    // fabricated zero deltas or a json exception
    double x_ratio = 0.0, yz_ratio = 0.0;
    if (!de::fcb::tracking::trackingLocationFromMessage(cmd, x_ratio, yz_ratio))
      break;

    // MV-0033: `cam`/`box` ride on the same message - resolve the camera
    // mount first: a cam change resets the controllers before the
    // legacy PID path below consumes this message
    m_tracking_manager.onTrackMessage(cmd, x_ratio, yz_ratio);
    de::fcb::depilot::CDEPilotTracking::getInstance().processTrackingData(x_ratio, yz_ratio);
  } break;

  case TYPE_AndruavMessage_TrackingTarget_STATUS: {
    // MV-0031: a, b and c are REQUIRED on the wire - a missing or
    // mistyped field causes no state change (and no json exception)
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::TRACKING_CONTROL))
    {
      break;
    }
    if (!de::fcb::tracking::trackingStatusMessageValid(cmd))
      break;

      const int status= cmd["a"].get<int>();
      const uint8_t tracking_camera_direction= cmd["b"].get<int>();
      const bool ai_priority= cmd["c"].get<bool>();
      const std::string tracking_cam_id =
          (cmd.contains("cam") && cmd["cam"].is_string())
              ? cmd["cam"].get<std::string>() : std::string();

      m_tracking_manager.onStatusChanged(status, tracking_camera_direction, ai_priority, tracking_cam_id);
  } break;

  case TYPE_AndruavMessage_PRECLAND_TARGET: {
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::PRECISION_LANDING))
    {
      break;
    }
    // Every field is validated before use - a malformed message must never
    // reach the FC as a LANDING_TARGET.
    if ((!validateField(cmd, "x", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "x", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "x", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "y", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "y", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "y", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "z", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "z", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "z", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "ax", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "ax", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "ax", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "ay", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "ay", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "ay", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "n", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "n", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "e", Json_de::value_t::number_float)) &&
        (!validateField(cmd, "e", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "e", Json_de::value_t::number_unsigned)))
      break;
    if ((!validateField(cmd, "t", Json_de::value_t::number_integer)) &&
        (!validateField(cmd, "t", Json_de::value_t::number_unsigned)))
      break;
    if (!validateField(cmd, "v", Json_de::value_t::boolean))
      break;

    const int target_num =
        cmd.contains("tn") && cmd["tn"].is_number() ? cmd["tn"].get<int>() : 0;

    m_precland_manager.onPreclandTarget(
        cmd["x"].get<double>(), cmd["y"].get<double>(), cmd["z"].get<double>(),
        cmd["ax"].get<double>(), cmd["ay"].get<double>(), cmd["n"].get<int>(),
        cmd["e"].get<double>(), cmd["t"].get<int64_t>(), cmd["v"].get<bool>(),
        target_num);
  } break;

  case TYPE_AndruavMessage_PRECLAND_STATUS: {
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::PRECISION_LANDING))
    {
      break;
    }
    if (!cmd["a"].is_number_integer())
      break;

    m_precland_manager.onPreclandStatus(cmd["a"].get<int>());
  } break;

  // MV-0024: a GNSS fix (9103) from a source module (phone app, GNSS
  // module) - intermodule only; a GCS can never feed the injection path
  case TYPE_AndruavModule_GNSS_Fix: {
    if (m_is_inter_module == false)
      break;

    gnss::CGnssInjectManager::getInstance().onFixMessage(cmd);
  } break;

  // an incoming 6549 is a request for the injection status: answer it
  case TYPE_AndruavMessage_GNSS_INJECT_STATUS: {
    gnss::CGnssInjectManager::getInstance().sendStatus(std::string());
  } break;
  }
}

void CFCBAndruavMessageParser::onConfigUpdated(const Json_de &cmd) {
  m_fcbMain.applyRuntimeConfig();
}

/**
 * @brief part of parseMessage that is responsible only for
 * parsing remote execute command.
 *
 * @param andruav_message
 */
void CFCBAndruavMessageParser::parseRemoteExecute(Json_de &andruav_message) {
  const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

  if (!validateField(cmd, "C", Json_de::value_t::number_unsigned))
    return;

  uint32_t permission = 0;
  if (validateField(andruav_message, ANDRUAV_PROTOCOL_MESSAGE_PERMISSION,
                    Json_de::value_t::number_unsigned)) {
    permission =
        andruav_message[ANDRUAV_PROTOCOL_MESSAGE_PERMISSION].get<int>();
  }

  bool m_is_system = false;
  if ((validateField(andruav_message, ANDRUAV_PROTOCOL_SENDER,
                     Json_de::value_t::string)) &&
      (andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>().compare(
           ANDRUAV_PROTOCOL_SENDER_COMM_SERVER) == 0)) {
    // permission is not needed if this command sender is the communication
    // server not a remote GCS or Unit.
    m_is_system = true;
  }

  if ((validateField(andruav_message, INTERMODULE_ROUTING_TYPE,
                     Json_de::value_t::string)) &&
      (andruav_message[INTERMODULE_ROUTING_TYPE].get<std::string>().compare(
           CMD_TYPE_INTERMODULE) == 0)) {
    // permission is not needed if this command sender is the communication
    // server not a remote GCS or Unit.
    m_is_inter_module = true;
  }

  const int remoteCommand = cmd["C"].get<int>();
  std::cout << "cmd: " << remoteCommand << std::endl;
  switch (remoteCommand) {

  case TYPE_AndruavMessage_MAVLINK: {
    const int request_type = cmd["Act"].get<int>();
    switch (request_type) {
    case MAVLINK_MSG_ID_HEARTBEAT:
      m_fcb_facade.sendHeartBeat(
          andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>());
      break;
    case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW:
      if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
        break;

      m_fcb_facade.sendServoReadings(
          andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>());
      break;
    }
  } break;

  case TYPE_AndruavMessage_ServoChannel: // OBSOLETE
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    CFCBFacade::getInstance().sendServoReadings(
        andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>());
    break;

  case RemoteCommand_REQUEST_PARA_LIST:
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    CFCBFacade::getInstance().sendParameterList(
        andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>());
    break;

  case TYPE_AndruavMessage_HomeLocation:
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    CFCBFacade::getInstance().sendHomeLocation(
        andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>());
    break;

  case RemoteCommand_MISSION_COUNT:
  case RemoteCommand_MISSION_CURRENT:
    CFCBFacade::getInstance().sendMissionCurrent(std::string());
    break;

  case RemoteCommand_RELOAD_WAY_POINTS_FROM_FCB:
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if (refuseMissionCommandIfNotAllowed(
            m_fcbMain,
            andruav_message,
            cmd,
            remoteCommand))
    {
      break;
    }
    // one mission transfer at a time: a read now would hijack a v2
    // load/check read-back or a running upload
    if (mavlinksdk::CMavlinkWayPointManager::getInstance().getState() !=
        WAYPOINT_STATE_IDLE) {
      CFCBFacade::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_3DR,
          NOTIFICATION_TYPE_WARNING,
          "mission transfer in progress - read waypoints again in a moment");
      // tell the requesting GCS its read did not start so its button recovers
      CFCBFacade::getInstance().sendWayPointsProgress(
          andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>(), "busy",
          0, 0);
      break;
    }
    m_mission_manager.reloadWayPoints();
    break;

  case RemoteCommand_CLEAR_WAY_POINTS:
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if (refuseMissionCommandIfNotAllowed(
            m_fcbMain,
            andruav_message,
            cmd,
            remoteCommand))
    {
      break;
    }
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_WP_CONTROL) !=
                           PERMISSION_ALLOW_GCS_WP_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "CLEAR_WAY_POINTS_FROM_FCB: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    m_mission_manager.clearWayPoints();
    break;

  case RemoteCommand_CLEAR_FENCE_DATA: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    // P4A-12: de_comm's mission supervisor erases fences intermodule at
    // a v2 package load/PREPARE - same bypass as TELEMETRYCTRL
    if ((!m_is_inter_module) && (!m_is_system) &&
        ((permission & PERMISSION_ALLOW_GCS_WP_CONTROL) !=
         PERMISSION_ALLOW_GCS_WP_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "CLEAR_FENCE_DATA: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (refuseUnsupportedCommand(
            m_fcbMain,
            betaflight::CommandCapability::GEOFENCE_CONTROL))
    {
      break;
    }
    std::string fence_name;
    if (cmd.contains("fn") == true) {
      fence_name = cmd["fn"].get<std::string>();
    }
    // clears all geo fence info for this unit and other units.
    geofence::CGeoFenceManager::getInstance().clearGeoFences(fence_name);
  } break;

  case RemoteCommand_SET_START_MISSION_ITEM:
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if (refuseMissionCommandIfNotAllowed(
            m_fcbMain,
            andruav_message,
            cmd,
            remoteCommand))
    {
      break;
    }
    if (!validateField(cmd, "n", Json_de::value_t::number_unsigned))
      return;
    mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(
        cmd["n"].get<int>());
    break;

  case RemoteCommand_CONNECT_FCB:
    break;

  case TYPE_AndruavSystem_LoadTasks:
    CFCBFacade::getInstance().callModule_reloadSavedTasks(
        TYPE_AndruavSystem_LoadTasks);
    break;

  case TYPE_AndruavMessage_GeoFence: {
    std::string fence_name;
    geofence::GEO_FENCE_STRUCT *geo_fence_struct = nullptr;

    // capture a fence of a specific name.
    if (cmd.contains("fn") == true) {
      fence_name = cmd["fn"].get<std::string>();
      geo_fence_struct =
          geofence::CGeoFenceManager::getInstance().getFenceByName(fence_name);
    }

    // if fence name exists, send back info.
    if (geo_fence_struct != nullptr) {
      CFCBFacade::getInstance().sendGeoFenceToTarget(
          andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>(),
          geo_fence_struct);
    } else {
      // send all fences data. as cmd["fn"] is null or ""
      std::vector<geofence::GEO_FENCE_STRUCT *> geo_fence_struct =
          geofence::CGeoFenceManager::getInstance().getFencesOfParty(
              m_fcbMain.getAndruavVehicleInfo().party_id);
      const std::size_t size = geo_fence_struct.size();
      for (int i = 0; i < size; i++) {
        CFCBFacade::getInstance().sendGeoFenceToTarget(
            andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>(),
            geo_fence_struct[i]);
      }
    }
  } break;

  case TYPE_AndruavMessage_GeoFenceAttachStatus: {
    std::string fence_name;
    if (cmd.contains("fn") == true) {
      fence_name = cmd["fn"].get<std::string>();
    }
    CFCBFacade::getInstance().sendGeoFenceAttachedStatusToTarget(
        andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>(),
        fence_name);
  } break;

  case TYPE_AndruavMessage_UDPProxy_Info: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_FULL_CONTROL) !=
                           PERMISSION_ALLOW_GCS_FULL_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "UDPProxy_Info: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    m_fcbMain.sendUdpProxyStatus(
        andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>());
  } break;

  case RemoteCommand_TELEMETRYCTRL: {
    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_inter_module) && (!m_is_system) &&
        ((permission & PERMISSION_ALLOW_GCS_FULL_CONTROL) !=
         PERMISSION_ALLOW_GCS_FULL_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "TELEMETRYCTRL: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (!validateField(cmd, "Act", Json_de::value_t::number_unsigned))
      return;
    const int request_type = cmd["Act"].get<int>();
    int streaming_level = -1;
    switch (request_type) {
    case CONST_TELEMETRY_ADJUST_RATE:
      if (validateField(cmd, "LVL", Json_de::value_t::number_unsigned)) {
        streaming_level = cmd["LVL"].get<int>();
      }
      break;
    case CONST_TELEMETRY_REQUEST_PAUSE:
      m_fcbMain.pauseUDPProxy(true);
      break;
    case CONST_TELEMETRY_REQUEST_RESUME:
      m_fcbMain.pauseUDPProxy(false);
      break;
    default:
      return;
    }
    m_fcbMain.setStreamingLevel(streaming_level);
    if (m_is_inter_module == true) {
      m_fcbMain.sendUdpProxyStatus(std::string(""));
    }
  } break;

  case RemoteCommand_SET_UDPPROXY_CLIENT_PORT: {
    /**
     * @brief Notice that fixed port requires comunication server to accept this
     * request. Communication server can choose to ignore this setting based on
     * it settings in server.config
     *
     */

    if (m_fcbMain.getAndruavVehicleInfo().is_gcs_blocked)
      break;
    if ((!m_is_system) && ((permission & PERMISSION_ALLOW_GCS_FULL_CONTROL) !=
                           PERMISSION_ALLOW_GCS_FULL_CONTROL)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "SET_UDPPROXY_CLIENT_PORT: " << _ERROR_CONSOLE_BOLD_TEXT_
                << "Permission Denied." << _NORMAL_CONSOLE_TEXT_ << std::endl;
      break;
    }
    if (cmd.contains("P") == true) {
      // read client port
      uint32_t udp_proxy_fixed_port = cmd["P"].get<int>();
      if (udp_proxy_fixed_port >= 0xffff)
        break;
      de::CLocalConfigFile &cLocalConfigFile =
          de::CLocalConfigFile::getInstance();
      cLocalConfigFile.addNumericField("udp_proxy_fixed_port",
                                       udp_proxy_fixed_port);
      cLocalConfigFile.apply();
      std::cout << std::endl
                << _ERROR_CONSOLE_BOLD_TEXT_ << "Change UDPProxy Port to "
                << _INFO_CONSOLE_TEXT << udp_proxy_fixed_port << std::endl;
      PLOG(plog::warning)
          << "SET_UDPPROXY_CLIENT_PORT: Change UDPProxy Port to:"
          << udp_proxy_fixed_port;
      m_fcb_facade.sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0,
          ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_WARNING,
          std::string("UDPProxy port update initiated."));
      m_fcbMain.requestChangeUDPProxyClientPort(udp_proxy_fixed_port);
    }
  }
  }
}
