#include "plog/Initializers/RollingFileInitializer.h"
#include <ctime>
#include <cstdio>
#include <iostream>
#include <plog/Log.h>
#include <signal.h>
#include <unistd.h>

#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/de_module.hpp"
#include "./de_common/de_databus/de_facade_base.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"
#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/udpClient.hpp"
#include "./de_common/helpers/colors.hpp"
#include "./de_common/helpers/shutdown_signal.hpp"
#include "./de_common/helpers/getopt_cpp.hpp"
#include "./de_common/helpers/helpers.hpp"
#include "./de_common/helpers/util_rpi.hpp"
#include "./de_common/de_platform/de_sim_gate.hpp"
// NB: de_sim_gate.hpp defines DE_SIM_BUILD=0 when unset, so use #if
// DE_SIM_BUILD for sim-only code, not #ifdef.
#if DE_SIM_BUILD
#include "./de_common/de_sim/de_sim_context.hpp"
#endif
#include "./mission/mission_manager.hpp"
#include "./mission/missions.hpp"
#include "./mission/nav_adapter.hpp"
#include "./swarm/fcb_swarm_follower.hpp"
#include "./swarm/fcb_swarm_manager.hpp"
#include "fcb_andruav_message_parser.hpp"
#include "fcb_facade.hpp"
#include "fcb_main.hpp"
#include "fcb_traffic_optimizer.hpp"
#include "gnss/fcb_gnss_inject.hpp"
#include "tracking/fcb_tracking_manager.hpp"
#include "precland/fcb_precland_manager.hpp"
#include "geo/fcb_geo_projector.hpp"
#include "payload/fcb_gripper.hpp"
#include "fc_io/fcb_fc_io.hpp"
#include "version.h"

#if defined(DE_ARDUPILOT) && defined(DE_BETAFLIGHT)
#error "Only one flight-controller family guard can be defined"
#endif
#if !defined(DE_ARDUPILOT) && !defined(DE_BETAFLIGHT)
#error "One flight-controller family guard is required"
#endif

namespace {
#ifdef DE_BETAFLIGHT
constexpr const char *fc_family_name = "Betaflight";
#else
constexpr const char *fc_family_name = "ArduPilot/PX4";
#endif
} // namespace

using namespace de;

// TODO: CREATE NEW COMMAND TYPE_AndruavMessage_ACTION to collect all Drone
// commands.
#define MESSAGE_FILTER                                                         \
  {                                                                            \
        TYPE_AndruavMessage_RemoteExecute, TYPE_AndruavMessage_FlightControl,  \
        TYPE_AndruavMessage_GeoFence, TYPE_AndruavMessage_ExternalGeoFence,    \
        TYPE_AndruavMessage_Arm, TYPE_AndruavMessage_ChangeAltitude,           \
        TYPE_AndruavMessage_Land, TYPE_AndruavMessage_GuidedPoint,             \
        TYPE_AndruavMessage_CirclePoint, TYPE_AndruavMessage_DoYAW,            \
        TYPE_AndruavMessage_DistinationLocation,                               \
        TYPE_AndruavMessage_ChangeSpeed,                                       \
        TYPE_AndruavMessage_TrackingTarget_ACTION,                             \
        TYPE_AndruavMessage_TrackingTargetLocation,                            \
        TYPE_AndruavMessage_TrackingTarget_STATUS,                             \
        TYPE_AndruavMessage_RemoteControlSettings,                             \
        TYPE_AndruavMessage_SET_HOME_LOCATION,                                 \
        TYPE_AndruavMessage_RemoteControl2,                                    \
        TYPE_AndruavMessage_LightTelemetry, TYPE_AndruavMessage_ServoChannel,  \
        TYPE_AndruavMessage_Sync_EventFire, TYPE_AndruavMessage_MAVLINK,       \
        TYPE_AndruavMessage_RTCM_DATA,                                        \
        TYPE_AndruavMessage_SWARM_MAVLINK, TYPE_AndruavMessage_Make_Swarm,     \
        TYPE_AndruavMessage_FollowHim_Request,                                 \
        TYPE_AndruavMessage_FollowMe_Guided, TYPE_AndruavMessage_UpdateSwarm,  \
        TYPE_AndruavMessage_UDPProxy_Info, TYPE_AndruavSystem_UDPProxy,        \
        TYPE_AndruavMessage_P2P_ACTION, TYPE_AndruavMessage_P2P_STATUS,        \
        TYPE_AndruavMessage_DEPilot_Control,                                   \
        TYPE_AndruavMessage_PRECLAND_TARGET,                                   \
        TYPE_AndruavMessage_PRECLAND_STATUS,                                   \
        TYPE_AndruavMessage_NAV_ADAPTER_ACTION,                              \
        TYPE_AndruavMessage_AI_Recognition_STATUS,                           \
        TYPE_AndruavMessage_AI_OBSERVATIONS,                                 \
        TYPE_AndruavModule_GNSS_Fix,                                         \
        TYPE_AndruavMessage_GNSS_INJECT_STATUS,                              \
        TYPE_AndruavMessage_CONFIG_ACTION, TYPE_AndruavMessage_DUMMY           \
  }

// This is a timestamp used as instance unique number. if changed then
// communicator module knows module has restarted.
std::time_t instance_time_stamp;


// DroneEngage Current PartyID read from communicator
std::string PartyID;
// DroneEngage Current GroupID read from communicator
std::string GroupID;
std::string ModuleID;
std::string ModuleKey;
int AndruavServerConnectionStatus = SOCKET_STATUS_FREASH;

de::comm::CModule &cModule = de::comm::CModule::getInstance();

de::fcb::CFCBMain &cFCBMain = de::fcb::CFCBMain::getInstance();
de::fcb::CFCBAndruavMessageParser &cAndruavResalaParser =
    de::fcb::CFCBAndruavMessageParser::getInstance();
de::fcb::tracking::CTrackingManager &cTracking_manager =
    de::fcb::tracking::CTrackingManager::getInstance();
de::fcb::precland::CPreclandManager &cPrecland_manager =
    de::fcb::precland::CPreclandManager::getInstance();
de::fcb::geo::CGeoProjector &cGeoProjector =
    de::fcb::geo::CGeoProjector::getInstance();

void setupCapabilities();
de::CConfigFile &cConfigFile = CConfigFile::getInstance();
de::CLocalConfigFile &cLocalConfigFile = de::CLocalConfigFile::getInstance();

/**
 * @brief hardware serial number
 *
 */
static std::string hardware_serial;

/**
 * @brief configuraytion file path & name
 *
 */
static std::string configName = "de_mavlink.config.module.json";
static std::string localConfigName = "de_mavlink.local";
// FC link given on the command line (--fcb_type/--fcb_ip/--fcb_port). It is
// layered over fcb_connection_uri from both config files (highest priority),
// so a host that owns the FC link setting (e.g. Andruav on Android) never has
// to write it to disk.
static Json_de cliOverrides = Json_de::object();

void onReceive(const char *message, int len);
void uninit();

/**
 * @brief display version info
 *
 */
void _version(void) {
  std::cout << std::endl
            << _SUCCESS_CONSOLE_BOLD_TEXT_ "Drone-Engage FCB Module ("
            << fc_family_name << ") version "
            << _INFO_CONSOLE_TEXT << version_string << _NORMAL_CONSOLE_TEXT_
            << std::endl;
}

/**
 * @brief display version info
 *
 */
void _versionOnly(void) { std::cout << version_string << std::endl; }

/**
 * @brief display help for -h command argument.
 *
 */
void _usage(void) {
  _version();
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT "Options" << _NORMAL_CONSOLE_TEXT_
            << std::endl;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT
      "\t--serial:          display serial number needed for registration"
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT
      "\t--fcb_type tcp|udp|serial --fcb_ip HOST --fcb_port N   FC link, overrides fcb_connection_uri"
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT "\t                   -s "
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT
      "\t--config:          name and path of configuration file. default "
      "[./de_mavlink.config.module.json]"
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT "\t                   -c ./config.json"
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT
      "\t--bconfig:          name and path of configuration file. default "
      "[./de_mavlink.config.module.local]"
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT "\t                   -b ./config.local"
            << _NORMAL_CONSOLE_TEXT_ << std::ends;
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT "\t--version:         -v"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

/**
 * @brief display hardware serial number.
 *
 */
void _displaySerial(void) {
  _version();
  std::cout << std::endl
            << _INFO_CONSOLE_TEXT "Serial Number: " << _TEXT_BOLD_HIGHTLITED_
            << hardware_serial << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

/**
 * @brief called when connection with ANdruavServer changed.
 *  !NOT CALLED
 * @param status
 */
void _onConnectionStatusChanged(const int status) {
  cFCBMain.OnConnectionStatusChangedWithAndruavServer(status);
}

// called from: void de::comm::CModule::onReceive
void onReceive(const char *message, int len, Json_de jMsg) {

#ifdef DDEBUG
  std::cout << _INFO_CONSOLE_TEXT << "RX MSG: :len " << std::to_string(len)
            << ":" << message << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  try {
    const int messageType = jMsg[ANDRUAV_PROTOCOL_MESSAGE_TYPE].get<int>();

    if (std::strcmp(jMsg[INTERMODULE_ROUTING_TYPE].get<std::string>().c_str(),
                    CMD_TYPE_INTERMODULE) == 0) {
      const Json_de cmd = jMsg[ANDRUAV_PROTOCOL_MESSAGE_CMD];

      if (messageType == TYPE_AndruavModule_ID) {
        cFCBMain.setPartyID(cModule.getPartyId(), cModule.getGroupId());

        // P2-04: announce nav-adapter support to de_comm on every
        // registration ack (also covers a de_comm restart). Mode goes with
        // it - the first tick can race registration and lose the status.
        fcb::mission::CNavAdapter::getInstance().sendHello();
        fcb::mission::CNavAdapter::getInstance().sendModeStatus();

        const int status = cmd["g"].get<int>();
        // TODO: Status Message should be a separate message
        if (AndruavServerConnectionStatus != status) {
          cFCBMain.OnConnectionStatusChangedWithAndruavServer(status);
        }
        AndruavServerConnectionStatus = status;

        return;
      }
    }

    // /*
    // * Handles SWARM MESSAGE
    // * P2P Message SHOULD BE ENCAPSULATED
    // */
    // if (messageType == TYPE_AndruavMessage_SWARM_MAVLINK)
    //     {
    //         const std::string leader_sender =
    //         jMsg[ANDRUAV_PROTOCOL_SENDER].get<std::string>();
    //         de::fcb::swarm::CSwarmFollower& swarm_follower =
    //         de::fcb::swarm::CSwarmFollower::getInstance();
    //         swarm_follower.handle_leader_traffic(leader_sender, message,
    //         len);

    //         return ;
    //     }
    cAndruavResalaParser.parseMessage(jMsg, message, len);

  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
  }
}

void initLogger() {
  const Json_de &jsonConfig = cConfigFile.GetConfigJSON();

  if ((jsonConfig.contains("logger_enabled") == false) ||
      (jsonConfig["logger_enabled"].get<bool>() == false)) {
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "Logging is "
              << _ERROR_CONSOLE_BOLD_TEXT_ << "DISABLED"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return;
  }

  std::string log_filename = "log";
  bool debug_log = false;
  if (jsonConfig.contains("logger_debug")) {
    debug_log = jsonConfig["logger_debug"].get<bool>();
  }

  std::cout << _LOG_CONSOLE_BOLD_TEXT << "Logging is "
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << "ENABLED" << _NORMAL_CONSOLE_TEXT_
            << std::endl;

  auto t = std::time(nullptr);
  auto tm = *std::localtime(&t);
  std::ostringstream log_filename_final;
  log_filename_final << "./logs/log_" << std::put_time(&tm, "%d-%m-%Y_%H-%M-%S")
                     << ".log";
  mkdir("./logs/", 0777);

  std::cout << _LOG_CONSOLE_BOLD_TEXT
            << "Logging to folder: " << _INFO_CONSOLE_TEXT << log_filename
            << _INFO_CONSOLE_BOLD_TEXT << " filename:" << _INFO_CONSOLE_TEXT
            << log_filename_final.str() << _NORMAL_CONSOLE_TEXT_ << std::endl;
  auto log_level = debug_log == true ? plog::debug : plog::info;

  plog::init(log_level, log_filename_final.str().c_str());

  PLOG(plog::info) << "Drone-Engage FCB Module version:" << version_string;
}

void initSerial() {
  helpers::CUtil_Rpi::getInstance().get_cpu_serial(hardware_serial);
  hardware_serial.append(get_linux_machine_id());
}

void initArguments(int argc, char *argv[]) {
  int opt;
  const struct GetOptLong::option options[] = {{"config", true, 0, 'c'},
                                               {"bconfig", true, 0, 'b'},
                                               {"serial", false, 0, 's'},
                                               {"version", false, 0, 'v'},
                                               {"versiononly", false, 0, 'o'},
                                               {"help", false, 0, 'h'},
                                               {"fcb_type", true, 0, 'T'},
                                               {"fcb_ip", true, 0, 'I'},
                                               {"fcb_port", true, 0, 'P'},
                                               {0, false, 0, 0}};
  cliOverrides = Json_de::object();
  // adding ':' means there is extra parameter needed
  GetOptLong gopt(argc, argv, "c:b:svohT:I:P:", options);

  /*
    parse command line options
   */
  while ((opt = gopt.getoption()) != -1) {
    switch (opt) {
    case 'c':
      configName = gopt.optarg;
      break;
    case 'b':
      localConfigName = gopt.optarg;
      break;
    case 'v':
      _version();
      exit(0);
      break;
    case 'o':
      _versionOnly();
      exit(0);
    case 's':
      _displaySerial();
      exit(0);
      break;
    case 'h':
      _usage();
      exit(0);
    case 'T':
      cliOverrides["fcb_connection_uri"]["type"] = std::string(gopt.optarg);
      break;
    case 'I':
      cliOverrides["fcb_connection_uri"]["ip"] = std::string(gopt.optarg);
      break;
    case 'P':
      cliOverrides["fcb_connection_uri"]["port"] = std::stoi(gopt.optarg);
      break;
    default:
      printf("Unknown option '%c'\n", (char)opt);
      exit(1);
    }
  }
}

void initDEModule(int argc, char *argv[]) {
  const Json_de &jsonConfig = cConfigFile.GetConfigJSON();
  CLocalConfigFile &cLocalConfigFile = de::CLocalConfigFile::getInstance();

  cModule.defineModule(MODULE_CLASS_FCB, trim(jsonConfig["module_id"]),
                       cLocalConfigFile.getStringField("module_key"),
                       version_string, Json_de::array(MESSAGE_FILTER));

  cModule.addModuleFeatures(MODULE_FEATURE_SENDING_TELEMETRY);
  cModule.addModuleFeatures(MODULE_FEATURE_RECEIVING_TELEMETRY);
  cModule.setHardware(hardware_serial, ENUM_HARDWARE_TYPE::HARDWARE_TYPE_CPU);

  cModule.setMessageOnReceive(&onReceive);

  // 0 = auto-detect: CModule::init() picks 8192 for localhost, 1472 for remote.
  int udp_chunk_size = 0;

  if (validateField(jsonConfig, "s2s_udp_packet_size",
                    Json_de::value_t::string)) {
    udp_chunk_size =
        std::stoi(jsonConfig["s2s_udp_packet_size"].get<std::string>());
  } else {
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "WARNING:" << _INFO_CONSOLE_TEXT
              << " MISSING FIELD " << _ERROR_CONSOLE_BOLD_TEXT_
              << "s2s_udp_packet_size " << _INFO_CONSOLE_TEXT
              << "is missing in config file. Auto-detect mode is used."
              << _NORMAL_CONSOLE_TEXT_
              << std::endl;
  }

  bool use_unix_socket = false;
  if (validateField(jsonConfig, "use_unix_socket",
                    Json_de::value_t::boolean)) {
    use_unix_socket = jsonConfig["use_unix_socket"].get<bool>();
  }

  // Optional base dir for the unix-socket module bus (GL-0057). Empty =
  // DE_UNIX_SOCKET_DIR env, else /run/de_comm -> /tmp/de_comm.
  std::string unix_socket_dir;
  if (validateField(jsonConfig, "unix_socket_dir",
                    Json_de::value_t::string)) {
    unix_socket_dir = jsonConfig["unix_socket_dir"].get<std::string>();
  }

  cTracking_manager.init();
  cPrecland_manager.init();

  // P3-07: geo-referenced AI detections (config "geo_projection")
  {
    const Json_de geo_cfg =
        jsonConfig.contains("geo_projection") ? jsonConfig["geo_projection"]
                                              : Json_de::object();
    cGeoProjector.init(geo_cfg);
  }

  // P3-05: "payload" via the FC gripper (config "payload_provider")
  de::fcb::payload::CGripperProvider::getInstance().init(jsonConfig);

  // GNSS injection: the gnss_source block picks none|bus|serial (MV-0027)
  de::fcb::gnss::CGnssInjectManager::getInstance().init(jsonConfig);

  // B9: "fc_io" - FC relays/servos/RC-channel inputs (config "fc_io_pins")
  de::fcb::fcio::CFCIOProvider::getInstance().init(
      jsonConfig,
      [](const mavlink_command_long_t &command) {
        mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();
        if (!vehicle.isFCBConnected()) return;

        mavlink_command_long_t target_command = command;
        target_command.target_system    = vehicle.getSysId();
        target_command.target_component = vehicle.getCompId();

        mavlink_message_t mavlink_message;
        mavlink_msg_command_long_encode(
            (uint8_t)vehicle.getSysId(), (uint8_t)MAV_COMP_ID_ONBOARD_COMPUTER,
            &mavlink_message, &target_command);
        mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);
      },
      [](const std::string &ns, const std::string &name,
         const Json_de &payload) {
        de::fcb::CFCBFacade::getInstance().fireEvent(ns, name, payload);
      });

  setupCapabilities();

  // UDP Server
  cModule.init(
      jsonConfig["s2s_udp_target_ip"].get<std::string>().c_str(),
      std::stoi(jsonConfig["s2s_udp_target_port"].get<std::string>().c_str()),
      jsonConfig["s2s_udp_listening_ip"].get<std::string>().c_str(),
      std::stoi(
          jsonConfig["s2s_udp_listening_port"].get<std::string>().c_str()),
      udp_chunk_size,
      use_unix_socket,
      unix_socket_dir);
}

/**
 * Phase-3 adverts. setCapabilities() replaces the module's whole advert list
 * and onInvoke() its single handler, so every de_mavlink namespace is
 * registered here in one call and invokes are routed by ns.
 */
void setupCapabilities() {
  de::fcb::payload::CGripperProvider &gripper =
      de::fcb::payload::CGripperProvider::getInstance();
  de::fcb::fcio::CFCIOProvider &fc_io =
      de::fcb::fcio::CFCIOProvider::getInstance();
  de::fcb::swarm::CSwarmManager &swarm_manager =
      de::fcb::swarm::CSwarmManager::getInstance();

  std::vector<std::string> adverts = {cGeoProjector.buildAdvert().dump()};
  if (gripper.isEnabled()) {
    adverts.push_back(gripper.buildAdvert(std::string(version_string)).dump());
  }
  if (fc_io.isEnabled()) {
    adverts.push_back(fc_io.buildAdvert(std::string(version_string)).dump());
  }
  // MV-0028: "swarm" - replaces the de_comm bridge stub on this unit
  adverts.push_back(
      de::fcb::swarm::swarmBuildAdvert(std::string(version_string)).dump());

  de::fcb::CFCBFacade &facade = de::fcb::CFCBFacade::getInstance();
  if (!facade.setCapabilities(adverts)) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "capability adverts rejected"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  facade.onInvoke([&gripper, &fc_io, &swarm_manager](const std::string &id, const std::string &ns,
                             const std::string &act, const Json_de &params,
                             std::string &err) -> Json_de {
    if (ns == de::geo::GEO_CAP_NS)
      return cGeoProjector.onCapabilityInvoke(id, ns, act, params, err);
    if (ns == de::fcb::payload::PAYLOAD_CAP_NS && gripper.isEnabled())
      return gripper.onCapabilityInvoke(act, params, err);
    if (ns == de::fcb::fcio::FCIO_CAP_NS && fc_io.isEnabled())
      return fc_io.onCapabilityInvoke(act, params, err);
    if (ns == de::fcb::swarm::SWARM_CAP_NS)
      return swarm_manager.onCapabilityInvoke(act, params, err);
    err = "unknown namespace " + ns;
    return Json_de::object();
  });

  cGeoProjector.onAdvertised();
  if (gripper.isEnabled()) gripper.onAdvertised();
  swarm_manager.onAdvertised();
}

/**
 * initialize components
 **/
void init(int argc, char *argv[]) {
  instance_time_stamp = std::time(nullptr);

  // initialize serial
  initSerial();

  initArguments(argc, argv);

#ifndef DE_ANDROID
  de::shutdown::installHandlers();
#endif

  // Reading Configuration
  std::cout << std::endl
            << _SUCCESS_CONSOLE_BOLD_TEXT_ << "=================== "
            << "STARTING PLUGIN ===================" << _NORMAL_CONSOLE_TEXT_
            << std::endl;
  _version();

  std::cout << _LOG_CONSOLE_BOLD_TEXT
            << std::asctime(std::localtime(&instance_time_stamp))
            << instance_time_stamp << _INFO_CONSOLE_BOLD_TEXT
            << " seconds since the Epoch" << std::endl;

  cConfigFile.initConfigFile(configName.c_str());
  cLocalConfigFile.InitConfigFile(localConfigName.c_str());

  // Apply device-specific overrides from the gitignored *.local file on top
  // of the published config, in memory only. The published file stays clean.
  // Command-line FC link settings win over both files; merging them into the
  // override set keeps them applied across config reloads.
  Json_de overrides = cLocalConfigFile.GetConfigJSON();
  if (!overrides.is_object()) overrides = Json_de::object();
  for (auto it = cliOverrides.begin(); it != cliOverrides.end(); ++it) {
    if (overrides.contains(it.key()) && overrides[it.key()].is_object() && it.value().is_object())
      overrides[it.key()].update(it.value());
    else
      overrides[it.key()] = it.value();
  }
  cConfigFile.applyLocalOverrides(overrides);

  const Json_de &jsonConfig = cConfigFile.GetConfigJSON();

  // GL-0200: stop here when the build mode and the sim block disagree -
  // a production de_ardupilot must not run with sim.enabled true, and a
  // sim de_mavlink_sim must not run without it.
  de::sim::verifyStartup(jsonConfig);

#if DE_SIM_BUILD
    // GL-0200: the one place that loads the "sim" block - every other
    // component asks de::sim::context() for seed/unit/feed/truth_path
    de::sim::context().load(jsonConfig);
#endif

  // Retrieve or Create unique ModuleKey
  ModuleKey = cLocalConfigFile.getStringField("module_key");
  if (ModuleKey == "") {

    ModuleKey = std::to_string(get_time_usec());
    cLocalConfigFile.addStringField("module_key", ModuleKey.c_str());
    cLocalConfigFile.apply();
  }



  initLogger();

  cFCBMain.init();

  // should be last
  initDEModule(argc, argv);

  // de_mavlink is a MAVLink bridge with moderate memory use; tighten the
  // generic 500MB/20MB-h defaults so a real leak trips WARNING/CRITICAL.
  de::comm::CFacade_Base::getInstance().configureMemoryStatus(300, 15);
}

void uninit() {

#ifdef DEBUG
  std::cout << __FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: Unint" << _NORMAL_CONSOLE_TEXT_
            << std::endl;
#endif

  // Stop the databus first: senders blocked in sendMSG (e.g. the scheduler
  // thread holding locks, or the sender-ID thread in its ENOENT backoff)
  // return immediately once the client is stopped. Doing this before the
  // scheduler join avoids a long shutdown convoy.
  cModule.uninit();

#ifdef DEBUG
  std::cout << __FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: Unint" << _NORMAL_CONSOLE_TEXT_
            << std::endl;
#endif

  cFCBMain.uninit();

#ifdef DEBUG
  std::cout << __FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "
            << _LOG_CONSOLE_TEXT << "DEBUG: Unint_after Stop"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  // end program here
#ifdef DE_ANDROID
  std::cout.flush();
  std::cerr.flush();
  std::clog.flush();
  fflush(stdout);
  fflush(stderr);
  _exit(0);
#else
  exit(0);
#endif
}


#if !DE_SIM_BUILD
// The production marker exists in a production build only. In a sim
// build this file still provides moduleMain(); main_sim.cpp holds
// main() and its own DE_EXPECT_SIM(true).
DE_EXPECT_SIM(false);
#endif

#ifdef DE_ANDROID
extern "C" __attribute__((visibility("default"))) void de_module_request_stop(void)
{
  de::shutdown::request();
}

extern "C" __attribute__((visibility("default"))) int de_module_main(int argc,
                                                                    char *argv[])
#else
int moduleMain(int argc, char *argv[])
#endif
{
#ifdef DDEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << " ========================== D-DEBUG ENABLED "
               "=========================="
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  init(argc, argv);

  de::shutdown::waitForRequest();

  uninit();
}

#if !DE_SIM_BUILD && !defined(DE_ANDROID)
// GL-0200: main() lives here in the production build; the sim build's
// main() is in main_sim.cpp - both reach this file's moduleMain().
int main(int argc, char *argv[])
{
  return moduleMain(argc, argv);
}
#endif