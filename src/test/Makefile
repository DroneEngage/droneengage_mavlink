# Makefile for Advanced PID Controller Test

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -g
INCLUDES = -I.. -I../de_pilot
SRCDIR = ..
TESTDIR = .

# Source files
PID_SOURCES = $(SRCDIR)/de_pilot/advanced_pid_controller.cpp
TEST_SOURCES = test_advanced_pid_controller_standalone.cpp
INTEGRAL_TEST_SOURCES = test_integral_increment.cpp
DETAILED_TEST_SOURCES = test_integral_detailed.cpp
NAV_ADAPTER_LOGIC_TEST_SOURCES = test_nav_adapter_logic.cpp
GEO_PROJECTION_TEST_SOURCES = test_geo_projection.cpp
PRECLAND_GATE_TEST_SOURCES = test_precland_gate_logic.cpp
COMMAND_ACK_TEST_SOURCES = test_command_ack.cpp
RTCM_FRAGMENTER_TEST_SOURCES = test_rtcm_fragmenter.cpp

# Object files
PID_OBJECTS = advanced_pid_controller.o
TEST_OBJECTS = test_advanced_pid_controller_standalone.o
INTEGRAL_TEST_OBJECTS = test_integral_increment.o
DETAILED_TEST_OBJECTS = test_integral_detailed.o
NAV_ADAPTER_LOGIC_TEST_OBJECTS = test_nav_adapter_logic.o
GEO_PROJECTION_TEST_OBJECTS = test_geo_projection.o
PRECLAND_GATE_TEST_OBJECTS = test_precland_gate_logic.o

# Target executables
TARGET = test_advanced_pid_controller_standalone
INTEGRAL_TARGET = test_integral_increment
DETAILED_TARGET = test_integral_detailed
NAV_ADAPTER_LOGIC_TARGET = test_nav_adapter_logic
GEO_PROJECTION_TARGET = test_geo_projection
PRECLAND_GATE_TARGET = test_precland_gate_logic
PAYLOAD_GRIPPER_TARGET = test_payload_gripper
MISSION_MSG_FILTER_TARGET = test_mission_msg_filter
COMMAND_ACK_TARGET = test_command_ack
RTCM_FRAGMENTER_TARGET = test_rtcm_fragmenter
UDP_PROXY_TOKEN_TARGET = test_udp_proxy_token
FCIO_TARGET = test_fc_io
PROXY_SIGNING_TARGET = test_udp_proxy_signing
FC_SIGNING_TARGET = test_fc_signing
GNSS_INPUT_TARGET = test_gnss_input
GNSS_NMEA_TARGET = test_gnss_nmea
NTRIP_CLIENT_TARGET = test_ntrip_client
SWARM_CAPS_TARGET = test_swarm_caps
FCB_STATE_LOGIC_TARGET = test_fcb_state_logic
TRACKING_SAFETY_TARGET = test_tracking_safety_logic
TRACKING_GEOMETRY_TARGET = test_tracking_geometry
TRACKING_CAMERA_TARGET = test_tracking_camera
DEPILOT_CMD_LOGIC_TARGET = test_depilot_command_logic
STICK_MAPPING_TARGET = test_stick_mapping
DEPILOT_VEHICLE_GATE_TARGET = test_depilot_vehicle_gate
TRACKING_INPUT_TARGET = test_tracking_input_logic
CAMERA_REGISTRY_LOAD_TARGET = test_camera_registry_load
TRACKING_REGISTRY_RACE_TARGET = test_tracking_registry_race
TRACKING_RUN_STATE_RACE_TARGET = test_tracking_run_state_race
TRACKING_DOWN_LOGIC_TARGET = test_tracking_down_logic
TRACKING_FRONT_LOGIC_TARGET = test_tracking_front_logic
TRACKING_UP_LOGIC_TARGET = test_tracking_up_logic
VEHICLE_TYPE_MAPPING_TARGET = test_vehicle_type_mapping
DEPILOT_MANAGER_LOGIC_TARGET = test_depilot_manager_logic
DEPILOT_HOLD_POLICY_TARGET = test_depilot_hold_policy
DEPILOT_FC_ADAPTER_TARGET = test_depilot_fc_adapter
BETAFLIGHT_MODE_TRANSLATION_TARGET = test_betaflight_mode_translation
BETAFLIGHT_CAPABILITIES_TARGET = test_betaflight_capabilities
BETAFLIGHT_MSP_TARGET = test_betaflight_msp
BETAFLIGHT_TIME_TARGET = test_betaflight_time
BETAFLIGHT_TELEMETRY_TARGET = test_betaflight_telemetry
BETAFLIGHT_CONTROL_TARGET = test_betaflight_control
BETAFLIGHT_ALTITUDE_TARGET = test_betaflight_altitude
BETAFLIGHT_DEPILOT_COMMAND_PATH_TARGET = test_betaflight_depilot_command_path
BETAFLIGHT_HEIGHT_HOLD_TARGET = test_betaflight_height_hold
MAVLINK_SDK_TEST_SOURCES = $(wildcard ../../mavlink_sdk/src/*.cpp) $(wildcard ../../mavlink_sdk/src/tlog/*.cpp)

# MV-0069: run the controller-independent suite and each controller-family
# suite separately. The list is conservative: a test enters a family list only
# when it checks that family's mode or control conversion. Later Betaflight
# tests join BETAFLIGHT_TEST_TARGETS beside the build-input inspection.
COMMON_TEST_TARGETS = \
	$(TARGET) \
	$(FCIO_TARGET) \
	$(SWARM_CAPS_TARGET) \
	$(TRACKING_SAFETY_TARGET) \
	$(TRACKING_GEOMETRY_TARGET) \
	$(TRACKING_CAMERA_TARGET) \
	$(DEPILOT_CMD_LOGIC_TARGET) \
	$(DEPILOT_VEHICLE_GATE_TARGET) \
	$(TRACKING_INPUT_TARGET) \
	$(VEHICLE_TYPE_MAPPING_TARGET) \
	$(CAMERA_REGISTRY_LOAD_TARGET) \
	$(TRACKING_REGISTRY_RACE_TARGET) \
	$(TRACKING_RUN_STATE_RACE_TARGET) \
	$(TRACKING_DOWN_LOGIC_TARGET) \
	$(TRACKING_FRONT_LOGIC_TARGET) \
	$(TRACKING_UP_LOGIC_TARGET) \
	$(DEPILOT_MANAGER_LOGIC_TARGET)

ARDUPILOT_TEST_TARGETS = \
	$(STICK_MAPPING_TARGET) \
	$(DEPILOT_HOLD_POLICY_TARGET) \
	$(DEPILOT_FC_ADAPTER_TARGET)

BETAFLIGHT_TEST_TARGETS = \
	$(BETAFLIGHT_MODE_TRANSLATION_TARGET) \
	$(BETAFLIGHT_CAPABILITIES_TARGET) \
	$(BETAFLIGHT_MSP_TARGET) \
	$(BETAFLIGHT_TIME_TARGET) \
	$(BETAFLIGHT_TELEMETRY_TARGET) \
	$(BETAFLIGHT_CONTROL_TARGET) \
	$(BETAFLIGHT_ALTITUDE_TARGET) \
	$(BETAFLIGHT_DEPILOT_COMMAND_PATH_TARGET) \
	$(BETAFLIGHT_HEIGHT_HOLD_TARGET)

BUILD_DIR ?= ../../build
REQUIRE_BETAFLIGHT ?= 0

.PHONY: all clean test test-common test-ardupilot test-betaflight test-families check-build-inputs run integral detailed nav-adapter-logic precland-gate rtcm-fragmenter betaflight-mode-translation betaflight-capabilities betaflight-msp betaflight-time betaflight-telemetry betaflight-control betaflight-altitude betaflight-depilot-command-path betaflight-height-hold

all: $(TARGET)

integral: $(INTEGRAL_TARGET)

detailed: $(DETAILED_TARGET)




nav-adapter-logic: $(NAV_ADAPTER_LOGIC_TARGET)

geo-projection: $(GEO_PROJECTION_TARGET)

# pure LANDING_TARGET gate decision (fcb_precland_gate_logic.hpp, PL-06)
precland-gate: $(PRECLAND_GATE_TARGET)

# FC gripper provider: ack waiter + payload advert (links de_common cap_schema)
payload-gripper: $(PAYLOAD_GRIPPER_TARGET)

$(PAYLOAD_GRIPPER_TARGET): test_payload_gripper.cpp ../payload/ack_waiter.hpp ../payload/gripper_advert.hpp ../de_common/de_databus/cap_schema.cpp
	$(CXX) $(CXXFLAGS) -o $@ test_payload_gripper.cpp ../de_common/de_databus/cap_schema.cpp -lpthread

# header-only check of the waypoint manager's reply filter (needs MAVLink headers)
mission-msg-filter: $(MISSION_MSG_FILTER_TARGET)

$(MISSION_MSG_FILTER_TARGET): test_mission_msg_filter.cpp ../../mavlink_sdk/src/mavlink_waypoint_manager.h
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_mission_msg_filter.cpp

# COMMAND_ACK routing: IN_PROGRESS is not terminal (TASK-11 / MV-0012)
command-ack: $(COMMAND_ACK_TARGET)

$(COMMAND_ACK_TARGET): test_command_ack.cpp ../../mavlink_sdk/src/mavlink_command_ack_route.h ../payload/ack_waiter.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_command_ack.cpp -lpthread

# DE-0200: pure vehicle-state replay helpers (fcb_state_logic.hpp), header-only
fcb-state-logic: $(FCB_STATE_LOGIC_TARGET)

$(FCB_STATE_LOGIC_TARGET): test_fcb_state_logic.cpp ../fcb_state_logic.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_fcb_state_logic.cpp

# GL-0404 A2-A4 (MV-0030): pure tracking safety decisions
# (de_pilot/fcb_de_pilot_tracking_logic.hpp), header-only
tracking-safety: $(TRACKING_SAFETY_TARGET)

$(TRACKING_SAFETY_TARGET): test_tracking_safety_logic.cpp ../de_pilot/fcb_de_pilot_tracking_logic.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_safety_logic.cpp

# MV-0032: image offset -> level-frame bearing
# (tracking/fcb_tracking_geometry.hpp), header-only
tracking-geometry: $(TRACKING_GEOMETRY_TARGET)

$(TRACKING_GEOMETRY_TARGET): test_tracking_geometry.cpp ../tracking/fcb_tracking_geometry.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_geometry.cpp

# MV-0033: cam_id -> registry mount/intrinsics or direction preset,
# plus the `box` parse and wire-delta inversion (tracking/fcb_tracking_camera.hpp), header-only
tracking-camera: $(TRACKING_CAMERA_TARGET)

$(TRACKING_CAMERA_TARGET): test_tracking_camera.cpp ../tracking/fcb_tracking_camera.hpp ../tracking/fcb_tracking_geometry.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_camera.cpp

# GL-0404 B7/B10-B13 (MV-0041): pure altitude/yaw command decisions
# (de_pilot/fcb_de_pilot_altitude_logic.hpp + fcb_de_pilot_yaw_logic.hpp), header-only
depilot-command-logic: $(DEPILOT_CMD_LOGIC_TARGET)

$(DEPILOT_CMD_LOGIC_TARGET): test_depilot_command_logic.cpp ../de_pilot/fcb_de_pilot_altitude_logic.hpp ../de_pilot/fcb_de_pilot_yaw_logic.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_depilot_command_logic.cpp

# GL-0404 C15-C17 (MV-0042): bus-free ALT_HOLD stick mapping + measured
# PID dt (de_pilot/fcb_de_pilot_stick_mapping.hpp, links the PID cpp)
stick-mapping: $(STICK_MAPPING_TARGET)

$(STICK_MAPPING_TARGET): test_stick_mapping.cpp ../de_pilot/fcb_de_pilot_stick_mapping.hpp ../de_pilot/fcb_de_pilot_stick_params.hpp $(PID_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_stick_mapping.cpp $(PID_OBJECTS)

# MV-0039: pure vehicle gate + per-family operation set
# (de_pilot/fcb_de_pilot_vehicle_logic.hpp); links fcb_modes.cpp only
# for the real MAV_TYPE -> vehicle_type mapping (hexacopter check)
depilot-vehicle-gate: $(DEPILOT_VEHICLE_GATE_TARGET)

$(DEPILOT_VEHICLE_GATE_TARGET): test_depilot_vehicle_gate.cpp ../de_pilot/fcb_de_pilot_vehicle_logic.hpp ../de_pilot/fcb_de_pilot_hold_logic.hpp ../fcb_modes.cpp ../fcb_modes.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_depilot_vehicle_gate.cpp ../fcb_modes.cpp

# GL-0404 B5/B6/B8/B9 (MV-0040): pure manager state, shutdown ordering,
# queued-operation parameter dispatch and yaw completion gates, header-only
depilot-manager-logic: $(DEPILOT_MANAGER_LOGIC_TARGET)

$(DEPILOT_MANAGER_LOGIC_TARGET): test_depilot_manager_logic.cpp ../de_pilot/fcb_de_pilot_manager_logic.hpp ../de_pilot/fcb_de_pilot_yaw_logic.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_depilot_manager_logic.cpp

# MV-0031: pure tracking input decisions - 1043/1044 field validation,
# stop keeps camera direction, vehicle -> tracker logic selection
# (tracking/fcb_tracking_input_logic.hpp); links fcb_modes.cpp only
# for the real MAV_TYPE -> vehicle_type mapping (hexa/octo check)
tracking-input: $(TRACKING_INPUT_TARGET)

$(TRACKING_INPUT_TARGET): test_tracking_input_logic.cpp ../tracking/fcb_tracking_input_logic.hpp ../de_pilot/fcb_de_pilot_vehicle_logic.hpp ../fcb_modes.cpp ../fcb_modes.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_tracking_input_logic.cpp ../fcb_modes.cpp

$(VEHICLE_TYPE_MAPPING_TARGET): test_vehicle_type_mapping.cpp ../de_pilot/fcb_de_pilot_vehicle_logic.hpp ../tracking/fcb_tracking_input_logic.hpp ../fcb_modes.cpp ../fcb_modes.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_vehicle_type_mapping.cpp ../fcb_modes.cpp


# MV-0070: adapter contract + test-double injection. The source scan in the
# test proves the common DE-Pilot operations do not call MAVLink directly.
depilot-fc-adapter: $(DEPILOT_FC_ADAPTER_TARGET)

$(DEPILOT_FC_ADAPTER_TARGET): test_depilot_fc_adapter.cpp ../de_pilot/fcb_de_pilot_fc_adapter.cpp ../de_pilot/fcb_de_pilot_fc_adapter.hpp ../de_pilot/fcb_de_pilot_fc_adapter_logic.hpp ../de_pilot/fcb_de_pilot_stick_mapping.hpp ../de_pilot/fcb_de_pilot_hold_logic.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_depilot_fc_adapter.cpp ../de_pilot/fcb_de_pilot_fc_adapter.cpp

# MV-0071: Betaflight mode translation is exact and bounded. Links
# fcb_modes.cpp so the same regressions protect the ArduPilot/PX4 mappings.
betaflight-mode-translation: $(BETAFLIGHT_MODE_TRANSLATION_TARGET)

$(BETAFLIGHT_MODE_TRANSLATION_TARGET): test_betaflight_mode_translation.cpp ../betaflight/betaflight_capabilities.hpp ../fcb_modes.cpp ../fcb_modes.hpp ../defines.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_betaflight_mode_translation.cpp ../fcb_modes.cpp

# MV-0071: command capability matrix, mission restriction and
# acknowledgement/readback mode-command tracking.
betaflight-capabilities: $(BETAFLIGHT_CAPABILITIES_TARGET)

$(BETAFLIGHT_CAPABILITIES_TARGET): test_betaflight_capabilities.cpp ../betaflight/betaflight_capabilities.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_betaflight_capabilities.cpp

$(DEPILOT_HOLD_POLICY_TARGET): test_depilot_hold_policy.cpp ../de_pilot/fcb_de_pilot_hold_logic.hpp ../fcb_modes.cpp ../fcb_modes.hpp ../defines.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_depilot_hold_policy.cpp ../fcb_modes.cpp

# MV-0072: MSP v1 framing plus serial/TCP link, timeout, reconnect,
# state clearing and the control-write deadline. Uses a pseudo-terminal
# and loopback TCP fixture; no flight-controller hardware is necessary.
betaflight-msp: $(BETAFLIGHT_MSP_TARGET)

$(BETAFLIGHT_MSP_TARGET): test_betaflight_msp.cpp ../betaflight/fcb_betaflight_msp.cpp ../betaflight/fcb_betaflight_msp.hpp ../betaflight/fcb_betaflight_msp_link.cpp ../betaflight/fcb_betaflight_msp_link.hpp ../betaflight/fcb_betaflight_telemetry.cpp ../betaflight/fcb_betaflight_telemetry.hpp
	$(CXX) $(CXXFLAGS) -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" $(INCLUDES) -o $@ test_betaflight_msp.cpp ../betaflight/fcb_betaflight_msp.cpp ../betaflight/fcb_betaflight_msp_link.cpp ../betaflight/fcb_betaflight_telemetry.cpp -lpthread

# MV-0073: version-gated GLOBAL_POSITION_INT time correction. The fixtures
# compare one MAVLink byte stream as reconstructed by UART and TCP.
betaflight-time: $(BETAFLIGHT_TIME_TARGET)

$(BETAFLIGHT_TIME_TARGET): test_betaflight_time.cpp ../betaflight/fcb_betaflight_time.hpp ../betaflight/betaflight_capabilities.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_betaflight_time.cpp -lpthread

# MV-0074: stock MSP telemetry units, angular-rate conversion, altitude
# validity, stale/recovered feedback and the Betaflight DE-Pilot adapter.
betaflight-telemetry: $(BETAFLIGHT_TELEMETRY_TARGET)

$(BETAFLIGHT_TELEMETRY_TARGET): test_betaflight_telemetry.cpp ../betaflight/fcb_betaflight_msp.cpp ../betaflight/fcb_betaflight_msp.hpp ../betaflight/fcb_betaflight_msp_link.cpp ../betaflight/fcb_betaflight_msp_link.hpp ../betaflight/fcb_betaflight_telemetry.cpp ../betaflight/fcb_betaflight_telemetry.hpp ../betaflight/fcb_betaflight_control.cpp ../betaflight/fcb_betaflight_control.hpp ../betaflight/fcb_betaflight_altitude.cpp ../betaflight/fcb_betaflight_altitude.hpp ../de_pilot/fcb_de_pilot_bf_adapter.cpp ../de_pilot/fcb_de_pilot_bf_adapter.hpp ../de_common/de_databus/configFile.cpp ../de_common/helpers/helpers.cpp $(MAVLINK_SDK_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -DDE_BETAFLIGHT -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" -I../../mavlink_sdk/src -I../../c_library_v2 $(INCLUDES) -o $@ test_betaflight_telemetry.cpp ../betaflight/fcb_betaflight_msp.cpp ../betaflight/fcb_betaflight_msp_link.cpp ../betaflight/fcb_betaflight_telemetry.cpp ../betaflight/fcb_betaflight_control.cpp ../betaflight/fcb_betaflight_altitude.cpp ../de_pilot/fcb_de_pilot_bf_adapter.cpp ../de_common/de_databus/configFile.cpp ../de_common/helpers/helpers.cpp $(MAVLINK_SDK_TEST_SOURCES) -lpthread -lssl -lcrypto

# MV-0075: stock MSP ANGLE rates/channel conversion, AUX and readback
# policy, receiver/link-loss latching and the production-source boundary.
betaflight-control: $(BETAFLIGHT_CONTROL_TARGET)

$(BETAFLIGHT_CONTROL_TARGET): test_betaflight_control.cpp ../betaflight/fcb_betaflight_control.cpp ../betaflight/fcb_betaflight_control.hpp
	$(CXX) $(CXXFLAGS) -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" $(INCLUDES) -o $@ test_betaflight_control.cpp ../betaflight/fcb_betaflight_control.cpp

# MV-0076: climb/hold/descent conversion, irregular measured periods,
# output limits, integral recovery, invalid-feedback freeze, loop reset and
# ArduPilot separation.
betaflight-altitude: $(BETAFLIGHT_ALTITUDE_TARGET)

$(BETAFLIGHT_ALTITUDE_TARGET): test_betaflight_altitude.cpp ../betaflight/fcb_betaflight_altitude.cpp ../betaflight/fcb_betaflight_altitude.hpp ../betaflight/fcb_betaflight_control.cpp ../betaflight/fcb_betaflight_control.hpp
	$(CXX) $(CXXFLAGS) -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" $(INCLUDES) -o $@ test_betaflight_altitude.cpp ../betaflight/fcb_betaflight_altitude.cpp ../betaflight/fcb_betaflight_control.cpp

# MV-0079: a zero climb demand holds the reached height on Betaflight
betaflight-height-hold: $(BETAFLIGHT_HEIGHT_HOLD_TARGET)

$(BETAFLIGHT_HEIGHT_HOLD_TARGET): test_betaflight_height_hold.cpp ../de_pilot/fcb_de_pilot_bf_height_hold.hpp ../betaflight/fcb_betaflight_altitude.cpp ../betaflight/fcb_betaflight_altitude.hpp ../betaflight/fcb_betaflight_control.cpp ../betaflight/fcb_betaflight_control.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_betaflight_height_hold.cpp ../betaflight/fcb_betaflight_altitude.cpp ../betaflight/fcb_betaflight_control.cpp

# MV-0078: ChangeAltitude and DoYAW validation/de-pilot/refusal order. The
# test compiles the parser translation unit with section garbage collection
# so it exercises the production helper without linking the module runtime.
betaflight-depilot-command-path: $(BETAFLIGHT_DEPILOT_COMMAND_PATH_TARGET)

$(BETAFLIGHT_DEPILOT_COMMAND_PATH_TARGET): test_betaflight_depilot_command_path.cpp ../fcb_andruav_message_parser.cpp ../de_common/helpers/helpers.cpp
	$(CXX) $(CXXFLAGS) -ffunction-sections -fdata-sections -Wno-address-of-packed-member -DDE_BETAFLIGHT -DDE_TEST_SOURCE_ROOT=\"$(abspath ../..)\" -I../../mavlink_sdk/src -I../../c_library_v2 -I../../3rdparty $(INCLUDES) -o $@ test_betaflight_depilot_command_path.cpp ../de_common/helpers/helpers.cpp -Wl,--gc-sections -lpthread

# MV-0051: registry load skips an entry whose values carry the wrong
# JSON type instead of letting the type_error escape
# (de_common de_libs/camera_registry.hpp), header-only
camera-registry-load: $(CAMERA_REGISTRY_LOAD_TARGET)

$(CAMERA_REGISTRY_LOAD_TARGET): test_camera_registry_load.cpp ../de_common/de_libs/camera_registry.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_camera_registry_load.cpp

# MV-0052: mutex-guarded tracking camera store - the scheduler-thread
# config reload and the bus-thread camera resolve share the registry,
# the direction and the active key
# (tracking/fcb_tracking_camera_store.hpp), header-only; -lpthread for
# the reload-vs-resolve stress run
tracking-registry-race: $(TRACKING_REGISTRY_RACE_TARGET)

$(TRACKING_REGISTRY_RACE_TARGET): test_tracking_registry_race.cpp ../tracking/fcb_tracking_camera_store.hpp ../tracking/fcb_tracking_camera.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_registry_race.cpp -lpthread

tracking-run-state-race: $(TRACKING_RUN_STATE_RACE_TARGET)

$(TRACKING_RUN_STATE_RACE_TARGET): test_tracking_run_state_race.cpp ../tracking/fcb_tracking_run_state.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_run_state_race.cpp -lpthread

# MV-0035: down-camera behaviour - bearing + altitude -> velocity
# demand -> lean angles -> neutral sticks on loss
# (tracking/fcb_tracking_down_logic.hpp), header-only
tracking-down-logic: $(TRACKING_DOWN_LOGIC_TARGET)

$(TRACKING_DOWN_LOGIC_TARGET): test_tracking_down_logic.cpp ../tracking/fcb_tracking_down_logic.hpp ../tracking/fcb_tracking_geometry.hpp ../de_pilot/fcb_de_pilot_stick_mapping.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_down_logic.cpp

# MV-0036: front-camera behaviour - bearing steers yaw + climb, box
# ratio drives the range loop under KEEP / FLY_TO / FLY_AWAY aims,
# LOST neutral gate
# (tracking/fcb_tracking_front_logic.hpp), header-only
tracking-front-logic: $(TRACKING_FRONT_LOGIC_TARGET)

$(TRACKING_FRONT_LOGIC_TARGET): test_tracking_front_logic.cpp ../tracking/fcb_tracking_front_logic.hpp ../tracking/fcb_tracking_geometry.hpp ../de_pilot/fcb_de_pilot_stick_mapping.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_front_logic.cpp

# MV-0037: up-camera behaviour - the mirrored up bearing feeds the
# down horizontal controller with the same roll/pitch signs; the box
# ratio drives the vertical KEEP / FLY_TO / FLY_AWAY aim machine,
# LOST neutral gate
# (tracking/fcb_tracking_up_logic.hpp), header-only
tracking-up-logic: $(TRACKING_UP_LOGIC_TARGET)

$(TRACKING_UP_LOGIC_TARGET): test_tracking_up_logic.cpp ../tracking/fcb_tracking_up_logic.hpp ../tracking/fcb_tracking_down_logic.hpp ../tracking/fcb_tracking_front_logic.hpp ../tracking/fcb_tracking_geometry.hpp ../de_pilot/fcb_de_pilot_stick_mapping.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_tracking_up_logic.cpp

# RTCM3 stream parser + GPS_RTCM_DATA fragmenter (MV-0025), header-only
rtcm-fragmenter: $(RTCM_FRAGMENTER_TARGET)

$(RTCM_FRAGMENTER_TARGET): $(RTCM_FRAGMENTER_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $(RTCM_FRAGMENTER_TEST_SOURCES)

# relay unit token: base64url decode + 'DEU1'+token hello (TASK-16 / MV-0017)
udp-proxy-token: $(UDP_PROXY_TOKEN_TARGET)

$(UDP_PROXY_TOKEN_TARGET): test_udp_proxy_token.cpp ../udp_proxy/udp_proxy_token.cpp ../udp_proxy/udp_proxy_token.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_udp_proxy_token.cpp ../udp_proxy/udp_proxy_token.cpp

# B9 fc_io surface: config parse, verb table, edge facts, debounce, advert (MV-0020)
fc-io: $(FCIO_TARGET)

$(FCIO_TARGET): test_fc_io.cpp ../fc_io/fc_io_caps.hpp ../fc_io/fc_io_events.hpp ../de_common/de_databus/cap_schema.cpp
	$(CXX) $(CXXFLAGS) -o $@ test_fc_io.cpp ../de_common/de_databus/cap_schema.cpp -lpthread

# UDP proxy MAVLink2 signing (MV-0018): key validation, outbound signing,
# inbound signed/unsigned/wrong-key/replay gating via mavlink_parse_char
proxy-signing: $(PROXY_SIGNING_TARGET)

$(PROXY_SIGNING_TARGET): test_udp_proxy_signing.cpp ../udp_proxy/udp_proxy_signing.cpp ../udp_proxy/udp_proxy_signing.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_udp_proxy_signing.cpp ../udp_proxy/udp_proxy_signing.cpp ../de_common/helpers/helpers.cpp -lpthread

# FC-leg MAVLink2 signing (MP-0460): send-time in-place signing, inbound
# signed/unsigned/wrong-key message gate, re-sign for forwarded frames,
# SETUP_SIGNING payload, fail-closed drop context
fc-signing: $(FC_SIGNING_TARGET)

$(FC_SIGNING_TARGET): test_fc_signing.cpp ../udp_proxy/udp_proxy_signing.cpp ../udp_proxy/udp_proxy_signing.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_fc_signing.cpp ../udp_proxy/udp_proxy_signing.cpp ../de_common/helpers/helpers.cpp -lpthread

# GNSS injection (MV-0024): 9103 decode, ignore flags, gps_id, sender ids
gnss-input: $(GNSS_INPUT_TARGET)

$(GNSS_INPUT_TARGET): test_gnss_input.cpp ../gnss/gnss_fix.cpp ../gnss/gnss_fix.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_gnss_input.cpp ../gnss/gnss_fix.cpp ../de_common/helpers/helpers.cpp -lpthread

# serial GNSS source (MV-0027): NMEA 0183 parse -> the same internal fix
gnss-nmea: $(GNSS_NMEA_TARGET)

$(GNSS_NMEA_TARGET): test_gnss_nmea.cpp ../gnss/gnss_nmea.cpp ../gnss/gnss_nmea.hpp ../gnss/gnss_fix.cpp ../gnss/gnss_fix.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_gnss_nmea.cpp ../gnss/gnss_nmea.cpp ../gnss/gnss_fix.cpp ../de_common/helpers/helpers.cpp -lpthread

# NTRIP client (MV-0026): fake caster - auth, reconnect waits, GGA, stop
ntrip-client: $(NTRIP_CLIENT_TARGET)

$(NTRIP_CLIENT_TARGET): test_ntrip_client.cpp ../gnss/ntrip_client.cpp ../gnss/ntrip_client.hpp ../gnss/gnss_nmea.cpp ../gnss/gnss_fix.cpp ../gnss/gnss_nmea.hpp ../gnss/gnss_fix.hpp
	$(CXX) $(CXXFLAGS) -Wno-address-of-packed-member -I../../mavlink_sdk/src -I../../c_library_v2 -o $@ test_ntrip_client.cpp ../gnss/ntrip_client.cpp ../gnss/gnss_nmea.cpp ../gnss/gnss_fix.cpp ../de_common/helpers/helpers.cpp -lpthread

# MV-0028 "swarm" surface: advert validation, make/follow param checks,
# invoke params -> legacy "ms" mapping (pure, links de_common cap_schema)
swarm-caps: $(SWARM_CAPS_TARGET)

$(SWARM_CAPS_TARGET): test_swarm_caps.cpp ../swarm/swarm_caps.hpp ../de_common/de_databus/cap_schema.cpp
	$(CXX) $(CXXFLAGS) -o $@ test_swarm_caps.cpp ../de_common/de_databus/cap_schema.cpp -lpthread

$(TARGET): $(PID_OBJECTS) $(TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(INTEGRAL_TARGET): $(PID_OBJECTS) $(INTEGRAL_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(DETAILED_TARGET): $(PID_OBJECTS) $(DETAILED_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(NAV_ADAPTER_LOGIC_TARGET): $(NAV_ADAPTER_LOGIC_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(GEO_PROJECTION_TARGET): $(GEO_PROJECTION_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(PRECLAND_GATE_TARGET): $(PRECLAND_GATE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(PID_OBJECTS): $(PID_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(PID_SOURCES)

$(TEST_OBJECTS): $(TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(TEST_SOURCES)

$(INTEGRAL_TEST_OBJECTS): $(INTEGRAL_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(INTEGRAL_TEST_SOURCES)

$(DETAILED_TEST_OBJECTS): $(DETAILED_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(DETAILED_TEST_SOURCES)




$(NAV_ADAPTER_LOGIC_TEST_OBJECTS): $(NAV_ADAPTER_LOGIC_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(NAV_ADAPTER_LOGIC_TEST_SOURCES)

$(GEO_PROJECTION_TEST_OBJECTS): $(GEO_PROJECTION_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(GEO_PROJECTION_TEST_SOURCES)

$(PRECLAND_GATE_TEST_OBJECTS): $(PRECLAND_GATE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(PRECLAND_GATE_TEST_SOURCES)

test: $(COMMON_TEST_TARGETS) $(ARDUPILOT_TEST_TARGETS)
	@set -e; for test_binary in $(COMMON_TEST_TARGETS) $(ARDUPILOT_TEST_TARGETS); do \
		echo "== $$test_binary"; \
		./$$test_binary; \
	done

test-common: $(COMMON_TEST_TARGETS)
	@set -e; for test_binary in $(COMMON_TEST_TARGETS); do \
		echo "== $$test_binary"; \
		./$$test_binary; \
	done

test-ardupilot: $(ARDUPILOT_TEST_TARGETS)
	@set -e; for test_binary in $(ARDUPILOT_TEST_TARGETS); do \
		echo "== $$test_binary"; \
		./$$test_binary; \
	done

# The Betaflight family suite owns the cross-family build-input inspection.
test-betaflight: $(BETAFLIGHT_TEST_TARGETS)
	@set -e; for test_binary in $(BETAFLIGHT_TEST_TARGETS); do \
		echo "== $$test_binary"; \
		./$$test_binary; \
	done
	@$(MAKE) --no-print-directory check-build-inputs BUILD_DIR=$(BUILD_DIR) REQUIRE_BETAFLIGHT=1

test-families:
	@$(MAKE) --no-print-directory test-ardupilot
	@$(MAKE) --no-print-directory test-betaflight

check-build-inputs:
	@test -f "$(BUILD_DIR)/compile_commands.json" || { \
		echo "missing $(BUILD_DIR)/compile_commands.json - configure the root build first" >&2; \
		exit 1; \
	}
	@printf '%s\n' \
		'import json,re,sys' \
		'db=json.load(open(sys.argv[1]))' \
		'beta=re.compile(r"(/src/(betaflight|msp)/|/[^/]*(betaflight|msp)[^/]*\.cpp$$)",re.I)' \
		'ard=re.compile(r"(/src/ardupilot/|/[^/]*ardupilot[^/]*\.cpp$$)",re.I)' \
		'bad=[]' \
		'beta_entries=0' \
		'for e in db:' \
		'    out=e.get("output","")' \
		'    cmd=e.get("command","")' \
		'    if not out and "-o" in cmd.split():' \
		'        parts=cmd.split()' \
		'        out=parts[parts.index("-o")+1]' \
		'    src=e.get("file","")' \
		'    is_beta=bool(beta.search(src))' \
		'    is_ard=bool(ard.search(src))' \
		'    if out.startswith("CMakeFiles/de_betaflight_sim.dir/"):' \
		'        bad.append(out+": de_betaflight_sim input exists")' \
		'    if out.startswith("CMakeFiles/de_ardupilot.dir/"):' \
		'        if is_beta: bad.append(out+": Betaflight/MSP source in de_ardupilot")' \
		'        if "-DDE_BETAFLIGHT" in cmd: bad.append(out+": Betaflight guard in de_ardupilot")' \
		'        if "-DDE_ARDUPILOT" not in cmd: bad.append(out+": missing ArduPilot guard")' \
		'    if out.startswith("CMakeFiles/de_mavlink_sim.dir/"):' \
		'        if is_beta: bad.append(out+": Betaflight/MSP source in de_mavlink_sim")' \
		'        if "-DDE_BETAFLIGHT" in cmd: bad.append(out+": Betaflight guard in de_mavlink_sim")' \
		'    if out.startswith("CMakeFiles/de_betaflight.dir/"):' \
		'        beta_entries += 1' \
		'        if is_ard: bad.append(out+": ArduPilot source in de_betaflight")' \
		'        if "-DDE_ARDUPILOT" in cmd: bad.append(out+": ArduPilot guard in de_betaflight")' \
		'        if "-DDE_BETAFLIGHT" not in cmd: bad.append(out+": missing Betaflight guard")' \
		'        if "DE_SIM_BUILD=1" in cmd: bad.append(out+": simulator guard in de_betaflight")' \
		'if sys.argv[2] == "1" and beta_entries == 0:' \
		'    bad.append("compile database has no de_betaflight inputs")' \
		'if bad:' \
		'    print("build input inspection failed:")' \
		'    print("\n".join(bad))' \
		'    sys.exit(1)' \
		'print("build input inspection passed (%d de_betaflight inputs)" % beta_entries)' \
		| python3 - "$(BUILD_DIR)/compile_commands.json" "$(REQUIRE_BETAFLIGHT)"

run-integral: $(INTEGRAL_TARGET)
	./$(INTEGRAL_TARGET)

run-detailed: $(DETAILED_TARGET)
	./$(DETAILED_TARGET)




run-nav-adapter-logic: $(NAV_ADAPTER_LOGIC_TARGET)
	./$(NAV_ADAPTER_LOGIC_TARGET)

run-fcb-state-logic: $(FCB_STATE_LOGIC_TARGET)
	./$(FCB_STATE_LOGIC_TARGET)

run-geo-projection: $(GEO_PROJECTION_TARGET)
	./$(GEO_PROJECTION_TARGET)

run-precland-gate: $(PRECLAND_GATE_TARGET)
	./$(PRECLAND_GATE_TARGET)

run-payload-gripper: $(PAYLOAD_GRIPPER_TARGET)
	./$(PAYLOAD_GRIPPER_TARGET)

run-command-ack: $(COMMAND_ACK_TARGET)
	./$(COMMAND_ACK_TARGET)

run-rtcm-fragmenter: $(RTCM_FRAGMENTER_TARGET)
	./$(RTCM_FRAGMENTER_TARGET)

run-udp-proxy-token: $(UDP_PROXY_TOKEN_TARGET)
	./$(UDP_PROXY_TOKEN_TARGET)

run-fc-io: $(FCIO_TARGET)
	./$(FCIO_TARGET)

run-proxy-signing: $(PROXY_SIGNING_TARGET)
	./$(PROXY_SIGNING_TARGET)

run-fc-signing: $(FC_SIGNING_TARGET)
	./$(FC_SIGNING_TARGET)

run-gnss-input: $(GNSS_INPUT_TARGET)
	./$(GNSS_INPUT_TARGET)

run-gnss-nmea: $(GNSS_NMEA_TARGET)
	./$(GNSS_NMEA_TARGET)

run-swarm-caps: $(SWARM_CAPS_TARGET)
	./$(SWARM_CAPS_TARGET)

run-tracking-safety: $(TRACKING_SAFETY_TARGET)
	./$(TRACKING_SAFETY_TARGET)

run-tracking-camera: $(TRACKING_CAMERA_TARGET)
	./$(TRACKING_CAMERA_TARGET)

run-depilot-command-logic: $(DEPILOT_CMD_LOGIC_TARGET)
	./$(DEPILOT_CMD_LOGIC_TARGET)

run-stick-mapping: $(STICK_MAPPING_TARGET)
	./$(STICK_MAPPING_TARGET)

run-depilot-vehicle-gate: $(DEPILOT_VEHICLE_GATE_TARGET)
	./$(DEPILOT_VEHICLE_GATE_TARGET)

run-depilot-manager-logic: $(DEPILOT_MANAGER_LOGIC_TARGET)
	./$(DEPILOT_MANAGER_LOGIC_TARGET)

run-depilot-hold-policy: $(DEPILOT_HOLD_POLICY_TARGET)
	./$(DEPILOT_HOLD_POLICY_TARGET)

run-tracking-input: $(TRACKING_INPUT_TARGET)
	./$(TRACKING_INPUT_TARGET)

run-vehicle-type-mapping: $(VEHICLE_TYPE_MAPPING_TARGET)
	./$(VEHICLE_TYPE_MAPPING_TARGET)

run-camera-registry-load: $(CAMERA_REGISTRY_LOAD_TARGET)
	./$(CAMERA_REGISTRY_LOAD_TARGET)

run-tracking-registry-race: $(TRACKING_REGISTRY_RACE_TARGET)
	./$(TRACKING_REGISTRY_RACE_TARGET)

run-tracking-run-state-race: $(TRACKING_RUN_STATE_RACE_TARGET)
	./$(TRACKING_RUN_STATE_RACE_TARGET)

run-tracking-down-logic: $(TRACKING_DOWN_LOGIC_TARGET)
	./$(TRACKING_DOWN_LOGIC_TARGET)

run-tracking-front-logic: $(TRACKING_FRONT_LOGIC_TARGET)
	./$(TRACKING_FRONT_LOGIC_TARGET)

run-ntrip-client: $(NTRIP_CLIENT_TARGET)
	./$(NTRIP_CLIENT_TARGET)

run: test

clean:
	rm -f $(PID_OBJECTS) $(TEST_OBJECTS) $(INTEGRAL_TEST_OBJECTS) $(DETAILED_TEST_OBJECTS) $(NAV_ADAPTER_LOGIC_TEST_OBJECTS) $(GEO_PROJECTION_TEST_OBJECTS) $(PRECLAND_GATE_TEST_OBJECTS) $(TARGET) $(INTEGRAL_TARGET) $(DETAILED_TARGET) $(NAV_ADAPTER_LOGIC_TARGET) $(GEO_PROJECTION_TARGET) $(PRECLAND_GATE_TARGET) $(PAYLOAD_GRIPPER_TARGET) $(COMMAND_ACK_TARGET) $(UDP_PROXY_TOKEN_TARGET) $(RTCM_FRAGMENTER_TARGET) $(SWARM_CAPS_TARGET) $(NTRIP_CLIENT_TARGET) $(TRACKING_SAFETY_TARGET) $(DEPILOT_CMD_LOGIC_TARGET) $(TRACKING_CAMERA_TARGET) $(STICK_MAPPING_TARGET) $(DEPILOT_VEHICLE_GATE_TARGET) $(TRACKING_INPUT_TARGET) $(VEHICLE_TYPE_MAPPING_TARGET) $(CAMERA_REGISTRY_LOAD_TARGET) $(TRACKING_REGISTRY_RACE_TARGET) $(TRACKING_RUN_STATE_RACE_TARGET) $(TRACKING_DOWN_LOGIC_TARGET) $(TRACKING_FRONT_LOGIC_TARGET) $(TRACKING_UP_LOGIC_TARGET) $(DEPILOT_MANAGER_LOGIC_TARGET) $(DEPILOT_HOLD_POLICY_TARGET) $(BETAFLIGHT_MODE_TRANSLATION_TARGET) $(BETAFLIGHT_CAPABILITIES_TARGET) $(BETAFLIGHT_MSP_TARGET) $(BETAFLIGHT_HEIGHT_HOLD_TARGET)

# Help target
help:
	@echo "Available targets:"
	@echo "  all          - Build the main test executable"
	@echo "  integral     - Build the integral increment test executable"
	@echo "  detailed     - Build the detailed integral test executable"
	@echo "  test         - Build and run common plus ArduPilot tests"
	@echo "  test-common  - Build and run controller-independent tests"
	@echo "  test-ardupilot - Build and run ArduPilot/PX4-family tests"
	@echo "  test-betaflight - Run Betaflight tests and inspect family build inputs"
	@echo "  test-families - Run the ArduPilot and Betaflight family suites"
	@echo "  run-integral - Build and run integral increment test"
	@echo "  run-detailed - Build and run detailed integral test"
	@echo "  run-payload-gripper - Build and run FC gripper ack/advert test"
	@echo "  run-command-ack - Build and run the COMMAND_ACK routing test"
	@echo "  rtcm-fragmenter - Build the RTCM3 fragmenter test (MV-0025)"
	@echo "  run-precland-gate - Build and run the precland LANDING_TARGET gate test"
	@echo "  run-swarm-caps - Build and run the swarm capability advert/mapping test"
	@echo "  run-depilot-vehicle-gate - Build and run the DE-Pilot vehicle gate test (MV-0039)"
	@echo "  run          - Same as test"
	@echo "  clean        - Remove built files"
	@echo "  help         - Show this help message"
