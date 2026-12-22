cmake_minimum_required(VERSION 3.10)
project(advanced_pid_controller_test)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

# Add the PID controller source
add_library(advanced_pid_controller STATIC
    ../de_pilot/advanced_pid_controller.cpp
)

# Include directories
target_include_directories(advanced_pid_controller PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../de_pilot
)

# Add the test executable
add_executable(test_advanced_pid_controller_standalone
    test_advanced_pid_controller_standalone.cpp
)

# Link the PID controller library
target_link_libraries(test_advanced_pid_controller_standalone
    advanced_pid_controller
)

# Include directories for test
target_include_directories(test_advanced_pid_controller_standalone PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../de_pilot
)

# RTCM3 stream parser + GPS_RTCM_DATA fragmenter (MV-0025), header-only
add_executable(test_rtcm_fragmenter
    test_rtcm_fragmenter.cpp
)

target_include_directories(test_rtcm_fragmenter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

# GNSS injection (MV-0024): 9103 -> GPS_INPUT conversion unit test
add_executable(test_gnss_input
    test_gnss_input.cpp
    ../gnss/gnss_fix.cpp
    ../de_common/helpers/helpers.cpp
)

target_include_directories(test_gnss_input PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_gnss_input PRIVATE -Wno-address-of-packed-member)

find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED)

file(GLOB MAVLINK_SDK_TEST_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src/tlog/*.cpp"
)
target_link_libraries(test_gnss_input Threads::Threads)

# serial GNSS source (MV-0027): NMEA 0183 parser unit test
add_executable(test_gnss_nmea
    test_gnss_nmea.cpp
    ../gnss/gnss_nmea.cpp
    ../gnss/gnss_fix.cpp
    ../de_common/helpers/helpers.cpp
)

target_include_directories(test_gnss_nmea PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_gnss_nmea PRIVATE -Wno-address-of-packed-member)
target_link_libraries(test_gnss_nmea Threads::Threads)

# NTRIP client (MV-0026): in-process fake caster - auth, backoff, GGA, stop
add_executable(test_ntrip_client
    test_ntrip_client.cpp
    ../gnss/ntrip_client.cpp
    ../gnss/gnss_nmea.cpp
    ../gnss/gnss_fix.cpp
    ../de_common/helpers/helpers.cpp
)

target_include_directories(test_ntrip_client PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_ntrip_client PRIVATE -Wno-address-of-packed-member)
target_link_libraries(test_ntrip_client Threads::Threads)

# ArduPilot/PX4 family tests. These check the current ALT_HOLD stick and
# ArduCopter hold-mode conversions; controller-independent tests stay common.
add_executable(test_stick_mapping
    test_stick_mapping.cpp
)

target_link_libraries(test_stick_mapping
    advanced_pid_controller
)

target_include_directories(test_stick_mapping PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../de_pilot
)


# MV-0070: DE-Pilot flight-controller adapter contract. The test links only
# the adapter registry and uses a test double; the ArduPilot conversion check
# stays in the pure header beside the MV-0042 stick mapping.
add_executable(test_depilot_fc_adapter
    test_depilot_fc_adapter.cpp
    ../de_pilot/fcb_de_pilot_fc_adapter.cpp
)

target_include_directories(test_depilot_fc_adapter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../de_pilot
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_depilot_fc_adapter PRIVATE -Wno-address-of-packed-member)
target_compile_definitions(test_depilot_fc_adapter PRIVATE DE_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../..")

add_executable(test_depilot_hold_policy
    test_depilot_hold_policy.cpp
    ../fcb_modes.cpp
)

target_include_directories(test_depilot_hold_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../de_pilot
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_depilot_hold_policy PRIVATE -Wno-address-of-packed-member)

add_executable(test_betaflight_mode_translation
    test_betaflight_mode_translation.cpp
    ../fcb_modes.cpp
)

target_include_directories(test_betaflight_mode_translation PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_betaflight_mode_translation PRIVATE -Wno-address-of-packed-member)

add_executable(test_betaflight_capabilities
    test_betaflight_capabilities.cpp
)

target_include_directories(test_betaflight_capabilities PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_betaflight_capabilities PRIVATE -Wno-address-of-packed-member)

# MV-0072: standard MSP v1 framing, serial/TCP link behaviour, reconnect,
# state clearing and the control-write deadline. The fixtures use a local
# pseudo-terminal and loopback TCP only.
add_executable(test_betaflight_msp
    test_betaflight_msp.cpp
    ../betaflight/fcb_betaflight_msp.cpp
    ../betaflight/fcb_betaflight_msp_link.cpp
    ../betaflight/fcb_betaflight_telemetry.cpp
)

target_include_directories(test_betaflight_msp PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_compile_definitions(test_betaflight_msp PRIVATE DE_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../..")
target_link_libraries(test_betaflight_msp Threads::Threads)

# MV-0073: version-gated position timestamp correction. The UART and TCP
# fixtures use the same MAVLink byte stream because the correction runs after
# transport frame reconstruction.
add_executable(test_betaflight_time
    test_betaflight_time.cpp
)

target_include_directories(test_betaflight_time PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_betaflight_time PRIVATE -Wno-address-of-packed-member)
target_compile_definitions(test_betaflight_time PRIVATE DE_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../..")

# MV-0074: stock MSP telemetry decode, angular-rate conversion, altitude
# validity and the Betaflight DE-Pilot feedback adapter over loopback TCP.
add_executable(test_betaflight_telemetry
    test_betaflight_telemetry.cpp
    ../betaflight/fcb_betaflight_msp.cpp
    ../betaflight/fcb_betaflight_msp_link.cpp
    ../betaflight/fcb_betaflight_telemetry.cpp
    ../betaflight/fcb_betaflight_control.cpp
    ../betaflight/fcb_betaflight_altitude.cpp
    ../de_pilot/fcb_de_pilot_bf_adapter.cpp
    ../de_common/de_databus/configFile.cpp
    ../de_common/helpers/helpers.cpp
    ${MAVLINK_SDK_TEST_SOURCES}
)

target_include_directories(test_betaflight_telemetry PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_CURRENT_SOURCE_DIR}/../de_pilot
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink_sdk/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../c_library_v2
)

target_compile_options(test_betaflight_telemetry PRIVATE -Wno-address-of-packed-member)
target_compile_definitions(test_betaflight_telemetry PRIVATE
    DE_BETAFLIGHT
    DE_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../.."
)
target_link_libraries(test_betaflight_telemetry Threads::Threads OpenSSL::SSL OpenSSL::Crypto)

# MV-0075: stock MSP ANGLE control conversion, AUX/arm logic readback policy,
# receiver/link-loss latching and the production-source command boundary.
add_executable(test_betaflight_control
    test_betaflight_control.cpp
    ../betaflight/fcb_betaflight_control.cpp
)

target_include_directories(test_betaflight_control PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_compile_definitions(test_betaflight_control PRIVATE DE_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../..")

# MV-0076: climb/hold/descent conversion, measured dt, output limits,
# integral recovery, invalid-feedback freeze and ArduPilot separation.
add_executable(test_betaflight_altitude
    test_betaflight_altitude.cpp
    ../betaflight/fcb_betaflight_altitude.cpp
    ../betaflight/fcb_betaflight_control.cpp
)

target_include_directories(test_betaflight_altitude PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_compile_definitions(test_betaflight_altitude PRIVATE DE_TEST_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../..")

# MV-0069 test families. Later Betaflight tests join BETAFLIGHT_TEST_TARGETS;
# the Makefile family target also inspects the root build inputs.
set(COMMON_TEST_TARGETS
    test_advanced_pid_controller_standalone
    test_rtcm_fragmenter
    test_gnss_input
    test_gnss_nmea
    test_ntrip_client
)

set(ARDUPILOT_TEST_TARGETS
    test_stick_mapping
    test_depilot_hold_policy
    test_depilot_fc_adapter
)

set(BETAFLIGHT_TEST_TARGETS
    test_betaflight_mode_translation
    test_betaflight_capabilities
    test_betaflight_msp
    test_betaflight_time
    test_betaflight_telemetry
    test_betaflight_control
    test_betaflight_altitude
)

foreach(test_target IN LISTS COMMON_TEST_TARGETS)
    add_test(NAME ${test_target} COMMAND ${test_target})
    set_tests_properties(${test_target} PROPERTIES LABELS common)
endforeach()

foreach(test_target IN LISTS ARDUPILOT_TEST_TARGETS)
    add_test(NAME ${test_target} COMMAND ${test_target})
    set_tests_properties(${test_target} PROPERTIES LABELS ardupilot)
endforeach()

foreach(test_target IN LISTS BETAFLIGHT_TEST_TARGETS)
    add_test(NAME ${test_target} COMMAND ${test_target})
    set_tests_properties(${test_target} PROPERTIES LABELS betaflight)
endforeach()

add_custom_target(test-common
    COMMAND ${CMAKE_CTEST_COMMAND} -L common --output-on-failure
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
)
add_dependencies(test-common ${COMMON_TEST_TARGETS})

add_custom_target(test-ardupilot
    COMMAND ${CMAKE_CTEST_COMMAND} -L ardupilot --output-on-failure
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
)
add_dependencies(test-ardupilot ${ARDUPILOT_TEST_TARGETS})

if(BETAFLIGHT_TEST_TARGETS)
    add_custom_target(test-betaflight
        COMMAND ${CMAKE_CTEST_COMMAND} -L betaflight --output-on-failure
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    )
    add_dependencies(test-betaflight ${BETAFLIGHT_TEST_TARGETS})
else()
    add_custom_target(test-betaflight
        COMMAND ${CMAKE_COMMAND} -E echo "No Betaflight CTest binaries yet. Use the Makefile test-betaflight target for the build-input inspection"
    )
endif()
