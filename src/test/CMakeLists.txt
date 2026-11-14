cmake_minimum_required(VERSION 3.10)
project(advanced_pid_controller_test)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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
