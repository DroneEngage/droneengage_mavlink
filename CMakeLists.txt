cmake_minimum_required(VERSION 3.10)

if(NOT WIN32)
  string(ASCII 27 Esc)
  SET(ColourReset "${Esc}[m")
  SET(ColourBold  "${Esc}[1m")
  SET(Red         "${Esc}[31m")
  SET(Green       "${Esc}[32m")
  SET(Yellow      "${Esc}[33m")
  SET(Blue        "${Esc}[34m")
  SET(Magenta     "${Esc}[35m")
  SET(Cyan        "${Esc}[36m")
  SET(White       "${Esc}[37m")
  SET(BoldRed     "${Esc}[1;31m")
  SET(BoldGreen   "${Esc}[1;32m")
  SET(BoldYellow  "${Esc}[1;33m")
  SET(BoldBlue    "${Esc}[1;34m")
  SET(BoldMagenta "${Esc}[1;35m")
  SET(BoldCyan    "${Esc}[1;36m")
  SET(BoldWhite   "${Esc}[1;37m")
endif()


if ( ${CMAKE_SOURCE_DIR} STREQUAL ${CMAKE_BINARY_DIR} )
message ("${Red} In-source builds not allowed! Create a build directory and run CMake from there.  ${ColourReset}")
message( FATAL_ERROR "${Red}In-source builds not allowed! Create a build directory and run CMake from there.${ColourReset}" )
exit(1)
endif()

# Auto-increment version on each build
set(VERSION_FILE "${CMAKE_SOURCE_DIR}/.version")

# Manually set major, minor, and bugfix versions (you can change these)
set(MAJOR_VERSION 7)
set(MINOR_VERSION 5)
set(BUGFIX_VERSION 71)


# de_common sync check: the vendored submodule must contain the commit
# recorded by this module's gitlink, so an outdated de_common can never
# build silently (e.g. module pulled without 'git submodule update').
# Bypass with -DSKIP_DE_COMMON_CHECK=ON
if (NOT SKIP_DE_COMMON_CHECK)
    find_package(Git QUIET)
    if (GIT_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/.git")
        execute_process(
            COMMAND ${GIT_EXECUTABLE} ls-tree HEAD -- src/de_common
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
            OUTPUT_VARIABLE DE_COMMON_GITLINK
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
        string(REGEX MATCH "commit ([0-9a-f]+)" DE_COMMON_MATCH "${DE_COMMON_GITLINK}")
        set(DE_COMMON_REQUIRED_COMMIT "${CMAKE_MATCH_1}")
        if (DE_COMMON_REQUIRED_COMMIT)
            execute_process(
                COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_SOURCE_DIR}/src/de_common
                        merge-base --is-ancestor ${DE_COMMON_REQUIRED_COMMIT} HEAD
                RESULT_VARIABLE DE_COMMON_SYNC_RESULT
                OUTPUT_QUIET ERROR_QUIET)
            if (DE_COMMON_SYNC_RESULT STREQUAL "0")
                message(STATUS "${Green}de_common in sync (contains ${DE_COMMON_REQUIRED_COMMIT})${ColourReset}")
            else()
                message(FATAL_ERROR "${Red}src/de_common does not contain commit ${DE_COMMON_REQUIRED_COMMIT} recorded by this module. Run: git submodule update --init src/de_common  (or -DSKIP_DE_COMMON_CHECK=ON)${ColourReset}")
            endif()
        endif()
    else()
        message(STATUS "${Yellow}de_common sync check skipped (no git metadata)${ColourReset}")
    endif()
endif()


if(EXISTS ${VERSION_FILE})
    file(READ ${VERSION_FILE} CURRENT_VERSION)
    string(STRIP "${CURRENT_VERSION}" CURRENT_VERSION)
    # Extract current version components
    string(REPLACE "." ";" VERSION_LIST ${CURRENT_VERSION})
    list(LENGTH VERSION_LIST LIST_LENGTH)
    if(LIST_LENGTH EQUAL 4)
        list(GET VERSION_LIST 0 STORED_MAJOR)
        list(GET VERSION_LIST 1 STORED_MINOR)
        list(GET VERSION_LIST 2 STORED_BUGFIX)
        list(GET VERSION_LIST 3 STORED_BUILD)
        
        # Check if major, minor, or bugfix version changed
        if(NOT (${STORED_MAJOR} EQUAL ${MAJOR_VERSION} AND ${STORED_MINOR} EQUAL ${MINOR_VERSION} AND ${STORED_BUGFIX} EQUAL ${BUGFIX_VERSION}))
            set(BUILD_VERSION 0)  # Reset build when major/minor/bugfix changes
            message(STATUS "${Yellow}Version changed from ${Green}${STORED_MAJOR}.${STORED_MINOR}.${STORED_BUGFIX}.${STORED_BUILD} ${Yellow}to ${Green}${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}${Yellow}, resetting build to 0${ColourReset}")
        else()
            set(BUILD_VERSION ${STORED_BUILD})  # Continue with existing build
        endif()
    else()
        set(BUILD_VERSION 0)  # Default build version
    endif()
else()
    set(BUILD_VERSION 0)  # Default build version
endif()

# Increment build version only for RELEASE builds
IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
    math(EXPR BUILD_VERSION "${BUILD_VERSION} + 1")
    message(STATUS "${Yellow}Incrementing build version for RELEASE build${ColourReset}")
ELSE()
    message(STATUS "${Green}Non-release build - keeping current build version${ColourReset}")
ENDIF()

# Create new version string
set(__APP__VERSION__ "${MAJOR_VERSION}.${MINOR_VERSION}.${BUGFIX_VERSION}.${BUILD_VERSION}")

message(STATUS "${Yellow}Building version: ${Green}${__APP__VERSION__}${ColourReset}")
message(STATUS "${Yellow}To change major/minor/bugfix versions, edit MAJOR_VERSION, MINOR_VERSION, and BUGFIX_VERSION above${ColourReset}")

SET (__APP__VERSION__ "${__APP__VERSION__}")
add_definitions( -D__APP__VERSION__="${__APP__VERSION__}")
project(DE_MAVLINK_PLUGIN VERSION "${__APP__VERSION__}")



option(DE_ANDROID "Build de_mavlink as an Android shared library" OFF)

if(NOT DE_ANDROID)
SET (CMAKE_C_COMPILER /usr/bin/gcc)
SET (CMAKE_CXX_COMPILER /usr/bin/g++)
endif()

if(DE_ANDROID)
# Third-party deps produced by deNative/third_party (see deNative build_deps.sh).
set(DE_THIRDPARTY_DIR "" CACHE PATH "deNative/third_party/out/<abi> output directory")
if(NOT DE_THIRDPARTY_DIR)
    message(FATAL_ERROR "${Red}DE_ANDROID requires -DDE_THIRDPARTY_DIR=<deNative third_party out>/<abi>${ColourReset}")
endif()
set(OPENSSL_ROOT_DIR ${DE_THIRDPARTY_DIR})
set(OPENSSL_INCLUDE_DIR ${DE_THIRDPARTY_DIR}/include)
set(OPENSSL_CRYPTO_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libcrypto.a)
set(OPENSSL_SSL_LIBRARY ${DE_THIRDPARTY_DIR}/lib/libssl.a)
endif()

#C++ Version
SET(CMAKE_CXX_STANDARD 17)
SET(CMAKE_CXX_STANDARD_REQUIRED True)
SET(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Threads REQUIRED)

# Find OpenSSL package
find_package(OpenSSL REQUIRED)


# Define an option for user control over DETAILED_DEBUG
option(DDEBUG "Detailed Debug" OFF) # Default is OFF

option(DE_SIM_BUILD "Also build de_mavlink_sim, the sim-mode mavlink module" OFF)
option(DE_BETAFLIGHT_BUILD "Build de_betaflight, the Betaflight MAVLink+MSP module" ON)


#define default build
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
SET(CMAKE_BUILD_TYPE DEBUG)
ENDIF()

message ("${Yellow}=========================================================================${ColourReset}")
message ("${Yellow}CMAKE_C_COMPILER: ${Green}"  ${CMAKE_C_COMPILER} "${ColourReset}")
message ("${Yellow}CMAKE_CXX_COMPILER: ${Green}" ${CMAKE_CXX_COMPILER} "${ColourReset}")

#deceide debug or release
IF(CMAKE_BUILD_TYPE MATCHES DEBUG)
message("CMAKE_BUILD_TYPE: ${BoldYellow} DEBUG ${ColourReset}")
ELSEIF (CMAKE_BUILD_TYPE MATCHES RELEASE)
message("CMAKE_BUILD_TYPE: ${BoldGreen} RELEASE ${ColourReset}")
ENDIF()

# adding CMAKE_CXX_FLAGS properly
add_compile_options(
  -Wno-return-type 
  -Wno-address-of-packed-member
  $<$<CONFIG:DEBUG>:-g3>
  $<$<CONFIG:DEBUG>:-Og>
  $<$<CONFIG:RELEASE>:-O2>
  $<$<CONFIG:RELEASE>:-Werror=parentheses>
)

if(NOT DE_ANDROID)
add_compile_options(
  -Werror=unused-variable
  -Werror=unused-result
)
endif()

# adding DEFINEs
add_compile_definitions(
    $<$<CONFIG:DEBUG>:DEBUG>
    $<$<CONFIG:RELEASE>:RELEASE>
    # DEBUG_CHECK_INTEGRITY
)

# add_link_options(
#   $<$<CONFIG:DEBUG>:>
#   $<$<CONFIG:RELEASE>:>
# )

if(NOT DE_ANDROID)
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--no-export-dynamic")
endif()


#add_subdirectory(src)

file(GLOB folder_sdk "./mavlink_sdk/src/*.cpp")
file(GLOB folder_sdk_helper "./mavlink_sdk/src/helpers/*.cpp")
file(GLOB folder_sdk_tlog "./mavlink_sdk/src/tlog/*.cpp")
file(GLOB folder_src "./src/*.cpp")
# main_sim.cpp is the sim-only entry point; the production file list must
# not see it (its DE_EXPECT_SIM(true) marks the boundary if it is).
# The glob may store the path in a form list(REMOVE_ITEM) does not match
# literally, so filter on the file name suffix.
list(FILTER folder_src EXCLUDE REGEX "main_sim\\.cpp$")
file(GLOB folder_de_sim "./src/de_common/de_sim/*.cpp")
file(GLOB folder_helpers "./src/helpers/*.cpp")
file(GLOB folder_udpproxy "./src/udp_proxy/*.cpp")
file(GLOB folder_uavos "./src/de_common/*.cpp")
file(GLOB folder_uavos1 "./src/de_common/de_databus/*.cpp")
file(GLOB folder_uavos2 "./src/de_common/helpers/*.cpp")
file(GLOB folder_mission "./src/mission/*.cpp")
file(GLOB folder_geofence "./src/geofence/*.cpp")
file(GLOB folder_general_mission_planner "./src/de_general_mission_planner/*.cpp")
file(GLOB folder_swarm "./src/swarm/*.cpp")
file(GLOB folder_tracking "./src/tracking/*.cpp")
file(GLOB folder_precland "./src/precland/*.cpp")
file(GLOB folder_de_pilot "./src/de_pilot/*.cpp")
file(GLOB folder_geo "./src/geo/*.cpp")
file(GLOB folder_payload "./src/payload/*.cpp")
file(GLOB folder_fcio "./src/fc_io/*.cpp")
file(GLOB folder_gnss "./src/gnss/*.cpp")
# Flight-controller family sources are target-specific. Keep these
# directories out of the common glob so one family can never link the other.
file(GLOB folder_ardupilot "./src/ardupilot/*.cpp")
file(GLOB folder_betaflight "./src/betaflight/*.cpp")
file(GLOB folder_msp "./src/msp/*.cpp")



set(module_common_files ${folder_src} ${folder_udpproxy} ${folder_uavos} ${folder_uavos1} ${folder_uavos2} ${folder_helpers}
 ${folder_mission} ${folder_geofence}  ${folder_swarm}
 ${folder_sdk} ${folder_sdk_helper} ${folder_sdk_tlog} ${folder_tracking} ${folder_precland} ${folder_de_pilot} ${folder_geo} ${folder_payload} ${folder_fcio} ${folder_gnss})

# Each controller executable owns its source list. The Betaflight target is
# the hybrid MAVLink module plus MSP; the ArduPilot/PX4 target never receives
# the MSP or Betaflight adapter files.
set(de_ardupilot_sources ${module_common_files} ${folder_ardupilot})
set(de_betaflight_sources ${module_common_files} ${folder_betaflight} ${folder_msp})

set(betaflight_source_regex "(/src/(betaflight|msp)/|/[^/]*(betaflight|msp)[^/]*\\.cpp$)")
set(ardupilot_source_regex "(/src/ardupilot/|/[^/]*ardupilot[^/]*\\.cpp$)")

foreach(source_file IN LISTS module_common_files)
    string(TOLOWER "${source_file}" source_file_lower)
    if(source_file_lower MATCHES "${betaflight_source_regex}" OR source_file_lower MATCHES "${ardupilot_source_regex}")
        message(FATAL_ERROR "${Red}Family source ${source_file} is in the common input list${ColourReset}")
    endif()
endforeach()

foreach(source_file IN LISTS de_ardupilot_sources)
    string(TOLOWER "${source_file}" source_file_lower)
    if(source_file_lower MATCHES "${betaflight_source_regex}")
        message(FATAL_ERROR "${Red}Betaflight/MSP source ${source_file} is in the de_ardupilot input list${ColourReset}")
    endif()
endforeach()

foreach(source_file IN LISTS de_betaflight_sources)
    string(TOLOWER "${source_file}" source_file_lower)
    if(source_file_lower MATCHES "${ardupilot_source_regex}")
        message(FATAL_ERROR "${Red}ArduPilot source ${source_file} is in the de_betaflight input list${ColourReset}")
    endif()
endforeach()

include_directories(${PROJECT_SOURCE_DIR}/3rdparty)
include_directories (${PROJECT_SOURCE_DIR}/mavlink_sdk/src)
include_directories (${PROJECT_SOURCE_DIR}/c_library_v2)

if(DE_ANDROID)

add_library(de_mavlink SHARED ${de_ardupilot_sources})

set_target_properties(de_mavlink
                PROPERTIES
                    CXX_VISIBILITY_PRESET hidden
                )

target_compile_definitions(de_mavlink PRIVATE DE_ANDROID DE_ARDUPILOT)

target_compile_options(de_mavlink PRIVATE "-Dpthread_setschedprio(t,p)=0")

target_link_libraries(de_mavlink Threads::Threads OpenSSL::SSL OpenSSL::Crypto log)

else()

add_executable( de_ardupilot ${de_ardupilot_sources})

set_target_properties( de_ardupilot
                PROPERTIES
                    OUTPUT_NAME "de_ardupilot"
                )


target_link_libraries(de_ardupilot Threads::Threads OpenSSL::SSL OpenSSL::Crypto)

# Conditionally define DDEBUG based on the DDEBUG option. The family guard is
# private to this target; shared sources compile once for each variant.
target_compile_definitions(de_ardupilot PRIVATE
    DE_ARDUPILOT
    $<$<BOOL:${DDEBUG}>:DDEBUG>
    $<$<CONFIG:DEBUG>:DEBUG_UNIX>
)

# Legacy build target name. The binary name stays de_ardupilot.
add_custom_target(de_mavlink DEPENDS de_ardupilot)

# DE_BETAFLIGHT_BUILD adds exactly one Betaflight executable. There is no
# de_betaflight_sim: hardware, SITL, UART and TCP use this same binary, with
# only connection settings different.
if(DE_BETAFLIGHT_BUILD)

add_executable( de_betaflight ${de_betaflight_sources})

set_target_properties( de_betaflight
                PROPERTIES
                    OUTPUT_NAME "de_betaflight"
                )

target_link_libraries(de_betaflight Threads::Threads OpenSSL::SSL OpenSSL::Crypto)

target_compile_definitions(de_betaflight PRIVATE
    DE_BETAFLIGHT
    $<$<BOOL:${DDEBUG}>:DDEBUG>
    $<$<CONFIG:DEBUG>:DEBUG_UNIX>
)

endif()

# The sim build (GL-0200): same ArduPilot sources plus the sim entry point
# and the de_common sim layer, with DE_SIM_BUILD=1 scoped to this target only.
# DE_SIM_BUILD stays independent of the flight-controller family.
if(DE_SIM_BUILD)

add_executable( de_mavlink_sim ${de_ardupilot_sources} ${folder_de_sim} "${CMAKE_CURRENT_SOURCE_DIR}/src/main_sim.cpp")

set_target_properties( de_mavlink_sim
                PROPERTIES
                    OUTPUT_NAME "de_mavlink_sim"
                )

target_link_libraries(de_mavlink_sim Threads::Threads OpenSSL::SSL OpenSSL::Crypto)

target_compile_definitions(de_mavlink_sim PRIVATE
    DE_ARDUPILOT
    DE_SIM_BUILD=1
    $<$<BOOL:${DDEBUG}>:DDEBUG>
    $<$<CONFIG:DEBUG>:DEBUG_UNIX>
)

endif()

endif()

SET(OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin)
file(MAKE_DIRECTORY ${OUTPUT_DIRECTORY})
SET(EXECUTABLE_OUTPUT_PATH ${OUTPUT_DIRECTORY})


if(NOT DE_ANDROID)
configure_file(de_mavlink.config.module.json ${OUTPUT_DIRECTORY}/de_mavlink.config.module.json COPYONLY)
configure_file(template.json ${OUTPUT_DIRECTORY}/template.json COPYONLY)
endif()

# Highlight if DDEBUG or TEST_MODE_NO_HAILO_LINK are enabled
if (DDEBUG)
    message(STATUS "${Red}Option DDEBUG is ENABLED.${ColourReset}")
endif()

message ("${Yellow}=========================================================================${ColourReset}")

if(NOT DE_ANDROID)

# CPack configuration for package generation without installation
set(CPACK_PACKAGE_NAME "de-mavlink-plugin")
set(CPACK_PACKAGE_VERSION "${__APP__VERSION__}")
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libstdc++6") # Example dependency
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "DroneEngage Team")
set(CPACK_DEBIAN_PACKAGE_SECTION "science")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_DEBIAN_PACKAGE_DESCRIPTION "DroneEngage MAVLink Plugin - Ardupilot communication module")

# Configure CPack to generate packages in build directory
set(CPACK_PACKAGE_DIRECTORY "${CMAKE_BINARY_DIR}/packages")
set(CPACK_SET_DESTDIR TRUE)
set(CPACK_INSTALL_PREFIX "/home/$USER/drone_engage/de_mavlink")

# Enable DEB generator
set(CPACK_GENERATOR "DEB;TGZ;STGZ")

include(CPack)

# Installation configuration
install(TARGETS de_ardupilot
    RUNTIME DESTINATION .
    COMPONENT runtime
)

if(DE_BETAFLIGHT_BUILD)
install(TARGETS de_betaflight
    RUNTIME DESTINATION .
    COMPONENT runtime
)
endif()

install(FILES 
    ${PROJECT_SOURCE_DIR}/de_mavlink.config.module.json
    ${PROJECT_SOURCE_DIR}/template.json
    DESTINATION .
    COMPONENT runtime
)

set(BUILD_SUCCESS_SCRIPT "${CMAKE_BINARY_DIR}/build_success.cmake")
file(WRITE "${BUILD_SUCCESS_SCRIPT}" "")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"BUILD COMPLETED SUCCESSFULLY\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Version: ${__APP__VERSION__}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Build Number: ${BUILD_VERSION}\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --cyan --bold \"Dependency Files: ${CMAKE_BINARY_DIR}/CMakeFiles/de_ardupilot.dir/*.d\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E cmake_echo_color --green --bold \"=========================================================================\")\n")
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "execute_process(COMMAND \"${CMAKE_COMMAND}\" -E echo \"\")\n")

IF(CMAKE_BUILD_TYPE MATCHES RELEASE)
file(APPEND "${BUILD_SUCCESS_SCRIPT}" "file(WRITE \"${VERSION_FILE}\" \"${__APP__VERSION__}\")\n")
ENDIF()

endif() # NOT DE_ANDROID

