#ifndef FCB_DE_PILOT_ALTITUDE_LOGIC_H_
#define FCB_DE_PILOT_ALTITUDE_LOGIC_H_

/**
 * @file fcb_de_pilot_altitude_logic.hpp
 * @brief pure decisions for the DE-Pilot altitude-command faults
 *  (GL-0404 B10, B12, B13). Primitives only - no MAVLink SDK, no module
 *  state; fcb_de_pilot_change_altitude.cpp and
 *  fcb_de_pilot_stabilization.cpp read the vehicle snapshot at the
 *  boundary (same pattern as fcb_de_pilot_tracking_logic.hpp).
 */

#include <cstdint>

namespace de
{
namespace fcb
{
namespace depilot
{

enum GuidedAltitudeCommand
{
    GUIDED_ALTITUDE_CMD_TAKEOFF = 0,
    GUIDED_ALTITUDE_CMD_CHANGE_ALTITUDE = 1,
};

/**
 * @brief which guided command a climb uses (GL-0404 B10): NAV_TAKEOFF
 *  only lifts off from the ground - the FC refuses it in the air, so an
 *  airborne climb must go through changeAltitude.
 */
inline GuidedAltitudeCommand guidedAltitudeCommand (const bool is_flying)
{
    return is_flying ? GUIDED_ALTITUDE_CMD_CHANGE_ALTITUDE
                     : GUIDED_ALTITUDE_CMD_TAKEOFF;
}

/**
 * @brief the guided altitude command goes out once per target, not on
 *  every 100 ms update cycle; it is due again only when the target
 *  altitude changed.
 */
inline bool guidedAltitudeCommandDue (const double target_altitude_m,
                                      const double last_commanded_altitude_m,
                                      const bool already_sent)
{
    return !already_sent || (last_commanded_altitude_m != target_altitude_m);
}

// literal kept in sync with
// CDEPilotChangeAltitude::AltitudeControlPhase::PHASE_ABORTED by a
// static_assert in fcb_de_pilot_change_altitude.cpp
constexpr int ALTITUDE_PHASE_ABORTED = 6;

/**
 * @brief a climb or descend that times out is a failure - the phase ends
 *  ABORTED, not COMPLETE (GL-0404 B13).
 */
constexpr int altitudePhaseAfterTimeout ()
{
    return ALTITUDE_PHASE_ABORTED;
}

// arm-wait warning period (GL-0404 B12): the comment said 10 s while the
// code waited 20 s and reset a leaked heap variable instead of the timer
constexpr uint64_t ARM_WAIT_WARN_US = 10000000; // 10 s
constexpr uint64_t ARM_WAIT_CONSOLE_LOG_US = 5000000; // 5 s

/**
 * @brief is the next "waiting for arm" console line due? GL-0404 D20
 *  allows at most one line every 5 s; last log 0 prints the first line.
 */
inline bool armWaitConsoleLogDue (const uint64_t now_us,
                                  const uint64_t last_log_us)
{
    return (last_log_us == 0) ||
           ((now_us - last_log_us) >= ARM_WAIT_CONSOLE_LOG_US);
}

/**
 * @brief is the "waiting for arm" warning due? the timer resets to 0
 *  when the vehicle arms, so the warning repeats every ARM_WAIT_WARN_US
 *  while the vehicle stays disarmed.
 */
inline bool armWaitWarnDue (const uint64_t now_us,
                            const uint64_t wait_start_us)
{
    return (wait_start_us > 0) && ((now_us - wait_start_us) > ARM_WAIT_WARN_US);
}

// GL-0404 C18 / MV-0062: GLOBAL_POSITION_INT.relative_alt is the
// primary home-relative altitude even when GPS is off. The receive stamp
// owns freshness; the value itself gets only a wide sanity bound. The
// global lat/lon/alt fields are deliberately not validity inputs - the
// MV-0043 no-GPS SITL run had all three at zero while relative_alt stayed
// correct.
constexpr uint64_t HOME_ALTITUDE_MAX_AGE_US = 1000000; // 1 s
constexpr int32_t HOME_RELATIVE_ALTITUDE_LIMIT_MM = 20000000; // 20 km

struct GlobalPositionAltitudeFields
{
    int32_t lat_degE7 = 0;        // wire: GLOBAL_POSITION_INT.lat
    int32_t lon_degE7 = 0;        // wire: GLOBAL_POSITION_INT.lon
    int32_t alt_msl_mm = 0;       // wire: GLOBAL_POSITION_INT.alt
    int32_t relative_alt_mm = 0;  // wire: GLOBAL_POSITION_INT.relative_alt
};

struct HomeRelativeAltitudeReading
{
    bool valid = false;
    bool message_fresh = false;
    bool altitude_sane = false;
    double altitude_m = 0.0;
    uint64_t age_us = 0;
};

inline bool homeAltitudeMessageFresh (const uint64_t now_us,
                                      const uint64_t message_time_us,
                                      const uint64_t max_age_us = HOME_ALTITUDE_MAX_AGE_US)
{
    if ((message_time_us == 0) || (now_us < message_time_us)) return false;
    return (now_us - message_time_us) <= max_age_us;
}

inline bool homeRelativeAltitudeSane (const int32_t relative_alt_mm)
{
    return (relative_alt_mm <= HOME_RELATIVE_ALTITUDE_LIMIT_MM) &&
           (relative_alt_mm >= -HOME_RELATIVE_ALTITUDE_LIMIT_MM);
}

/**
 * @brief evaluate the GLOBAL_POSITION_INT altitude snapshot. lat, lon
 *  and alt travel in the input so the caller cannot accidentally split
 *  relative_alt away from the wire message, but they take no part in the
 *  decision: zero values are normal when GPS is off.
 */
inline HomeRelativeAltitudeReading evaluateHomeRelativeAltitude (
    const GlobalPositionAltitudeFields &fields,
    const uint64_t message_time_us,
    const uint64_t now_us,
    const uint64_t max_age_us = HOME_ALTITUDE_MAX_AGE_US)
{
    HomeRelativeAltitudeReading reading;
    reading.message_fresh = homeAltitudeMessageFresh(
        now_us, message_time_us, max_age_us);
    if ((message_time_us != 0) && (now_us >= message_time_us))
    {
        reading.age_us = now_us - message_time_us;
    }
    else
    {
        reading.age_us = max_age_us + 1;
    }

    reading.altitude_sane = homeRelativeAltitudeSane(fields.relative_alt_mm);
    reading.altitude_m = static_cast<double>(fields.relative_alt_mm) / 1000.0;
    reading.valid = reading.message_fresh && reading.altitude_sane;
    return reading;
}

// MAV_SENSOR_ROTATION_PITCH_270: the downward orientation used by
// ArduPilot's downward rangefinder.
constexpr uint8_t DOWNWARD_DISTANCE_SENSOR_ORIENTATION = 25;

struct DownwardDistanceSensorFields
{
    uint8_t orientation = 0;        // wire: DISTANCE_SENSOR.orientation
    uint16_t min_distance_cm = 0;   // wire: DISTANCE_SENSOR.min_distance
    uint16_t max_distance_cm = 0;   // wire: DISTANCE_SENSOR.max_distance
    uint16_t current_distance_cm = 0; // wire: DISTANCE_SENSOR.current_distance
};

/**
 * @brief is this DISTANCE_SENSOR a usable downward surface measurement?
 *  Orientation and range both gate it: another rangefinder direction is
 *  never surface clearance, and a measurement outside the sensor's own
 *  min/max range is not trusted. The limits are strict: a sensor that
 *  reports exactly its limit can be reporting saturation, not a measured
 *  surface.
 */
inline bool downwardDistanceSensorValid (const DownwardDistanceSensorFields &fields)
{
    if (fields.orientation != DOWNWARD_DISTANCE_SENSOR_ORIENTATION) return false;
    if (fields.min_distance_cm >= fields.max_distance_cm) return false;
    if (fields.current_distance_cm == 0) return false;
    return (fields.current_distance_cm > fields.min_distance_cm) &&
           (fields.current_distance_cm < fields.max_distance_cm);
}

inline double downwardDistanceSensorRangeM (const DownwardDistanceSensorFields &fields)
{
    return static_cast<double>(fields.current_distance_cm) / 100.0;
}

struct DownCameraSurfaceRange
{
    bool valid = false;
    bool rangefinder_used = false;
    bool flat_ground_fallback_used = false;
    double range_m = 0.0;
};

/**
 * @brief choose the down-camera surface range. A valid downward
 *  rangefinder is the surface-clearance source. relative_alt is only the
 *  flat-ground fallback when no valid rangefinder exists: it assumes the
 *  ground below the copter is level with home and is not a true terrain
 *  clearance source.
 */
inline DownCameraSurfaceRange selectDownCameraSurfaceRange (
    const DownwardDistanceSensorFields &distance_fields,
    const HomeRelativeAltitudeReading &altitude_reading)
{
    DownCameraSurfaceRange selection;
    if (downwardDistanceSensorValid(distance_fields))
    {
        selection.valid = true;
        selection.rangefinder_used = true;
        selection.range_m = downwardDistanceSensorRangeM(distance_fields);
        return selection;
    }

    if (altitude_reading.valid)
    {
        selection.valid = true;
        selection.flat_ground_fallback_used = true;
        selection.range_m = altitude_reading.altitude_m;
    }
    return selection;
}

/**
 * @brief one operator text notice budget for one altitude operation
 *  (GL-0404 D20). startAltitudeChange() calls
 *  altitudeOperatorNoticeBegin once for the start notice; terminal
 *  completion/abort paths then consume altitudeOperatorTerminalNoticeDue.
 *  The terminal flag stays consumed even when uninit() aborts an already
 *  completed operation, so the operation cannot print a second end or
 *  failure message to the GCS.
 */
struct AltitudeOperatorNoticeState
{
    bool operation_started = false;
    bool terminal_notice_sent = false;
};

inline void altitudeOperatorNoticeBegin (AltitudeOperatorNoticeState &state)
{
    state.operation_started = true;
    state.terminal_notice_sent = false;
}

inline bool altitudeOperatorTerminalNoticeDue (AltitudeOperatorNoticeState &state)
{
    if (!state.operation_started || state.terminal_notice_sent) return false;

    state.terminal_notice_sent = true;
    return true;
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_ALTITUDE_LOGIC_H_
