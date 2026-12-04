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

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_ALTITUDE_LOGIC_H_
