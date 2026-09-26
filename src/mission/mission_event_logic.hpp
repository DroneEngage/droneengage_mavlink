#ifndef MISSION_EVENT_LOGIC_H_
#define MISSION_EVENT_LOGIC_H_

/**
 * @brief pure decision helpers for the "wait for event" mission gate.
 * Primitives only - this header (and its unit test) does not need the
 * MAVLink SDK or any module state.
 *
 * A wait gate is encoded as DO_SET_SERVO(wait_channel, event) at seq S
 * followed by NAV_DELAY at seq S+1. ArduPilot runs the SERVO item as soon
 * as the previous nav leg starts, so a latched event must only release the
 * gate while the vehicle is really holding in the NAV_DELAY
 * (MISSION_CURRENT.seq == S+1).
 */

namespace de
{
namespace fcb
{
namespace mission
{

// MAVLink command ids used by the wait gate. Kept as literals so this header
// compiles without the MAVLink headers; mission_manager.cpp static_asserts
// them against the real enums.
constexpr int DE_GATE_MAV_CMD_NAV_DELAY    = 93;   // MAV_CMD_NAV_DELAY
constexpr int DE_GATE_MAV_CMD_DO_SET_SERVO = 183;  // MAV_CMD_DO_SET_SERVO


/**
 * @brief returns true when the latched event may release the gate at
 * seq cur_seq-1.
 * 
 * @param cur_seq    current nav seq reported by MISSION_CURRENT
 * @param cmd_at_cur mavlink command of mission_items[cur_seq], -1 if missing
 * @param cmd_at_prev mavlink command of mission_items[cur_seq-1], -1 if missing
 * @param prev_param1 param1 of the mission_items[cur_seq-1] item (-1 if missing)
 * @param prev_param2 param2 of the mission_items[cur_seq-1] item (-1 if missing)
 * @param wait_channel configured event wait channel
 * @param event      the latched event id
 */
inline bool isGateReleasable (const int cur_seq,
                              const int cmd_at_cur,
                              const int cmd_at_prev,
                              const int prev_param1,
                              const int prev_param2,
                              const int wait_channel,
                              const int event)
{
    if (cur_seq <= 0) return false;                            // no mission item running
    if (cmd_at_cur  != DE_GATE_MAV_CMD_NAV_DELAY) return false;    // not holding in a delay step
    if (cmd_at_prev != DE_GATE_MAV_CMD_DO_SET_SERVO) return false; // previous item is not a gate
    if (prev_param1 != wait_channel) return false;             // not the wait channel
    if (prev_param2 != event) return false;                    // not the latched event

    return true;
}

}
}
}

#endif
