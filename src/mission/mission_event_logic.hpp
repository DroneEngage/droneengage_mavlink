#ifndef MISSION_EVENT_LOGIC_H_
#define MISSION_EVENT_LOGIC_H_

/**
 * @brief pure decision helpers for the mission "wait for event" gate and
 * the fire-channel edge tracking.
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


/**
 * @brief what one fire-channel sample decided: NONE is no edge (the
 * baseline sample, the same value again, or the "no event" 0 level),
 * FIRE is a real new edge - broadcast it.
 */
constexpr int DE_FIRE_SAMPLE_NONE = 0;
constexpr int DE_FIRE_SAMPLE_FIRE = 1;


/**
 * @brief one SERVO_OUTPUT_RAW sample of the fire channel -> an edge
 * decision. `last_value` is the last value SAMPLED on the channel - the
 * edge-tracking state, never the last value BROADCAST: broadcasts write
 * no tracker state, so a leg-start broadcast can never desync the
 * tracked level from the real servo level (DE-0301).
 *
 * @param last_value in/out: last sampled fire-channel value
 * @param primed in/out: false until the first sample seeds last_value
 * @param event_value value on the fire channel this sample (0 = no event)
 * @return DE_FIRE_SAMPLE_*
 */
inline int fireChannelEdge (int& last_value, bool& primed,
                            const int event_value)
{
    if (primed == false)
    {   // the first sample only seeds the tracker - it can be a stale
        // servo state, never an edge.
        primed = true;
        last_value = event_value;
        return DE_FIRE_SAMPLE_NONE;
    }

    if (event_value == 0)
    {   // 0 is "no event": never broadcast, just track the servo state
        last_value = event_value;
        return DE_FIRE_SAMPLE_NONE;
    }

    if (event_value == last_value)
    {   // no edge
        return DE_FIRE_SAMPLE_NONE;
    }

    last_value = event_value;
    return DE_FIRE_SAMPLE_FIRE;
}


/**
 * @brief whether a leg's fire item broadcasts at leg start. The servo
 * edge is the primary broadcast: when the channel level differs from
 * fire_v the FC's own DO_SET_SERVO write lands in SERVO_OUTPUT_RAW and
 * the edge broadcast covers it. The leg start only broadcasts when the
 * channel ALREADY holds fire_v - a repeated value writes the same level,
 * produces no edge, and would otherwise never be announced.
 * `fire_leg_seq != leg` keeps an edge that arrived before
 * MISSION_CURRENT (its leg already claimed) from double-broadcasting.
 * (-1/0 sentinels match mission_manager.cpp's missing-value and
 * AP_EVENT_DISABLED conventions.)
 *
 * @param last_value last sampled fire-channel value
 * @param fire_leg_seq leg whose fire was already broadcast, -1 if none
 * @param leg the nav seq that just became current
 * @param fire_v event value on this leg's fire item (-1 if none)
 */
inline bool legStartFires (const int last_value,
                           const int fire_leg_seq,
                           const int leg,
                           const int fire_v)
{
    if ((fire_v == -1) || (fire_v == 0)) return false;  // no fire item / disabled
    if (fire_leg_seq == leg) return false;              // this leg already fired
    return last_value == fire_v;                        // repeat: no edge can come
}

}
}
}

#endif
