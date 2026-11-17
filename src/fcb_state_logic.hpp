#ifndef FCB_STATE_LOGIC_H_
#define FCB_STATE_LOGIC_H_

/**
 * @brief pure decision helpers for the vehicle-state replay (DE-0200).
 * No MAVLink SDK or module state needed - fcb_main.cpp maps the result
 * onto CFCBFacade::sendSyncFireEvent.
 *
 * DRONE_ARMED / DRONE_FLYING fire on a state change only, so a module
 * that restarts with the FC link up never relearns the state and its
 * release gate stays closed. de_comm consumes module registrations, so
 * no rejoin broadcast reaches CFCBMain - the state is replayed on a
 * slow cadence instead and a rejoining module relearns it within one
 * period.
 */

#include <cstdint>
#include <utility>

#include "./de_common/de_databus/sync_fire_events.hpp"

namespace de
{
namespace fcb
{

// m_counter counts 10 ms ticks, so 500 ticks is a 5 second cadence.
constexpr std::uint64_t DE_VEHICLE_STATE_REPLAY_TICKS = 500;

inline bool vehicleStateReplayDue(const std::uint64_t tick_counter)
{
    return (tick_counter % DE_VEHICLE_STATE_REPLAY_TICKS) == 0;
}

// event-name pair for the current state: {armed event, flying event}.
// Negative states map to DRONE_DISARMED / DRONE_LANDED so a replay also
// corrects a listener that missed the negative edge.
inline std::pair<const char *, const char *> vehicleStateEventNames(
    const bool armed, const bool flying)
{
    return {armed ? DRONE_ARMED : DRONE_DISARMED,
            flying ? DRONE_FLYING : DRONE_LANDED};
}

} // namespace fcb
} // namespace de

#endif
