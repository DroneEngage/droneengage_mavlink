#ifndef MAVLINK_COMMAND_ACK_ROUTE_H_
#define MAVLINK_COMMAND_ACK_ROUTE_H_

#include <all/mavlink.h>
#include <ardupilotmega/ardupilotmega.h>

namespace mavlinksdk
{
    /**
     * @brief routing decision for one decoded COMMAND_ACK.
     * MAV_RESULT_IN_PROGRESS is NOT a terminal result: the pending command is
     * still awaited and a later terminal ACK (ACCEPTED/FAILED/...) completes it.
     */
    struct COMMAND_ACK_ROUTE
    {
        bool is_final;      ///< any result other than MAV_RESULT_IN_PROGRESS
        bool has_progress;  ///< progress field valid (progress != 255)
    };

    inline COMMAND_ACK_ROUTE routeCommandAck (const mavlink_command_ack_t& command_ack)
    {
        COMMAND_ACK_ROUTE route;
        route.is_final = (command_ack.result != MAV_RESULT::MAV_RESULT_IN_PROGRESS);
        route.has_progress = (command_ack.progress != 255);
        return route;
    }
}

#endif // MAVLINK_COMMAND_ACK_ROUTE_H_
