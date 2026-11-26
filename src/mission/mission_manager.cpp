
#include <all/mavlink.h>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/de_databus/messages.hpp"

#include "mission_manager.hpp"
#include "nav_adapter.hpp"
#include "../precland/fcb_precland_gate_logic.hpp"

// PL-06: the precland gate's "current item is a land" helper lives in the
// pure gate header - keep its literal synced with mavlink
static_assert(de::fcb::precland::PRECLAND_GATE_MAV_CMD_NAV_LAND == MAV_CMD_NAV_LAND);

using namespace de::fcb::mission;

/**
 * @brief seq-0 home item used by the nav adapter. Position comes from the
 *  FC HOME_POSITION (degE7); when no home is known the item is left at 0,0,0.
 */
mavlink_mission_item_int_t CMissionManager::makeHomeMissionItem ()
{
    mavlink_mission_item_int_t item = {};
    item.seq = 0;
    item.autocontinue = 1;
    item.current = false;
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    item.mission_type = MAV_MISSION_TYPE_MISSION;

    mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();
    const mavlink_home_position_t& home_pos = vehicle.getMsgHomePosition();
    if ((home_pos.latitude != 0) && (home_pos.longitude != 0))
    {
        // HOME_POSITION latitude/longitude are already degE7.
        item.x = home_pos.latitude;
        item.y = home_pos.longitude;
        item.z = 0;
    }

    return item;
}


/**
 * @brief clear way points from andruav and fcb.
 * * In FCB it clears all types of maps.
 * * But in andruav geo fence is not affected by this command.
 *
 */
void CMissionManager::clearWayPoints()
{
    // our own clear changes the FC mission count - not an external change
    CNavAdapter::getInstance().noteOwnMissionWrite();

    clearMissionItems();
    m_andruav_missions.clear();
    mavlinksdk::CMavlinkCommand::getInstance().clearWayPoints();

    return;
}

/**
 * @brief Clear Mission from DroneEngage NOT Ardupilot Flight Controller.
 */
void CMissionManager::clearMissionItems ()
{
    m_mavlink_mission_item_last_seq = 0;
}


bool CMissionManager::isCurrentItemLand () const
{
    // m_andruav_missions.mission_items is fed by every FC mission read-back
    // (v2 load/check included) - it is the mission de_mavlink knows.
    // A missing seq means unknown/out of sync -> not a land.
    const auto it = m_andruav_missions.mission_items.find(m_mavlink_mission_item_last_seq);
    if (it == m_andruav_missions.mission_items.end()) return false;

    return de::fcb::precland::preclandMissionItemIsLand(it->second->m_mission_command);
}


void CMissionManager::handleMissionCurrentCount(const mavlink_mission_current_t &mission_current)
{
    // IMPORTANT: Ardupilot sends seq of mission items not mission commands.
    m_mavlink_mission_item_last_seq = mission_current.seq;
}


void CMissionManager::reloadWayPoints()
{
    m_andruav_missions.clear();
    mavlinksdk::CMavlinkCommand::getInstance().reloadWayPoints();

    return;
}
