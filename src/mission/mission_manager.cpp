
#include <vector>
#include <chrono>

#include <plog/Log.h>

#include <all/mavlink.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include <mavlink_waypoint_manager.h>

#include "../de_common/de_databus/messages.hpp"

#include "mission_translator.hpp"
#include "mission_event_logic.hpp"
#include "mission_manager.hpp"
#include "nav_adapter.hpp"
#include "../precland/fcb_precland_gate_logic.hpp"

// keep the literal command ids in mission_event_logic.hpp synced with mavlink
static_assert(de::fcb::mission::DE_GATE_MAV_CMD_NAV_DELAY    == MAV_CMD_NAV_DELAY);
static_assert(de::fcb::mission::DE_GATE_MAV_CMD_DO_SET_SERVO == MAV_CMD_DO_SET_SERVO);
// PL-06: the precland gate's "current item is a land" helper lives in the
// pure gate header - keep its literal synced with mavlink
static_assert(de::fcb::precland::PRECLAND_GATE_MAV_CMD_NAV_LAND == MAV_CMD_NAV_LAND);
#include "../geofence/fcb_geo_fence_manager.hpp"
#include "../fcb_facade.hpp"
#include "../fcb_main.hpp"

using namespace de::fcb::mission;

/**
 * @brief fresh nonce for a new Sync_EventFire occurrence:
 * "<ms-since-epoch>-<counter>".
 */
static std::string fn_makeEventNonce ()
{
    static uint64_t s_counter = 0;
    const uint64_t ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count(); // wall-clock: the nonce is a date stamp, not sim timing
    return std::to_string(ms) + "-" + std::to_string(++s_counter);
}

/**
 * @brief seq-0 home item shared by the v1 loader (extractPlanMavlinkMission)
 *  and the P2-04 nav adapter. Position comes from the FC HOME_POSITION
 *  (degE7); when no home is known the item is left at 0,0,0.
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
 * @brief only Mavlink Mission Upload for Mission Planner & QGC files.
 * 
 * @param plan_text 
 */
void CMissionManager::uploadMissionIntoSystem(const std::string& plan_text)
{
    m_pending_plan_hash.clear(); // QGC/MP text missions carry no plan_hash

    CMissionTranslator cMissionTranslator;

    std::unique_ptr<std::map <int, std::unique_ptr<mission::CMissionItem>>> new_mission_items = cMissionTranslator.translateMissionText(plan_text);
    
    if (!new_mission_items)    
    {
        CFCBFacade::getInstance().sendErrorMessage(std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR, "Bad input plan file");
        return ;
    }
    
    clearWayPoints();
    mission::ANDRUAV_UNIT_MISSION& andruav_missions = de::fcb::mission::CMissionManager::getInstance().getAndruavMission();                
                
             
    std::map<int, std::unique_ptr<mission::CMissionItem>>::iterator it;
    for (it = new_mission_items->begin(); it != new_mission_items->end(); it++)
    {
        int seq = it->first;
                    
        andruav_missions.mission_items.insert(std::make_pair( seq, std::move(it->second)));
    }

    new_mission_items->clear();
                
    saveWayPointsToFCB();                
}


/**
 * @brief clear way points from andruav and fcb.
 * * In FCB it clears all types of maps.
 * * But in andruav geo fence is not affected by this command.
 *
 */
bool CMissionManager::dropDePlanOnExternalChange()
{
    const bool had_plan = m_de_plan_active || m_de_plan_pending;
    if (had_plan)
    {
        m_pending_plan_hash.clear();
        clearMissionItems();
    }
    return had_plan;
}

void CMissionManager::clearWayPoints()
{
    m_pending_plan_hash.clear();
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
    m_event_waiting_for = "";
    m_event_waiting_for_has_processed = true;
    m_mavlink_event_waiting_for = 0;
    m_mavlink_mission_item_last_seq =0;
    m_last_mission_mode = 0;

    // DE plan state belongs to the plan being cleared
    m_de_plan_pending = false;
    m_de_plan_active = false;

    // events latched for the OLD plan must not release gates of the NEW one
    m_event_received_from_others.clear();
    // first fire-channel sample after clear only initialises, never broadcasts
    m_fire_channel_primed = false;
    m_fire_leg_seq = -1;
    // scope is re-read from the uploaded plan right after this clear
    m_event_scope.clear();

    m_mission_items.clear();

    if (m_event_fire_channel != AP_EVENT_DISABLED)
    {
        mavlinksdk::CMavlinkCommand::getInstance().setServo (m_event_fire_channel, AP_EVENT_DISABLED);
    }
    
    if (m_event_wait_channel != AP_EVENT_DISABLED)
    {
        mavlinksdk::CMavlinkCommand::getInstance().setServo (m_event_wait_channel, AP_EVENT_DISABLED);
    }
    
    m_event_fired_by_me = -1; // nothing fired
}


/**
 * @brief Upload mission for DE Mission File
 * 
 * @param plan 
 */
void CMissionManager::uploadMissionIntoSystem2(const Json_de& plan)
{
    // plan_hash stamped by the GCS is echoed back when the FC accepts the upload
    if (validateField(plan, "plan_hash", Json_de::value_t::string))
    {
        m_pending_plan_hash = plan["plan_hash"].get<std::string>();
    }
    else
    {
        m_pending_plan_hash.clear();
    }

    if (extractPlanMavlinkMission(plan) == false)
    {
        // parse failed: error already reported to GCS, upload nothing
        m_pending_plan_hash.clear(); // rejected plan is never handed to the FC
        return ;
    }

    // optional event scope of this plan ("de_mission.event_scope"):
    // filters incoming Sync_EventFire messages that carry a different "sc".
    if (validateField(plan, "de_mission", Json_de::value_t::object))
    {
        const Json_de de_mission = plan["de_mission"];
        if (validateField(de_mission, "event_scope", Json_de::value_t::string))
        {
            m_event_scope = de_mission["event_scope"].get<std::string>();
        }
    }

    extractPlanModule(plan);

    if (m_mission_items.size()==0)
    {
        m_pending_plan_hash.clear(); // rejected plan is never handed to the FC
        CFCBFacade::getInstance().sendErrorMessage(std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR, "Bad input plan file");
        return ;
    }

    mission::ANDRUAV_UNIT_MISSION& andruav_missions = de::fcb::mission::CMissionManager::getInstance().getAndruavMission();                

    // replace the whole mission: std::map::insert never overwrites an existing key,
    // so items left from a previous upload/read-back would keep stale seqs.
    andruav_missions.clear();

    std::map<int, std::unique_ptr<mission::CMissionItem>>::iterator it;
    for (it = m_mission_items.begin(); it != m_mission_items.end(); it++)
    {
        int seq = it->first;
                    
        andruav_missions.mission_items.insert(std::make_pair( seq, std::move(it->second)));
    }

    m_de_plan_pending = true; // becomes m_de_plan_active when the FC accepts (OnMissionSaveFinished)
    saveWayPointsToFCB();
}

bool CMissionManager::extractPlanMavlinkMission (const Json_de& plan)
{
    std::map<int, std::unique_ptr<mission::CMissionItem>> new_mission_items;

    try
    {
        clearMissionItems();
        
        if (std::string(plan["fileType"]).find("de_plan") != std::string::npos)
        {
            if (plan.contains("de_mission"))
            {
                // mission seq zero is the home position: always create it so that
                // seq 1..n of mav_waypoints map directly onto the uploaded mission.
                mavlink_mission_item_int_t mavlink_mission_item =
                    makeHomeMissionItem(); // seq 0, waypoint at the FC home

                bool home_found = false;
                if (validateField(plan, "unit",Json_de::value_t::object))
                {
                    const Json_de unit = plan["unit"];

                    if (validateField(unit, "home",Json_de::value_t::object))
                    {
                        const Json_de home = unit["home"];

                        if (home.contains("lat")
                            && home.contains("lng")
                            && home.contains("alt"))
                        {
                            mavlink_mission_item.x = home["lat"].get<double>() * 10000000;
                            mavlink_mission_item.y = home["lng"].get<double>() * 10000000;
                            mavlink_mission_item.z = home["alt"].get<int>();
                            home_found = true;
                        }
                    }
                }

                if ((home_found == false)
                    && (mavlink_mission_item.x == 0)
                    && (mavlink_mission_item.y == 0))
                {
                    std::cout << _LOG_CONSOLE_TEXT << "extractPlanMavlinkMission: no unit.home and no FC home position, seq 0 set to 0,0,0" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                }
                    
                de::fcb::mission::CMissionItem *mission_item = de::fcb::mission::CMissionItemBuilder::getClassByMavlinkCMD(mavlink_mission_item);
                if (mission_item != nullptr)
                {
                    mission_item->decodeMavlink (mavlink_mission_item);
                    new_mission_items.insert(std::make_pair(mavlink_mission_item.seq, std::unique_ptr<de::fcb::mission::CMissionItem>(mission_item)));
                }

                // there is a waypoint data
                const Json_de de_mission = plan["de_mission"];
                
                if (validateField(de_mission, "mav_waypoints",Json_de::value_t::array))
                {
                    const Json_de waypoints = de_mission["mav_waypoints"];
                    
                    int item_id = 0;
                    for (const auto& waypoint : waypoints) {
                        item_id++;

                        if ((waypoint.is_object() == false)
                            || (waypoint.contains("c") == false) || (waypoint["c"].is_number_integer() == false)
                            || (waypoint.contains("ft") == false) || (waypoint["ft"].is_number_integer() == false)
                            || (waypoint.contains("mv") == false) || (waypoint["mv"].is_array() == false)
                            || (waypoint["mv"].size() < 7))
                        {
                            throw std::runtime_error("item " + std::to_string(item_id) + ": expected integer 'c' and 'ft' and 'mv' array of at least 7 numbers");
                        }

                        const Json_de mavlink_params = waypoint["mv"];
                        for (int k = 0; k < 7; ++k)
                        {
                            if (mavlink_params[k].is_number() == false)
                            {
                                throw std::runtime_error("item " + std::to_string(item_id) + ": mv[" + std::to_string(k) + "] is not a number");
                            }
                        }

                        mavlink_mission_item_int_t mavlink_mission_item = {};
                        mavlink_mission_item.seq = item_id;
                        mavlink_mission_item.frame = waypoint["ft"].get<int>();
                        mavlink_mission_item.autocontinue = 1;
                        mavlink_mission_item.current = (item_id == 1)?1:0;
                        mavlink_mission_item.command = waypoint["c"].get<int>();       // 183
                        mavlink_mission_item.param1 = mavlink_params[0].get<double>(); // [15,16]
                        mavlink_mission_item.param2 = mavlink_params[1].get<double>(); // event number
                        mavlink_mission_item.param3 = mavlink_params[2].get<double>();
                        mavlink_mission_item.param4 = mavlink_params[3].get<double>();
                        mavlink_mission_item.x = mavlink_params[4].get<double>() * 10000000;
                        mavlink_mission_item.y = mavlink_params[5].get<double>() * 10000000;
                        mavlink_mission_item.z = mavlink_params[6].get<double>();
                        mavlink_mission_item.mission_type = MAV_MISSION_TYPE_MISSION;

                        de::fcb::mission::CMissionItem *mission_item = de::fcb::mission::CMissionItemBuilder::getClassByMavlinkCMD(mavlink_mission_item);
                        if (mission_item != nullptr)
                        {
                            mission_item->decodeMavlink (mavlink_mission_item);
                            new_mission_items.insert(std::make_pair(mavlink_mission_item.seq, std::unique_ptr<de::fcb::mission::CMissionItem>(mission_item)));
                        }
                    }
                }
            }
        }
    }
    catch(const std::exception& e)
    {
        // m_mission_items stays empty (cleared above): nothing is uploaded.
        CFCBFacade::getInstance().sendErrorMessage(std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR, std::string("DE plan rejected: ") + e.what());
        return false;
    }

    m_mission_items = std::move(new_mission_items);

    return true;
}

void CMissionManager::extractPlanModule (const Json_de& plan) 
{
    // do nothing.
}
                
/**
 * @brief
 *  add mission-id event to event list.
 *  dependent paused mission should be fired as a response.
 *  Important: Waiting events are created as mission items, so they are not listed
 *  here since the beginning of the mission.
 *  What we store ares the fired events that we keep test them to resume a waiting event.
 *  This is the OPPOSITE of Communication Module logic where DE events are pre-initialized.
 * @see CMissionManager::processMyWaitingEvent
 */
void CMissionManager::deEventFiredExternally(const std::string de_event_sid) 
{
    deEventFiredExternally(de_event_sid, std::string(), std::string(), std::string());
}

/**
 * @brief external Sync_EventFire handler with de-dup and scope filtering.
 * 
 * @param de_event_sid event id ("d")
 * @param sender message sender (ANDRUAV_PROTOCOL_SENDER), "" if unknown
 * @param nonce optional "n" field - drops a duplicate delivery of the same fire
 * @param scope optional "sc" field - dropped only if both sides set a scope and differ
 */
void CMissionManager::deEventFiredExternally(const std::string de_event_sid, const std::string sender, const std::string nonce, const std::string scope)
{
    // scope filter: drop only when both sides carry a scope and they differ.
    // events without "sc" (e.g. from the GCS) are accepted by all.
    if ((m_event_scope.empty() == false) && (scope.empty() == false) && (scope != m_event_scope))
    {
        return ;
    }

    // nonce de-dup: drop a duplicated delivery of the same fire.
    // events without "n" are always accepted (legacy senders).
    if (nonce.empty() == false)
    {
        const std::string key = sender + "|" + de_event_sid + "|" + nonce;
        if (m_received_event_keys.find(key) != m_received_event_keys.end())
        {
            return ;
        }
        m_received_event_keys.insert(key);
        m_received_event_keys_fifo.push_back(key);
        while (m_received_event_keys_fifo.size() > 64)
        {
            m_received_event_keys.erase(m_received_event_keys_fifo.front());
            m_received_event_keys_fifo.pop_front();
        }
    }

    //TODO:: In future you may determine if the event will be used or not, so unneeded events dont need to be stored.
    if (std::find(m_event_received_from_others.begin(), m_event_received_from_others.end(), de_event_sid) == m_event_received_from_others.end())
    {
        m_event_received_from_others.push_back(de_event_sid);

        std::cout << _INFO_CONSOLE_TEXT << "Event Received (new): " << de_event_sid << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    // processMyWaitingEvent is called elsewhere and it will use this stored event to resume missions if needed.
}

void CMissionManager::deEventFiredInternally(const std::string de_event_sid) 
{
    deEventFiredExternally (de_event_sid);
}



/**
 * @brief checks if there is an action depends on an event and resumes it.
 *  This is the executor function where a waiting mission way-point resumes.
 * 
 */
void CMissionManager::processMyWaitingEvent()
{
    // P2-04: a v2 package owns the FC mission - v1 wait-gate logic is off
    if (CNavAdapter::getInstance().isV2Active()) return ;

    if (m_event_waiting_for_has_processed) return ;

    std::vector<std::string>::iterator it = std::find(m_event_received_from_others.begin(), m_event_received_from_others.end(), m_event_waiting_for);

    if (it != m_event_received_from_others.end())
    { // event that is [m_event_waiting_for] is fired by another unit or module found 
        
        std::cout << "event: " << m_event_waiting_for << " : found" << std::endl;

        if (de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().flying_mode == VEHICLE_MODE_AUTO)
        {
            int waiting_event;
            try
            {
                waiting_event = std::stoi(m_event_waiting_for);
            }
            catch(const std::exception& e)
            {
                return ;
            }

            // A wait gate is SERVO(wait_channel, event) at seq S followed by
            // NAV_DELAY at seq S+1. ArduPilot runs the SERVO item as soon as the
            // previous nav leg starts, so releasing while MISSION_CURRENT is
            // still the waypoint before S would cut the corner and skip that
            // waypoint. Release only while the vehicle is really holding:
            // MISSION_CURRENT.seq == S+1 (the NAV_DELAY itself).
            const uint16_t cur_seq = mavlinksdk::CMavlinkWayPointManager::getInstance().getMissionCurrent().seq;
            if (cur_seq == 0) return ; // no mission running yet

            const auto it_delay = m_andruav_missions.mission_items.find(cur_seq);
            const auto it_servo = m_andruav_missions.mission_items.find(cur_seq - 1);

            int cmd_at_cur  = -1;
            int cmd_at_prev = -1;
            int prev_param1 = -1;
            int prev_param2 = -1;

            if (it_delay != m_andruav_missions.mission_items.end())
            {
                cmd_at_cur = it_delay->second->m_mission_command;
            }
            if (it_servo != m_andruav_missions.mission_items.end())
            {
                const CMissionItem* item = it_servo->second.get();
                cmd_at_prev = item->m_mission_command;
                const mavlink_mission_item_int_t cmd = item->getArdupilotMission();
                prev_param1 = (int) cmd.param1;
                prev_param2 = (int) cmd.param2;
            }

            if (isGateReleasable(cur_seq, cmd_at_cur, cmd_at_prev, prev_param1, prev_param2, m_event_wait_channel, waiting_event) == false)
            {
                // keep the event latched; the next SERVO_OUTPUT_RAW retries
                if (m_last_gate_log_seq != (int)cur_seq)
                {
                    m_last_gate_log_seq = cur_seq;
                    const int gate_seq = findWaitGateSeq(cur_seq, waiting_event);
                    if (gate_seq != -1)
                    {
                        std::cout << _INFO_CONSOLE_TEXT << "event " << m_event_waiting_for << " latched, waiting for hold at seq " << (gate_seq + 1) << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    }
                    else
                    {
                        std::cout << _INFO_CONSOLE_TEXT << "event " << m_event_waiting_for << " latched, no gate for it ahead" << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    }
                }
                return ;
            }

            m_event_waiting_for_has_processed = true;
            m_last_gate_log_seq = -1;

            // cur_seq is the NAV_DELAY: jump to the item after it (S+2)
            mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(cur_seq + 1);

            std::cout << "Continue from task Key: " << (cur_seq - 1) << std::endl ;

            // erase it 
            m_event_received_from_others.erase(it);

            return;
        }
    }
}


/**
 * @brief scan forward for the next DO_SET_SERVO gate for event on the wait
 * channel. Used for logging only - not part of the release decision.
 * 
 * @param from_seq first seq to inspect
 * @param event event id
 * @return gate servo seq, or -1 if none ahead
 */
int CMissionManager::findWaitGateSeq (const int from_seq, const int event) const
{
    for (const auto& pair : m_andruav_missions.mission_items)
    {
        const int key = pair.first;
        if (key < from_seq) continue;

        const CMissionItem* item = pair.second.get();
        if (item->m_mission_command == MAV_CMD_DO_SET_SERVO)
        {
            const mavlink_mission_item_int_t cmd = item->getArdupilotMission();
            if (((int)cmd.param1 == m_event_wait_channel) && ((int)cmd.param2 == event))
            {
                return key;
            }
        }
    }

    return -1;
}



/**
 * @brief Process RCOut signals to extract SYNC Event sent by Ardupilot.
 *  This event is FIRED by the board to other modules and units.
 */
void CMissionManager::readFiredEventFromFCB(const mavlink_servo_output_raw_t &servo_output_raw)
{
    // P2-04: a v2 package owns the FC mission - v1 servo-event logic is off
    if (CNavAdapter::getInstance().isV2Active()) return ;

    // no need to get here with every event.
    int event_value;
    switch (m_event_fire_channel)
    {
    case 11:
        event_value = servo_output_raw.servo11_raw;
        break;
    case 12:
        event_value = servo_output_raw.servo12_raw;
        break;
    case 13:
        event_value = servo_output_raw.servo13_raw;
        break;
    case 14:
        event_value = servo_output_raw.servo14_raw;
        break;
    case 15:
        event_value = servo_output_raw.servo15_raw;
        break;
    case 16:
        event_value = servo_output_raw.servo16_raw;
        break;
    default:
        // Waiting event is disabled.
        return ;
    }

    if (m_fire_channel_primed == false)
    {   // first sample after start / clearMissionItems only initialises the
        // last-seen value - it may be a stale servo state, never broadcast it.
        m_fire_channel_primed = true;
        m_event_fired_by_me = event_value;
        return ;
    }

    if (event_value == AP_EVENT_DISABLED)
    {   // 0 is "no event": never broadcast, just track the servo state
        m_event_fired_by_me = event_value;
        return ;
    }

    if (m_event_fired_by_me != event_value)
    {   // event is not in the list ... i.e. has not been fired yet....
        // SERVO_OUTPUT_RAW and MISSION_CURRENT arrive in either order: if the
        // leg-start path in handleMissionCurrentCount already broadcast this
        // leg's fire, only track the servo value - never broadcast twice.
        const int leg = findLegFiringValue(event_value);
        if ((leg != -1) && (leg == m_fire_leg_seq))
        {
            m_event_fired_by_me = event_value;
            return ;
        }

        broadcastFiredEvent(event_value);
        if (leg != -1) m_fire_leg_seq = leg;
    }
}


int CMissionManager::nextNavSeq (const int after_seq) const
{
    auto it = m_andruav_missions.mission_items.upper_bound(after_seq);
    for (; it != m_andruav_missions.mission_items.end(); ++it)
    {
        if (it->second->m_mission_command <= MAV_CMD_NAV_LAST) return it->first;
    }

    return -1;
}


int CMissionManager::findLegFiringValue (const int event_value) const
{
    int fire_v;
    int wait_v;

    const int cur = m_mavlink_mission_item_last_seq;
    collectLegServoValues(cur, fire_v, wait_v);
    if (fire_v == event_value) return cur;

    const int next = nextNavSeq(cur);
    if (next == -1) return -1;
    collectLegServoValues(next, fire_v, wait_v);
    if (fire_v == event_value) return next;

    return -1;
}


/**
 * @brief broadcast a fire event exactly as a servo edge does
 *  (GCS warning + Sync_EventFire + local latch).
 *  Used by readFiredEventFromFCB and by the leg-start re-fire for repeated
 *  event values that produce no PWM edge.
 * 
 * @param event_value event id
 */
void CMissionManager::broadcastFiredEvent (const int event_value)
{
    m_event_fired_by_me = event_value;

    CFCBFacade::getInstance().sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_WARNING, std::string("Trigger Event:") + std::to_string(event_value));
    const std::string de_event_sid = std::to_string(event_value);

    //IMPORTANT: this is a event from servo channel. You need to broadcast it globally.
    CFCBFacade::getInstance().sendSyncFireEvent(ANDRUAV_PROTOCOL_SENDER_ALL_AGENTS, de_event_sid, fn_makeEventNonce(), m_event_scope, false);
    
    de::fcb::mission::CMissionManager::getInstance().deEventFiredInternally(de_event_sid);
    std::cout << _INFO_CONSOLE_TEXT << "Event Triggered: " << std::to_string(event_value) << _NORMAL_CONSOLE_TEXT_ << std::endl;
}


/**
 * @brief find the DO_SET_SERVO values of the DO block that runs when nav leg
 *  nav_seq starts: items with key in (nav_seq, next_nav) where next_nav is the
 *  first key > nav_seq whose command is a nav command (id <= MAV_CMD_NAV_LAST).
 *  The last servo write in the block wins, same as on the FC.
 */
void CMissionManager::collectLegServoValues (const uint16_t nav_seq, int& fire_v, int& wait_v) const
{
    fire_v = -1;
    wait_v = -1;

    auto it = m_andruav_missions.mission_items.upper_bound(nav_seq);
    for (; it != m_andruav_missions.mission_items.end(); ++it)
    {
        const CMissionItem* item = it->second.get();
        if (item->m_mission_command <= MAV_CMD_NAV_LAST)
        {
            break; // next nav item reached - end of this leg's DO block
        }
        if (item->m_mission_command == MAV_CMD_DO_SET_SERVO)
        {
            const mavlink_mission_item_int_t cmd = item->getArdupilotMission();
            const int channel = (int) cmd.param1;
            const int value   = (int) cmd.param2;
            if (channel == m_event_fire_channel) fire_v = value;
            if (channel == m_event_wait_channel) wait_v = value;
        }
    }
}


bool CMissionManager::isCurrentItemLand () const
{
    // m_andruav_missions.mission_items is fed by the v1 upload and by every
    // FC mission read-back (v2 load/check included) - it is the mission
    // de_mavlink knows. A missing seq means unknown/out of sync -> not a land.
    const auto it = m_andruav_missions.mission_items.find(m_mavlink_mission_item_last_seq);
    if (it == m_andruav_missions.mission_items.end()) return false;

    return de::fcb::precland::preclandMissionItemIsLand(it->second->m_mission_command);
}


void CMissionManager::handleMissionCurrentCount(const mavlink_mission_current_t &mission_current)
{
    // IMPORTANT: Ardupilot sends seq of mission items not mission commands.

    const uint16_t seq = mission_current.seq ;
    const uint16_t last = m_mavlink_mission_item_last_seq;
    const uint8_t mission_mode = mission_current.mission_mode; // 0 unknown, 1 in mission, 2 suspended

    // P2-04: a v2 package owns the FC mission - the v1 servo-leg logic and
    // Mission_Item_Sequence (6518) are off. The seq/mode trackers still
    // follow the FC so v1 resumes without a phantom restart on unload.
    if (CNavAdapter::getInstance().isV2Active())
    {
        m_mavlink_mission_item_last_seq = seq;
        m_last_mission_mode = mission_mode;
        return ;
    }

    bool restarted = false;

    if (last < seq)
    {
        for (uint16_t i=last; i<= seq; ++i)
        {
            CFCBFacade::getInstance().sendMissionItemSequence(std::to_string(i));
        }

        m_mavlink_mission_item_last_seq = seq;
    }
    else if ((seq < last) && (seq <= 1))
    {
        // restart: mission went back to its first item (re-run, AUTO re-entered)
        onMissionRestart();
        restarted = true;
        std::cout << _INFO_CONSOLE_TEXT << "mission restart (last=" << last << ", seq=" << seq << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "mission restart (last=" << last << ", seq=" << seq << ")";
        m_mavlink_mission_item_last_seq = seq;
        CFCBFacade::getInstance().sendMissionItemSequence(std::to_string(seq), true);
    }
    else if (seq < last)
    {
        // rewind: GCS set-current or a jump back to an earlier item mid-mission
        std::cout << _INFO_CONSOLE_TEXT << "mission rewind (last=" << last << ", seq=" << seq << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "mission rewind (last=" << last << ", seq=" << seq << ")";
        m_mavlink_mission_item_last_seq = seq;
        m_fire_leg_seq = -1; // re-flown legs fire again
        CFCBFacade::getInstance().sendMissionItemSequence(std::to_string(seq), true);
    }
    else if ((seq == last) && (seq <= 1) && (m_last_mission_mode != 1) && (mission_mode == 1))
    {
        // AUTO re-entered while still at the first item: same as a restart
        onMissionRestart();
        restarted = true;
        std::cout << _INFO_CONSOLE_TEXT << "mission restart (last=" << last << ", seq=" << seq << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::info) << "mission restart (last=" << last << ", seq=" << seq << ")";
        CFCBFacade::getInstance().sendMissionItemSequence(std::to_string(seq), true);
    }

    // a new current nav seq (or a restart) means the FC just ran that leg's
    // DO block. The leg start is the primary trigger for its fire: it also
    // covers a repeated value that produces no PWM edge. m_fire_leg_seq makes
    // sure the servo-edge path in readFiredEventFromFCB does not broadcast the
    // same fire again when its sample arrives before or after this message.
    // Known limit: a leg shorter than one MISSION_CURRENT interval is never
    // reported as current, so its fire relies on the servo edge alone.
    if ((m_mavlink_mission_item_last_seq != last) || (restarted == true))
    {
        const int leg = m_mavlink_mission_item_last_seq;
        int fire_v;
        int wait_v;
        collectLegServoValues(leg, fire_v, wait_v);

        if ((fire_v != -1) && (fire_v != AP_EVENT_DISABLED) && (m_fire_leg_seq != leg))
        {
            broadcastFiredEvent(fire_v);
            m_fire_leg_seq = leg;
        }

        if ((wait_v != -1) && (wait_v != AP_EVENT_DISABLED) && (wait_v == m_mavlink_event_waiting_for)
            && (m_event_waiting_for_has_processed == true))
        {
            // repeated wait for the same value produces no PWM edge: re-arm the gate
            setCurrentWaitingEvent(std::to_string(wait_v));
        }
    }

    m_last_mission_mode = mission_mode;
}


/**
 * @brief single hook for "a new mission run begins" (seq went back to the
 *  start / AUTO re-entered at seq <= 1). Currently logs only.
 */
void CMissionManager::onMissionRestart ()
{
    // a new run begins: events latched during the previous run must not
    // release this run's gates
    m_event_received_from_others.clear();
    // fires of the new run must broadcast again
    m_fire_leg_seq = -1;

    #ifdef DDEBUG
    std::cout << _LOG_CONSOLE_TEXT << "onMissionRestart: new mission run" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}

/**
 * @brief Process RCOut signals to extract SYNC Event sent by Ardupilot.
 * The board is WAITING from other modules or units.
 */
void CMissionManager::readWaitingEventFromFCB(const mavlink_servo_output_raw_t &servo_output_raw)
{
    // P2-04: a v2 package owns the FC mission - v1 servo-event logic is off
    if (CNavAdapter::getInstance().isV2Active()) return ;

    // Events that I am waiting for from other drones or modules.
    int event_value;
    switch (m_event_wait_channel)
    {
    case 11:
        event_value = servo_output_raw.servo11_raw;
        break;
    case 12:
        event_value = servo_output_raw.servo12_raw;
        break;
    case 13:
        event_value = servo_output_raw.servo13_raw;
        break;
    case 14:
        event_value = servo_output_raw.servo14_raw;
        break;
    case 15:
        event_value = servo_output_raw.servo15_raw;
        break;
    case 16:
        event_value = servo_output_raw.servo16_raw;
        break;
    default:
        return ;
    }

    if (event_value == AP_EVENT_DISABLED)
    {   // 0 means "no gate": nothing is waiting
        m_mavlink_event_waiting_for = event_value;
        m_event_waiting_for = "";
        m_event_waiting_for_has_processed = true;
    }
    else if (m_mavlink_event_waiting_for != event_value)
    {   // new event has been fired.
        m_mavlink_event_waiting_for = event_value;
        de::fcb::mission::CMissionManager::getInstance().setCurrentWaitingEvent(std::to_string(event_value));
        CFCBFacade::getInstance().sendErrorMessage(std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_WARNING, std::string("Wait Event:") + std::to_string(m_mavlink_event_waiting_for));
    }
    
    // Adding fired event to the list of fired events waiting to be processed
    // when fcb fire the correspondent waiting event.
    de::fcb::mission::CMissionManager::getInstance().processMyWaitingEvent();
}


/**
 * @brief uploads mavlink mission items to FCB.
 *
 */
void CMissionManager::saveWayPointsToFCB()
{
    // m_andruav_missions.clear();
    // m_fcb_facade.sendWayPoints(std::string());

    const std::size_t length = m_andruav_missions.mission_items.size();
    if (length == 0)
    {
        // ignore
        return;
    }

    // seq keys must be exactly 0..n-1 (seq 0 is home). A gap means the plan is
    // inconsistent: report it and upload nothing. Keys are NOT renumbered
    // because module 'ls' linkage depends on the seq value.
    int expected_seq = 0;
    for (const auto& pair : m_andruav_missions.mission_items)
    {
        if (pair.first != expected_seq)
        {
            CFCBFacade::getInstance().sendErrorMessage(std::string(), 0, ERROR_3DR, NOTIFICATION_TYPE_ERROR, std::string("DE plan rejected: mission has gap at seq ") + std::to_string(expected_seq));
            return;
        }
        ++expected_seq;
    }

    std::map<int, mavlink_mission_item_int_t> mavlink_mission;
    for (const auto& pair : m_andruav_missions.mission_items)
    {
        mavlink_mission.insert(std::make_pair(pair.first, pair.second.get()->getArdupilotMission()));
    }

    mavlinksdk::CMavlinkWayPointManager::getInstance().saveWayPoints(mavlink_mission, MAV_MISSION_TYPE_MISSION);

    return;
}


void CMissionManager::reloadWayPoints()
{
    m_andruav_missions.clear();
    mavlinksdk::CMavlinkCommand::getInstance().reloadWayPoints();

    return;
}