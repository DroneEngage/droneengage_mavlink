#include <iostream>
#include <chrono>
#include "./helpers/colors.h"
#include "mavlink_helper.h"
#include "mavlink_command.h"
#include "mavlink_waypoint_manager.h"





using namespace mavlinksdk;


void CMavlinkWayPointManager::setCallbackWaypoint (mavlinksdk::CCallBack_WayPoint* callback_waypoint)
{
	m_callback_waypoint = callback_waypoint;
}


void CMavlinkWayPointManager::touch ()
{
    m_last_activity_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}


void CMavlinkWayPointManager::reloadWayPoints ()
{
    touch();
    m_mission_waiting_for_seq = 0;
    m_state = WAYPOINT_STATE_READ_REQUEST;
    mavlinksdk::CMavlinkCommand::getInstance().requestMissionList();
}


void CMavlinkWayPointManager::clearWayPoints ()
{
    m_mission_waiting_for_seq = 0;
    m_state = WAYPOINT_STATE_IDLE;
    m_expect_clear_ack = true;   // the FC ACKs the MISSION_CLEAR_ALL we send next
    m_callback_waypoint->OnWayPointsLoadingCompleted();

}


/**
 * @brief abort an in-flight read/write transfer (TASK-P2-04 nav adapter
 *  deadline). Returns the state machine to IDLE; late FC replies are then
 *  ignored by the state guards in the handle_* methods.
 */
void CMavlinkWayPointManager::cancel ()
{
    // report the abort only for a read: cancel() is also used for writes
    // and nav-adapter deadlines
    const bool was_reading = (m_state == WAYPOINT_STATE_READ_REQUEST);
    m_mission_waiting_for_seq = 0;
    m_state = WAYPOINT_STATE_IDLE;
    m_mavlink_mission.clear();
    if (was_reading)
    {
        m_callback_waypoint->OnWayPointsLoadingAborted();
    }
}

/**
 * @brief Upload Mission to Ardupilot.
 * This is the entery function.
 * 
 * @param mavlink_mission std::map of mavlink_missions
 * @param mission_type MAV_MISSION_TYPE
 */
void CMavlinkWayPointManager::saveWayPoints (std::map <int, mavlink_mission_item_int_t> mavlink_mission, const MAV_MISSION_TYPE& mission_type)
{
    touch();
    m_state = WAYPOINT_STATE_WRITING_WP_COUNT;
    m_mavlink_mission = mavlink_mission;
    const int waypoint_count = mavlink_mission.size();
    m_mission_write_count = waypoint_count;
    mavlinksdk::CMavlinkCommand::getInstance().setMissionCount (waypoint_count, mission_type);
    m_state = WAYPOINT_STATE_WRITING_ACK;
}




void CMavlinkWayPointManager::handle_mission_ack (const mavlink_mission_ack_t& mission_ack)
{
    touch();
	#ifdef DDEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: handle_mission_ack "  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    // The FC addresses the ACK to whoever wrote/cleared the mission. One
    // addressed to another GCS (e.g. Mission Planner behind the UDP proxy)
    // is never ours - even while a DE transfer is in flight - and must not
    // complete or fail that transfer.
    if (!isMissionMsgForDE(mission_ack.target_system, mission_ack.target_component))
    {
        m_callback_waypoint->OnMissionAckUnsolicited (mission_ack.type, mission_ack.mission_type);
        return;
    }

    // addressed to DE: it answers our transfer or our MISSION_CLEAR_ALL; a
    // late duplicate (IDLE, no clear pending) is a stale reply - ignore it
    const bool ours = (m_state != WAYPOINT_STATE_IDLE) || m_expect_clear_ack;
    m_expect_clear_ack = false;
    if (!ours) return;

    switch (m_state)
    {
        case WAYPOINT_STATE_WRITING_WP_COUNT:
            m_state = WAYPOINT_STATE_WRITING_ACK;
        break;

        case WAYPOINT_STATE_WRITING_ACK:
            // the write is over - back to IDLE first (the callback may start
            // a read-back), so a later foreign ACK is not taken for ours.
            // Drop the uploaded items: they must never answer a later
            // MISSION_REQUEST (e.g. one meant for Mission Planner).
            m_state = WAYPOINT_STATE_IDLE;
            m_mavlink_mission.clear();
            m_callback_waypoint->OnMissionSaveFinished(mission_ack.type, mission_ack.mission_type, mavlinksdk::CMavlinkHelper::getMissionACKResult (mission_ack.type));        
        break;

        default:
        break;
    }

    m_callback_waypoint->OnMissionACK (mission_ack.type, mission_ack.mission_type, mavlinksdk::CMavlinkHelper::getMissionACKResult (mission_ack.type));
}


void CMavlinkWayPointManager::handle_mission_count (const mavlink_mission_count_t& mission_count)
{
    // the FC answering another GCS's download (Mission Planner reading the
    // mission through the UDP proxy) - not ours
    if (!isMissionMsgForDE(mission_count.target_system, mission_count.target_component)) return;

    touch();
    
    m_mission_count = mission_count;

    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: m_mission_count:" << std::to_string(m_mission_count.count) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    switch (mission_count.mission_type)
    {
        case MAV_MISSION_TYPE_MISSION:
        {
            if (m_mission_count.count == 0)
            {
                // an empty mission is a complete download too - the nav
                // adapter's read-back compare (P2-04) still needs its
                // completion callback or the action would time out
                if (m_state == WAYPOINT_STATE_READ_REQUEST)
                {
                    m_state = WAYPOINT_STATE_IDLE;
                    m_callback_waypoint->OnWayPointsLoadingCompleted();
                }
                return ;
            }
            
            switch (m_state)
            {
                case WAYPOINT_STATE_READ_REQUEST:
                    m_callback_waypoint->OnWayPointsLoadingProgress(0, m_mission_count.count);
                    mavlinksdk::CMavlinkCommand::getInstance().getWayPointByNumber(0);
                    break;
                
                default:
                    break;
            } 
            
        }
        break;

        
    };
}


void CMavlinkWayPointManager::writeMissionItems ()
{
    const std::size_t length = m_mavlink_mission.size();
    for (int i=0; i<length; ++i)
    {
        writeMissionItem(m_mavlink_mission.at(i));
    }

    m_state = WAYPOINT_STATE_WRITING_ACK;
}

/**
 * @brief write individual mission item to Ardupilot
 * 
 * @param mission_item_int 
 */
void CMavlinkWayPointManager::writeMissionItem(mavlink_mission_item_int_t& mission_item_int)
{

    mavlinksdk::CMavlinkCommand::getInstance().writeMissionItem(mission_item_int);
}

void CMavlinkWayPointManager::handle_mission_current (const mavlink_mission_current_t& mission_current)
{
    // handle_mission_item_reached detects changes
    const mavlink_mission_current_t last_mission_current = m_mission_current;
    m_mission_current = mission_current;
    if ((last_mission_current.seq != mission_current.seq)
        || (last_mission_current.mission_state != mission_current.mission_state)
        || (last_mission_current.mission_mode != mission_current.mission_mode))
    {
        m_callback_waypoint->OnMissionCurrentChanged(mission_current);
    }
	
}


void CMavlinkWayPointManager::handle_mission_item (const mavlink_message_t& mavlink_message) //const mavlink_mission_item_int_t& mission_item_int)
{
    touch();
    if (m_state != WAYPOINT_STATE_READ_REQUEST) 
    {
        return ; //ignore
    }


    mavlink_mission_item_int_t mission_item_int;
    mavlink_msg_mission_item_int_decode (&mavlink_message, &mission_item_int);

    // an item the FC sends to another GCS during its own download
    if (!isMissionMsgForDE(mission_item_int.target_system, mission_item_int.target_component)) return;


    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: mission_item_int.seq " << std::to_string(mission_item_int.seq) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    if (mission_item_int.mission_type == MAV_MISSION_TYPE_MISSION)
    {
        if (m_state == WAYPOINT_STATE_READ_REQUEST) 
        {
            m_callback_waypoint->OnWayPointReceived (mission_item_int);
            m_callback_waypoint->OnWayPointsLoadingProgress (mission_item_int.seq + 1, m_mission_count.count);
        }
    
        if (m_mission_waiting_for_seq == mission_item_int.seq)
        {
            m_mission_waiting_for_seq +=1;
            m_mission_waiting_for_seq %=m_mission_count.count+1;
            
        }

        const int next_seq = mission_item_int.seq + 1;
        
        if (m_mission_count.count == next_seq)
        {
            // inform FCB that you received missions.
            std::cout << _SUCCESS_CONSOLE_TEXT_ << "Mission Received Way points count: " << std::to_string(m_mission_count.count) << _NORMAL_CONSOLE_TEXT_ << std::endl;
            mavlinksdk::CMavlinkCommand::getInstance().sendMissionAck(mavlink_message.sysid, mavlink_message.compid, MAV_MISSION_ACCEPTED);
            if (m_state == WAYPOINT_STATE_READ_REQUEST) 
            {
                m_state = WAYPOINT_STATE_IDLE;
                m_callback_waypoint->OnWayPointsLoadingCompleted();
            }
        }
        else
        {
            mavlinksdk::CMavlinkCommand::getInstance().getWayPointByNumber(next_seq);
        }
        
    }
}


void CMavlinkWayPointManager::handle_mission_item_reached (const mavlink_mission_item_reached_t& mission_item_reached)
{
    m_callback_waypoint->OnWaypointReached(mission_item_reached.seq);
}


void CMavlinkWayPointManager::handle_mission_item_request (const mavlink_mission_request_int_t& mission_request_int)
{
    touch();
    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: handle_mission_item_request  I AM HERE"  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
   

    if (mission_request_int.mission_type != MAV_MISSION_TYPE_MISSION ) return ;
    // only answer the FC while DE itself is uploading, and only requests
    // addressed to DE: a request for another GCS's upload (Mission Planner
    // via the UDP proxy) answered with DE's items would corrupt its mission
    if (!isWriting()) return;
    if (!isMissionMsgForDE(mission_request_int.target_system, mission_request_int.target_component)) return;
    if (m_mavlink_mission.find(mission_request_int.seq) == m_mavlink_mission.end()) return ;
    
    mavlinksdk::CMavlinkCommand::getInstance().writeMissionItem(m_mavlink_mission.at(mission_request_int.seq));
}


void CMavlinkWayPointManager::handle_mission_item_request (const mavlink_mission_request_t& mission_request)
{
    touch();
    
    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: mission_request  "  << std::to_string(mission_request.seq) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
   
    if (mission_request.mission_type != MAV_MISSION_TYPE_MISSION ) return ;
    // see the MISSION_REQUEST_INT handler: DE's own upload only
    if (!isWriting()) return;
    if (!isMissionMsgForDE(mission_request.target_system, mission_request.target_component)) return;
    if (m_mavlink_mission.find(mission_request.seq) == m_mavlink_mission.end()) return ;
    
    writeMissionItem(m_mavlink_mission.at(mission_request.seq));
    //mavlinksdk::CMavlinkCommand::getInstance().writeMissionItem(m_mavlink_mission.at(mission_request.seq+1));

    // mavlink_mission_item_int_t t1 = m_mavlink_mission.at(mission_request.seq);
    
    // mavlink_mission_item_t t2;
    
    // t2.target_component = t1.target_component;
    // t2.target_system = t1.target_system;
    // t2.command = t1.command;
    // t2.autocontinue = t1.autocontinue;
    // t2.current = t1.current;
    
    // t2.seq = t1.seq;
    // t2.mission_type = t1.mission_type;
    // t2.frame = t1.frame;
    
    // t2.x = t1.x / 10000000;
    // t2.y = t1.y / 10000000;
    // t2.z = t1.z;
    // t2.param1 = t1.param1;
    // t2.param2 = t1.param2;
    // t2.param3 = t1.param3;
    // t2.param4 = t1.param4;
    
    // mavlinksdk::CMavlinkCommand::getInstance().writeMissionItem(t2);
    
}


