#include <iostream>
#include <chrono>
#include "./helpers/colors.h"
#include "../../src/de_common/de_platform/de_clock.hpp"
#include "mavlink_helper.h"
#include "mavlink_command.h"
#include "mavlink_ftp_manager.h"
#include "mavlink_waypoint_manager.h"





using namespace mavlinksdk;


void CMavlinkWayPointManager::setCallbackWaypoint (mavlinksdk::CCallBack_WayPoint* callback_waypoint)
{
	m_callback_waypoint = callback_waypoint;
}


void CMavlinkWayPointManager::touch ()
{
    // GL-0201: the mission upload timer rides the sim clock - a scaled or
    // paused sim keeps the deadline on the fleet clock.
    m_last_activity_ms = static_cast<int64_t>(de::clock::simNowUsec() / 1000);
}


void CMavlinkWayPointManager::reloadWayPoints ()
{
    touch();
    m_mission_waiting_for_seq = 0;
    if (m_ftp_read_active)
    {
        // a previous FTP read is still in flight - supersede it
        m_ftp_read_active = false;
        mavlinksdk::CMavlinkFTPManager::getInstance().abortRead();
    }
    m_state = WAYPOINT_STATE_READ_REQUEST;

    if (m_ftp_mission_read_enabled &&
        mavlinksdk::CMavlinkFTPManager::getInstance().readFile(
            "@MISSION/mission.dat",
            [this](uint32_t bytes_received, uint32_t total_bytes) {
                onFTPProgress(bytes_received, total_bytes);
            },
            [this](const std::vector<uint8_t>& data, mavlinksdk::FTP_ERROR error) {
                onFTPDone(data, static_cast<uint8_t>(error));
            }))
    {
        m_ftp_read_active = true;
        return;
    }

    mavlinksdk::CMavlinkCommand::getInstance().requestMissionList();
}

/**
 * @brief MAVLink FTP byte progress reported as mission-item progress:
 * mission.dat is a 10-byte header followed by packed 38-byte
 * MISSION_ITEM_INT records.
 */
void CMavlinkWayPointManager::onFTPProgress (const uint32_t bytes_received, const uint32_t total_bytes)
{
    if (m_state != WAYPOINT_STATE_READ_REQUEST) return;
    touch();   // keep the transfer watchdog quiet while bytes flow

    const uint32_t item_len = MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN;
    const int items_total = (total_bytes > 10) ? (int) ((total_bytes - 10) / item_len) : 0;
    const int items_read = (bytes_received > 10)
        ? std::min (items_total, (int) ((bytes_received - 10) / item_len)) : 0;

    m_callback_waypoint->OnWayPointsLoadingProgress (items_read, items_total);
}

/**
 * @brief FTP file read completed. On success the packed items are fed
 * through the same OnWayPointReceived/OnWayPointsLoadingCompleted path
 * the item-by-item download uses; on any failure the mission-protocol
 * download is started as a fallback.
 */
void CMavlinkWayPointManager::onFTPDone (const std::vector<uint8_t>& data, const uint8_t error_code)
{
    if (!m_ftp_read_active) return;   // cancelled or superseded
    m_ftp_read_active = false;
    if (m_state != WAYPOINT_STATE_READ_REQUEST) return;   // watchdog cancelled

    const bool ok = (error_code == static_cast<uint8_t>(mavlinksdk::FTP_ERROR::None))
                    && parseMissionDat (data);
    if (ok)
    {
        std::cout << _SUCCESS_CONSOLE_TEXT_ << "Mission Received Way points count: "
                  << std::to_string(m_mission_count.count) << " (FTP)"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_state = WAYPOINT_STATE_IDLE;
        m_callback_waypoint->OnWayPointsLoadingCompleted();
        return;
    }

    std::cout << _ERROR_CONSOLE_TEXT_ << "FTP mission read failed (err "
              << std::to_string(error_code) << ") - falling back to item-by-item read"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    touch();
    mavlinksdk::CMavlinkCommand::getInstance().requestMissionList();
}

/**
 * @brief Parse an ArduPilot @MISSION/mission.dat file:
 *   header {u16 magic=0x763d, u16 data_type, u16 options, u16 start, u16 num_items}
 *   followed by num_items x MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN records in
 *   MAVLink wire layout.
 * @return true when the file decoded cleanly and all items were delivered
 */
bool CMavlinkWayPointManager::parseMissionDat (const std::vector<uint8_t>& data)
{
    static constexpr uint16_t MISSION_DAT_MAGIC = 0x763d;
    static constexpr uint8_t HEADER_LEN = 10;
    const uint8_t item_len = MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN;

    if (data.size() < HEADER_LEN) return false;

    const uint16_t magic = (uint16_t) data[0] | ((uint16_t) data[1] << 8);
    const uint16_t data_type = (uint16_t) data[2] | ((uint16_t) data[3] << 8);
    const uint16_t num_items = (uint16_t) data[8] | ((uint16_t) data[9] << 8);

    if (magic != MISSION_DAT_MAGIC || data_type != MAV_MISSION_TYPE_MISSION) return false;
    if (data.size() != (size_t) HEADER_LEN + (size_t) num_items * item_len) return false;

    m_mission_count.count = num_items;
    m_mission_count.mission_type = MAV_MISSION_TYPE_MISSION;

    for (uint16_t i = 0; i < num_items; ++i)
    {
        mavlink_message_t item_msg;
        memset (&item_msg, 0, sizeof (item_msg));
        item_msg.len = item_len;
        memcpy (item_msg.payload64, &data[HEADER_LEN + (size_t) i * item_len], item_len);

        mavlink_mission_item_int_t mission_item_int;
        mavlink_msg_mission_item_int_decode (&item_msg, &mission_item_int);
        m_callback_waypoint->OnWayPointReceived (mission_item_int);
    }

    m_callback_waypoint->OnWayPointsLoadingProgress (num_items, num_items);
    return true;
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
    if (m_ftp_read_active)
    {
        // clear the flag first: abortRead() fires the done callback
        // re-entrantly and it must observe the read as already dead
        m_ftp_read_active = false;
        mavlinksdk::CMavlinkFTPManager::getInstance().abortRead();
    }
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
    // seq keys must run 0..n-1. A gap is a caller bug: the FC never
    // requests the missing seq, so the served count never reaches the
    // item count and even the success ACK would be dropped by the
    // WRITING_ACK gate - and writeMissionItems() would throw on at(i).
    // Reject the map and report the error instead of starting a write
    // that cannot end (DE-0269).
    int expected_seq = 0;
    for (const auto& mission_pair : mavlink_mission)
    {
        if (mission_pair.first != expected_seq)
        {
            m_callback_waypoint->OnMissionSaveFinished (
                MAV_MISSION_INVALID_SEQUENCE, mission_type,
                "mission map rejected: seq keys are not 0..n-1");
            return;
        }
        ++expected_seq;
    }
    m_state = WAYPOINT_STATE_WRITING_WP_COUNT;
    m_mavlink_mission = mavlink_mission;
    m_write_served_seqs.clear();
    const int waypoint_count = mavlink_mission.size();
    m_mission_write_count = waypoint_count;
    m_mission_write_type = mission_type;
    mavlinksdk::CMavlinkCommand::getInstance().setMissionCount (waypoint_count, mission_type);
    m_state = WAYPOINT_STATE_WRITING_ACK;
}


/**
 * @brief re-send MISSION_COUNT while a DE write is in flight. A fresh
 *  count makes the FC restart its upload - recovery for a dropped count
 *  or an FC-side transfer that aborted after unanswered item requests.
 *  touch() marks the resend as activity so the caller's watchdog paces
 *  retries instead of bursting them.
 */
void CMavlinkWayPointManager::resendMissionCount ()
{
    if (!isWriting()) return;
    touch();
    mavlinksdk::CMavlinkCommand::getInstance().setMissionCount (m_mission_write_count, m_mission_write_type);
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
            // an early success ACK while the FC has not requested every
            // item is not the end of this write - it belongs to another
            // in-flight transfer (e.g. a bare MISSION_ITEM_INT answered to
            // DE sysid). Without this gate the early ACK cleared the
            // upload map and faked success before the FC had stored a
            // single item (DE-0220).
            // An error ACK is different: the FC can reject OUR upload (for
            // example INVALID_SEQUENCE or NO_SPACE) before it requests
            // every item, and that rejection must end the write at once -
            // otherwise the user sees the failure only at the watchdog
            // timeout (DE-0269).
            if ((mission_ack.type == MAV_MISSION_ACCEPTED)
                && ((int)m_write_served_seqs.size() < (int)m_mission_write_count)) return;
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

    // an FTP mission read owns the download: a DE-addressed count (late
    // reply or a duplicate list request) must not start a parallel
    // item-by-item transfer
    if (m_ftp_read_active) return;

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
        m_write_served_seqs.insert(i);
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

    // an FTP mission read owns the download - ignore late/parallel items
    if (m_ftp_read_active) return;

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
    
    m_write_served_seqs.insert(mission_request_int.seq);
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
    
    m_write_served_seqs.insert(mission_request.seq);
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


