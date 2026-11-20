#include <cstdint>
#include <set>
#ifndef WAYPOINT_MANAGER_H_
#define WAYPOINT_MANAGER_H_
#include <map>
#include <vector>

#include <all/mavlink.h>
#include <ardupilotmega/ardupilotmega.h>



namespace mavlinksdk
{

#define WAYPOINT_STATE_IDLE                 0
#define WAYPOINT_STATE_READ_REQUEST         1
#define WAYPOINT_STATE_READ_WP              2    
#define WAYPOINT_STATE_WRITING_WP_COUNT     3    
#define WAYPOINT_STATE_WRITING_WP           4    
#define WAYPOINT_STATE_WRITING_ACK          5

/**
 * Source identity of DE's own mission-protocol messages (count, items,
 * requests, clear, ack). It must differ from a GCS behind the UDP proxy:
 * Mission Planner / QGC default to 255/190, and the FC addresses its
 * MISSION_REQUEST/ACK replies to whoever started the transfer. With a
 * distinct component the FC keeps the two transfers apart (ArduPilot only
 * accepts items from the sender that sent MISSION_COUNT) and de_mavlink can
 * tell the replies meant for it from the ones meant for the proxied GCS.
 */
#define DE_MISSION_SRC_SYSID                255
#define DE_MISSION_SRC_COMPID               MAV_COMP_ID_ONBOARD_COMPUTER

/// true when an FC mission-protocol reply is addressed to DE (or broadcast)
inline bool isMissionMsgForDE (const uint8_t target_system, const uint8_t target_component)
{
    if (target_system == 0) return true;
    if (target_system != DE_MISSION_SRC_SYSID) return false;
    return (target_component == 0) || (target_component == DE_MISSION_SRC_COMPID);
}


/**
 * @brief This class manages waypoints
 * 
 */
class CCallBack_WayPoint
{
    public:

    virtual void OnWaypointReached(const int& sequence)                                                             {};
    virtual void OnWayPointsLoadingCompleted()                                                                      {}; 
    virtual void OnMissionACK (const int& result, const int& mission_type, const std::string& result_msg)           {};
    virtual void OnMissionSaveFinished (const int& result, const int& mission_type, const std::string& result_msg)  {};
    virtual void OnWayPointReceived (const mavlink_mission_item_int_t& mission_item_int)                            {};
    // FC mission download progress: items_read of items_total received so far
    virtual void OnWayPointsLoadingProgress (const int& items_read, const int& items_total)                       {};
    // an in-flight mission download was aborted (cancel()); a retry starts progress again from 0
    virtual void OnWayPointsLoadingAborted ()                                                                   {};

    virtual void OnMissionCurrentChanged (const mavlink_mission_current_t& mission_current)                         {};
    // a MISSION_ACK arrived while no transfer of ours is in flight: another
    // GCS (e.g. Mission Planner through the telemetry proxy) wrote/cleared
    // the FC mission - or our own MISSION_CLEAR_ALL was acknowledged
    virtual void OnMissionAckUnsolicited (const int& result, const int& mission_type)                               {};
};

class CMavlinkWayPointManager
{
    public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CMavlinkWayPointManager& getInstance()
            {
                static CMavlinkWayPointManager instance;
                return instance;
            }

            CMavlinkWayPointManager(CMavlinkWayPointManager const&)               = delete;
            void operator=(CMavlinkWayPointManager const&)                        = delete;

        
            // Note: Scott Meyers mentions in his Effective Modern
            //       C++ book, that deleted functions should generally
            //       be public as it results in better error messages
            //       due to the compilers behavior to check accessibility
            //       before deleted status

    private:

        CMavlinkWayPointManager() {
            memset (&m_mission_current,0, sizeof (mavlink_mission_current_t));
            memset (&m_mission_count,0, sizeof(mavlink_mission_count_t));
        };  

    public:
            
        ~CMavlinkWayPointManager ()
        {

        }

        
    public:
        
    
        void setCallbackWaypoint (mavlinksdk::CCallBack_WayPoint* callback_waypoint);
        inline const mavlink_mission_current_t getMissionCurrent () const { return m_mission_current;}
        inline const mavlink_mission_count_t getMissionCount () const { return m_mission_count;}
        

    public:

            void reloadWayPoints();
            void clearWayPoints();
            void saveWayPoints (std::map <int, mavlink_mission_item_int_t> mavlink_mission, const MAV_MISSION_TYPE& mission_type);

            /// config: prefer a MAVLink FTP file read (@MISSION/mission.dat)
            /// for mission downloads; the item-by-item protocol remains the
            /// fallback when the FTP read fails or is unsupported
            inline void setMissionFTPReadEnabled (const bool enabled) { m_ftp_mission_read_enabled = enabled; }
            inline bool isMissionFTPReadEnabled () const { return m_ftp_mission_read_enabled; }

            /**
             * @brief abort an in-flight transfer and return the manager to
             *  IDLE (TASK-P2-04: nav adapter action timeout). Stray FC
             *  replies are ignored once the state is IDLE.
             */
            void cancel();

            /**
             * @brief re-send MISSION_COUNT for a write that stopped making
             *  progress - the FC restarts its upload on a fresh count, so a
             *  dropped count or an aborted FC-side transfer recovers inside
             *  the owning action's deadline instead of stalling until it.
             *  No-op unless a DE write owns the transfer.
             */
            void resendMissionCount ();

            inline int getState () const { return m_state; }
            /// a DE upload is in flight (MISSION_COUNT sent, final ACK pending)
            inline bool isWriting () const
            {
                return (m_state == WAYPOINT_STATE_WRITING_WP_COUNT)
                    || (m_state == WAYPOINT_STATE_WRITING_WP)
                    || (m_state == WAYPOINT_STATE_WRITING_ACK);
            }
            /// steady-clock ms of the last mission-protocol step (request
            /// sent or FC reply handled) - a transfer watchdog uses it to
            /// cancel a transfer that stopped making progress
            inline int64_t getLastActivityMs () const { return m_last_activity_ms; }

            void handle_mission_ack   (const mavlink_mission_ack_t& mission_ack);
            void handle_mission_count (const mavlink_mission_count_t& mission_count);
            void handle_mission_current   (const mavlink_mission_current_t& mission_current);
            void handle_mission_item (const mavlink_message_t& mavlink_message); //const mavlink_mission_item_int_t& mission_item_int);
            void handle_mission_item_reached (const mavlink_mission_item_reached_t& mission_item_reached);
            void handle_mission_item_request (const mavlink_mission_request_int_t& mission_request_int);
            void handle_mission_item_request (const mavlink_mission_request_t& mission_request);

    protected:
            void writeMissionItems ();  
            void writeMissionItem(mavlink_mission_item_int_t& mission_item_int);

    // Class Members
    protected:
        mavlinksdk::CCallBack_WayPoint* m_callback_waypoint;

        mavlink_mission_current_t  m_mission_current;
        mavlink_mission_count_t  m_mission_count;
        uint16_t  m_mission_write_count   = 0;
        uint16_t  m_mission_write_current   = 0;
        MAV_MISSION_TYPE m_mission_write_type = MAV_MISSION_TYPE_MISSION;
        uint16_t  m_mission_waiting_for_seq   = 0;
        std::map <int, mavlink_mission_item_int_t> m_mavlink_mission;
        std::set <int> m_write_served_seqs;   // seqs the FC requested and we served in the current write

        int m_state = WAYPOINT_STATE_IDLE;
        bool m_expect_clear_ack = false;   // our MISSION_CLEAR_ALL awaits its ACK
        int64_t m_last_activity_ms = 0;
        void touch ();

        bool m_ftp_mission_read_enabled = true;
        bool m_ftp_read_active = false;    // an FTP mission read feeds this download
        void onFTPProgress (const uint32_t bytes_received, const uint32_t total_bytes);
        void onFTPDone (const std::vector<uint8_t>& data, const uint8_t error_code);
        bool parseMissionDat (const std::vector<uint8_t>& data);
        
      
};

}


#endif