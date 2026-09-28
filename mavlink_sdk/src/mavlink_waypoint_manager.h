#include <cstdint>
#ifndef WAYPOINT_MANAGER_H_
#define WAYPOINT_MANAGER_H_
#include <map>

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

            /**
             * @brief abort an in-flight transfer and return the manager to
             *  IDLE (TASK-P2-04: nav adapter action timeout). Stray FC
             *  replies are ignored once the state is IDLE.
             */
            void cancel();

            inline int getState () const { return m_state; }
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
        uint16_t  m_mission_waiting_for_seq   = 0;
        std::map <int, mavlink_mission_item_int_t> m_mavlink_mission;

        int m_state = WAYPOINT_STATE_IDLE;
        bool m_expect_clear_ack = false;   // our MISSION_CLEAR_ALL awaits its ACK
        int64_t m_last_activity_ms = 0;
        void touch ();
        
      
};

}


#endif