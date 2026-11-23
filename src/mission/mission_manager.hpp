#ifndef MISSION_MANAGER_H_
#define MISSION_MANAGER_H_

#include <iostream>
#include <vector>
#include <deque>
#include <set>
#include <string>

#include <mavlink_command.h>
#include <mavlink_sdk.h>

#include "missions.hpp"
#include "../de_general_mission_planner/mission_manager_base.hpp"

#define AP_EVENT_DISABLED 0


namespace de
{
namespace fcb
{
namespace mission
{
    class CMissionManager : public de::mission::CMissionManagerBase
    {
        public:

            
            static CMissionManager& getInstance()
            {
                static CMissionManager instance;

                return instance;
            }

            CMissionManager(CMissionManager const&)             = delete;
            void operator=(CMissionManager const&)              = delete;

        
            private:

                CMissionManager()
                {
                    clearMissionItems(); // clear DroneEngage Events & Mission (NOT ARDUPILOT FCB)
                }

                
            public:
                
                ~CMissionManager ()
                {

                }



            public:

                void uploadMissionIntoSystem(const std::string& plan_text);
                
                void uploadMissionIntoSystem2(const Json_de& plan);

                bool extractPlanMavlinkMission (const Json_de& plan);
                
                void extractPlanModule (const Json_de& plan) override;
                void deEventFiredExternally (const std::string de_event_sid) override;
                void deEventFiredExternally (const std::string de_event_sid, const std::string sender, const std::string nonce, const std::string scope);
                void deEventFiredInternally (const std::string de_event_sid);
                

            public:

                void processMyWaitingEvent();
                void reloadWayPoints();
                void saveWayPointsToFCB();
                void clearWayPoints();
                /**
                 * @brief another GCS (e.g. Mission Planner) replaced the FC
                 *  mission: the v1 DE plan (module/servo items tied to seqs)
                 *  no longer matches it - drop the plan state, keep the FC
                 *  mission. true when a DE plan was active.
                 */
                bool dropDePlanOnExternalChange();

            public:
                void readWaitingEventFromFCB(const mavlink_servo_output_raw_t &servo_output_raw);
                void readFiredEventFromFCB(const mavlink_servo_output_raw_t &servo_output_raw);
                void handleMissionCurrentCount(const mavlink_mission_current_t &mission_current);

                /**
                 * @brief PL-06: true when the item the FC reports as current
                 *  (MISSION_CURRENT.seq, tracked in m_mavlink_mission_item_last_seq)
                 *  is a MAV_CMD_NAV_LAND in the mission de_mavlink knows
                 *  (m_andruav_missions.mission_items - v1 upload or FC read-back).
                 *  false when the seq is unknown there: mission never loaded
                 *  through DE or out of sync.
                 */
                bool isCurrentItemLand () const;

                /// seq of the last MISSION_CURRENT report (FC item being flown)
                inline int getCurrentMissionSeq () const
                {
                    return (int) m_mavlink_mission_item_last_seq;
                }

            public:

                inline void setCurrentWaitingEvent(const std::string event_id)
                {
                    m_event_waiting_for = event_id;
                    m_event_waiting_for_has_processed = false;
                    m_last_gate_log_seq = -1;
                }

                void clearMissionItems ();
                
                /**
                 * @brief single hook for "a new mission run begins" (seq went
                 *  back to the start / AUTO re-entered at seq <= 1).
                 */
                void onMissionRestart ();

                /**
                 * @brief returns the plan_hash of the last DE plan handed to
                 *  the FC and clears it. Used by OnMissionSaveFinished to echo
                 *  the applied hash to the GCS.
                 */
                inline std::string takePendingPlanHash ()
                {
                    const std::string hash = m_pending_plan_hash;
                    m_pending_plan_hash.clear();
                    return hash;
                }

                /**
                 * @brief a DE plan is loaded in the FC (its upload was
                 *  accepted). Saved cloud missions are blocked while this is
                 *  true; Phase 2 P2-04 adds m_v2_active to the same check.
                 */
                inline const bool isDePlanActive () const
                {
                    return m_de_plan_active;
                }

                /**
                 * @brief called by CFCBMain::OnMissionSaveFinished where
                 *  TASK-16 echoes the plan hash: a pending DE plan becomes
                 *  active only when the FC accepted it.
                 */
                inline void onMissionSaveFinished (const bool accepted)
                {
                    if (m_de_plan_pending == true)
                    {
                        m_de_plan_pending = false;
                        m_de_plan_active = accepted;
                    }
                }
                
                /**
                 * @brief scan forward for the next DO_SET_SERVO gate for
                 *  event on the wait channel. Used for logging only.
                 * 
                 * @param from_seq first seq to inspect
                 * @param event event id
                 * @return gate servo seq, or -1 if none ahead
                 */
                int findWaitGateSeq (const int from_seq, const int event) const;
                

                /**
                * @brief Set (define) the Event Channels used for Fire & Wait Events
                * 
                * @param event_fire_channel 
                * @param event_wait_channel 
                */
                void setEventChannel (const int event_fire_channel, const int event_wait_channel)
                {
                    m_event_fire_channel = event_fire_channel; 
                    m_event_wait_channel = event_wait_channel;
                }
                

                inline de::fcb::mission::ANDRUAV_UNIT_MISSION& getAndruavMission()
                {
                    return m_andruav_missions;      
                } 

                /**
                 * @brief seq-0 synthesized home item shared by the v1 plan
                 *  loader and the P2-04 nav adapter: waypoint at the FC home
                 *  position (0,0,0 when no home is known yet).
                 */
                static mavlink_mission_item_int_t makeHomeMissionItem ();

            protected:

                inline void addMissionItem(int id, std::unique_ptr<CMissionItem> item) {
                    // Move the unique_ptr into the map
                    m_mission_items[id] = std::move(item);
                }

        
            private:

                /**
                 * @brief find the DO_SET_SERVO values of the DO block that runs
                 *  when nav leg nav_seq starts: items with key in
                 *  (nav_seq, next_nav) where next_nav is the first key > nav_seq
                 *  whose command is a nav command (id <= MAV_CMD_NAV_LAST).
                 * 
                 * @param nav_seq nav item seq whose leg is starting
                 * @param fire_v out: last DO_SET_SERVO value on the fire channel, -1 if none
                 * @param wait_v out: last DO_SET_SERVO value on the wait channel, -1 if none
                 */
                void collectLegServoValues (const uint16_t nav_seq, int& fire_v, int& wait_v) const;

                /**
                 * @brief first key > after_seq whose command is a nav command,
                 *  -1 if none.
                 */
                int nextNavSeq (const int after_seq) const;

                /**
                 * @brief the nav leg whose DO block writes event_value on the
                 *  fire channel: the current leg, else the next one (the servo
                 *  sample can arrive before MISSION_CURRENT reports the new leg).
                 *  -1 if neither leg fires it (e.g. mission unknown).
                 */
                int findLegFiringValue (const int event_value) const;

                /**
                 * @brief broadcast a fire event exactly as a servo edge does
                 *  (GCS warning + Sync_EventFire + local latch).
                 * 
                 * @param event_value event id read from the fire channel
                 */
                void broadcastFiredEvent (const int event_value);

            private:

                std::string m_event_waiting_for;
                bool m_event_waiting_for_has_processed = true;
                std::map <int, std::unique_ptr<CMissionItem>> m_mission_items;
                de::fcb::mission::ANDRUAV_UNIT_MISSION m_andruav_missions;      

                
                std::vector<std::string>  m_event_received_from_others;
            
                //event sent from Ardupilot-Board (RCOUT) to indicate that it is waiting for it.
                int m_mavlink_event_waiting_for = 0;
                // last value SAMPLED on the fire channel - the edge-tracking
                // state. Leg-start broadcasts never touch it, so it cannot
                // desync from the real servo level (DE-0301).
                int m_event_fired_by_me = -1;   
                uint16_t m_mavlink_mission_item_last_seq = 0;
                // last MISSION_CURRENT.mission_mode (0 unknown, 1 mission, 2 suspended)
                uint8_t m_last_mission_mode = 0;
                // last cur_seq we logged a "latched, waiting for hold" line for
                int m_last_gate_log_seq = -1;
                // false until the first fire-channel servo sample was read
                bool m_fire_channel_primed = false;
                // nav seq whose DO-block fire was already broadcast; stops the
                // servo edge and the leg-start path from both broadcasting it
                int m_fire_leg_seq = -1;

                // optional plan scope (de_mission.event_scope): filters incoming events
                std::string m_event_scope;
                // plan_hash of the last DE plan handed to the FC, echoed on MAV_MISSION_ACCEPTED
                std::string m_pending_plan_hash;
                // a DE plan (1075) was sent to the FC and awaits the mission ACK
                bool m_de_plan_pending = false;
                // a DE plan is loaded in the FC (upload accepted); blocks cloud-task reloads
                bool m_de_plan_active = false;
                // bounded FIFO of seen (sender|event|nonce) keys for duplicate drops
                std::deque<std::string>  m_received_event_keys_fifo;
                std::set<std::string>    m_received_event_keys;

            private:
                /**
                * @brief servo channel used for sending events
                * 
                */
                int m_event_fire_channel = AP_EVENT_DISABLED;
                int m_event_wait_channel = AP_EVENT_DISABLED;
            
    };
}
}
}
#endif