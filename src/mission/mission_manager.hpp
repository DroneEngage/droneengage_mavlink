#ifndef MISSION_MANAGER_H_
#define MISSION_MANAGER_H_

#include <iostream>
#include <vector>
#include <string>

#include <mavlink_command.h>
#include <mavlink_sdk.h>

#include "missions.hpp"


namespace de
{
namespace fcb
{
namespace mission
{
    /**
     * @brief DE's view of the mission that the FC holds: the items of the
     *  last read-back and the seq that the FC reports as current. DE has
     *  two mission modes: a de.package/2 run (CNavAdapter writes the FC
     *  mission) or a mission that a tool outside DE writes to the FC.
     *  This class writes no mission and syncs no events.
     */
    class CMissionManager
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
                }


            public:

                ~CMissionManager ()
                {

                }


            public:

                void reloadWayPoints();
                void clearWayPoints();

            public:
                void handleMissionCurrentCount(const mavlink_mission_current_t &mission_current);

                /**
                 * @brief PL-06: true when the item the FC reports as current
                 *  (MISSION_CURRENT.seq, tracked in m_mavlink_mission_item_last_seq)
                 *  is a MAV_CMD_NAV_LAND in the mission de_mavlink knows
                 *  (m_andruav_missions.mission_items - FC read-back).
                 *  false when the seq is unknown there: mission never read
                 *  through DE or out of sync.
                 */
                bool isCurrentItemLand () const;

                /// seq of the last MISSION_CURRENT report (FC item being flown)
                inline int getCurrentMissionSeq () const
                {
                    return (int) m_mavlink_mission_item_last_seq;
                }

            public:

                void clearMissionItems ();

                inline de::fcb::mission::ANDRUAV_UNIT_MISSION& getAndruavMission()
                {
                    return m_andruav_missions;
                }

                /**
                 * @brief seq-0 synthesized home item used by the P2-04 nav
                 *  adapter: waypoint at the FC home position (0,0,0 when no
                 *  home is known yet).
                 */
                static mavlink_mission_item_int_t makeHomeMissionItem ();

            private:

                de::fcb::mission::ANDRUAV_UNIT_MISSION m_andruav_missions;
                uint16_t m_mavlink_mission_item_last_seq = 0;
    };
}
}
}
#endif
