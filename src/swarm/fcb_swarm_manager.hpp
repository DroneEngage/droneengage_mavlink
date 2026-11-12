#ifndef FCB_SWARM_MANAGER_H_
#define FCB_SWARM_MANAGER_H_

#include <iostream>
#include <vector>
#include <unordered_map>
#include <mutex>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "swarm_caps.hpp"

const uint32_t KNODE_LENGTH = 100;


namespace de
{
namespace fcb
{
namespace swarm
{
// Swarm Formation
#define FORMATION_SERB_NO_SWARM     0
#define FORMATION_SERB_THREAD       1
#define FORMATION_SERB_VECTOR       2 // requires angle
#define FORMATION_SERB_VECTOR_180   3

    typedef enum
    {
        FORMATION_NO_SWARM      = 0, 
        FORMATION_THREAD        = 1,
        FORMATION_ARROW         = 2, 
        FORMATION_VECTOR        = 3, 
        FORMATION_ARROW_DYNAMIC = 4,

    } ANDRUAV_SWARM_FORMATION;

    typedef struct 
    {
        std::string party_id;
        int follower_index;

    } ANDRUAV_UNIT_FOLLOWER;


    class CSwarmManager
    {

        public:

            
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CSwarmManager& getInstance()
            {
                static CSwarmManager instance;

                return instance;
            }

            CSwarmManager(CSwarmManager const&)            = delete;
            void operator=(CSwarmManager const&)            = delete;

        
            // Note: Scott Meyers mentions in his Effective Modern
            //       C++ book, that deleted functions should generally
            //       be public as it results in better error messages
            //       due to the compilers behavior to check accessibility
            //       before deleted status

        private:

            CSwarmManager():m_leader_party_id(std::string(""))
            {
                
            }

            
        public:
            
            ~CSwarmManager ()
            {

            }


        public:

            void followLeader(const std::string& leader_party_id, const int follower_index, const ANDRUAV_SWARM_FORMATION follower_formation, const std::string& party_id_request);
            void unFollowLeader(const std::string& party_id_leader_to_unfollow, const std::string& party_id_request);
            ANDRUAV_SWARM_FORMATION getFormationAsLeader() const;
            ANDRUAV_SWARM_FORMATION getFormationAsFollower() const;
            void addFollower (const std::string& party_id);
            void releaseSingleFollower (const std::string& party_id);
            void releaseFollowers ();
            int followerExist (const std::string& party_id) const;
            int insertFollowerInSwarmFormation(const std::string& party_id);


        public:

            void handleSwarmsAsLeader();
            

        public:
            
            void handleMakeSwarm(const Json_de& andruav_message, const char * full_message, const int & full_message_length);
            void handleFollowHimRequest(const Json_de& andruav_message, const char * full_message, const int & full_message_length);
            void handleSwarmMavlink(const Json_de& andruav_message, const char * full_message, const int & full_message_length);
            void handleUpdateSwarm(const Json_de& andruav_message, const char * full_message, const int & full_message_length);

        public:

            // MV-0028: the "swarm" de.cap/1 surface
            Json_de onCapabilityInvoke(const std::string& act, const Json_de& params, std::string& err);
            void onAdvertised();
            void publishSwarmState(const bool full = false);

        public:

            // MV-0028 review fix: state is touched from three threads -
            // the UDP receive thread (1054/1056/1058/6503 handlers), the
            // CAPABILITY_INVOKE worker and the 1 Hz scheduler via
            // CSwarmLeader getters. m_lock guards every public entry
            // point; it is recursive because the message handlers call
            // followLeader/unFollowLeader/release*/publishSwarmState.
            // getFollowerUnits() returns a snapshot - callers iterate it
            // after the lock is released.

            inline std::vector<ANDRUAV_UNIT_FOLLOWER> getFollowerUnits() const
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                return m_follower_units;
            }

            inline std::string getLeader() const
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                return m_leader_party_id;
            }

            inline bool isMyLeader(const std::string& leader_party_id) const
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                return  (m_leader_party_id.compare (leader_party_id)==0);
            }

            /**
             * @brief a unit can be a follower and a leader at the same time
             *
             * @return true
             * @return false
             */
            inline bool isLeader() const
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                return m_is_leader;
            }

            /**
             * @brief a unit can be a follower and a leader at the same time.
             * Note: m_follower_formation can be 0 ubtill leader confirms.
             * but m_follower_index can be set by GCS as initial request.
             * @return true
             * @return false
             */
            inline bool isFollower() const
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                return m_follower_index != -1;
            }

            inline int getFollowerIndex() const
            {
                std::lock_guard<std::recursive_mutex> lock(m_lock);
                return m_follower_index;
            }


        private:
            mutable std::recursive_mutex m_lock;

            ANDRUAV_SWARM_FORMATION m_formation_as_leader = FORMATION_NO_SWARM;
            bool m_is_leader = false;

            std::vector <ANDRUAV_UNIT_FOLLOWER> m_follower_units;

            std::string m_leader_party_id;
            /**
             * @brief valid if I am a follower.
             *
             */
            int m_follower_index=-1;
            ANDRUAV_SWARM_FORMATION m_formation_as_follower = FORMATION_NO_SWARM;
            
            
    
    } ;
}
}
}

#endif