#ifndef FCB_FACADE_H_
#define FCB_FACADE_H_

#include <iostream>

#include <mavlink_sdk.h>
#include "global.hpp"
#include "defines.hpp"

#include "./de_common/de_databus/de_facade_base.hpp"
#include "./udp_proxy/udpProxy.hpp"
#include "./udp_proxy/udp_proxy_signing.hpp"
#include "./geofence/fcb_geo_fence_base.hpp"
#include "./geofence/fcb_geo_fence_manager.hpp"



typedef void (*SEND_SYSMSG_CALLBACK)(const Json_de&, const int& );

/**
 * @brief sends JSON packet
 * 
 * @param targetPartyID 
 * @param jmsg 
 * @param andruav_message_id 
 * @param internal_message if true @link INTERMODULE_MODULE_KEY @endlink equaqls to Module key
 */
typedef void (*SEND_JMSG_CALLBACK)(const std::string& targetPartyID, const Json_de&, const int&, const bool& );

typedef void (*SEND_BMSG_CALLBACK)(const std::string& targetPartyID, const char *, const int bmsg_length, const int& , const bool&, const Json_de& );
typedef void (*SEND_MREMSG_CALLBACK)(const int& );



namespace de
{
namespace fcb
{
    /**
     * @brief Mainly this class handles communication received from FCB or andruav fcb unit internal status
     * and sends it to communicator and server.
     * 
     */
    class CFCBFacade : public de::comm::CFacade_Base
    {

        public:

            
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CFCBFacade& getInstance()
            {
                static CFCBFacade instance;

                return instance;
            }

            CFCBFacade(CFCBFacade const&)            = delete;
            void operator=(CFCBFacade const&)        = delete;

        
            // Note: Scott Meyers mentions in his Effective Modern
            //       C++ book, that deleted functions should generally
            //       be public as it results in better error messages
            //       due to the compilers behavior to check accessibility
            //       before deleted status

        private:

            CFCBFacade() 
            {
            }

            
        public:
            
            ~CFCBFacade ()
            {

            }


        public:

            void API_IC_sendID(const std::string&target_party_id) const;
            void sendHeartBeat(const std::string&target_party_id) const;
            void sendHighLatencyInfo(const std::string&target_party_id) const;
            void sendEKFInfo(const std::string&target_party_id) const;
            void sendVibrationInfo(const std::string&target_party_id) const;
            void sendGPSInfo(const std::string&target_party_id) const;
            void sendNavInfo(const std::string&target_party_id) const;
            void sendWindInfo (const std::string&target_party_id) const;
            void sendTerrainReport (const std::string&target_party_id) const;
            void sendADSBVehicleInfo(const std::string&target_party_id) const;
            void sendDistanceSensorInfo(const std::string&target_party_id) const;
            void sendDistanceSensorInfo(const std::string&target_party_id,const mavlink_distance_sensor_t& distance_sensor) const;
            void sendLocationInfo() const; 
            void sendParameterList (const std::string&target_party_id) const;
            void sendParameterValue (const std::string&target_party_id, const mavlink_param_value_t& param_message) const;
            void sendPowerInfo(const std::string&target_party_id) const;
            void sendHomeLocation(const std::string&target_party_id) const;
            void sendFCBTargetLocation(const std::string&target_party_id, const double &latitude, const double &longitude, const double &altitude, const int &target_type) const;
            void sendWayPoints(const std::string&target_party_id) const;
            void sendWayPointsProgress(const std::string&target_party_id, const std::string& phase, const int& items_read, const int& items_total) const;
            void sendMavlinkData(const std::string&target_party_id, const mavlink_message_t& mavlink_message)  const;
            void sendCommandAckProgress(const int& command, const int& progress) const;
            void sendMavlinkData_3(const std::string&target_party_id, const mavlink_message_t& mavlink_message1, const mavlink_message_t& mavlink_message2, const mavlink_message_t& mavlink_message3)  const;
            void sendMavlinkData_Packed(const std::string&target_party_id, const mavlink_message_t* mavlink_message, const uint16_t count, const bool& internal_message)  const;
            void sendServoReadings(const std::string&target_party_id) const;
            void sendWayPointReached(const std::string&target_party_id, const int& mission_sequence) const;
            void sendMissionCurrent(const std::string&target_party_id) const;
            void sendGeoFenceAttachedStatusToTarget(const std::string&target_party_id, const std::string&fence_name) const;
            void sendGeoFenceToTarget(const std::string&target_party_id, const geofence::GEO_FENCE_STRUCT * geo_fenct_struct) const;
            void sendGeoFenceHit(const std::string&target_party_id, const std::string fence_name, const double distance, const bool in_zone, const bool should_keep_outside) const;

            /**
             * @brief TYPE_AndruavMessage_Error plus optional plan-hash echo
             *  fields "ph" (hash) and "pm" (source: "fcb"/"comm") used by the
             *  GCS to verify both modules applied the same plan.
             */
            void sendErrorMessageWithPlan(const std::string&target_party_id, const int& error_number, const int& info_type, const int& notification_type, const std::string& description, const std::string& plan_hash, const std::string& plan_source) const;

            void sendSyncFireEvent(const std::string&target_party_id, const std::string event_sid, const bool internal_only) const;
            void sendSyncFireEvent(const std::string&target_party_id, const std::string event_sid, const Json_de& json_event_message, const bool internal_only) const;
            void sendSyncFireEvent(const std::string&target_party_id, const std::string event_sid, const std::string nonce, const std::string scope, const bool internal_only) const;
            
            // SWARM API
            void requestToFollowLeader(const std::string&target_party_id) const;
            void requestUnFollowLeader(const std::string&target_party_id) const;
            void requestFromUnitToFollowMe(const std::string&target_party_id, const int follower_index) const;
            void requestFromUnitToChangeFormation(const std::string&target_party_id, const int follower_index) const;
            void requestFromUnitToUnFollowMe(const std::string&target_party_id) const;
            void sendSWARM_M(const std::string&target_party_id, const mavlink_message_t* mavlink_message, const uint16_t count)  const;
            // END SWARM API
            
            void requestUdpProxyTelemetry(const bool enable, const std::string&udp_ip1, const int& udp_port1, const std::string&udp_ip2, const int& udp_port2);
            void sendUdpProxyStatus(const std::string&target_party_id, const bool& enabled, const bool& paused, const std::string&udp_ip_other, const int& udp_port_other, const int& optimization_level, const int& effective_level);
            // Inter Module Remote Execute Commands - commands executed by other modules in droneengage.
            void callModule_reloadSavedTasks (const int& inter_module_command);
            void internalCommand_takeImage () const;
            /**
             * @return UDP send() duration in usec, or negative errno on failure.
             */
            std::int64_t sendUdpProxyMavlink(const mavlink_message_t& mavlink_message, de::comm::CUDPProxy& udp_client, de::comm::CUDPProxySigning * proxy_signer = nullptr) const;
            void sendMissionItemSequence(const std::string event_sid) const;
            void sendMissionItemSequence(const std::string event_sid, const bool restart) const;
            /**
             * @brief TYPE_AndruavMessage_GNSS_INJECT_STATUS (6549) - the
             *  GNSS injection state report. Goes on both routes: intermodule
             *  (modules on the unit) and group (reaches GCSs) per the
             *  design doc's MODULE_TO_MODULE + MODULE_TO_WEB direction.
             */
            void sendGnssInjectStatus(const std::string&target_party_id, const Json_de& status_message) const;
            
        public:

            void API_IC_P2P_connectToMeshOnMac (const std::string& target_party_id) const;
            void API_IC_P2P_accessMac (const std::string& target_party_id) const;

        private:
            mavlinksdk::CVehicle&    m_vehicle      =  mavlinksdk::CVehicle::getInstance();

            
    };
}
}
#endif