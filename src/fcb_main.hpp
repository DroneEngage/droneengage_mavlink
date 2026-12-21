#ifndef FCB_MAIN_H_
#define FCB_MAIN_H_
#include <atomic>
#include <thread>         // std::thread
#include <memory>
#include <vector>
#include <all/mavlink.h>
#include <mavlink_sdk.h>
#include <mavlink_command.h>
#include <mavlink_events.h>
#include <vehicle.h>
#include "fcb_facade.hpp"
#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/de_module.hpp"
#include "./udp_proxy/udpProxy.hpp"
#include "./udp_proxy/udp_proxy_signing.hpp"
#include "./mission/missions.hpp"
#include "fcb_traffic_optimizer.hpp"
#include "./de_common/de_databus/de_common_callback.hpp"

#include "./de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;


#include "defines.hpp"
#include "betaflight/betaflight_capabilities.hpp"


namespace de
{
namespace fcb
{


    typedef struct 
    {
        std::string party_id;
        bool is_online;

    } ANDRUAV_UNIT_STRUCT;

    typedef struct 
    {
        std::string udp_ip1;
        int udp_port1;
        std::string udp_ip2;
        int udp_port2;
        bool enabled = false;
        bool paused = true; // by default Smart Telemetry is paused to save traffic and ensure security.
        de::comm::CUDPProxy udp_client;
    } ANDRUAV_UDP_PROXY;

    /**
     * @brief This class is the heart of FCB module. 
     * It handles logic and vehicle states that is related to Andruav.
     * It also communicates with physical FCB using mavlinksdk library.
     * 
     */
    class CFCBMain: public mavlinksdk::CMavlinkEvents, de::comm::CCallBack_UdpProxy, de::comm::CCommon_Callback
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CFCBMain& getInstance()
            {
                static CFCBMain instance;

                return instance;
            }

            CFCBMain(CFCBMain const&)               = delete;
            void operator=(CFCBMain const&)         = delete;

        
            // Note: Scott Meyers mentions in his Effective Modern
            //       C++ book, that deleted functions should generally
            //       be public as it results in better error messages
            //       due to the compilers behavior to check accessibility
            //       before deleted status

        private:

            CFCBMain()
            {
                
            };

        public:
            
            ~CFCBMain ()
            {
                if (m_exit_thread == false)
                {
                    uninit();
                }
            };
                

        public:

            bool init ();
            bool uninit ();

            void loopScheduler();

            /* cannot connect to de comm*/
            void alertDroneEngageOffline ();

            /**
             * @brief C4g/F6: config-gated comm-loss flight failsafe - drives
             *  the configured mode over the FC link once per comm-offline
             *  edge. Fired from alertDroneEngageOffline() (the de_comm
             *  Module_ID socket-status broadcast) and from d_cl_off_*
             *  Sync_EventFire events when de_comm emits them to modules.
             *  No-op unless failsafe_on_comm_lost is set in the config.
             */
            void applyCommLostFailsafe ();

            /**
             * @brief clears the comm-loss failsafe latch on a comm-online
             *  edge (socket status REGISTERED or a d_cl_on event) so the
             *  next offline edge can fire it again.
             */
            void resetCommLostFailsafe ();

            /// MP-0432: is the comm-loss flight failsafe armed in the
            /// config - the owned hold's bound check reads it
            bool getFailsafeOnCommLost () const
            {
                return m_failsafe_on_comm_lost;
            }

            const ANDRUAV_VEHICLE_INFO& getAndruavVehicleInfo ()
            {
                return m_andruav_vehicle_info;
            }

            bool requestFlightMode (const int& andruav_unit_mode, const std::string& command_source);
            bool isFlightControllerCommandSupported (const betaflight::CommandCapability capability, std::string *refusal_reason = nullptr) const;
            bool isMissionControlAllowed (std::string *refusal_reason = nullptr) const;
            bool isRawMavlinkCommandSupported (const mavlink_message_t& mavlink_message, std::string *refusal_reason = nullptr) const;

            
            


        public:

            

            void releaseRemoteControl();
            void updateRemoteControlChannels(const int16_t rc_channels[RC_CHANNELS_MAX]);
            void updateTrackingControlChannels(const int16_t rc_channels_tracker[RC_CHANNEL_TRACKING_COUNT]);

            void adjustRemoteJoystickByMode(RC_SUB_ACTION rc_sub_action);
            void remoteControlSignal();
            void centerRemoteControl();
            void freezeRemoteControl();
            void enableRemoteControl();
            void enableRemoteControlGuided();
            /**
             * @brief Set the PartyID & GroupID
             * 
             * @param party_id 
             * @param group_id 
             */
            void setPartyID (const std::string& party_id, const std::string& group_id) 
            {
                m_andruav_vehicle_info.party_id = party_id;
                m_andruav_vehicle_info.group_id = group_id;
            }

            
            
            void setStreamingLevel (const int& streaming_level);

            /**
             * @details Re-reads the live CConfigFile JSON (updated by
             * CONFIG_ACTION_APPLY_CONFIG) into m_jsonConfig and re-applies the
             * runtime-tunable telemetry optimization keys. Lightweight — does
             * NOT reconnect the FCB or reload module parameters; that heavier
             * path runs in the fileUpdated() block on the main loop.
             */
            void applyRuntimeConfig ();

            bool isFCBConnected () const { return m_fcb_connected;}; 
            
            const RCMAP_CHANNELS_MAP_INFO_STRUCT getRCChannelsMapInfo() const
            {
                return m_rcmap_channels_info;
            };

            // DRONEENGAGE_PILOT control methods
            void updateDEPilotOperations();

            /**
             * @brief called when receive {@link TYPE_AndruavSystem_UDPProxy @endlink} to 
             * add update udpProxy database and creates a UDP socket. 
             * 
             * @param enabled 
             * @param udp_ip1 
             * @param udp_port1 
             * @param udp_ip2 
             * @param udp_port2 
             */
            void updateUDPProxy(const bool& enabled, const std::string&udp_ip1, const int& udp_port1, const std::string&udp_ip2, const int& udp_port2, const std::string& token_base64url);

            /**
             * @brief sends udpProxy socket info to another party to start communication with me.
             * send only one socket info not the one that I use here to communicate.
             * 
             * @param target_party_id 
             */
            void sendUdpProxyStatus (const std::string& target_party_id);

            /**
             * @brief in future there maybe multiple udp proxy for multiple purpose. for now
             * this message will return true of there is a single udpProxy enabled.
             * 
             * @return true 
             * @return false 
             */
            bool isUdpProxyMavlinkAvailable () const;

            /**
             * @brief Pause UDP Proxy without stoping or deleting it.
             * 
             * @param paused 
             */
            void pauseUDPProxy (const bool paused);

            void requestChangeUDPProxyClientPort(const uint16_t udp_proxy_fixed_port);

        public:
            void OnHeartBeat ();
            void OnCommandLong (const mavlink_command_long_t& command_long);
            
        // Events implementation of mavlinksdk::CMavlinkEvents
        public:
            void OnMessageReceived (const mavlink_message_t& mavlink_message, const bool& processed_by_vehicle = true) override;           
            void OnConnected (const bool& connected) override;
            void OnHeartBeat_First (const mavlink_heartbeat_t& heartbeat) override;
            void OnHeartBeat_Resumed (const mavlink_heartbeat_t& heartbeat) override ;
            void OnBoardRestarted () override;
            void OnArmed (const bool& armed, const bool& ready_to_arm) override;
            void OnFlying (const bool& isFlying) override;
            void OnStatusText (const std::uint8_t& severity, const std::string& status) override;
            void OnMissionAckUnsolicited (const int& result, const int& mission_type) override;
            void noteProxyMissionWrite (const mavlink_message_t& mavlink_message, const uint64_t now_us);
            void OnModeChanges(const uint32_t& custom_mode, const int& firmware_type, const MAV_AUTOPILOT& autopilot) override;
            void OnHomePositionUpdated(const mavlink_home_position_t& home_position)  override;
            void OnServoOutputRaw(const mavlink_servo_output_raw_t& servo_output_raw, const bool& changed)  override;
            void OnMissionACK (const int& result, const int& mission_type, const std::string& result_msg)override;
            void OnACK (const int& acknowledged_cmd, const int& result, const std::string& result_msg) override;
            void OnCommandProgress (const int& command, const int& progress) override;
            void OnWaypointReached(const int& seq) override;
            void OnWayPointReceived(const mavlink_mission_item_int_t& mission_item_int) override;
            void OnWayPointsLoadingProgress (const int& items_read, const int& items_total) override;
            void OnWayPointsLoadingAborted () override;
            void OnWayPointsLoadingCompleted () override;
            void OnMissionSaveFinished (const int& result, const int& mission_type, const std::string& result_msg) override;            
            void OnMissionCurrentChanged (const mavlink_mission_current_t& mission_current) override;
            void OnParamReceived(const std::string& param_name, const mavlink_param_value_t& param_message, const bool& changed, const bool &load_parameters_1st_iteration) override;
            void OnParamReceivedCompleted() override;
            void OnHighLatencyModeChanged (const int& latency_mode) override;
            void OnHighLatencyMessageReceived (const int& latency_mode) override;
            void OnEKFStatusReportChanged (const mavlink_ekf_status_report_t& ekf_status_report) override;
            void OnVibrationChanged (const mavlink_vibration_t& vibration) override;
            void OnADSBVechileReceived (const mavlink_adsb_vehicle_t& adsb_vehicle) override;
            void OnDistanceSensorChanged (const mavlink_distance_sensor_t& distance_sensor) override;        
            
            // called from main
            void OnConnectionStatusChangedWithAndruavServer (const int status) override;
        
        
        // Events implementation of de::comm::CCallBack_UdpProxy
        public:
            void OnMessageReceived (const de::comm::CUDPProxy * udp_proxy, const char *, int len) override;

        private: 
            void initVehicleChannelLimits();
            /// reads failsafe_on_comm_lost / failsafe_on_comm_lost_mode from
            /// m_jsonConfig (init() and applyRuntimeConfig() share it)
            void applyCommLostFailsafeConfig();
            /// MP-0460: attaches/detaches the FC-leg signing context on the
            /// MAVLink channel statuses (COMM_0..COMM_2). COMM_0 is also the
            /// channel every mavlink_msg_*_pack()/encode() finalizes on, so
            /// attaching there signs all packed outbound frames; the parse
            /// side verifies inbound frames.
            void applyFCSigning();
            /// sends SETUP_SIGNING to the FC - idempotent; resent while the
            /// link reports no heartbeat so a restarted FC re-arms signing
            void sendFCSetupSigning();
            /// per-second tick from loopScheduler: resend SETUP_SIGNING
            /// while disconnected and report frames the signature check
            /// dropped.
            void updateFCSigning();
            /// starts, restarts or stops the separate Betaflight MSP link
            /// from betaflight_msp in the module config. It is a no-op in
            /// the ArduPilot/PX4 binary.
            void applyBetaflightMspLinkConfig();
            betaflight::ModuleFlightControllerFamily getModuleFlightControllerFamily() const;
            betaflight::ControlAuthorization getControlAuthorization() const;
            void reportBetaflightModeCommandTerminal();
     
        private:
            mavlinksdk::CMavlinkSDK& m_mavlink_sdk = mavlinksdk::CMavlinkSDK::getInstance();
            de::fcb::CFCBFacade& m_fcb_facade = de::fcb::CFCBFacade::getInstance();
            de::fcb::CMavlinkTrafficOptimizer& m_mavlink_optimizer = de::fcb::CMavlinkTrafficOptimizer::getInstance();
            
        private:
            int getConnectionType () const; 
            bool connectToFCB ();
            void readConfigParameters();
            
            
            void calculateChannels(const int16_t scaled_channels[MAX_RC_CHANNELS], const bool ignode_dead_band, uint16_t *output);
            void update_rcmap_info();
            void checkBlockedStatus();
            /// sends the current armed/flying state as DRONE_* events -
            /// shared by the DRONE_CONNECTED replay (DE-0187) and the
            /// slow periodic replay (DE-0200)
            void sendVehicleStateReplay();
            /**
             * @brief emulate a camera for ardupilot.
             * 
             */
            void heartbeatCamera ();

        private:
            Json_de m_jsonConfig;
            int m_connection_type;
            

            ANDRUAV_VEHICLE_INFO m_andruav_vehicle_info;
            
            RCMAP_CHANNELS_MAP_INFO_STRUCT m_rcmap_channels_info;

            /**
             * @brief Andruav units subscribed in telemetry streaming.
             * 
             */
            std::vector<std::unique_ptr<de::fcb::ANDRUAV_UNIT_STRUCT>> m_TelemetryUnits;
            

            bool m_exit_thread = true;
            std::thread m_scheduler_thread;
            u_int64_t m_last_start_flying =0 ;
            u_int64_t m_counter =0;


            bool m_fcb_connected = false;
            bool m_enable_udp_telemetry_in_config = false; // defined in config file.
            bool m_udp_proxy_requested_enabled = false;
            /// when true, only MAVLink2 frames with a valid signature are
            /// forwarded from the UDP proxy to the FC.
            bool m_udp_proxy_signing_required = false;
            de::comm::CUDPProxySigning m_udp_proxy_signer;
            /// MP-0460: MAVLink2 signing on the FC link itself. Set by a
            /// valid 64-hex fc_signing_key in the config; absent key keeps
            /// the unsigned link as today.
            bool m_fc_signing_wanted = false;
            /// fc_signing_key present but not a valid 64-hex key - fail
            /// closed: a never-matching signing context is installed on the
            /// communicator so it drops every FC-link frame both ways.
            bool m_fc_signing_blocked = false;
            de::comm::CUDPProxySigning m_fc_signer;
            /// all-zero contexts installed when m_fc_signing_blocked is set
            mavlink_signing_t m_fc_signing_drop {};
            mavlink_signing_streams_t m_fc_signing_drop_streams {};
            /// last SETUP_SIGNING send (monotonic) - resent while the link
            /// is down so a rebooted FC re-arms its side of the signing
            uint64_t m_fc_last_setup_signing_us = 0;
            /// running total of FC-link signing drops at last report
            uint32_t m_fc_last_parse_errors = 0;
            bool m_saved_tasks_reloaded = false;
            bool m_reload_tasks_on_every_reconnect = false; // defined in config file.
            bool m_failsafe_on_comm_lost = false; // defined in config file.
            /// ANDRUAV_UNIT_MODE the comm-loss failsafe drives (config
            /// failsafe_on_comm_lost_mode name resolved at config read)
            int m_failsafe_on_comm_lost_mode = VEHICLE_MODE_RTL;
            std::string m_failsafe_on_comm_lost_mode_name = "rtl";
            /// one failsafe fire per comm-offline edge - reset on comm online
            bool m_comm_lost_failsafe_fired = false;
            uint16_t m_udp_telemetry_fixed_port = 0;
            uint64_t m_last_access_telemetry = 0;
            /// last time a waypoint read-progress frame went out - the GCS
            /// gets the first 0/total at once, then at most ~1 per second
            uint64_t m_last_wp_progress_us = 0;
            /// last time the UDP proxy carried a mission write (MISSION_COUNT,
            /// item or CLEAR_ALL) from the external GCS to the FC - an
            /// unsolicited MISSION_ACK only means "foreign mission" after one
            /// (Mission Planner's guided "Fly To Here" is ACKed the same way)
            std::atomic<uint64_t> m_proxy_mission_write_us {0};
            ANDRUAV_UDP_PROXY m_udp_proxy;


            mavlinksdk::CVehicle &m_vehicle = mavlinksdk::CVehicle::getInstance();
            betaflight::BetaflightModeCommandTracker m_betaflight_mode_tracker;
            
            
            /**
            * @brief servo channel used for sending events
            * 
            */
    
    };
}
}
#endif