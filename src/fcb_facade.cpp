#include <math.h>       /* floor */
#include <memory>
#include <thread>
#include <mutex>
#include "./de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;
#include "./de_common/helpers/helpers.hpp"
#include "./de_common/helpers/colors.hpp"
#include "./de_common/de_databus/messages.hpp"

#include "fcb_facade.hpp"
#include "fcb_main.hpp"
#include "fcb_traffic_optimizer.hpp"
#include "./mission/missions.hpp"
#include "./swarm/fcb_swarm_manager.hpp"
#include "./swarm/fcb_swarm_leader.hpp"
#include "./swarm/fcb_swarm_follower.hpp"
#include "./mission/mission_manager.hpp"
#include "./de_pilot/fcb_de_pilot_manager.hpp"


using namespace de::fcb;

/**
/// @brief This is an internal command that communicator will extend i.e. will add extra fields to this messages.
/// Communicator can resend it directly or choose to send it later 
/// based on logic implemented in the communicator module.
/// @param target_party_id 
*/
void CFCBFacade::API_IC_sendID(const std::string&target_party_id)  const
{
    
    
    /*
         VT : vehicle type
         FM : flying mode
         GM : gps mode
         FI : use FCB
        [AR]: arming_status                       // optional 
        [FL]: is flying                           // optional
         SD : shutdown
         TP : telemetry protocol
         [z]: flying last start time              // optional 
         [a]: flying total duration.              // optional 
         [b]: is in cv tracking mode.             // optional 
          C : manual TX blocked mode subAction    
          B : is GCSBlocked
          o : leader formation -if I am a leader.
          q : partyID I follow. -if I am following someone.

    */
    CFCBMain&  fcbMain = CFCBMain::getInstance();
    swarm::CSwarmManager& fcb_swarm_manager = swarm::CSwarmManager::getInstance();

        
    const ANDRUAV_VEHICLE_INFO& andruav_vehicle_info = fcbMain.getAndruavVehicleInfo();

    uint8_t arming_status = 0; // Initialize arm_status

    // Set bit 0 if ready to arm
    if (andruav_vehicle_info.is_ready_to_arm) {
        arming_status |= (1 << 0); // Set bit 0
    }

    // Set bit 1 if armed
    if (andruav_vehicle_info.is_armed) {
        arming_status |= (1 << 1); // Set bit 1
    }

    Json_de message =
        {
            {"VT", andruav_vehicle_info.vehicle_type},     
            {"FM", andruav_vehicle_info.flying_mode},     
            {"AP", andruav_vehicle_info.autopilot},
            {"GM", andruav_vehicle_info.gps_mode},
            {"FI", andruav_vehicle_info.use_fcb},
            {"AR", arming_status},
            {"FL", andruav_vehicle_info.is_flying},
            {"TP", fcbMain.isFCBConnected()?TelemetryProtocol_DroneKit_Telemetry:TelemetryProtocol_No_Telemetry},
            //{"SD", false},
            {"z", andruav_vehicle_info.flying_last_start_time / 1000},
            {"a", andruav_vehicle_info.flying_total_duration / 1000},
            {"b", andruav_vehicle_info.is_tracking_mode},
            {"C", andruav_vehicle_info.rc_sub_action},
            {"B", andruav_vehicle_info.is_gcs_blocked},
            {"DE", de::fcb::depilot::CDEPilotManager::getInstance().getActive()},
            {"DO", (int)de::fcb::depilot::CDEPilotManager::getInstance().getCurrentOperation()},

            {"n", (int)fcb_swarm_manager.getFormationAsFollower()},
            {"o", (int)fcb_swarm_manager.getFormationAsLeader()},
            {"q", fcb_swarm_manager.getLeader()}
        };
        

        

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_ID, true);
    
    return ;
}

void CFCBFacade::sendHeartBeat(const std::string& target_party_id) const
{
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();
    mavlink_message_t mavlink_message;

    const mavlink_heartbeat_t& heartbeat = m_vehicle.getMsgHeartBeat();
    mavlink_msg_heartbeat_encode(sys_id, comp_id, &mavlink_message, &heartbeat);
    sendMavlinkData (target_party_id, mavlink_message);
}

void CFCBFacade::sendHighLatencyInfo(const std::string&target_party_id) const 
{
    
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();
    mavlink_message_t mavlink_message;

    const int mode = m_vehicle.getHighLatencyMode();
    
    switch (mode)
    {
        case 0:
        {   // no high latency info ... construct one from available info.

            const mavlink_heartbeat_t& heartbeat = m_vehicle.getMsgHeartBeat();
            const mavlink_gps_raw_int_t& gps = m_vehicle.getMSGGPSRaw();
            const mavlink_global_position_int_t&  gpos = m_vehicle.getMsgGlobalPositionInt();
            const mavlink_nav_controller_output_t& nav_controller = m_vehicle.getMsgNavController();
            const mavlink_attitude_t& attitude = m_vehicle.getMsgAttitude();
            const mavlink_battery_status_t& battery_status = m_vehicle.getMsgBatteryStatus();
            const mavlink_vfr_hud_t& vfr_hud = m_vehicle.getMsgVFRHud();

            nav_controller.target_bearing;
            mavlink_high_latency2_t high_latency2;
            memset(&high_latency2,0,sizeof(mavlink_high_latency2_t));
            
            high_latency2.timestamp=(get_time_usec()/1000) & 0xffffffff; //millis
            high_latency2.type = heartbeat.type;
            high_latency2.autopilot = heartbeat.autopilot;
            high_latency2.custom_mode = heartbeat.custom_mode;
            high_latency2.airspeed = vfr_hud.airspeed;
            high_latency2.groundspeed = vfr_hud.groundspeed;
            high_latency2.latitude = gpos.lat;
            high_latency2.longitude = gpos.lon;
            high_latency2.altitude = gpos.alt;
            high_latency2.heading = vfr_hud.heading;
            high_latency2.battery = battery_status.battery_remaining;
            high_latency2.wp_num = de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().current_waypoint;
            high_latency2.target_distance = nav_controller.wp_dist;
            mavlink_msg_high_latency2_encode(sys_id, comp_id, &mavlink_message, &high_latency2);

            mavlink_high_latency_t high_latency;
            memset(&high_latency,0,sizeof(mavlink_high_latency_t));
            
    
            high_latency.custom_mode = heartbeat.custom_mode;
            high_latency.airspeed = vfr_hud.airspeed;
            high_latency.groundspeed = vfr_hud.groundspeed;
            high_latency.latitude = gpos.lat;
            high_latency.longitude = gpos.lon;
            high_latency.altitude_amsl = gpos.alt;
            high_latency.heading = vfr_hud.heading;
            high_latency.gps_nsat = gps.satellites_visible;
            high_latency.gps_fix_type = gps.fix_type;
            high_latency.battery_remaining = battery_status.battery_remaining;
            high_latency.wp_distance = nav_controller.wp_dist;
            high_latency.wp_num = de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().current_waypoint;
            high_latency.roll = attitude.roll;
            high_latency.pitch = attitude.pitch;
            
            
            mavlink_msg_high_latency_encode(sys_id, comp_id, &mavlink_message, &high_latency);
        };
        break;

        case MAVLINK_MSG_ID_HIGH_LATENCY:
        {
            if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_HIGH_LATENCY) != MESSAGE_UNPROCESSED) return ;
            m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_HIGH_LATENCY,MESSAGE_PROCESSED);
            const mavlink_high_latency_t& high_latency = m_vehicle.getHighLatency();
            mavlink_msg_high_latency_encode(sys_id, comp_id, &mavlink_message, &high_latency);
        }
        break;

        case MAVLINK_MSG_ID_HIGH_LATENCY2:
        {
            if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_HIGH_LATENCY2) != MESSAGE_UNPROCESSED) return ;
            m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_HIGH_LATENCY2,MESSAGE_PROCESSED);
            const mavlink_high_latency2_t& high_latency2 = m_vehicle.getHighLatency2();   
            mavlink_msg_high_latency2_encode(sys_id, comp_id, &mavlink_message, &high_latency2);
        }
        break;
    }
    
    sendMavlinkData (target_party_id, mavlink_message);
}


void CFCBFacade::sendEKFInfo(const std::string&target_party_id) const
{
    
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_EKF_STATUS_REPORT) != MESSAGE_UNPROCESSED) 
    return ;
   
    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_EKF_STATUS_REPORT,MESSAGE_PROCESSED);

    const mavlink_ekf_status_report_t&  ekf_status_report = m_vehicle.getEkf_status_report();
    mavlink_msg_ekf_status_report_encode(sys_id, comp_id, &mavlink_message, &ekf_status_report);
    
    sendMavlinkData (target_party_id, mavlink_message);

    return ;
}

void CFCBFacade::sendVibrationInfo(const std::string&target_party_id) const
{
    
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_VIBRATION) != MESSAGE_UNPROCESSED) 
    return ;

    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_VIBRATION,MESSAGE_PROCESSED);

    const mavlink_vibration_t&  vibration = m_vehicle.getVibration();
    mavlink_msg_vibration_encode(sys_id, comp_id, &mavlink_message, &vibration);
    
    sendMavlinkData (target_party_id, mavlink_message);

    return ;
}
            
void CFCBFacade::sendGPSInfo(const std::string&target_party_id)  const
{
    /*
        3D          : int 3D fix
        GS          : bool GPS internal from FCB or external "injected"
        SATC        : satellite count
        [g]         : ground altitude
        [p]         : location exists
        [la]        : latitude
        [ln]        : longitude
        [a]         : relative altitude
        [pa]        : predicted latitude
        [pn]        : predicted longitude
        [s]         : speed m/s
        [b]         : bearing
        [c]         : accuracy
    */

    
    
    if (m_vehicle.getHighLatencyMode()!=0) return ;
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message[3];
    int i=0;

    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_GLOBAL_POSITION_INT) == MESSAGE_UNPROCESSED) 
    {
        m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_GLOBAL_POSITION_INT,MESSAGE_PROCESSED);
        const mavlink_global_position_int_t&  gpos = m_vehicle.getMsgGlobalPositionInt();
        mavlink_msg_global_position_int_encode(sys_id, comp_id, &mavlink_message[i], &gpos);
        ++i;
    }
   
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_GPS_RAW_INT) == MESSAGE_UNPROCESSED) 
    {
        m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_GPS_RAW_INT,MESSAGE_PROCESSED);
        const mavlink_gps_raw_int_t& gps = m_vehicle.getMSGGPSRaw();
        mavlink_msg_gps_raw_int_encode(sys_id, comp_id, &mavlink_message[i], &gps);
        ++i;
    }
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_GPS2_RAW) == MESSAGE_UNPROCESSED)
    {
        m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_GPS2_RAW,MESSAGE_PROCESSED);
        const mavlink_gps2_raw_t& gps2 = m_vehicle.getMSGGPS2Raw();
        mavlink_msg_gps2_raw_encode(sys_id, comp_id, &mavlink_message[i], &gps2);
        ++i;
    }
    
    
    sendMavlinkData_Packed (target_party_id, mavlink_message, i, false);

    return ;
}


void CFCBFacade::sendWindInfo (const std::string&target_party_id) const
{
    
    
    if (m_vehicle.getHighLatencyMode()!=0) return ;
    
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_WIND) != MESSAGE_UNPROCESSED) return ;
    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_WIND,MESSAGE_PROCESSED);

    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    const mavlink_wind_t& wind = m_vehicle.getMsgWind();
    mavlink_msg_wind_encode(sys_id, comp_id, &mavlink_message, &wind);
    
    sendMavlinkData (target_party_id, mavlink_message);

    return ;
}


void CFCBFacade::sendTerrainReport (const std::string&target_party_id) const
{
    
    
    if (m_vehicle.getHighLatencyMode()!=0) return ;
    
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_TERRAIN_REPORT) != MESSAGE_UNPROCESSED) return ;
    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_TERRAIN_REPORT,MESSAGE_PROCESSED);

    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    const mavlink_terrain_report_t& terrain_report = m_vehicle.getTerrainReport();
    mavlink_msg_terrain_report_encode(sys_id, comp_id, &mavlink_message, &terrain_report);
    
    sendMavlinkData (target_party_id, mavlink_message);

    return ;
    
}


void CFCBFacade::sendADSBVehicleInfo(const std::string&target_party_id) const
{
    
    
    if (m_vehicle.getHighLatencyMode()!=0) return ;
    
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_ADSB_VEHICLE) != MESSAGE_UNPROCESSED) return ;
    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_WIND,MESSAGE_PROCESSED);

    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    const mavlink_adsb_vehicle_t& adsb_vehicle = m_vehicle.getADSBVechile();
    mavlink_msg_adsb_vehicle_encode(sys_id, comp_id, &mavlink_message, &adsb_vehicle);
    
    sendMavlinkData (target_party_id, mavlink_message);

    return ;
}

void CFCBFacade::sendDistanceSensorInfo(const std::string&target_party_id,const mavlink_distance_sensor_t& distance_sensor) const 
{
    
    
    if (m_vehicle.getHighLatencyMode()!=0) return ;
    
    // this is not accurate check as there are many messages of different orientation with the same id
    // but if we send them all then it is safe to check this.
    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_DISTANCE_SENSOR) != MESSAGE_UNPROCESSED) return ;
    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_DISTANCE_SENSOR,MESSAGE_PROCESSED);

    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    mavlink_msg_distance_sensor_encode(sys_id, comp_id, &mavlink_message, &distance_sensor);
    
    sendMavlinkData (target_party_id, mavlink_message);

    return ;
}

void CFCBFacade::sendDistanceSensorInfo(const std::string&target_party_id) const
{

}


void CFCBFacade::sendLocationInfo () const 
{
    /*
        la          : latitude   [degE7]
        ln          : longitude  [degE7]
        a           : absolute altitude
        r           : relative altitude
    */
    
    
    mavlinksdk::CVehicle&  vehicle =  mavlinksdk::CVehicle::getInstance();
    const mavlink_global_position_int_t&  gpos = vehicle.getMsgGlobalPositionInt();
    const mavlink_gps_raw_int_t& gps = vehicle.getMSGGPSRaw();

    // No FC position to report: without a heartbeat the cached gpos is a
    // stale (or never-set) value, and a (0,0) fix is not a real position.
    // Emitting it anyway fights other location modules on the bus
    // (e.g. andruav_phone) - de_comm is last-write-wins and this 300 ms
    // stream wins. Silent module = the other source owns the unit position.
    if (!vehicle.isFCBConnected()) return;
    if ((gpos.lat == 0) && (gpos.lon == 0)) return;

    Json_de message=
    {
        {"la", gpos.lat},           // latitude   [degE7]
        {"ln", gpos.lon},           // longitude  [degE7]
        {"a", gpos.alt},            // absolute altitude in mm
        {"r", gpos.relative_alt},    // relative altitude in mm
        {"ha", gps.h_acc},          // position uncertanty in mm
        {"v_acc", gps.v_acc},       // altitude uncertainty in mm (UINT32_MAX = unknown)
        {"vel_acc", gps.vel_acc},   // speed uncertainty in mm/s (UINT32_MAX = unknown)
        {"y", gps.yaw},             // yaw in cdeg
        // {"gs", groundspeed}, // ground speed
        // {"ws", windspeed}   
    };

    m_module.sendJMSG ("", message, TYPE_AndruavModule_Location_Info, false);
    
    
}

/**
 * @brief sends mavlink @link mavlink_attitude_t @endlink @link mavlink_nav_controller_output_t @endlink
 * 
 * @param target_party_id 
 */
void CFCBFacade::sendNavInfo(const std::string&target_party_id)  const
{
    
    
    if (mavlinksdk::CVehicle::getInstance().getHighLatencyMode()!=0) return ;
               
    const mavlink_attitude_t& attitude = m_vehicle.getMsgAttitude();
    const mavlink_nav_controller_output_t& nav_controller = m_vehicle.getMsgNavController();
    const mavlink_vfr_hud_t& vfr_hud = m_vehicle.getMsgVFRHud();
    
    
    // Send Mavlink
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    //mavlink_message_t mavlink_message1, mavlink_message2, mavlink_message3;
    mavlink_message_t mavlink_message[3];
    
    // roll - pitch - yaw - rollspeed - pitchspeed - yawspeed
    mavlink_msg_attitude_encode(sys_id, comp_id, &mavlink_message[0], &attitude);
    // nav_roll - nav_pitch - nav_bearing - target_bearing - wp_dist - alt_error - aspd_error - xtrack_error
    mavlink_msg_nav_controller_output_encode(sys_id, comp_id, &mavlink_message[1], &nav_controller);
    // airpeed - groundspeed - heading - throttle - alt - climb
    mavlink_msg_vfr_hud_encode(sys_id, comp_id, &mavlink_message[2], &vfr_hud);

    sendMavlinkData_Packed (target_party_id, mavlink_message, 3, false);
    
    return ;
}

/**
 * @brief Send complete list of parameters in chunks.
 * 
 * @param target_party_id 
 */
void CFCBFacade::sendParameterList (const std::string&target_party_id) const 
{
    
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    	
    mavlinksdk::CMavlinkParameterManager &parameter_manager =  mavlinksdk::CMavlinkParameterManager::getInstance();
    if (!parameter_manager.isParametersListAvailable())
    {
        sendErrorMessage(std::string(), 0, ERROR_TYPE_LO7ETTA7AKOM, NOTIFICATION_TYPE_WARNING, std::string("Still Loading Parameters."));
        return ;
    }
    const std::map<std::string, mavlink_param_value_t>& parameters_list = parameter_manager.getParametersList();
    
    char buf[600];
    unsigned total_length =0;

    for (auto it = parameters_list.begin(); it != parameters_list.end(); it++)
    {
        mavlink_param_value_t param_message = it->second;
        mavlink_msg_param_value_encode(sys_id, comp_id, &mavlink_message, &param_message);
        unsigned len = mavlink_msg_to_send_buffer((uint8_t*)&buf[total_length], &mavlink_message);
        total_length += len;

        std::cout << it->first << " len:" << std::to_string(len) << " value:" <<std::to_string(param_message.param_value) << std::endl;

        if (total_length > 500)
        {
            m_module.sendBMSG (target_party_id, buf, total_length, TYPE_AndruavMessage_MAVLINK, false, Json_de());
            total_length = 0;
        }
    }

    if (total_length >0)
    {
        m_module.sendBMSG (target_party_id, buf, total_length, TYPE_AndruavMessage_MAVLINK, false, Json_de());
    }
}

/**
 * @brief Send single parameter.
 * 
 * @param target_party_id 
 * @param param_message 
 */
void CFCBFacade::sendParameterValue (const std::string&target_party_id, const mavlink_param_value_t& param_message) const 
{
    
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    mavlink_message_t mavlink_message;
    
    mavlink_msg_param_value_encode(sys_id, comp_id, &mavlink_message, &param_message);

    sendMavlinkData (target_party_id, mavlink_message);

    return ;
}

void CFCBFacade::sendPowerInfo(const std::string&target_party_id)  const
{

    
    if (m_vehicle.getHighLatencyMode()!=0) return ;
    
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    
    mavlink_message_t mavlink_message[2];
    int i=0;

    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_BATTERY_STATUS) == MESSAGE_UNPROCESSED) 
    {
        m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_BATTERY_STATUS,MESSAGE_PROCESSED);
        const mavlink_battery_status_t& battery_status = m_vehicle.getMsgBatteryStatus();    
        mavlink_msg_battery_status_encode(sys_id, comp_id, &mavlink_message[i], &battery_status);
        ++i;
    }


    if (m_vehicle.getProcessedFlag(MAVLINK_MSG_ID_BATTERY2) == MESSAGE_UNPROCESSED) 
    {
        m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_BATTERY2,MESSAGE_PROCESSED);
        const mavlink_battery2_t& battery2 = m_vehicle.getMsgBattery2Status();    
        mavlink_msg_battery2_encode(sys_id, comp_id, &mavlink_message[i], &battery2);
        ++i;
    }


    sendMavlinkData_Packed(target_party_id, mavlink_message, i, false);
    
    return ;
}




void CFCBFacade::sendMissionCurrent(const std::string&target_party_id) const
{
    

    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();

    
    mavlink_message_t mavlink_message[2];
    
    const mavlink_mission_current_t mission_current = mavlinksdk::CMavlinkWayPointManager::getInstance().getMissionCurrent();

    // you do not need to do the following check as you can resent this message to different GCS once then become online.
    // there is no obsolete message here.
    //if (vehicle.getProcessedFlag(MAVLINK_MSG_ID_MISSION_COUNT) == MESSAGE_UNPROCESSED) 
    m_vehicle.setProcessedFlag(MAVLINK_MSG_ID_MISSION_COUNT,MESSAGE_PROCESSED);
    mavlink_msg_mission_current_encode(sys_id, comp_id, &mavlink_message[0], &mission_current);
    
    const mavlink_mission_count_t mission_count = mavlinksdk::CMavlinkWayPointManager::getInstance().getMissionCount();
    mavlink_msg_mission_count_encode(sys_id, comp_id, &mavlink_message[1], &mission_count);
    
    // send current mission + mission count.
    sendMavlinkData_Packed(target_party_id, mavlink_message, 2, false);

}


void CFCBFacade::sendHomeLocation(const std::string&target_party_id)  const
{
    
    const mavlink_home_position_t& home = m_vehicle.getMsgHomePosition();
    
    /*
        T : latitude in xx.xxxxx
        O : longitude in xx.xxxxx
        A : altitude in meters
    */
    Json_de message=
    {
        {"T", home.latitude / 1e7},
        {"O", home.longitude / 1e7},
        {"A", home.altitude / 1000.0f}
    };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_HomeLocation, false);
    
    return ;
}

/**
* @brief Send points of destination guided point or swarm location or similar destination points.
* @details This function sends destination points after confirmed from FCB.
* GCS sends these points to de and then oavos sends it to FCB then de should send it back to gcs as a confirmation.
*/
void CFCBFacade::sendFCBTargetLocation(const std::string&target_party_id, const double &latitude, const double &longitude, const double &altitude, const int &target_type) const
{
    
    
    
    /*
        T : latitude in xx.xxxxx
        O : longitude in xx.xxxxx
        A : altitude in meters
    */
    Json_de message=
    {
        {"P", target_type},
        {"T", latitude},
        {"O", longitude},
        {"A", altitude}
    };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_DistinationLocation, false);
    
    return ;
}


std::mutex g_pages_mutex;

/**
* @details Chunked Waypoint version
* In this version field "i" is mandatory
* "i" = WAYPOINT_CHUNK except the last one is WAYPOINT_LAST_CHUNK
* A chunk may contain zero or more waypoints.
* "n" represents number of waypoint in the chunk.
* waypoints are numbered zero-based in each chunk.
*/
void CFCBFacade::sendWayPoints(const std::string&target_party_id) const
{

    
    
    std::lock_guard<std::mutex> guard(g_pages_mutex);
    
    const mission::ANDRUAV_UNIT_MISSION& andruav_missions = de::fcb::mission::CMissionManager::getInstance().getAndruavMission(); 
    const std::size_t length = andruav_missions.mission_items.size();
    

    if (length ==0)
    {
        Json_de message =
        {
            {"n", 0}
        };

        m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_WayPoints, false);
        
        return ;
    }

    //Note: you can put any  number here. as UDP connection now in de_common/de_databus handles chunks implicitly.
    #define MAX_WAYPOINT_CHUNK  20

    // walk the map in seq order: a read-back can be sparse (an interrupted or
    // interleaved transfer) - never assume keys 0..length-1 exist
    auto it = andruav_missions.mission_items.begin();
    for (std::size_t i=0; i< length; i+=MAX_WAYPOINT_CHUNK)
    {
        Json_de message;
        int lastsentIndex = 0;
        for (int j =0; (j<MAX_WAYPOINT_CHUNK) && (it != andruav_missions.mission_items.end()); ++j, ++it)
        {
            mission::CMissionItem *mi= it->second.get();
            if (mi == nullptr) continue;
            
            Json_de message_item = mi->getAndruavMission();
            message[std::to_string(lastsentIndex)] = message_item;
            
            lastsentIndex++;   
        }

        message ["n"] = lastsentIndex;
        if (it == andruav_missions.mission_items.end())
        {
            message["i"] = WAYPOINT_LAST_CHUNK;
        }
        else
        {
            message["i"] = WAYPOINT_CHUNK;
        }

        m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_WayPoints, false);
        
    }

    #undef MAX_WAYPOINT_CHUNK
 
    return ;
}

/**
* @details Waypoint read-progress frame on TYPE_AndruavMessage_WayPoints:
* {n:0, i:WAYPOINT_PROGRESS, ph:phase, c:items_read, t:items_total}.
* Carries no waypoint items; old GCS clients ignore it.
*/
void CFCBFacade::sendWayPointsProgress(const std::string&target_party_id, const std::string& phase, const int& items_read, const int& items_total) const
{
    Json_de message =
    {
        {"n", 0},
        {"i", WAYPOINT_PROGRESS},
        {"ph", phase},
        {"c", items_read},
        {"t", items_total}
    };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_WayPoints, false);

    return ;
}

std::int64_t CFCBFacade::sendUdpProxyMavlink(const mavlink_message_t& mavlink_message, de::comm::CUDPProxy& udp_client, de::comm::CUDPProxySigning * proxy_signer) const
{

     char buf[300];
    // Translate message to buffer
	int len;
	if ((proxy_signer != nullptr) && (proxy_signer->isReady()))
	{
		len = proxy_signer->signToBuffer(mavlink_message, (uint8_t*)buf, (int)sizeof(buf));
	}
	else
	{
		len = (int)mavlink_msg_to_send_buffer((uint8_t*)buf, &mavlink_message);
	}
	if ((len < 0) || (len >= 300))
	{
		std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR LEN = " << std::to_string(len) << _NORMAL_CONSOLE_TEXT_ << std::endl;
		return (std::int64_t)(-1);
	}


    return udp_client.sendMSG (buf, len);
}



/**
 * @brief Forwards a COMMAND_ACK progress update (MAV_RESULT_IN_PROGRESS) to
 * the GCS as a raw mavlink frame over TYPE_AndruavMessage_MAVLINK - the same
 * channel sendNavInfo telemetry uses. progress 255 (unknown) is not forwarded.
 */
void CFCBFacade::sendCommandAckProgress(const int& command, const int& progress) const
{
    if (progress == 255) return ; // 255 = progress unknown, nothing to report

    mavlink_message_t mavlink_message;
    mavlink_msg_command_ack_pack (m_vehicle.getSysId(), m_vehicle.getCompId(), &mavlink_message,
        command, MAV_RESULT_IN_PROGRESS, progress, 0, 0, 0);

    sendMavlinkData (std::string(), mavlink_message);

    return ;
}


void CFCBFacade::sendMavlinkData(const std::string&target_party_id, const mavlink_message_t& mavlink_message)  const
{
    // Determine the maximum possible size of the MAVLink message (you may need to adjust this)
    const size_t maxMessageSize = 400; // Example maximum size

    // Dynamically allocate a buffer using std::vector
    std::vector<uint8_t> buf(maxMessageSize);

    // Translate message to buffer
    uint16_t len = mavlink_msg_to_send_buffer(buf.data(), &mavlink_message);


	if (len > maxMessageSize)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR: MAVLink message too large for allocated buffer. LEN = " << std::to_string(len) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        // Optionally, throw an exception here
        return;
    }

    // Send the message
    m_module.sendBMSG(target_party_id, reinterpret_cast<char*>(buf.data()), len, TYPE_AndruavMessage_MAVLINK, false, Json_de());

    return ;
}



void CFCBFacade::sendMavlinkData_3(const std::string& target_party_id, const mavlink_message_t& mavlink_message1, const mavlink_message_t& mavlink_message2, const mavlink_message_t& mavlink_message3) const
{
    // Determine the maximum possible size of the combined MAVLink messages
    const size_t maxMessageSize = 900; // Adjust as needed, ensure it's larger than the sum of the maximum possible sizes of the 3 messages.

    // Dynamically allocate a buffer using std::vector
    std::vector<uint8_t> buf(maxMessageSize);

    // Translate messages to buffer
    memset(buf.data(), 0, maxMessageSize); // Zero out the buffer

    uint16_t len = mavlink_msg_to_send_buffer(buf.data(), &mavlink_message1);
    len += mavlink_msg_to_send_buffer(buf.data() + len, &mavlink_message2);
    len += mavlink_msg_to_send_buffer(buf.data() + len, &mavlink_message3);

    // Check for buffer overflow
    if (len > maxMessageSize)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR: Combined MAVLink messages too large for allocated buffer. LEN = " << std::to_string(len) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        // Optionally, throw an exception here
        return;
    }

    // Send the combined messages
    m_module.sendBMSG(target_party_id, reinterpret_cast<char*>(buf.data()), len, TYPE_AndruavMessage_MAVLINK, false, Json_de());

    return;
}


void CFCBFacade::sendMavlinkData_Packed(const std::string& target_party_id, const mavlink_message_t* mavlink_message, const uint16_t count, const bool& internal_message) const
{
    if (count == 0) return;

    // Determine the maximum possible size of the combined MAVLink messages
    const size_t maxMessageSize = 400 * count; // Adjust as needed, ensure it's larger than the sum of the maximum possible sizes of all messages.

    // Dynamically allocate a buffer using std::vector
    std::vector<uint8_t> buf(maxMessageSize);

    // Translate messages to buffer
    memset(buf.data(), 0, maxMessageSize); // Zero out the buffer

    uint16_t len = 0;

    for (uint16_t i = 0; i < count; ++i)
    {
        len += mavlink_msg_to_send_buffer(buf.data() + len, &mavlink_message[i]);
    }

    // Check for buffer overflow
    if (len > maxMessageSize)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR: Combined MAVLink messages too large for allocated buffer. LEN = " << std::to_string(len) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        // Optionally, throw an exception here
        return;
    }

    // Send the combined messages
    m_module.sendBMSG(target_party_id, reinterpret_cast<char*>(buf.data()), len, TYPE_AndruavMessage_MAVLINK, internal_message, Json_de());

    return;
}


void CFCBFacade::sendSWARM_M(const std::string& target_party_id, const mavlink_message_t* mavlink_message, const uint16_t count) const
{
    if (count == 0) return;

    // Determine the maximum possible size of the combined MAVLink messages
    const size_t maxMessageSize = count * 400; // Adjust as needed, ensure it's larger than the sum of the maximum possible sizes of all messages.

    // Dynamically allocate a buffer using std::vector
    std::vector<uint8_t> buf(maxMessageSize);

    // Translate messages to buffer
    memset(buf.data(), 0, maxMessageSize); // Zero out the buffer

    uint16_t len = 0;

    for (uint16_t i = 0; i < count; ++i)
    {
        len += mavlink_msg_to_send_buffer(buf.data() + len, &mavlink_message[i]);
    }

    // Check for buffer overflow
    if (len > maxMessageSize)
    {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR: Combined MAVLink messages too large for allocated buffer. LEN = " << std::to_string(len) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        // Optionally, throw an exception here
        return;
    }

    // Send the combined messages
    m_module.sendBMSG(target_party_id, reinterpret_cast<char*>(buf.data()), len, TYPE_AndruavMessage_SWARM_MAVLINK, true, Json_de());

    return;
}


void CFCBFacade::sendServoReadings(const std::string&target_party_id)  const
{
    const int sys_id = m_vehicle.getSysId();
    const int comp_id = m_vehicle.getCompId();
    mavlink_message_t mavlink_message[1];
    const mavlink_servo_output_raw_t& mavlink_servo_output_raw = m_vehicle.getServoOutputRaw();
    
    mavlink_msg_servo_output_raw_encode(sys_id, comp_id, &mavlink_message[0], &mavlink_servo_output_raw);
    
    sendMavlinkData_Packed(target_party_id, mavlink_message, 1, false);
    
    return ;
}


void CFCBFacade::sendWayPointReached (const std::string&target_party_id, const int& mission_sequence)  const
{
    
    
    /*
        R: Report Type
        P: Parameter1
    */

    Json_de message =
    {
        {"R", Drone_Report_NAV_ItemReached},
        {"P", mission_sequence}
    };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_DroneReport, false);
    
    return ;
}


            
/**
 * @brief 
 * 
 * @param target_party_id 
 * @param fence_name null means all fences of party
 */
void CFCBFacade::sendGeoFenceAttachedStatusToTarget(const std::string&target_party_id, const std::string&fence_name) const
{
    
    
    
    if (fence_name.empty()==true)
    {   //walk through all fences.
        std::vector<geofence::GEO_FENCE_STRUCT*> geo_fence_struct_list = geofence::CGeoFenceManager::getInstance().getFencesOfParty(de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id);
        
        const std::size_t size = geo_fence_struct_list.size();

        for(int i = 0; i < size; i++)
        {
            Json_de message =
                {
                    {"n", geo_fence_struct_list[i]->geoFence.get()->getName()},
                    {"a", true}
                };
                
            m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_GeoFenceAttachStatus, false);
        }
    }
    else
    {
        Json_de message =
                {
                    {"n", fence_name}
                };
                
        geofence::GEO_FENCE_STRUCT * geo_fence_struct = geofence::CGeoFenceManager::getInstance().getFenceByName(fence_name);
        message["a"] = ((geo_fence_struct != nullptr) && (geofence::CGeoFenceManager::getInstance().getIndexOfPartyInGeoFence(de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id, geo_fence_struct)>=0));
        
        #ifdef DDEBUG
            std::cout << message.dump() << std::endl;
        #endif

        m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_GeoFenceAttachStatus, false);
    }

        
    
    return ;
}


/**
 * @brief Sends fence shape, dimension, actions to a target.
 * 
 * @param target_party_id 
 * @param geo_fenct_struct 
 */
void CFCBFacade::sendGeoFenceToTarget(const std::string&target_party_id, const geofence::GEO_FENCE_STRUCT * geo_fenct_struct) const
{
    de::fcb::geofence::CGeoFenceBase* geo_fence_base = geo_fenct_struct->geoFence.get();

    if (geo_fence_base == nullptr) return ;
    
    Json_de message = geo_fence_base->getMessage();
    

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_GeoFence, false);
    
}


/**
 * @brief Send hit status
 * 
 * @param target_party_id 
 * @param fence_name 
 * @param distance 
 * @param in_zone 
 * @param should_keep_outside 
 */
void CFCBFacade::sendGeoFenceHit(const std::string&target_party_id, const std::string fence_name, const double distance, const bool in_zone, const bool should_keep_outside) const
{
    Json_de message =
            {
                {"n", fence_name},
                {"z", in_zone},
                {"d", distance},
                {"o", should_keep_outside}
            };
                
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_GEOFenceHit, false);
        
}




/**
 * @brief Fire DroneEngage Events.
 * GF-02: Sync_EventFire is unit-local only - always sent intermodule;
 * events cross units on the 1090 fleet bus, never to the comm server.
 *
 * @param target_party_id
 * @param event_sid
 */
void CFCBFacade::sendSyncFireEvent(const std::string&target_party_id, const std::string event_sid, const bool internal_only) const
{
    Json_de message =
    {
        {"d", event_sid}
    };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_Sync_EventFire, true);

}

void CFCBFacade::sendSyncFireEvent(const std::string&target_party_id, const std::string event_sid, const Json_de& json_event_message , const bool internal_only) const
{
    Json_de message =
    {
        {"d", event_sid},
        {"m", json_event_message}
    };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_Sync_EventFire, true);

}

/**
 * @brief TYPE_AndruavMessage_Error with "ph" (plan_hash) + "pm" (source)
 *  added on top of CFacade_Base::sendErrorMessage fields. Lets the GCS verify
 *  that the FC-side upload applied the plan it sent.
 */
void CFCBFacade::sendErrorMessageWithPlan (const std::string&target_party_id, const int& error_number, const int& info_type, const int& notification_type, const std::string& description, const std::string& plan_hash, const std::string& plan_source) const
{
    Json_de message =
        {
            {"EN", error_number},
            {"IT", info_type},
            {"NT", notification_type},
            {"DS", description},
            {"ph", plan_hash},
            {"pm", plan_source}
        };

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_Error, false);
    
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << " -- sendErrorMessage " << _NORMAL_CONSOLE_TEXT_ << description << std::endl;
    
    return ;
}

/**
 * Same as above plus optional dedup nonce ("n") and plan event scope ("sc").
 * Fields are only added when non-empty, so legacy receivers see {"d": sid}.
 */
void CFCBFacade::sendSyncFireEvent(const std::string&target_party_id, const std::string event_sid, const std::string nonce, const std::string scope, const bool internal_only) const
{
    Json_de message =
    {
        {"d", event_sid}
    };
    if (nonce.empty() == false)
    {
        message["n"] = nonce;
    }
    if (scope.empty() == false)
    {
        message["sc"] = scope;
    }

    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_Sync_EventFire, true);

}

/**
 * This is an INTERMODULE Message ONLY used to tell communicator about the current mission item so that
 * it can trigger related module mission items.
 */
void CFCBFacade::sendMissionItemSequence(const std::string event_sid) const
{
    sendMissionItemSequence(event_sid, false);
}

/**
 * @param restart when true adds "rs": true so de_comm resets its per-seq
 *  de-duplication (mission re-run / rewind).
 */
void CFCBFacade::sendMissionItemSequence(const std::string event_sid, const bool restart) const
{
    Json_de message =
    {
        {"s", event_sid}
    };
    if (restart == true)
    {
        message["rs"] = true;
    }
                
    m_module.sendJMSG (std::string(""), message, TYPE_AndruavMessage_Mission_Item_Sequence, true);
   
}

/**
 * @brief Sends to a leader from GCS or a follower or an agent wants to be a follower
 * in order to add itself as a follower, or request to release itself.
 * Leader should reply with an updated TYPE_AndruavMessage_FollowHim_Request with new infomration.
 *      Sender: GCS or Follower
 *      Receiver: Leader
 *      Action:    Leader should reply with an updated TYPE_AndruavMessage_FollowHim_Request with new infomration.
 * @param target_party_id 
 */
void CFCBFacade::requestToFollowLeader(const std::string&target_party_id) const
{
    /*
        a: action
        b: follower index (can be -1 so leader can deceide or can be non zero as a suggestion)
        c: leader id
        d: follower party id 
    */
    Json_de message =
            {
                {"a", (int)SWARM_ADD},
                {"c", target_party_id},
                {"d", de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id}
            };
                
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_UpdateSwarm, false);

}

/**
 * @brief sends a message to my leader informing it that I am no longer following it.
 * @details this message is sent from a drone folower to a leader drone. It can also be sent from a third party.
 * It is up to the leader to approve or reject the request.
 * 
 * @param target_party_id 
 */
void CFCBFacade::requestUnFollowLeader(const std::string&target_party_id) const
{
    /*
        a: action
        c: leader id
        d: slave party id 
    */
    Json_de message =
            {
                {"a", (int)SWARM_DELETE},
                {"c", target_party_id},
                {"d", de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id}
            };
                
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_UpdateSwarm, false);

}


void CFCBFacade::requestFromUnitToChangeFormation(const std::string&target_party_id, const int follower_index) const
{
    swarm::CSwarmManager& fcb_swarm_manager = swarm::CSwarmManager::getInstance();
    swarm::CSwarmLeader& fcb_swarm_leader = swarm::CSwarmLeader::getInstance();

    /*
        a: null
        b: follower index
        c: leader id
    */
    Json_de message =
            {   
                {"a", follower_index },
                {"b", de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id},
                {"c", target_party_id},
                {"d", fcb_swarm_manager.getFormationAsLeader()},
                {"h", fcb_swarm_leader.getMinHorizontalDistance()},
                {"v", fcb_swarm_leader.getMinVerticalDistance()},
                {"f", SWARM_CHANGE_FORMATION}
                
            };
                
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_FollowHim_Request, false);

}

void CFCBFacade::requestFromUnitToFollowMe(const std::string&target_party_id, const int follower_index) const
{
    swarm::CSwarmManager& fcb_swarm_manager = swarm::CSwarmManager::getInstance();
    swarm::CSwarmLeader& fcb_swarm_leader = swarm::CSwarmLeader::getInstance();

    /*
        a: null
        b: follower index
        c: leader id
    */
    Json_de message =
            {   
                {"a", follower_index },
                {"b", de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id},
                {"c", target_party_id},
                {"d", fcb_swarm_manager.getFormationAsLeader()},
                {"h", fcb_swarm_leader.getMinHorizontalDistance()},
                {"v", fcb_swarm_leader.getMinVerticalDistance()},
                {"f", SWARM_FOLLOW}
                
            };
                
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_FollowHim_Request, false);
}

void CFCBFacade::requestFromUnitToUnFollowMe(const std::string&target_party_id) const
{
    /*
        a: null
        b: follower index
        c: leader id
    */
    Json_de message =
            {
                {"b", de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo().party_id},
                {"c", target_party_id},
                {"f", SWARM_UNFOLLOW}
            };
                
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_FollowHim_Request, false);
}


/**
 * @brief send inter-module-command to communication module to load tasks.
 * @details it is up to communication module to handle this command. 
 * this is NOT LoadTasksCommand that is sent to server. It is a request to communication 
 * and it deceides how and when it executes it.
 * 
 * @param inter_module_command 
 */
void CFCBFacade::callModule_reloadSavedTasks(const int& inter_module_command)
{
    m_module.sendMREMSG(inter_module_command);
}


void CFCBFacade::internalCommand_takeImage() const
{
    /*
        a: channelName  []
        b: numberOfImages
        c: timeBetweenShots
        d: distanceBetweenShots
    */
    Json_de message =
            {
                {"a", ""},  //first available camera
                {"b", 1},
                {"c", 0},
                {"d",0}
            };
            
    m_module.sendJMSG (std::string(), message, TYPE_AndruavMessage_Ctrl_Cameras, true);
}

/**
 * @brief start/stop udp proxy. <b>This is a system command.</b>
 * 
 * @param enable 
 * @param udp_ip1 
 * @param udp_port1
 * @param udp_ip2 
 * @param udp_port2 
 */
void CFCBFacade::requestUdpProxyTelemetry(const bool enable, const std::string&udp_ip1, const int& udp_port1, const std::string&udp_ip2, const int& udp_port2)
{
    /*
        {
            en: enabled (true/false)
            socket1: {"address":"x.x.x.x", "port":nn}
            socket2: {"address":"x.x.x.x", "port":nn}
        }
    */

    Json_de address1 = 
            {
                {"address",udp_ip1},
                {"port",udp_port1}
            };

    Json_de address2 =
            {
                {"address",udp_ip2},
                {"port",udp_port2}
            };
    Json_de message =
            {
                {"en",enable},
                {"socket1", address1},          // socket1
                {"socket2",  address2},         // socket2
                {"cap", {"tk"}}                 // can carry the relay DEU1 token (TASK-16)
            };
            
    m_module.sendSYSMSG (message, TYPE_AndruavSystem_UDPProxy);
}



void CFCBFacade::sendUdpProxyStatus(const std::string&target_party_id, const bool& enabled, const bool& paused, const std::string&udp_ip_other, const int& udp_port_other, const int& optimization_level, const int& effective_level)
{
    /*
        {
            en: enabled (true/false)
            a: ip address_"x.x.x.x",
            p: port in integer
            o: optimization_level in integer (4 = AUTO)
            e: effective optimization level while AUTO (optional)
        }
    */

    Json_de message =
            {
                {"a", udp_ip_other},
                {"p", udp_port_other},
                {"o", optimization_level},
                {"e", effective_level},
                {"en", enabled},
                {"z", paused},
            };
            
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_UDPProxy_Info, false);
}

void CFCBFacade::sendGnssInjectStatus(const std::string&target_party_id, const Json_de& status_message) const
{
    // intermodule: modules on the same unit bus
    m_module.sendJMSG (target_party_id, status_message, TYPE_AndruavMessage_GNSS_INJECT_STATUS, true);
    // group route: forwarded to the server, reaches GCSs
    m_module.sendJMSG (target_party_id, status_message, TYPE_AndruavMessage_GNSS_INJECT_STATUS, false);
}

/**
/// @brief Instruct a unit to connect via P2P mesh to a given address.
/// 
/// *This is an internal command that the communication mobule will extend and fill
/// *and will send it to target party [target_party_id].
/// @param target_party_id 
*/
void CFCBFacade::API_IC_P2P_connectToMeshOnMac (const std::string& target_party_id) const 
{
    
    Json_de message = { 
        {"a", P2P_ACTION_CONNECT_TO_MAC},
        {"int_prty", target_party_id},   // to be removed by communicator and replaced by more mesh related data.
        /*
            Mesh related data:
                {"b", node_mac},
                {"p", wifi_password},
                {"c", wifi_channel},
        */

     };
    
    // internal message used by communicator.
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_P2P_ACTION, true);
 
}

void CFCBFacade::API_IC_P2P_accessMac (const std::string& target_party_id) const 
{
    Json_de message = { 
        {"a", P2P_ACTION_ACCESS_TO_MAC},
        {"int_prty", target_party_id},   // to be removed by communicator and replaced by more mesh related data.
        /*
            Mesh related data:
                {"b", node_mac},
                {"p", wifi_password},
                {"c", wifi_channel},
        */
     };
    
    // internal message used by communicator.
    m_module.sendJMSG (target_party_id, message, TYPE_AndruavMessage_P2P_ACTION, true);
 
}
    
