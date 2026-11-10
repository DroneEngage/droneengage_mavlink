#ifndef GNSS_FIX_H_
#define GNSS_FIX_H_

/**
 * @brief One GNSS fix as message 9103 (TYPE_AndruavModule_GNSS_Fix)
 *  carries it, plus its conversion to MAVLink GPS_INPUT.
 *
 *  Design: wiki/GNSS-Injection-Design.md (AN-0165). Send rules ported
 *  from the Java sender (ControlBoard_DroneKit.java /
 *  DroneKitServer.java, task MV-0024):
 *  - the newest fix is re-sent at a fixed 10 Hz; ArduPilot marks a GPS
 *    unhealthy below about 5 Hz
 *  - a fix older than 2 s is "no fix"
 *  - an absent field sets its GPS_INPUT_IGNORE_FLAG bit; 0 is never sent
 *    for an unknown accuracy
 *  - MAVLink2, sysid 255 (GCS) and compid 190 (MAV_COMP_ID_MISSIONPLANNER);
 *    the FC's own ids are dropped by ArduPilot routing
 *  - gps_id must equal the FC GPS instance index: 0 when GPS1_TYPE
 *    (GPS_TYPE before 4.6) is 14, 1 when GPS2_TYPE (GPS_TYPE2) is 14,
 *    otherwise nothing is sent
 *
 *  Pure functions and a data struct only - no module state - so
 *  src/test/test_gnss_input.cpp links this file on its own.
 */

#include <cstdint>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include <all/mavlink.h>
#include <ardupilotmega/ardupilotmega.h>

namespace de
{
namespace fcb
{
namespace gnss
{

/// re-send period of the newest fix (10 Hz)
constexpr uint64_t GPS_INPUT_RESEND_PERIOD_MS = 100;
/// a fix older than this is treated as "no fix"
constexpr uint64_t GPS_INPUT_MAX_FIX_AGE_MS = 2000;
/// GPS_INPUT sender identity: a ground station, never the FC's own ids
constexpr uint8_t GPS_INPUT_SENDER_SYSID = 255;
constexpr uint8_t GPS_INPUT_SENDER_COMPID = MAV_COMP_ID_MISSIONPLANNER; // 190
/// ArduPilot GPSx_TYPE value that accepts MAVLink GPS_INPUT
constexpr int GPS_TYPE_MAV = 14;

/// one decoded 9103 fix; wire field name noted per member
struct GnssFix
{
    int32_t latitude_deg_e7 = 0;      // ms.la
    int32_t longitude_deg_e7 = 0;     // ms.ln
    int32_t altitude_msl_mm = 0;      // ms.a
    uint8_t fix_type = 0;             // ms.fix  (GPS_FIX_TYPE)
    uint8_t satellites_visible = 0;   // ms.ns

    bool has_hdop = false;            // ms.hd  (x100)
    bool has_vdop = false;            // ms.vd  (x100)
    float hdop = 0.0f;
    float vdop = 0.0f;

    bool has_horiz_accuracy = false;  // ms.ha  (mm)
    bool has_vert_accuracy = false;   // ms.va  (mm)
    float horiz_accuracy_m = 0.0f;
    float vert_accuracy_m = 0.0f;

    bool has_velocity_north = false;  // ms.vn  (mm/s)
    bool has_velocity_east = false;   // ms.ve  (mm/s)
    bool has_velocity_down = false;   // ms.vdn (mm/s)
    float velocity_north_mps = 0.0f;
    float velocity_east_mps = 0.0f;
    float velocity_down_mps = 0.0f;

    bool has_speed_accuracy = false;  // ms.sa  (mm/s)
    float speed_accuracy_mps = 0.0f;

    uint16_t yaw_cdeg = 0;            // ms.yw  (0 = not set)

    bool has_gps_time = false;        // ms.tw + ms.tms present
    uint16_t time_week = 0;           // ms.tw
    uint32_t time_week_ms = 0;        // ms.tms

    std::string source_tag;           // ms.src ("phone", "serial", ...)

    uint64_t received_mono_ms = 0;    // monotonic stamp at arrival (age base)
    uint64_t received_utc_ms = 0;     // UTC stamp at arrival (GPS-time base)
};

/**
 * @brief decode the "ms" command of a 9103 message into a fix.
 * @return false when a REQUIRED field (la, ln, a, fix, ns) is absent or
 *  not a number - the message is then dropped whole.
 */
bool parseGnssFixJson(const Json_de &cmd, GnssFix &fix);

/**
 * @brief the FC GPS instance a GPS_INPUT must address.
 * @param gps1_type  value of GPS1_TYPE (GPS_TYPE pre-4.6), -1 when unknown
 * @param gps2_type  value of GPS2_TYPE (GPS_TYPE2), -1 when unknown
 * @return 0 for the first instance, 1 for the second, -1 when no slot is
 *  MAV (14) - nothing may be sent then (AP_GPS_MAV drops any gps_id that
 *  is not its own instance; there is no broadcast value).
 */
int resolveGpsInputId(const int gps1_type, const int gps2_type);

/**
 * @brief true while a fix may still feed GPS_INPUT (age <= 2 s).
 */
bool isGnssFixFresh(const uint64_t fix_age_ms);

/**
 * @brief GPS week and time-of-week from a UTC stamp.
 *  GPS time = UTC + leap seconds from the GPS epoch (1980-01-06), the
 *  same conversion the Java sender used.
 */
void computeGpsWeekTow(const uint64_t utc_ms, uint16_t &time_week,
                       uint32_t &time_week_ms);

/**
 * @brief encode one GPS_INPUT (232) from a fix.
 *  time_usec/time_week_ms are stamped with the fix time plus its age, so
 *  the re-sent packets keep advancing (ArduPilot runs them through its
 *  jitter correction). When the fix carries tw/tms those are advanced by
 *  the age; otherwise GPS time is computed from the fix's UTC stamp.
 * @param gps_id  resolved instance id (resolveGpsInputId); < 0 returns
 *  false and nothing is encoded.
 */
bool buildGpsInputMessage(const GnssFix &fix, const uint64_t fix_age_ms,
                          const uint64_t utc_now_ms, const int gps_id,
                          mavlink_message_t *mavlink_message);

} // namespace gnss
} // namespace fcb
} // namespace de

#endif // GNSS_FIX_H_
