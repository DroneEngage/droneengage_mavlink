#include "gnss_fix.hpp"

#include "../de_common/helpers/helpers.hpp"

using namespace de::fcb::gnss;

namespace
{
/// GPS epoch (1980-01-06T00:00:00Z) as Unix milliseconds
constexpr int64_t GPS_EPOCH_UNIX_MS = 315964800000LL;
/// UTC - GPS leap seconds, same value the Java sender used
constexpr int64_t GPS_LEAP_SECONDS_MS = 18000LL;
constexpr int64_t GPS_MS_PER_WEEK = 7LL * 86400LL * 1000LL;

bool readOptionalNumber(const Json_de &cmd, const char *field, double &value)
{
    if (!validateField(cmd, field, Json_de::value_t::number_integer) &&
        !validateField(cmd, field, Json_de::value_t::number_unsigned) &&
        !validateField(cmd, field, Json_de::value_t::number_float))
        return false;
    value = cmd[field].get<double>();
    return true;
}
} // namespace

bool de::fcb::gnss::parseGnssFixJson(const Json_de &cmd, GnssFix &fix)
{
    double value;

    // REQUIRED fields - a message without them is dropped whole
    if (!readOptionalNumber(cmd, "la", value)) return false;
    fix.latitude_deg_e7 = static_cast<int32_t>(value);
    if (!readOptionalNumber(cmd, "ln", value)) return false;
    fix.longitude_deg_e7 = static_cast<int32_t>(value);
    if (!readOptionalNumber(cmd, "a", value)) return false;
    fix.altitude_msl_mm = static_cast<int32_t>(value);
    if (!readOptionalNumber(cmd, "fix", value)) return false;
    fix.fix_type = static_cast<uint8_t>(value);
    if (!readOptionalNumber(cmd, "ns", value)) return false;
    fix.satellites_visible = static_cast<uint8_t>(value);

    // OPTIONAL fields - each absent one sets its ignore flag on the wire
    fix.has_hdop = readOptionalNumber(cmd, "hd", value);
    if (fix.has_hdop) fix.hdop = static_cast<float>(value) / 100.0f;
    fix.has_vdop = readOptionalNumber(cmd, "vd", value);
    if (fix.has_vdop) fix.vdop = static_cast<float>(value) / 100.0f;
    fix.has_horiz_accuracy = readOptionalNumber(cmd, "ha", value);
    if (fix.has_horiz_accuracy)
        fix.horiz_accuracy_m = static_cast<float>(value) / 1000.0f;
    fix.has_vert_accuracy = readOptionalNumber(cmd, "va", value);
    if (fix.has_vert_accuracy)
        fix.vert_accuracy_m = static_cast<float>(value) / 1000.0f;
    fix.has_velocity_north = readOptionalNumber(cmd, "vn", value);
    if (fix.has_velocity_north)
        fix.velocity_north_mps = static_cast<float>(value) / 1000.0f;
    fix.has_velocity_east = readOptionalNumber(cmd, "ve", value);
    if (fix.has_velocity_east)
        fix.velocity_east_mps = static_cast<float>(value) / 1000.0f;
    fix.has_velocity_down = readOptionalNumber(cmd, "vdn", value);
    if (fix.has_velocity_down)
        fix.velocity_down_mps = static_cast<float>(value) / 1000.0f;
    fix.has_speed_accuracy = readOptionalNumber(cmd, "sa", value);
    if (fix.has_speed_accuracy)
        fix.speed_accuracy_mps = static_cast<float>(value) / 1000.0f;

    fix.yaw_cdeg = 0;
    if (readOptionalNumber(cmd, "yw", value))
        fix.yaw_cdeg = static_cast<uint16_t>(value);

    fix.has_gps_time = readOptionalNumber(cmd, "tw", value) &&
                       readOptionalNumber(cmd, "tms", value);
    if (fix.has_gps_time)
    {
        fix.time_week = static_cast<uint16_t>(cmd["tw"].get<double>());
        fix.time_week_ms = static_cast<uint32_t>(cmd["tms"].get<double>());
    }

    fix.source_tag.clear();
    if (validateField(cmd, "src", Json_de::value_t::string))
        fix.source_tag = cmd["src"].get<std::string>();

    return true;
}

int de::fcb::gnss::resolveGpsInputId(const int gps1_type, const int gps2_type)
{
    if (gps1_type == GPS_TYPE_MAV) return 0;
    if (gps2_type == GPS_TYPE_MAV) return 1;
    return -1;
}

bool de::fcb::gnss::isGnssFixFresh(const uint64_t fix_age_ms)
{
    return fix_age_ms <= GPS_INPUT_MAX_FIX_AGE_MS;
}

void de::fcb::gnss::computeGpsWeekTow(const uint64_t utc_ms,
                                    uint16_t &time_week,
                                    uint32_t &time_week_ms)
{
    const int64_t gps_ms =
        static_cast<int64_t>(utc_ms) - GPS_EPOCH_UNIX_MS + GPS_LEAP_SECONDS_MS;
    if (gps_ms <= 0)
    {
        time_week = 0;
        time_week_ms = 0;
        return;
    }
    time_week = static_cast<uint16_t>(gps_ms / GPS_MS_PER_WEEK);
    time_week_ms = static_cast<uint32_t>(gps_ms % GPS_MS_PER_WEEK);
}

bool de::fcb::gnss::buildGpsInputMessage(const GnssFix &fix,
                                       const uint64_t fix_age_ms,
                                       const uint64_t utc_now_ms,
                                       const int gps_id,
                                       mavlink_message_t *mavlink_message)
{
    if (gps_id < 0 || mavlink_message == nullptr) return false;

    mavlink_gps_input_t gps_input;
    memset(&gps_input, 0, sizeof(gps_input));

    // GPS time: the fix's own stamp (tw/tms or its UTC arrival) advanced
    // by the fix age, so re-sends move forward instead of repeating
    uint16_t time_week;
    uint32_t time_week_ms;
    if (fix.has_gps_time)
    {
        const uint64_t tow = static_cast<uint64_t>(fix.time_week_ms) + fix_age_ms;
        time_week = static_cast<uint16_t>(
            fix.time_week + tow / static_cast<uint64_t>(GPS_MS_PER_WEEK));
        time_week_ms = static_cast<uint32_t>(
            tow % static_cast<uint64_t>(GPS_MS_PER_WEEK));
    }
    else
    {
        computeGpsWeekTow(fix.received_utc_ms + fix_age_ms,
                          time_week, time_week_ms);
    }
    gps_input.time_week = time_week;
    gps_input.time_week_ms = time_week_ms;
    gps_input.time_usec = utc_now_ms * 1000ULL;

    gps_input.lat = fix.latitude_deg_e7;
    gps_input.lon = fix.longitude_deg_e7;
    gps_input.fix_type = fix.fix_type;
    gps_input.gps_id = static_cast<uint8_t>(gps_id);
    gps_input.satellites_visible = fix.satellites_visible;
    gps_input.yaw = fix.yaw_cdeg; // 0 = "not available" on the wire

    // an absent value gets its ignore flag: a 0 accuracy would pass
    // EKF3's GPS checks as a perfect measurement
    uint16_t ignore_flags = 0;

    // altitude is REQUIRED on the wire (ms.a) so it is never ignored
    gps_input.alt = static_cast<float>(fix.altitude_msl_mm) / 1000.0f;

    if (fix.has_hdop)
        gps_input.hdop = fix.hdop;
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_HDOP;

    if (fix.has_vdop)
        gps_input.vdop = fix.vdop;
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_VDOP;

    // vn and ve are sent or ignored together (AP_GPS_MAV semantics)
    if (fix.has_velocity_north && fix.has_velocity_east)
    {
        gps_input.vn = fix.velocity_north_mps;
        gps_input.ve = fix.velocity_east_mps;
    }
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_VEL_HORIZ;

    if (fix.has_velocity_down)
        gps_input.vd = fix.velocity_down_mps;
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_VEL_VERT;

    if (fix.has_speed_accuracy)
        gps_input.speed_accuracy = fix.speed_accuracy_mps;
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_SPEED_ACCURACY;

    if (fix.has_horiz_accuracy)
        gps_input.horiz_accuracy = fix.horiz_accuracy_m;
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_HORIZONTAL_ACCURACY;

    if (fix.has_vert_accuracy)
        gps_input.vert_accuracy = fix.vert_accuracy_m;
    else
        ignore_flags |= GPS_INPUT_IGNORE_FLAG_VERTICAL_ACCURACY;

    gps_input.ignore_flags = ignore_flags;

    mavlink_msg_gps_input_encode(GPS_INPUT_SENDER_SYSID,
                                 GPS_INPUT_SENDER_COMPID, mavlink_message,
                                 &gps_input);
    return true;
}
