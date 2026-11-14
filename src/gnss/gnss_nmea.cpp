#include "gnss_nmea.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <sstream>
#include <vector>

using namespace de::fcb::gnss;

namespace
{
std::vector<std::string> splitFields(const std::string &body)
{
    std::vector<std::string> fields;
    std::string field;
    std::istringstream stream(body);
    while (std::getline(stream, field, ',')) fields.push_back(field);
    return fields;
}

double fieldToDouble(const std::vector<std::string> &f, const size_t index,
                     bool &present)
{
    if (index >= f.size() || f[index].empty())
    {
        present = false;
        return 0.0;
    }
    char *end = nullptr;
    const double value = std::strtod(f[index].c_str(), &end);
    present = (end != f[index].c_str());
    return present ? value : 0.0;
}

/// NMEA quality indicator -> GPS_FIX_TYPE (fix field of 9103)
uint8_t qualityToFixType(const int quality)
{
    switch (quality)
    {
    case 1:  return 3; // GPS SPS -> 3D
    case 2:  return 4; // DGPS
    case 3:  return 3; // PPS
    case 4:  return 6; // RTK fixed
    case 5:  return 5; // RTK float
    case 6:  return 2; // estimated / dead reckoning -> 2D
    default: return 0; // 0 invalid, anything else: no fix
    }
}
} // namespace

bool CNmeaParser::checksumValid(const std::string &sentence)
{
    if (sentence.size() < 4 || sentence[0] != '$') return false;
    const size_t star = sentence.rfind('*');
    if (star == std::string::npos || star + 3 > sentence.size()) return false;

    uint8_t sum = 0;
    for (size_t i = 1; i < star; ++i) sum ^= static_cast<uint8_t>(sentence[i]);

    char *end = nullptr;
    const long given = std::strtol(sentence.c_str() + star + 1, &end, 16);
    if (end != sentence.c_str() + star + 3) return false;
    return given == sum;
}

/// "ddmm.mmmm" + hemisphere -> decimal degrees
double CNmeaParser::parseCoord(const std::string &field,
                               const std::string &hemi)
{
    if (field.empty() || hemi.empty()) return 0.0;
    const double raw = std::strtod(field.c_str(), nullptr);
    const int degrees = static_cast<int>(raw / 100.0);
    const double minutes = raw - degrees * 100.0;
    double result = degrees + minutes / 60.0;
    if (hemi == "S" || hemi == "W") result = -result;
    return result;
}

void CNmeaParser::setVelocity(const double speed_mps, const double course_deg)
{
    const double radians = course_deg * M_PI / 180.0;
    m_fix.velocity_north_mps = static_cast<float>(speed_mps * cos(radians));
    m_fix.velocity_east_mps = static_cast<float>(speed_mps * sin(radians));
    m_fix.has_velocity_north = true;
    m_fix.has_velocity_east = true;
}

bool CNmeaParser::feedLine(const std::string &line)
{
    std::string sentence = line;
    while (!sentence.empty() &&
           (sentence.back() == '\r' || sentence.back() == '\n'))
        sentence.pop_back();
    if (sentence.empty()) return false;

    if (!checksumValid(sentence))
    {
        m_dropped++;
        return false;
    }

    const std::string body =
        sentence.substr(1, sentence.rfind('*') - 1);
    const std::vector<std::string> fields = splitFields(body);
    if (fields.empty() || fields[0].size() < 5) return false;

    // 2-char talker + 3-char type: accept any talker (GP, GN, GL, ...)
    const std::string type = fields[0].substr(fields[0].size() - 3);

    if (type == "GGA")
        onGga(fields);
    else if (type == "RMC")
        onRmc(fields);
    else if (type == "GSA")
        onGsa(fields);
    else if (type == "VTG")
        onVtg(fields);

    return true;
}

void CNmeaParser::onGga(const std::vector<std::string> &f)
{
    // $--GGA,time,lat,NS,lon,EW,quality,sats,hdop,alt,M,geoid,M,...
    bool present;

    const int quality =
        static_cast<int>(fieldToDouble(f, 6, present));
    m_fix.fix_type = qualityToFixType(quality);

    m_fix.latitude_deg_e7 =
        static_cast<int32_t>(parseCoord(f.size() > 2 ? f[2] : "",
                                        f.size() > 3 ? f[3] : "") * 1e7);
    m_fix.longitude_deg_e7 =
        static_cast<int32_t>(parseCoord(f.size() > 4 ? f[4] : "",
                                        f.size() > 5 ? f[5] : "") * 1e7);

    fieldToDouble(f, 7, present);
    if (present) m_fix.satellites_visible =
        static_cast<uint8_t>(fieldToDouble(f, 7, present));

    const double hdop = fieldToDouble(f, 8, present);
    m_fix.has_hdop = present;
    if (present) m_fix.hdop = static_cast<float>(hdop);

    const double alt = fieldToDouble(f, 9, present);
    if (present)
        m_fix.altitude_msl_mm = static_cast<int32_t>(alt * 1000.0);

    m_fix.source_tag = "serial";
    m_fix_ready = true;
}

void CNmeaParser::onRmc(const std::vector<std::string> &f)
{
    // $--RMC,time,status,lat,NS,lon,EW,speedkn,course,date,...
    // only an "A"ctive sentence carries a usable position/velocity
    if (f.size() < 9 || f[2] != "A") return;

    const double speed_knots = [&] {
        bool present;
        return fieldToDouble(f, 7, present);
    }();
    bool course_present;
    const double course_deg = fieldToDouble(f, 8, course_present);
    if (course_present) setVelocity(speed_knots * 0.514444, course_deg);
}

void CNmeaParser::onGsa(const std::vector<std::string> &f)
{
    // $--GSA,mode,fixdim,sat1..sat12,pdop,hdop,vdop
    if (f.size() < 3) return;

    // GSA fix dimension complements the GGA quality: 1 none, 2 2D, 3 3D.
    // Only lower the fix type - a good GGA quality is never upgraded.
    if (!f[2].empty())
    {
        const int dimension = std::atoi(f[2].c_str());
        if (dimension == 1)
            m_fix.fix_type = 0;
        else if (dimension == 2 && m_fix.fix_type > 2)
            m_fix.fix_type = 2;
    }

    bool present;
    const double vdop = fieldToDouble(f, f.size() - 1, present);
    m_fix.has_vdop = present;
    if (present) m_fix.vdop = static_cast<float>(vdop);
}

void CNmeaParser::onVtg(const std::vector<std::string> &f)
{
    // $--VTG,courseT,T,courseM,M,speedkn,N,speedkmh,K,mode
    bool course_present, speed_present;
    const double course_deg = fieldToDouble(f, 1, course_present);
    const double speed_kmh = fieldToDouble(f, 7, speed_present);
    if (course_present && speed_present)
        setVelocity(speed_kmh / 3.6, course_deg);
}

GnssFix CNmeaParser::takeFix()
{
    m_fix_ready = false;
    return m_fix;
}

namespace
{
/// GPS_FIX_TYPE -> NMEA GGA quality indicator (inverse of the parser's
/// qualityToFixType)
int fixTypeToQuality(const int fix_type)
{
    switch (fix_type)
    {
    case 4:  return 2; // DGPS
    case 5:  return 5; // RTK float
    case 6:  return 4; // RTK fixed
    case 3:
    default: return 1; // 3D and 2D both read as GPS SPS
    }
}

/// decimal degrees -> "ddmm.mmmm" + hemisphere letter
void formatCoord(const double degrees_value, const bool is_latitude,
                 std::string &field, std::string &hemi)
{
    const double absolute = std::fabs(degrees_value);
    const int degrees = static_cast<int>(absolute);
    const double minutes = (absolute - degrees) * 60.0;
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer),
                  is_latitude ? "%02d%08.5f" : "%03d%08.5f",
                  degrees, minutes);
    field = buffer;
    hemi = is_latitude ? (degrees_value >= 0.0 ? "N" : "S")
                       : (degrees_value >= 0.0 ? "E" : "W");
}
} // namespace

std::string de::fcb::gnss::buildGgaSentence(
    const double latitude_deg, const double longitude_deg,
    const double altitude_msl_m, const int fix_type, const int satellites,
    const double hdop)
{
    if (fix_type < 3) return std::string();

    std::string lat_field, lat_hemi, lon_field, lon_hemi;
    formatCoord(latitude_deg, true, lat_field, lat_hemi);
    formatCoord(longitude_deg, false, lon_field, lon_hemi);

    const std::time_t now = std::time(nullptr);
    struct tm utc;
    gmtime_r(&now, &utc);

    char body[160];
    std::snprintf(
        body, sizeof(body),
        "GNGGA,%02d%02d%02d.00,%s,%s,%s,%s,%d,%02d,%.1f,%.1f,M,0.0,M,,",
        utc.tm_hour, utc.tm_min, utc.tm_sec, lat_field.c_str(),
        lat_hemi.c_str(), lon_field.c_str(), lon_hemi.c_str(),
        fixTypeToQuality(fix_type), satellites, hdop, altitude_msl_m);

    uint8_t sum = 0;
    for (const char *p = body; *p != 0; ++p)
        sum ^= static_cast<uint8_t>(*p);

    char sentence[180];
    std::snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", body, sum);
    return sentence;
}
