#ifndef GNSS_NMEA_H_
#define GNSS_NMEA_H_

/**
 * @brief NMEA 0183 parser for a GNSS receiver on a serial port
 *  (task MV-0027). Reads GGA, RMC, GSA and VTG sentences - checksum
 *  checked - and assembles them into the same GnssFix the 9103 bus
 *  handler produces.
 *
 *  A GGA completes one fix epoch: position, altitude, fix quality,
 *  satellites and HDOP come from it. GSA adds VDOP (and the 2D/3D fix
 *  dimension), RMC and VTG add the ground velocity. A missing value
 *  simply keeps its "has_" flag clear, so the GPS_INPUT conversion
 *  sets the matching ignore bit instead of sending a fake 0.
 *
 *  Pure parser - no serial port, no module state - so
 *  src/test/test_gnss_nmea.cpp links this file on its own.
 */

#include <cstdint>
#include <string>

#include "gnss_fix.hpp"

namespace de
{
namespace fcb
{
namespace gnss
{

class CNmeaParser
{
    public:
        CNmeaParser() {}

        /**
         * @brief feed one line, with or without the CR/LF.
         * @return true when the line was a checksum-valid NMEA sentence
         *  (any type); false on a bad checksum or a malformed frame.
         */
        bool feedLine(const std::string &line);

        /**
         * @brief true when a GGA completed a fix since the last takeFix().
         */
        bool hasFix() const { return m_fix_ready; }

        /**
         * @brief the assembled fix; clears the ready flag.
         *  The caller stamps received_mono_ms / received_utc_ms.
         */
        GnssFix takeFix();

        /// count of checksum-invalid or malformed sentences seen
        uint64_t droppedSentences() const { return m_dropped; }

    private:
        static bool checksumValid(const std::string &sentence);
        static double parseCoord(const std::string &field,
                                 const std::string &hemi);
        void onGga(const std::vector<std::string> &f);
        void onRmc(const std::vector<std::string> &f);
        void onGsa(const std::vector<std::string> &f);
        void onVtg(const std::vector<std::string> &f);
        void setVelocity(const double speed_mps, const double course_deg);

    private:
        GnssFix m_fix;
        bool m_fix_ready = false;
        uint64_t m_dropped = 0;
};

/**
 * @brief builds one checksum-valid GGA sentence (task MV-0026): the
 *  NTRIP client uploads it to a VRS caster every GGA period. The fix
 *  type maps to the NMEA quality indicator (3D->1, DGPS->2, RTK
 *  float->5, RTK fixed->4). Altitude is MSL metres; the geoid
 *  separation field is 0.0 (the FC does not report it).
 * @return "$GNGGA,...*CS\r\n" or "" when fix_type is below 3.
 */
std::string buildGgaSentence(const double latitude_deg,
                             const double longitude_deg,
                             const double altitude_msl_m,
                             const int fix_type,
                             const int satellites,
                             const double hdop);

} // namespace gnss
} // namespace fcb
} // namespace de

#endif // GNSS_NMEA_H_
