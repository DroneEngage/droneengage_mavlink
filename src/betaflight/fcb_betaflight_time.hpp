#ifndef FCB_BETAFLIGHT_TIME_H_
#define FCB_BETAFLIGHT_TIME_H_

/**
 * @file fcb_betaflight_time.hpp
 * @brief Betaflight firmware-version and boot-time helpers (MV-0073).
 *  Stock versions through 2026.12.2 write microseconds into
 *  GLOBAL_POSITION_INT.time_boot_ms. The correction below uses the valid
 *  millisecond clock from ATTITUDE as the wrap reference. It never infers
 *  the unit from the size of the position value.
 */

#include <cstdint>

#include "betaflight_capabilities.hpp"

namespace de
{
namespace fcb
{
namespace betaflight
{

constexpr uint8_t BETAFLIGHT_TIME_REFERENCE_YEAR_SINCE_2000 = 26;
constexpr uint8_t BETAFLIGHT_TIME_REFERENCE_MONTH = 12;
constexpr uint8_t BETAFLIGHT_TIME_REFERENCE_PATCH = 2;
constexpr uint64_t BETAFLIGHT_TIME_US_COUNTER_MODULUS = 1ULL << 32;
constexpr uint64_t BETAFLIGHT_TIME_MS_COUNTER_RANGE_US =
    BETAFLIGHT_TIME_US_COUNTER_MODULUS * 1000ULL;

struct BetaflightFirmwareVersion
{
    bool valid = false;
    // Calendar versions carry the year since 2000 here. Legacy versions carry
    // the major number here. Both orders compare correctly for this check.
    uint8_t major_or_year_since_2000 = 0;
    uint8_t minor_or_month = 0;
    uint8_t patch = 0;
};

inline BetaflightFirmwareVersion betaflightVersionFromFlightSwVersion(
    const uint32_t flight_sw_version)
{
    BetaflightFirmwareVersion version;
    version.major_or_year_since_2000 =
        static_cast<uint8_t>((flight_sw_version >> 24) & 0xFF);
    version.minor_or_month =
        static_cast<uint8_t>((flight_sw_version >> 16) & 0xFF);
    version.patch =
        static_cast<uint8_t>((flight_sw_version >> 8) & 0xFF);
    version.valid =
        (version.major_or_year_since_2000 != 0) ||
        (version.minor_or_month != 0) ||
        (version.patch != 0);
    return version;
}

inline BetaflightFirmwareVersion betaflightVersionFromMsp(
    const uint8_t major_or_year_since_2000,
    const uint8_t minor_or_month,
    const uint8_t patch)
{
    BetaflightFirmwareVersion version;
    version.major_or_year_since_2000 = major_or_year_since_2000;
    version.minor_or_month = minor_or_month;
    version.patch = patch;
    version.valid =
        (major_or_year_since_2000 != 0) ||
        (minor_or_month != 0) ||
        (patch != 0);
    return version;
}

inline bool betaflightPositionTimeVersionAffected(
    const BetaflightFirmwareVersion &version)
{
    if (!version.valid) return false;

    // The defect is present from the first MAVLink implementation through
    // the evidenced 2026.12.2 release. Later or malformed versions stay
    // unchanged until new source evidence marks them as affected.
    if ((version.major_or_year_since_2000 >= BETAFLIGHT_TIME_REFERENCE_YEAR_SINCE_2000) &&
        ((version.minor_or_month == 0) || (version.minor_or_month > 12)))
    {
        return false;
    }
    if (version.major_or_year_since_2000 < BETAFLIGHT_TIME_REFERENCE_YEAR_SINCE_2000)
    {
        return true;
    }
    if (version.major_or_year_since_2000 > BETAFLIGHT_TIME_REFERENCE_YEAR_SINCE_2000)
    {
        return false;
    }
    if (version.minor_or_month < BETAFLIGHT_TIME_REFERENCE_MONTH)
    {
        return true;
    }
    if (version.minor_or_month > BETAFLIGHT_TIME_REFERENCE_MONTH)
    {
        return false;
    }
    return version.patch <= BETAFLIGHT_TIME_REFERENCE_PATCH;
}

inline bool betaflightPositionTimeUsesMicroseconds(
    const int autopilot,
    const BetaflightFirmwareVersion &version)
{
    return (autopilot == AUTOPILOT_BETAFLIGHT_ID) &&
        betaflightPositionTimeVersionAffected(version);
}

inline uint32_t betaflightPositionUsToMsWithReference(
    const uint32_t position_time_us,
    const uint32_t reference_time_ms)
{
    // Unsigned multiplication and subtraction intentionally wrap to 32 bits,
    // as cmpTimeUs() does in the firmware. A millisecond field means one
    // 1-ms interval, so its midpoint is the best reference point. The signed
    // delta then selects the microsecond wrap cycle nearest to that reference.
    const uint32_t reference_time_us_low = reference_time_ms * 1000U + 500U;
    const int32_t offset_us =
        static_cast<int32_t>(position_time_us - reference_time_us_low);
    int64_t extended_position_us =
        (static_cast<int64_t>(reference_time_ms) * 1000LL) + 500LL + offset_us;
    if (extended_position_us < 0)
    {
        extended_position_us += static_cast<int64_t>(BETAFLIGHT_TIME_MS_COUNTER_RANGE_US);
    }

    return static_cast<uint32_t>(extended_position_us / 1000LL);
}

class BetaflightPositionTimeNormalizer
{
public:
    void reset()
    {
        m_has_reference = false;
        m_reference_time_ms = 0;
    }

    void noteMillisecondReference(const uint32_t reference_time_ms)
    {
        m_has_reference = true;
        m_reference_time_ms = reference_time_ms;
    }

    bool hasMillisecondReference() const
    {
        return m_has_reference;
    }

    uint32_t normalizePositionTimeUs(const uint32_t position_time_us) const
    {
        if (!m_has_reference)
        {
            return position_time_us / 1000U;
        }

        return betaflightPositionUsToMsWithReference(
            position_time_us,
            m_reference_time_ms);
    }

private:
    bool m_has_reference = false;
    uint32_t m_reference_time_ms = 0;
};

} // namespace betaflight
} // namespace fcb
} // namespace de

#endif // FCB_BETAFLIGHT_TIME_H_
