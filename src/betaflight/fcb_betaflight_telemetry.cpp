#include "fcb_betaflight_telemetry.hpp"

#include <cmath>
#include <mutex>

namespace de
{
namespace fcb
{
namespace betaflight
{

namespace
{

constexpr double BETAFLIGHT_HEADING_MIN_COS_PITCH = 0.001;

uint16_t readLe16(const uint8_t *data)
{
    return static_cast<uint16_t>(data[0]) |
           static_cast<uint16_t>(data[1] << 8);
}

int16_t readLeI16(const uint8_t *data)
{
    return static_cast<int16_t>(readLe16(data));
}

uint32_t readLe32(const uint8_t *data)
{
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

int32_t readLeI32(const uint8_t *data)
{
    return static_cast<int32_t>(readLe32(data));
}

struct TelemetryState
{
    bool raw_imu_valid = false;
    bool raw_gps_valid = false;
    bool attitude_valid = false;
    bool altitude_valid = false;
    MspRawImuSample raw_imu;
    MspRawGpsSample raw_gps;
    MspAttitudeSample attitude;
    MspAltitudeSample altitude;
    uint64_t next_raw_imu_poll_ms = 0;
    uint64_t next_raw_gps_poll_ms = 0;
    uint64_t next_attitude_poll_ms = 0;
    uint64_t next_altitude_poll_ms = 0;
};

TelemetryState g_telemetry_state;
std::mutex g_telemetry_mutex;

bool pollDue(uint64_t &next_poll_ms,
             const uint64_t period_ms,
             const uint64_t now_ms)
{
    if ((next_poll_ms != 0) && (now_ms < next_poll_ms)) return false;
    next_poll_ms = now_ms + period_ms;
    return true;
}

} // namespace

bool decodeMspRawImu(const std::vector<uint8_t> &payload,
                     MspRawImu &raw_imu)
{
    if (payload.size() < MSP_RAW_IMU_PAYLOAD_BYTES) return false;

    for (size_t axis = 0; axis < 3; ++axis)
    {
        raw_imu.acc[axis] = readLeI16(payload.data() + axis * 2);
        raw_imu.gyro[axis] = readLeI16(payload.data() + 6 + axis * 2);
        raw_imu.mag[axis] = readLeI16(payload.data() + 12 + axis * 2);
    }
    return true;
}

bool decodeMspRawGps(const std::vector<uint8_t> &payload,
                     MspRawGps &raw_gps)
{
    if (payload.size() < MSP_RAW_GPS_PAYLOAD_BYTES) return false;

    // Only the fix state and satellite count are feedback evidence. The
    // altitude in this payload is absolute GPS height and is clamped to a
    // non-negative metre value by stock Betaflight, so it is not read here.
    raw_gps.fix = payload[0] != 0;
    raw_gps.satellite_count = payload[1];
    return true;
}

bool decodeMspAttitude(const std::vector<uint8_t> &payload,
                       MspAttitude &attitude)
{
    if (payload.size() < MSP_ATTITUDE_PAYLOAD_BYTES) return false;

    const int16_t roll_decideg = readLeI16(payload.data());
    const int16_t pitch_decideg = readLeI16(payload.data() + 2);
    uint16_t yaw_deg = readLe16(payload.data() + 4);

    if ((roll_decideg < -1800) || (roll_decideg > 1800) ||
        (pitch_decideg < -900) || (pitch_decideg > 900) ||
        (yaw_deg > 360))
    {
        return false;
    }
    if (yaw_deg == 360) yaw_deg = 0;

    attitude.roll_decideg = roll_decideg;
    attitude.pitch_decideg = pitch_decideg;
    attitude.yaw_deg = yaw_deg;
    return true;
}

bool decodeMspAltitude(const std::vector<uint8_t> &payload,
                       MspAltitude &altitude)
{
    if (payload.size() < MSP_ALTITUDE_PAYLOAD_BYTES) return false;

    altitude.altitude_cm = readLeI32(payload.data());
    altitude.vario_cms = readLeI16(payload.data() + 4);
    return true;
}

bool isBetaflightTelemetryCommand(const uint8_t command)
{
    return command == MSP_CMD_RAW_IMU ||
           command == MSP_CMD_RAW_GPS ||
           command == MSP_CMD_ATTITUDE ||
           command == MSP_CMD_ALTITUDE;
}

double betaflightGyroCountToDps(const int16_t count)
{
    return static_cast<double>(count) / BETAFLIGHT_GYRO_LSB_PER_DPS;
}

bool betaflightHeadingRateDps(const double roll_deg,
                              const double pitch_deg,
                              const double gyro_x_dps,
                              const double gyro_y_dps,
                              const double gyro_z_dps,
                              double &heading_rate_dps)
{
    (void)gyro_x_dps;
    if (!std::isfinite(roll_deg) || !std::isfinite(pitch_deg) ||
        !std::isfinite(gyro_y_dps) || !std::isfinite(gyro_z_dps))
    {
        return false;
    }

    const double roll_rad = roll_deg * M_PI / 180.0;
    const double pitch_rad = pitch_deg * M_PI / 180.0;
    const double cos_pitch = std::cos(pitch_rad);
    if (std::fabs(cos_pitch) < BETAFLIGHT_HEADING_MIN_COS_PITCH) return false;

    // For Betaflight's forward-left-up body axes the clockwise heading
    // rate is the negative NWU Z Euler rate:
    // yaw_cw_dot = -(r cos(roll) + q sin(roll)) / cos(pitch).
    heading_rate_dps =
        -(gyro_z_dps * std::cos(roll_rad) +
          gyro_y_dps * std::sin(roll_rad)) / cos_pitch;
    return std::isfinite(heading_rate_dps);
}

void recordBetaflightTelemetry(const uint8_t command,
                               const std::vector<uint8_t> &payload,
                               const uint64_t rx_time_us)
{
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);
    switch (command)
    {
    case MSP_CMD_RAW_IMU:
    {
        MspRawImu raw_imu;
        if (decodeMspRawImu(payload, raw_imu))
        {
            g_telemetry_state.raw_imu.values = raw_imu;
            g_telemetry_state.raw_imu.rx_time_us = rx_time_us;
            g_telemetry_state.raw_imu_valid = true;
        }
        break;
    }

    case MSP_CMD_RAW_GPS:
    {
        MspRawGps raw_gps;
        if (decodeMspRawGps(payload, raw_gps))
        {
            g_telemetry_state.raw_gps.values = raw_gps;
            g_telemetry_state.raw_gps.rx_time_us = rx_time_us;
            g_telemetry_state.raw_gps_valid = true;
        }
        break;
    }

    case MSP_CMD_ATTITUDE:
    {
        MspAttitude attitude;
        if (decodeMspAttitude(payload, attitude))
        {
            g_telemetry_state.attitude.values = attitude;
            g_telemetry_state.attitude.rx_time_us = rx_time_us;
            g_telemetry_state.attitude_valid = true;
        }
        break;
    }

    case MSP_CMD_ALTITUDE:
    {
        MspAltitude altitude;
        if (decodeMspAltitude(payload, altitude))
        {
            g_telemetry_state.altitude.values = altitude;
            g_telemetry_state.altitude.rx_time_us = rx_time_us;
            g_telemetry_state.altitude_valid = true;
        }
        break;
    }

    default:
        break;
    }
}

bool readBetaflightRawImu(MspRawImuSample &sample)
{
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);
    if (!g_telemetry_state.raw_imu_valid) return false;
    sample = g_telemetry_state.raw_imu;
    return true;
}

bool readBetaflightRawGps(MspRawGpsSample &sample)
{
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);
    if (!g_telemetry_state.raw_gps_valid) return false;
    sample = g_telemetry_state.raw_gps;
    return true;
}

bool readBetaflightAttitude(MspAttitudeSample &sample)
{
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);
    if (!g_telemetry_state.attitude_valid) return false;
    sample = g_telemetry_state.attitude;
    return true;
}

bool readBetaflightAltitude(MspAltitudeSample &sample)
{
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);
    if (!g_telemetry_state.altitude_valid) return false;
    sample = g_telemetry_state.altitude;
    return true;
}

void clearBetaflightTelemetry()
{
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);
    g_telemetry_state = TelemetryState();
}

std::vector<uint8_t> betaflightTelemetryPollCommands(const uint64_t now_ms)
{
    std::vector<uint8_t> commands;
    std::lock_guard<std::mutex> lock(g_telemetry_mutex);

    if (pollDue(g_telemetry_state.next_raw_imu_poll_ms,
                BETAFLIGHT_IMU_TELEMETRY_PERIOD_MS, now_ms))
    {
        commands.push_back(MSP_CMD_RAW_IMU);
    }
    if (pollDue(g_telemetry_state.next_raw_gps_poll_ms,
                BETAFLIGHT_RAW_GPS_TELEMETRY_PERIOD_MS, now_ms))
    {
        commands.push_back(MSP_CMD_RAW_GPS);
    }
    if (pollDue(g_telemetry_state.next_attitude_poll_ms,
                BETAFLIGHT_ATTITUDE_TELEMETRY_PERIOD_MS, now_ms))
    {
        commands.push_back(MSP_CMD_ATTITUDE);
    }
    if (pollDue(g_telemetry_state.next_altitude_poll_ms,
                BETAFLIGHT_ALTITUDE_TELEMETRY_PERIOD_MS, now_ms))
    {
        commands.push_back(MSP_CMD_ALTITUDE);
    }
    return commands;
}

} // namespace betaflight
} // namespace fcb
} // namespace de
