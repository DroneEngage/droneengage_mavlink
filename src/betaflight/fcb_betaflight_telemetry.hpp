#ifndef FCB_BETAFLIGHT_TELEMETRY_H_
#define FCB_BETAFLIGHT_TELEMETRY_H_

/**
 * @file fcb_betaflight_telemetry.hpp
 * @brief stock MSP telemetry payloads and conversions for the Betaflight
 *  DE-Pilot adapter (MV-0074). The stock MAVLink ATTITUDE rates are zero,
 *  so the adapter reads MSP_RAW_IMU, MSP_RAW_GPS, MSP_ATTITUDE and MSP_ALTITUDE. Body
 *  rates stay distinct here from the clockwise heading rate that DE-Pilot
 *  consumes.
 *
 *  MSP sensor-mask bit positions are the MSP wire order, not the
 *  Betaflight sensors_e bit order: acc bit 0, baro bit 1, mag bit 2,
 *  GPS bit 3, rangefinder bit 4, gyro bit 5 and optical flow bit 6.
 */

#include <cstddef>
#include <cstdint>
#include <vector>

namespace de
{
namespace fcb
{
namespace betaflight
{

constexpr uint8_t MSP_CMD_RAW_IMU = 102;
constexpr uint8_t MSP_CMD_RAW_GPS = 106;
constexpr uint8_t MSP_CMD_ATTITUDE = 108;
constexpr uint8_t MSP_CMD_ALTITUDE = 109;

constexpr size_t MSP_RAW_IMU_PAYLOAD_BYTES = 18;
constexpr size_t MSP_RAW_GPS_PAYLOAD_BYTES = 16;
constexpr size_t MSP_ATTITUDE_PAYLOAD_BYTES = 6;
constexpr size_t MSP_ALTITUDE_PAYLOAD_BYTES = 6;

constexpr uint16_t MSP_SENSOR_MASK_ACC = 1 << 0;
constexpr uint16_t MSP_SENSOR_MASK_BARO = 1 << 1;
constexpr uint16_t MSP_SENSOR_MASK_MAG = 1 << 2;
constexpr uint16_t MSP_SENSOR_MASK_GPS = 1 << 3;
constexpr uint16_t MSP_SENSOR_MASK_RANGEFINDER = 1 << 4;
constexpr uint16_t MSP_SENSOR_MASK_GYRO = 1 << 5;
constexpr uint16_t MSP_SENSOR_MASK_OPTICAL_FLOW = 1 << 6;

// MSP_RAW_IMU carries raw gyro counts. It does not carry the sensor scale.
// The SPEEDYBEEF405V4 ICM42688P reference and the stock virtual SITL gyro
// both use the 2000 dps full-scale value: 32768 / 2000 = 16.384 counts/dps.
constexpr double BETAFLIGHT_GYRO_LSB_PER_DPS = 16.384;

constexpr uint64_t BETAFLIGHT_IMU_TELEMETRY_PERIOD_MS = 50;
constexpr uint64_t BETAFLIGHT_ATTITUDE_TELEMETRY_PERIOD_MS = 50;
constexpr uint64_t BETAFLIGHT_RAW_GPS_TELEMETRY_PERIOD_MS = 200;
constexpr uint64_t BETAFLIGHT_ALTITUDE_TELEMETRY_PERIOD_MS = 100;

struct MspRawImu
{
    int16_t acc[3] = {0, 0, 0};
    int16_t gyro[3] = {0, 0, 0};
    int16_t mag[3] = {0, 0, 0};
};

struct MspRawGps
{
    bool fix = false;
    uint8_t satellite_count = 0;
};

struct MspAttitude
{
    int16_t roll_decideg = 0;
    int16_t pitch_decideg = 0;
    uint16_t yaw_deg = 0;
};

struct MspAltitude
{
    int32_t altitude_cm = 0;
    int16_t vario_cms = 0;
};

struct MspRawImuSample
{
    MspRawImu values;
    uint64_t rx_time_us = 0;
};

struct MspRawGpsSample
{
    MspRawGps values;
    uint64_t rx_time_us = 0;
};

struct MspAttitudeSample
{
    MspAttitude values;
    uint64_t rx_time_us = 0;
};

struct MspAltitudeSample
{
    MspAltitude values;
    uint64_t rx_time_us = 0;
};

bool decodeMspRawImu(const std::vector<uint8_t> &payload,
                     MspRawImu &raw_imu);
bool decodeMspRawGps(const std::vector<uint8_t> &payload,
                     MspRawGps &raw_gps);
bool decodeMspAttitude(const std::vector<uint8_t> &payload,
                       MspAttitude &attitude);
bool decodeMspAltitude(const std::vector<uint8_t> &payload,
                       MspAltitude &altitude);

bool isBetaflightTelemetryCommand(const uint8_t command);

double betaflightGyroCountToDps(const int16_t count);

/**
 * @brief convert body rates to clockwise heading rate in degrees/second.
 *  Betaflight body axes are forward-left-up: gyro X positive rolls right,
 *  gyro Y positive pitches nose-down, and gyro Z positive turns
 *  counter-clockwise. roll_decideg is positive right and pitch_decideg is
 *  positive nose-down. The Euler heading rate is undefined at vertical
 *  pitch; false there means unavailable, not zero.
 */
bool betaflightHeadingRateDps(const double roll_deg,
                              const double pitch_deg,
                              const double gyro_x_dps,
                              const double gyro_y_dps,
                              const double gyro_z_dps,
                              double &heading_rate_dps);

void recordBetaflightTelemetry(const uint8_t command,
                               const std::vector<uint8_t> &payload,
                               const uint64_t rx_time_us);
bool readBetaflightRawImu(MspRawImuSample &sample);
bool readBetaflightRawGps(MspRawGpsSample &sample);
bool readBetaflightAttitude(MspAttitudeSample &sample);
bool readBetaflightAltitude(MspAltitudeSample &sample);
void clearBetaflightTelemetry();

/** @brief due stock telemetry poll commands; the MSP link sends each one. */
std::vector<uint8_t> betaflightTelemetryPollCommands(const uint64_t now_ms);

} // namespace betaflight
} // namespace fcb
} // namespace de

#endif // FCB_BETAFLIGHT_TELEMETRY_H_
