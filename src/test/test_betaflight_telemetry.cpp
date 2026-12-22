/**
 * @file test_betaflight_telemetry.cpp
 * @brief stock MSP telemetry decode, units, signs, freshness and DE-Pilot
 *  adapter feedback tests (MV-0074). The TCP fixture answers the same
 *  stock MSP messages a Betaflight board or SITL sends; no simulator-only
 *  telemetry path is used.
 */

#include <arpa/inet.h>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "../betaflight/fcb_betaflight_msp.hpp"
#include "../betaflight/fcb_betaflight_msp_link.hpp"
#include "../betaflight/fcb_betaflight_telemetry.hpp"
#include "../de_pilot/fcb_de_pilot_bf_adapter.hpp"

using namespace de::fcb::betaflight;
using namespace de::fcb::depilot;
using Clock = std::chrono::steady_clock;

#ifndef DE_TEST_SOURCE_ROOT
#define DE_TEST_SOURCE_ROOT "../.."
#endif

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                            \
    do                                                              \
    {                                                               \
        ++g_checks;                                                 \
        if (!(cond))                                                \
        {                                                           \
            ++g_failures;                                           \
            std::cout << "FAIL: " << msg << "  [" #cond "]"         \
                      << std::endl;                                 \
        }                                                           \
        else                                                        \
        {                                                           \
            std::cout << "ok:   " << msg << std::endl;              \
        }                                                           \
    } while (0)

#define ASSERT_TRUE(condition)                                      \
    do                                                              \
    {                                                               \
        if (!(condition))                                           \
        {                                                           \
            std::cout << "assert failed: " #condition               \
                      << " line " << __LINE__ << std::endl;         \
            return false;                                           \
        }                                                           \
    } while (0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_NEAR(value, expected, tolerance)                     \
    ASSERT_TRUE(std::fabs((value) - (expected)) <= (tolerance))

static void sleepMs(const int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

static bool waitUntil(const std::function<bool()> &condition,
                      const int timeout_ms)
{
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (Clock::now() < deadline)
    {
        if (condition()) return true;
        sleepMs(5);
    }
    return condition();
}

static void appendLe16(std::vector<uint8_t> &out, const uint16_t value)
{
    out.push_back(static_cast<uint8_t>(value & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
}

static void appendLeI16(std::vector<uint8_t> &out, const int16_t value)
{
    appendLe16(out, static_cast<uint16_t>(value));
}

static void appendLe32(std::vector<uint8_t> &out, const uint32_t value)
{
    out.push_back(static_cast<uint8_t>(value & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));
}

static void appendLeI32(std::vector<uint8_t> &out, const int32_t value)
{
    appendLe32(out, static_cast<uint32_t>(value));
}

static std::vector<uint8_t> rawImuPayload(
    const int16_t gyro_x,
    const int16_t gyro_y,
    const int16_t gyro_z)
{
    std::vector<uint8_t> payload;
    appendLeI16(payload, 0);      // acc X
    appendLeI16(payload, 0);      // acc Y
    appendLeI16(payload, 2048);   // acc Z
    appendLeI16(payload, gyro_x);
    appendLeI16(payload, gyro_y);
    appendLeI16(payload, gyro_z);
    appendLeI16(payload, 0);      // mag X
    appendLeI16(payload, 0);      // mag Y
    appendLeI16(payload, 0);      // mag Z
    return payload;
}

static std::vector<uint8_t> rawGpsPayload(
    const bool fix,
    const uint8_t satellite_count)
{
    std::vector<uint8_t> payload;
    payload.push_back(fix ? 1 : 0);
    payload.push_back(satellite_count);
    appendLe32(payload, 0);   // latitude, not feedback evidence
    appendLe32(payload, 0);   // longitude, not feedback evidence
    appendLe16(payload, 0);   // clamped absolute GPS altitude, unused
    appendLe16(payload, 0);   // ground speed
    appendLe16(payload, 0);   // ground course
    return payload;
}

static std::vector<uint8_t> attitudePayload(
    const int16_t roll_decideg,
    const int16_t pitch_decideg,
    const uint16_t yaw_deg)
{
    std::vector<uint8_t> payload;
    appendLeI16(payload, roll_decideg);
    appendLeI16(payload, pitch_decideg);
    appendLe16(payload, yaw_deg);
    return payload;
}

static std::vector<uint8_t> altitudePayload(
    const int32_t altitude_cm,
    const int16_t vario_cms)
{
    std::vector<uint8_t> payload;
    appendLeI32(payload, altitude_cm);
    appendLeI16(payload, vario_cms);
    return payload;
}

static bool testDecodeUnitsAndSigns()
{
    for (int axis = 0; axis < 3; ++axis)
    {
        for (const int sign : {1, -1})
        {
            int16_t gyro[3] = {0, 0, 0};
            gyro[axis] = static_cast<int16_t>(sign * 164);
            MspRawImu raw_imu;
            ASSERT_TRUE(decodeMspRawImu(
                rawImuPayload(gyro[0], gyro[1], gyro[2]), raw_imu));
            for (int check_axis = 0; check_axis < 3; ++check_axis)
            {
                ASSERT_TRUE(raw_imu.gyro[check_axis] == gyro[check_axis]);
            }
            const double rate_dps = betaflightGyroCountToDps(raw_imu.gyro[axis]);
            ASSERT_NEAR(rate_dps, sign * 10.009765625, 0.0001);
        }
    }

    MspRawImu short_raw;
    ASSERT_FALSE(decodeMspRawImu(std::vector<uint8_t>(17, 0), short_raw));

    MspRawGps raw_gps;
    ASSERT_TRUE(decodeMspRawGps(rawGpsPayload(true, 12), raw_gps));
    ASSERT_TRUE(raw_gps.fix);
    ASSERT_TRUE(raw_gps.satellite_count == 12);
    ASSERT_TRUE(decodeMspRawGps(rawGpsPayload(false, 3), raw_gps));
    ASSERT_FALSE(raw_gps.fix);
    ASSERT_TRUE(raw_gps.satellite_count == 3);
    ASSERT_FALSE(decodeMspRawGps(std::vector<uint8_t>(15, 0), raw_gps));

    MspAttitude attitude;
    ASSERT_TRUE(decodeMspAttitude(attitudePayload(200, -180, 135), attitude));
    ASSERT_TRUE(attitude.roll_decideg == 200);
    ASSERT_TRUE(attitude.pitch_decideg == -180);
    ASSERT_TRUE(attitude.yaw_deg == 135);

    ASSERT_TRUE(decodeMspAttitude(attitudePayload(-1800, 900, 360), attitude));
    ASSERT_TRUE(attitude.roll_decideg == -1800);
    ASSERT_TRUE(attitude.pitch_decideg == 900);
    ASSERT_TRUE(attitude.yaw_deg == 0);
    ASSERT_FALSE(decodeMspAttitude(attitudePayload(1801, 0, 0), attitude));
    ASSERT_FALSE(decodeMspAttitude(attitudePayload(0, 901, 0), attitude));
    ASSERT_FALSE(decodeMspAttitude(attitudePayload(0, 0, 361), attitude));

    MspAltitude altitude;
    ASSERT_TRUE(decodeMspAltitude(altitudePayload(12345, -230), altitude));
    ASSERT_TRUE(altitude.altitude_cm == 12345);
    ASSERT_TRUE(altitude.vario_cms == -230);
    ASSERT_TRUE(decodeMspAltitude(altitudePayload(-75, 0), altitude));
    ASSERT_TRUE(altitude.altitude_cm == -75);
    ASSERT_FALSE(decodeMspAltitude(std::vector<uint8_t>(5, 0), altitude));

    return true;
}

static bool testHeadingRateConversion()
{
    double heading_rate_dps = 0.0;

    ASSERT_TRUE(betaflightHeadingRateDps(
        0.0, 0.0, 0.0, 0.0, -30.0, heading_rate_dps));
    ASSERT_NEAR(heading_rate_dps, 30.0, 0.0001);

    ASSERT_TRUE(betaflightHeadingRateDps(
        0.0, 0.0, 0.0, 0.0, 30.0, heading_rate_dps));
    ASSERT_NEAR(heading_rate_dps, -30.0, 0.0001);

    ASSERT_TRUE(betaflightHeadingRateDps(
        20.0, 10.0, 0.0, 5.0, -20.0, heading_rate_dps));
    ASSERT_NEAR(heading_rate_dps, 17.3472961, 0.0001);

    ASSERT_TRUE(betaflightHeadingRateDps(
        -20.0, -10.0, 0.0, -5.0, 20.0, heading_rate_dps));
    ASSERT_NEAR(heading_rate_dps, -20.8202597, 0.0001);

    ASSERT_TRUE(betaflightHeadingRateDps(
        0.0, 20.0, 100.0, 0.0, 0.0, heading_rate_dps));
    ASSERT_NEAR(heading_rate_dps, 0.0, 0.0001);

    ASSERT_FALSE(betaflightHeadingRateDps(
        0.0, 90.0, 0.0, 0.0, -30.0, heading_rate_dps));
    ASSERT_FALSE(betaflightHeadingRateDps(
        0.0, -90.0, 0.0, 0.0, -30.0, heading_rate_dps));

    return true;
}

struct TelemetryFixtureState
{
    std::atomic<bool> stop {false};
    std::atomic<bool> silent_telemetry {false};
    mutable std::mutex mutex;
    std::map<uint8_t, int> request_counts;
    uint16_t sensor_mask = MSP_SENSOR_MASK_ACC |
                           MSP_SENSOR_MASK_BARO |
                           MSP_SENSOR_MASK_GYRO;
    int16_t gyro[3] = {0, 0, 0};
    int16_t roll_decideg = 0;
    int16_t pitch_decideg = 0;
    uint16_t yaw_deg = 0;
    bool gps_fix = false;
    bool armed = false;
    int32_t altitude_cm = 0;
    int16_t vario_cms = 0;
};

static bool isTelemetryCommand(const uint8_t command)
{
    return command == MSP_CMD_RAW_IMU ||
           command == MSP_CMD_RAW_GPS ||
           command == MSP_CMD_ATTITUDE ||
           command == MSP_CMD_ALTITUDE;
}

static std::vector<uint8_t> statusPayload(const uint16_t sensor_mask,
                                          const bool armed)
{
    std::vector<uint8_t> payload;
    appendLe16(payload, 125);          // cycle time
    appendLe16(payload, 0);            // I2C errors
    appendLe16(payload, sensor_mask);
    appendLe32(payload, armed ? 1 : 0); // flight mode flags: ARM box bit
    payload.push_back(0);              // pid profile
    appendLe16(payload, 20);           // system load
    appendLe16(payload, 0);            // legacy gyro cycle
    payload.push_back(0);              // no extra flight-mode bytes
    payload.push_back(32);             // arming-disable flag count
    appendLe32(payload, 0);            // arming-disable flags
    return payload;
}

static std::vector<uint8_t> fixtureResponse(
    TelemetryFixtureState &state,
    const uint8_t command)
{
    switch (command)
    {
    case MSP_CMD_API_VERSION:
        return encodeMspV1Frame(command, {0, 1, 49}, '>');
    case MSP_CMD_FC_VARIANT:
        return encodeMspV1Frame(command, {'B', 'T', 'F', 'L'}, '>');
    case MSP_CMD_FC_VERSION:
        return encodeMspV1Frame(command, {26, 12, 2}, '>');
    default:
        break;
    }

    std::lock_guard<std::mutex> lock(state.mutex);
    std::vector<uint8_t> payload;
    switch (command)
    {
    case MSP_CMD_STATUS:
        payload = statusPayload(state.sensor_mask, state.armed);
        break;
    case MSP_CMD_RAW_IMU:
        payload = rawImuPayload(state.gyro[0], state.gyro[1], state.gyro[2]);
        break;
    case MSP_CMD_RAW_GPS:
        payload = rawGpsPayload(state.gps_fix, state.gps_fix ? 10 : 3);
        break;
    case MSP_CMD_ATTITUDE:
        payload = attitudePayload(state.roll_decideg,
                                  state.pitch_decideg,
                                  state.yaw_deg);
        break;
    case MSP_CMD_ALTITUDE:
        payload = altitudePayload(state.altitude_cm, state.vario_cms);
        break;
    default:
        payload.clear();
        break;
    }
    return encodeMspV1Frame(command, payload, '>');
}

static bool writeAllBlocking(const int fd, const std::vector<uint8_t> &bytes)
{
    size_t written = 0;
    while (written < bytes.size())
    {
        const ssize_t result = ::send(fd, bytes.data() + written,
                                      bytes.size() - written, MSG_NOSIGNAL);
        if (result < 0)
        {
            if (errno == EINTR) continue;
            return false;
        }
        written += static_cast<size_t>(result);
    }
    return true;
}

static void fixtureClientLoop(const int client_fd,
                              TelemetryFixtureState &state)
{
    CMspV1Parser parser;
    uint8_t buffer[128];
    while (!state.stop.load())
    {
        struct pollfd poll_fd {};
        poll_fd.fd = client_fd;
        poll_fd.events = POLLIN;
        const int poll_result = ::poll(&poll_fd, 1, 20);
        if (poll_result < 0)
        {
            if (errno == EINTR) continue;
            break;
        }
        if (poll_result == 0) continue;
        if ((poll_fd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) break;
        if ((poll_fd.revents & POLLIN) == 0) continue;

        const ssize_t read_count = ::read(client_fd, buffer, sizeof(buffer));
        if (read_count <= 0) break;

        std::vector<uint8_t> responses;
        const std::vector<MspFrame> frames = parser.feed(
            buffer, static_cast<size_t>(read_count));
        for (const MspFrame &frame : frames)
        {
            if (frame.direction != '<') continue;
            {
                std::lock_guard<std::mutex> lock(state.mutex);
                state.request_counts[frame.command]++;
            }
            if (isTelemetryCommand(frame.command) && state.silent_telemetry.load())
            {
                continue;
            }
            const std::vector<uint8_t> response = fixtureResponse(state, frame.command);
            responses.insert(responses.end(), response.begin(), response.end());
        }

        if (!responses.empty() && !writeAllBlocking(client_fd, responses)) break;
    }
    ::close(client_fd);
}

class TcpTelemetryFixture
{
public:
    ~TcpTelemetryFixture() { stop(); }

    bool start()
    {
        m_listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (m_listen_fd < 0) return false;

        int one = 1;
        setsockopt(m_listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        struct sockaddr_in address {};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(0);
        if (::bind(m_listen_fd, reinterpret_cast<struct sockaddr *>(&address),
                   sizeof(address)) != 0)
        {
            ::close(m_listen_fd);
            m_listen_fd = -1;
            return false;
        }
        if (::listen(m_listen_fd, 2) != 0)
        {
            ::close(m_listen_fd);
            m_listen_fd = -1;
            return false;
        }

        socklen_t length = sizeof(address);
        if (::getsockname(m_listen_fd, reinterpret_cast<struct sockaddr *>(&address),
                          &length) != 0)
        {
            ::close(m_listen_fd);
            m_listen_fd = -1;
            return false;
        }
        m_port = ntohs(address.sin_port);
        m_thread = std::thread([this]() { acceptLoop(); });
        return true;
    }

    void stop()
    {
        state.stop.store(true);
        if (m_listen_fd >= 0)
        {
            ::shutdown(m_listen_fd, SHUT_RDWR);
            ::close(m_listen_fd);
            m_listen_fd = -1;
        }
        if (m_thread.joinable()) m_thread.join();
    }

    int port() const { return m_port; }

    void setMotion(const int16_t gyro_x,
                   const int16_t gyro_y,
                   const int16_t gyro_z,
                   const int16_t roll_decideg,
                   const int16_t pitch_decideg,
                   const uint16_t yaw_deg)
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.gyro[0] = gyro_x;
        state.gyro[1] = gyro_y;
        state.gyro[2] = gyro_z;
        state.roll_decideg = roll_decideg;
        state.pitch_decideg = pitch_decideg;
        state.yaw_deg = yaw_deg;
    }

    void setGpsFix(const bool fix)
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.gps_fix = fix;
    }

    void setArmed(const bool armed)
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.armed = armed;
    }

    void setAltitude(const int32_t altitude_cm, const int16_t vario_cms)
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.altitude_cm = altitude_cm;
        state.vario_cms = vario_cms;
    }

    void setSensorMask(const uint16_t sensor_mask)
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.sensor_mask = sensor_mask;
    }

    int requestCount(const uint8_t command)
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        return state.request_counts[command];
    }

    TelemetryFixtureState state;

private:
    void acceptLoop()
    {
        while (!state.stop.load())
        {
            struct pollfd poll_fd {};
            poll_fd.fd = m_listen_fd;
            poll_fd.events = POLLIN;
            const int poll_result = ::poll(&poll_fd, 1, 20);
            if (poll_result <= 0) continue;

            const int client_fd = ::accept(m_listen_fd, nullptr, nullptr);
            if (client_fd < 0) continue;
            fixtureClientLoop(client_fd, state);
        }
    }

private:
    int m_listen_fd = -1;
    int m_port = 0;
    std::thread m_thread;
};

class LinkGuard
{
public:
    ~LinkGuard()
    {
        CBetaflightMspLink::getInstance().stop();
        clearBetaflightTelemetry();
    }
};

static bool feedbackReady(const FCAdapterFeedback &feedback)
{
    return feedback.altitude_m.valid &&
           feedback.vertical_speed_ms.valid &&
           feedback.yaw_rad.valid &&
           feedback.yaw_rate_rads.valid;
}

static bool waitForFeedback(const std::function<bool(const FCAdapterFeedback&)> &predicate,
                            const int timeout_ms = 1000)
{
    return waitUntil([&]() {
        const FCAdapterFeedback feedback = betaflightPilotAdapter().readFeedback();
        return predicate(feedback);
    }, timeout_ms);
}

static bool testAdapterFeedbackIntegration()
{
    clearBetaflightTelemetry();
    TcpTelemetryFixture fixture;
    ASSERT_TRUE(fixture.start());

    BetaflightMspLinkConfig config;
    config.enabled = true;
    config.type = "tcp";
    config.ip = "127.0.0.1";
    config.tcp_port = fixture.port();
    config.connect_timeout_ms = 100;
    config.reconnect_ms = 40;
    config.identity_poll_ms = 200;
    config.status_poll_ms = 20;
    config.request_timeout_ms = 80;
    config.control_deadline_ms = 20;

    LinkGuard link_guard;
    ASSERT_TRUE(CBetaflightMspLink::getInstance().start(config));

    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedbackReady(feedback) &&
               std::fabs(feedback.altitude_m.value) < 0.001 &&
               std::fabs(feedback.vertical_speed_ms.value) < 0.001 &&
               std::fabs(feedback.yaw_rad.value) < 0.001 &&
               std::fabs(feedback.yaw_rate_rads.value) < 0.001;
    }, 1500));

    {
        const FCAdapterFeedback feedback = betaflightPilotAdapter().readFeedback();
        ASSERT_FALSE(feedback.flow_x_rads.valid);
        ASSERT_FALSE(feedback.flow_y_rads.valid);
        ASSERT_TRUE(feedback.altitude_m.sample_time_us != 0);
        ASSERT_TRUE(feedback.yaw_rate_rads.sample_time_us != 0);
    }

    // Takeoff, climb, descent and the disarm/ground-reference reset keep
    // their signs and units. A negative height is not clamped to zero.
    fixture.setArmed(true);
    fixture.setAltitude(500, 180);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid &&
               std::fabs(feedback.altitude_m.value - 5.0) < 0.01 &&
               feedback.vertical_speed_ms.valid &&
               std::fabs(feedback.vertical_speed_ms.value - 1.8) < 0.01;
    }));

    fixture.setAltitude(320, -90);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid &&
               std::fabs(feedback.altitude_m.value - 3.2) < 0.01 &&
               feedback.vertical_speed_ms.valid &&
               std::fabs(feedback.vertical_speed_ms.value + 0.9) < 0.01;
    }));

    fixture.setAltitude(-25, -20);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid &&
               std::fabs(feedback.altitude_m.value + 0.25) < 0.01 &&
               feedback.vertical_speed_ms.valid &&
               std::fabs(feedback.vertical_speed_ms.value + 0.2) < 0.01;
    }));

    fixture.setArmed(false);
    fixture.setAltitude(0, 0);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid &&
               std::fabs(feedback.altitude_m.value) < 0.01 &&
               feedback.vertical_speed_ms.valid &&
               std::fabs(feedback.vertical_speed_ms.value) < 0.01;
    }));

    // Level clockwise and counter-clockwise yaw use the verified 16.384
    // count/dps scale. Zero remains valid when the gyro is present.
    fixture.setMotion(0, 0, -491, 0, 0, 45);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.yaw_rad.valid &&
               std::fabs(feedback.yaw_rad.value - M_PI / 4.0) < 0.01 &&
               feedback.yaw_rate_rads.valid &&
               std::fabs(feedback.yaw_rate_rads.value - 0.5230448) < 0.002;
    }));

    fixture.setMotion(0, 0, 491, 0, 0, 315);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.yaw_rate_rads.valid &&
               std::fabs(feedback.yaw_rate_rads.value + 0.5230448) < 0.002;
    }));

    // Tilted attitude: body gyro Y and Z combine into heading rate. The
    // body rates are not copied as heading rate.
    fixture.setMotion(0, 82, -328, 200, 100, 225);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.yaw_rate_rads.valid &&
               std::fabs(feedback.yaw_rate_rads.value - 0.3030631) < 0.002;
    }));

    fixture.setMotion(0, 0, 0, 0, 0, 0);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.yaw_rate_rads.valid &&
               std::fabs(feedback.yaw_rate_rads.value) < 0.001;
    }));

    // Baro keeps the home-relative height usable after GPS loss. With no
    // baro, GPS or rangefinder bit the same numeric payload is unavailable.
    const uint16_t gyro_acc_baro = MSP_SENSOR_MASK_ACC |
                                   MSP_SENSOR_MASK_BARO |
                                   MSP_SENSOR_MASK_GYRO;
    const uint16_t gyro_acc_baro_gps = gyro_acc_baro | MSP_SENSOR_MASK_GPS;
    const uint16_t gyro_acc_only = MSP_SENSOR_MASK_ACC | MSP_SENSOR_MASK_GYRO;
    fixture.setSensorMask(gyro_acc_baro_gps);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid && feedback.vertical_speed_ms.valid;
    }));
    fixture.setSensorMask(gyro_acc_baro);
    sleepMs(80);
    ASSERT_TRUE(betaflightPilotAdapter().readFeedback().altitude_m.valid);
    fixture.setSensorMask(gyro_acc_only);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return !feedback.altitude_m.valid && !feedback.vertical_speed_ms.valid;
    }));

    // A rangefinder-only craft has height but stock Betaflight has no
    // variometer without BARO or GPS. Height stays valid; vertical speed is
    // explicitly unavailable rather than a false zero.
    fixture.setSensorMask(MSP_SENSOR_MASK_ACC |
                          MSP_SENSOR_MASK_GYRO |
                          MSP_SENSOR_MASK_RANGEFINDER);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid && !feedback.vertical_speed_ms.valid;
    }));

    // GPS-only height follows the fix state, not the clamped absolute GPS
    // altitude field. Loss makes the feedback unavailable and recovery makes
    // the same relative height valid again.
    const uint16_t gyro_acc_gps = MSP_SENSOR_MASK_ACC |
                                  MSP_SENSOR_MASK_GYRO |
                                  MSP_SENSOR_MASK_GPS;
    fixture.setSensorMask(gyro_acc_gps);
    fixture.setGpsFix(true);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid && feedback.vertical_speed_ms.valid;
    }));
    fixture.setGpsFix(false);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return !feedback.altitude_m.valid && !feedback.vertical_speed_ms.valid;
    }));
    fixture.setGpsFix(true);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid && feedback.vertical_speed_ms.valid;
    }));

    fixture.setSensorMask(gyro_acc_baro);
    fixture.setGpsFix(false);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.altitude_m.valid && feedback.vertical_speed_ms.valid;
    }));

    // An absent gyro makes attitude and heading-rate feedback unavailable;
    // recovery makes the same zero rate valid again.
    fixture.setSensorMask(MSP_SENSOR_MASK_ACC | MSP_SENSOR_MASK_BARO);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return !feedback.yaw_rad.valid && !feedback.yaw_rate_rads.valid &&
               feedback.altitude_m.valid;
    }));
    fixture.setSensorMask(gyro_acc_baro);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedback.yaw_rad.valid && feedback.yaw_rate_rads.valid &&
               std::fabs(feedback.yaw_rate_rads.value) < 0.001;
    }));

    // Stale telemetry is not a valid zero. Keep STATUS fresh so this check
    // isolates the telemetry sample age, then verify recovery.
    fixture.state.silent_telemetry.store(true);
    sleepMs(1200);
    {
        const FCAdapterFeedback feedback = betaflightPilotAdapter().readFeedback();
        ASSERT_FALSE(feedback.altitude_m.valid);
        ASSERT_FALSE(feedback.vertical_speed_ms.valid);
        ASSERT_FALSE(feedback.yaw_rad.valid);
        ASSERT_FALSE(feedback.yaw_rate_rads.valid);
    }
    fixture.state.silent_telemetry.store(false);
    ASSERT_TRUE(waitForFeedback([](const FCAdapterFeedback &feedback) {
        return feedbackReady(feedback);
    }, 1500));

    ASSERT_TRUE(fixture.requestCount(MSP_CMD_RAW_IMU) > 0);
    ASSERT_TRUE(fixture.requestCount(MSP_CMD_RAW_GPS) > 0);
    ASSERT_TRUE(fixture.requestCount(MSP_CMD_ATTITUDE) > 0);
    ASSERT_TRUE(fixture.requestCount(MSP_CMD_ALTITUDE) > 0);

    return true;
}

static bool readTextFile(const std::string &path, std::string &contents)
{
    std::ifstream input(path);
    if (!input) return false;
    std::ostringstream stream;
    stream << input.rdbuf();
    contents = stream.str();
    return true;
}

static bool testDependentOperationsGateInvalidFeedback()
{
    const std::filesystem::path root = std::filesystem::path(DE_TEST_SOURCE_ROOT);
    std::string altitude_source;
    std::string yaw_source;
    ASSERT_TRUE(readTextFile(
        (root / "src/de_pilot/fcb_de_pilot_change_altitude.cpp").string(),
        altitude_source));
    ASSERT_TRUE(readTextFile(
        (root / "src/de_pilot/fcb_de_pilot_yaw_control.cpp").string(),
        yaw_source));

    ASSERT_TRUE(altitude_source.find("!feedback.altitude_m.valid") != std::string::npos);
    ASSERT_TRUE(altitude_source.find("!feedback.vertical_speed_ms.valid") != std::string::npos);
    ASSERT_TRUE(altitude_source.find("abortAltitudeChange") != std::string::npos);
    ASSERT_TRUE(yaw_source.find("!feedback.yaw_rad.valid") != std::string::npos);
    ASSERT_TRUE(yaw_source.find("!feedback.yaw_rate_rads.valid") != std::string::npos);

    return true;
}

static bool testAdapterUsesOnlyStockTelemetry()
{
    const std::filesystem::path root = std::filesystem::path(DE_TEST_SOURCE_ROOT);
    std::string adapter_source;
    ASSERT_TRUE(readTextFile(
        (root / "src/de_pilot/fcb_de_pilot_bf_adapter.cpp").string(),
        adapter_source));

    ASSERT_TRUE(adapter_source.find("MSP_CMD_RAW_IMU") == std::string::npos);
    ASSERT_TRUE(adapter_source.find("readBetaflightRawImu") != std::string::npos);
    ASSERT_TRUE(adapter_source.find("readBetaflightAttitude") != std::string::npos);
    ASSERT_TRUE(adapter_source.find("readBetaflightAltitude") != std::string::npos);
    ASSERT_TRUE(adapter_source.find("getMsgGlobalPositionInt") == std::string::npos);
    ASSERT_TRUE(adapter_source.find("getMsgAttitude") == std::string::npos);
    ASSERT_TRUE(adapter_source.find("0x3013") == std::string::npos);

    return true;
}

int main()
{
    CHECK(testDecodeUnitsAndSigns(),
          "MSP telemetry payloads decode signed units, both signs on three axes, and the 16.384 count/dps scale");
    CHECK(testHeadingRateConversion(),
          "body-rate to clockwise heading-rate conversion handles both signs, level and tilted attitudes, and rejects vertical pitch");
    CHECK(testAdapterFeedbackIntegration(),
          "TCP stock MSP feed supplies valid zero, motion, altitude, stale, absent and recovered feedback");
    CHECK(testDependentOperationsGateInvalidFeedback(),
          "altitude and yaw operations keep explicit invalid-feedback gates");
    CHECK(testAdapterUsesOnlyStockTelemetry(),
          "Betaflight adapter feedback uses stock MSP telemetry rather than MAVLink attitude zeros or private estimate data");

    std::cout << (g_failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED")
              << " (" << (g_checks - g_failures) << "/" << g_checks << ")"
              << std::endl;
    return g_failures == 0 ? 0 : 1;
}
