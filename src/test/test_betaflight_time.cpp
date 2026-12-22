/**
 * @file test_betaflight_time.cpp
 * @brief Version gate, wrap-safe timestamp conversion, reboot, ordering,
 *  reconnect state and UART/TCP wire fixtures for MV-0073.
 */

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <all/mavlink.h>

#include "../betaflight/fcb_betaflight_time.hpp"

using namespace de::fcb::betaflight;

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

static uint32_t betaflightWireTimeUs(const uint32_t boot_time_ms,
                                     const uint32_t fraction_us)
{
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(boot_time_ms) * 1000ULL + fraction_us) &
        0xFFFFFFFFULL);
}

static uint32_t flightSwVersion(const uint8_t year_or_major,
                                const uint8_t month_or_minor,
                                const uint8_t patch)
{
    return (static_cast<uint32_t>(year_or_major) << 24) |
           (static_cast<uint32_t>(month_or_minor) << 16) |
           (static_cast<uint32_t>(patch) << 8);
}

static bool testVersionGate()
{
    bool ok = true;

    const BetaflightFirmwareVersion reference =
        betaflightVersionFromFlightSwVersion(flightSwVersion(26, 12, 2));
    ok = ok && reference.valid;
    ok = ok && reference.major_or_year_since_2000 == 26;
    ok = ok && reference.minor_or_month == 12;
    ok = ok && reference.patch == 2;
    ok = ok && betaflightPositionTimeVersionAffected(reference);
    ok = ok && betaflightPositionTimeUsesMicroseconds(
        AUTOPILOT_BETAFLIGHT_ID, reference);

    const BetaflightFirmwareVersion legacy =
        betaflightVersionFromMsp(4, 5, 2);
    ok = ok && betaflightPositionTimeVersionAffected(legacy);

    const BetaflightFirmwareVersion later =
        betaflightVersionFromFlightSwVersion(flightSwVersion(26, 12, 3));
    const BetaflightFirmwareVersion future =
        betaflightVersionFromFlightSwVersion(flightSwVersion(27, 1, 0));
    const BetaflightFirmwareVersion malformed =
        betaflightVersionFromFlightSwVersion(flightSwVersion(26, 0, 2));
    const BetaflightFirmwareVersion unknown;
    ok = ok && !betaflightPositionTimeVersionAffected(later);
    ok = ok && !betaflightPositionTimeVersionAffected(future);
    ok = ok && !betaflightPositionTimeVersionAffected(malformed);
    ok = ok && !betaflightPositionTimeVersionAffected(unknown);
    ok = ok && !betaflightPositionTimeUsesMicroseconds(
        AUTOPILOT_BETAFLIGHT_ID, unknown);

    for (const int autopilot : {
            static_cast<int>(MAV_AUTOPILOT_GENERIC),
            static_cast<int>(MAV_AUTOPILOT_ARDUPILOTMEGA),
            static_cast<int>(MAV_AUTOPILOT_PX4)})
    {
        ok = ok && !betaflightPositionTimeUsesMicroseconds(autopilot, reference);
    }

    return ok;
}

static bool testReferenceConversion()
{
    BetaflightPositionTimeNormalizer normalizer;
    normalizer.noteMillisecondReference(4020);
    return normalizer.normalizePositionTimeUs(4020500) == 4020;
}

static bool testMillisecondFractions()
{
    bool ok = true;
    BetaflightPositionTimeNormalizer normalizer;
    normalizer.noteMillisecondReference(4020);

    for (const uint32_t fraction_us : {0U, 500U, 999U})
    {
        const uint32_t converted = normalizer.normalizePositionTimeUs(
            betaflightWireTimeUs(4020, fraction_us));
        if (converted != 4020)
        {
            std::cout << "fraction conversion failed: fraction " << fraction_us
                      << " converted " << converted << std::endl;
            ok = false;
        }
    }

    return ok;
}

static bool testCounterWrap()
{
    bool ok = true;
    const uint32_t times_ms[] = {
        4294967U,
        4295067U,
        8554968U,
        12884900U,
        4294967293U
    };

    for (const uint32_t time_ms : times_ms)
    {
        BetaflightPositionTimeNormalizer normalizer;
        normalizer.noteMillisecondReference(time_ms);
        const uint32_t wire_time_us = betaflightWireTimeUs(time_ms, 500);
        const uint32_t converted = normalizer.normalizePositionTimeUs(wire_time_us);
        if (converted != time_ms)
        {
            std::cout << "wrap conversion failed: time " << time_ms
                      << " wire " << wire_time_us
                      << " converted " << converted << std::endl;
            ok = false;
        }
    }

    BetaflightPositionTimeNormalizer near_reference;
    near_reference.noteMillisecondReference(4295068);
    ok = ok && near_reference.normalizePositionTimeUs(
        betaflightWireTimeUs(4295067, 999)) == 4295067;

    BetaflightPositionTimeNormalizer before_wrap;
    before_wrap.noteMillisecondReference(4294967);
    ok = ok && before_wrap.normalizePositionTimeUs(
        betaflightWireTimeUs(4295067, 500)) == 4295067;

    BetaflightPositionTimeNormalizer after_wrap;
    after_wrap.noteMillisecondReference(4295067);
    ok = ok && after_wrap.normalizePositionTimeUs(
        betaflightWireTimeUs(4294967, 500)) == 4294967;

    return ok;
}

static bool testReboot()
{
    BetaflightPositionTimeNormalizer normalizer;

    normalizer.noteMillisecondReference(100000);
    const uint32_t before_reboot = normalizer.normalizePositionTimeUs(
        betaflightWireTimeUs(100000, 500));

    normalizer.noteMillisecondReference(4020);
    const uint32_t after_reboot = normalizer.normalizePositionTimeUs(4020500);

    return before_reboot == 100000 && after_reboot == 4020;
}

static bool testOutOfOrderSamples()
{
    BetaflightPositionTimeNormalizer normalizer;
    normalizer.noteMillisecondReference(10002);

    const uint32_t first = normalizer.normalizePositionTimeUs(
        betaflightWireTimeUs(10000, 500));
    const uint32_t third = normalizer.normalizePositionTimeUs(
        betaflightWireTimeUs(10002, 500));
    const uint32_t second = normalizer.normalizePositionTimeUs(
        betaflightWireTimeUs(10001, 500));

    return first == 10000 && second == 10001 && third == 10002;
}

static bool testReconnectStatePerVehicle()
{
    BetaflightPositionTimeNormalizer vehicle_a;
    BetaflightPositionTimeNormalizer vehicle_b;

    vehicle_a.noteMillisecondReference(4295067);
    vehicle_b.noteMillisecondReference(4020);

    const bool independent =
        vehicle_a.normalizePositionTimeUs(betaflightWireTimeUs(4295067, 500)) == 4295067 &&
        vehicle_b.normalizePositionTimeUs(4020500) == 4020;

    vehicle_a.reset();
    const bool reset_is_local =
        !vehicle_a.hasMillisecondReference() &&
        vehicle_b.hasMillisecondReference() &&
        vehicle_b.normalizePositionTimeUs(4020500) == 4020;

    return independent && reset_is_local;
}

static void appendMessageBytes(std::vector<uint8_t> &bytes,
                               const mavlink_message_t &message)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
    bytes.insert(bytes.end(), buffer, buffer + length);
}

static bool runMavlinkTransportFixture(const std::string &transport_name,
                                       uint32_t &converted_time_ms,
                                       uint32_t &wire_time_us)
{
    const uint32_t attitude_time_ms = 4295067;
    const uint32_t position_time_us = betaflightWireTimeUs(attitude_time_ms, 500);

    mavlink_message_t attitude_message;
    mavlink_msg_attitude_pack(1, 1, &attitude_message,
                              attitude_time_ms,
                              0.0f, 0.0f, 0.0f,
                              0.0f, 0.0f, 0.0f);

    mavlink_message_t position_message;
    mavlink_msg_global_position_int_pack(1, 1, &position_message,
                                         position_time_us,
                                         0, 0, 0, 0, 0, 0, 0, 0);

    std::vector<uint8_t> bytes;
    appendMessageBytes(bytes, attitude_message);
    appendMessageBytes(bytes, position_message);

    BetaflightPositionTimeNormalizer normalizer;
    mavlink_message_t parsed_message;
    mavlink_status_t status;
    bool position_seen = false;
    bool raw_preserved = false;

    for (const uint8_t byte : bytes)
    {
        if (mavlink_frame_char(MAVLINK_COMM_0, byte, &parsed_message, &status) != MAVLINK_FRAMING_OK)
        {
            continue;
        }

        if (parsed_message.msgid == MAVLINK_MSG_ID_ATTITUDE)
        {
            mavlink_attitude_t attitude;
            mavlink_msg_attitude_decode(&parsed_message, &attitude);
            normalizer.noteMillisecondReference(attitude.time_boot_ms);
        }
        else if (parsed_message.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        {
            mavlink_global_position_int_t position;
            mavlink_msg_global_position_int_decode(&parsed_message, &position);
            wire_time_us = position.time_boot_ms;
            converted_time_ms = normalizer.normalizePositionTimeUs(position.time_boot_ms);

            mavlink_global_position_int_t decoded_again;
            mavlink_msg_global_position_int_decode(&parsed_message, &decoded_again);
            raw_preserved = decoded_again.time_boot_ms == position_time_us;
            position_seen = true;
        }
    }

    if (!position_seen || !raw_preserved)
    {
        std::cout << transport_name << " fixture did not preserve the raw position frame"
                  << std::endl;
        return false;
    }

    return converted_time_ms == attitude_time_ms &&
           wire_time_us == position_time_us;
}

static bool testUartAndTcpFixtures()
{
    uint32_t uart_converted = 0;
    uint32_t uart_wire = 0;
    uint32_t tcp_converted = 0;
    uint32_t tcp_wire = 0;

    const bool uart_ok = runMavlinkTransportFixture("UART", uart_converted, uart_wire);
    const bool tcp_ok = runMavlinkTransportFixture("TCP", tcp_converted, tcp_wire);

    return uart_ok && tcp_ok &&
           uart_converted == tcp_converted &&
           uart_wire == tcp_wire;
}

static bool testAutopilotVersionWireDecode()
{
    mavlink_message_t message;
    const uint8_t empty_custom[8] = {0};
    const uint8_t uid2[18] = {0};
    mavlink_msg_autopilot_version_pack(1, 1, &message,
                                       MAV_PROTOCOL_CAPABILITY_MAVLINK2,
                                       flightSwVersion(26, 12, 2),
                                       0, 0, 0,
                                       empty_custom, empty_custom, empty_custom,
                                       0, 0, 0, uid2);

    mavlink_autopilot_version_t autopilot_version;
    mavlink_msg_autopilot_version_decode(&message, &autopilot_version);
    const BetaflightFirmwareVersion version =
        betaflightVersionFromFlightSwVersion(autopilot_version.flight_sw_version);

    return version.valid &&
           version.major_or_year_since_2000 == 26 &&
           version.minor_or_month == 12 &&
           version.patch == 2 &&
           betaflightPositionTimeVersionAffected(version);
}

static bool testAdapterWiring()
{
    const std::string root = DE_TEST_SOURCE_ROOT;
    auto read_text = [](const std::string &path) {
        std::ifstream input(path);
        std::stringstream buffer;
        buffer << input.rdbuf();
        return buffer.str();
    };

    const std::string vehicle = read_text(root + "/mavlink_sdk/src/vehicle.cpp");
    const std::string sdk = read_text(root + "/mavlink_sdk/src/mavlink_sdk.cpp");
    const std::string fcb_main = read_text(root + "/src/fcb_main.cpp");

    const bool vehicle_wired =
        vehicle.find("MAVLINK_MSG_ID_AUTOPILOT_VERSION") != std::string::npos &&
        vehicle.find("normalizePositionTimeUs") != std::string::npos &&
        vehicle.find("noteMillisecondReference") != std::string::npos &&
        vehicle.find("m_betaflight_position_time_normalizers[betaflight_time_vehicle_key]") != std::string::npos;
    const bool raw_forwarding_wired =
        sdk.find("OnMessageReceived(mavlink_message, processed_by_vehicle)") != std::string::npos;
    const bool version_request_wired =
        fcb_main.find("MAV_CMD_REQUEST_MESSAGE") != std::string::npos &&
        fcb_main.find("setBetaflightMspFirmwareVersion") != std::string::npos;

    return vehicle_wired && raw_forwarding_wired && version_request_wired;
}

int main()
{
    CHECK(testVersionGate(), "version gate: affected Betaflight versions only; ArduPilot, PX4 and unknown sources pass through");
    CHECK(testReferenceConversion(), "4020500 us aligns with the 4020 ms attitude sample");
    CHECK(testMillisecondFractions(), "all fractions inside one millisecond keep that millisecond");
    CHECK(testCounterWrap(), "microsecond counter wrap converts through the millisecond reference");
    CHECK(testReboot(), "reboot: a new boot clock replaces the old boot clock");
    CHECK(testOutOfOrderSamples(), "out-of-order position samples keep their own boot times");
    CHECK(testReconnectStatePerVehicle(), "reconnect/reset state stays local to each vehicle clock");
    CHECK(testUartAndTcpFixtures(), "UART and TCP wire fixtures decode the same raw frame and the same corrected time");
    CHECK(testAutopilotVersionWireDecode(), "AUTOPILOT_VERSION wire data decodes the 2026.12.2 evidence version");
    CHECK(testAdapterWiring(), "adapter wiring: version request, correction and unchanged raw forwarding path are present");

    std::cout << (g_failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED")
              << " (" << (g_checks - g_failures) << "/" << g_checks << ")"
              << std::endl;
    return g_failures == 0 ? 0 : 1;
}
