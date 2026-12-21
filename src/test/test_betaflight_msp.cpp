/**
 * @file test_betaflight_msp.cpp
 * @brief MSP v1 parser, serial/TCP link, reconnect and control-deadline
 *  tests for the Betaflight adapter connection (MV-0072).
 */

#include <arpa/inet.h>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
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

using namespace de::fcb::betaflight;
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

static void appendLe32(std::vector<uint8_t> &out, const uint32_t value)
{
    out.push_back(static_cast<uint8_t>(value & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));
}

static std::vector<uint8_t> apiPayload()
{
    return {0, 1, 49};
}

static std::vector<uint8_t> variantPayload()
{
    return {'B', 'T', 'F', 'L'};
}

static std::vector<uint8_t> fcVersionPayload()
{
    return {26, 12, 2};
}

static std::vector<uint8_t> statusPayload()
{
    std::vector<uint8_t> payload;
    appendLe16(payload, 125);          // cycle time
    appendLe16(payload, 2);            // I2C errors
    appendLe16(payload, 0x0025);       // sensor mask
    appendLe32(payload, 0x10203040);   // flight mode flags
    payload.push_back(1);              // pid profile
    appendLe16(payload, 42);           // system load
    appendLe16(payload, 0);            // legacy gyro cycle
    payload.push_back(0);              // no extra flight-mode bytes
    payload.push_back(32);             // arming-disable flag count
    appendLe32(payload, 0xA1B2C3D4);   // arming-disable flags
    return payload;
}

static std::vector<uint8_t> responseFrame(const uint8_t command)
{
    switch (command)
    {
    case MSP_CMD_API_VERSION:
        return encodeMspV1Frame(command, apiPayload(), '>');
    case MSP_CMD_FC_VARIANT:
        return encodeMspV1Frame(command, variantPayload(), '>');
    case MSP_CMD_FC_VERSION:
        return encodeMspV1Frame(command, fcVersionPayload(), '>');
    case MSP_CMD_STATUS:
        return encodeMspV1Frame(command, statusPayload(), '>');
    case MSP_CMD_SET_RAW_RC:
        return encodeMspV1Frame(command, {}, '>');
    default:
        return encodeMspV1Frame(command, {}, '>');
    }
}

struct ResponderState
{
    std::atomic<bool> stop {false};
    std::atomic<bool> silent {false};
    std::atomic<bool> fragment_writes {false};
    std::mutex mutex;
    std::map<uint8_t, int> request_counts;
    std::vector<uint16_t> last_rc_channels;
};

static void noteResponderRequest(ResponderState &state,
                                 const MspFrame &frame)
{
    std::lock_guard<std::mutex> lock(state.mutex);
    state.request_counts[frame.command]++;
    if (frame.command == MSP_CMD_SET_RAW_RC)
    {
        state.last_rc_channels.clear();
        for (size_t index = 0; index + 1 < frame.payload.size(); index += 2)
        {
            state.last_rc_channels.push_back(
                static_cast<uint16_t>(frame.payload[index]) |
                static_cast<uint16_t>(frame.payload[index + 1] << 8));
        }
    }
}

static int responderRequestCount(ResponderState &state, const uint8_t command)
{
    std::lock_guard<std::mutex> lock(state.mutex);
    return state.request_counts[command];
}

static std::vector<uint16_t> responderLastRc(ResponderState &state)
{
    std::lock_guard<std::mutex> lock(state.mutex);
    return state.last_rc_channels;
}

static bool writeAllBlocking(const int fd, const std::vector<uint8_t> &bytes,
                              const bool use_send)
{
    size_t written = 0;
    while (written < bytes.size())
    {
        const ssize_t result = use_send
            ? ::send(fd, bytes.data() + written,
                     bytes.size() - written, MSG_NOSIGNAL)
            : ::write(fd, bytes.data() + written,
                      bytes.size() - written);
        if (result > 0)
        {
            written += static_cast<size_t>(result);
            continue;
        }
        if (result < 0 && errno == EINTR) continue;
        return false;
    }
    return true;
}

static void responderLoop(const int fd, ResponderState &state, const bool close_fd,
                          const bool use_send)
{
    CMspV1Parser parser;
    uint8_t buffer[128];

    while (!state.stop.load())
    {
        struct pollfd poll_fd {};
        poll_fd.fd = fd;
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

        const ssize_t read_count = ::read(fd, buffer, sizeof(buffer));
        if (read_count <= 0) break;

        std::vector<uint8_t> responses;
        const std::vector<MspFrame> frames = parser.feed(
            buffer, static_cast<size_t>(read_count));
        for (const MspFrame &frame : frames)
        {
            if (frame.direction != '<') continue;
            noteResponderRequest(state, frame);
            const std::vector<uint8_t> response = responseFrame(frame.command);
            responses.insert(responses.end(), response.begin(), response.end());
        }

        if (!responses.empty() && !state.silent.load())
        {
            if (state.fragment_writes.load() && responses.size() > 2)
            {
                const std::vector<uint8_t> first(responses.begin(), responses.begin() + 2);
                const std::vector<uint8_t> rest(responses.begin() + 2, responses.end());
                if (!writeAllBlocking(fd, first, use_send)) break;
                sleepMs(2);
                if (!writeAllBlocking(fd, rest, use_send)) break;
            }
            else if (!writeAllBlocking(fd, responses, use_send))
            {
                break;
            }
        }
    }

    if (close_fd) ::close(fd);
}

class TcpMspResponder
{
public:
    ~TcpMspResponder() { stop(); }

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
        if (::listen(m_listen_fd, 4) != 0)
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
        closeClient();
        if (m_listen_fd >= 0)
        {
            ::shutdown(m_listen_fd, SHUT_RDWR);
            ::close(m_listen_fd);
            m_listen_fd = -1;
        }
        if (m_thread.joinable()) m_thread.join();
    }

    void closeClient()
    {
        const int client_fd = m_client_fd.load();
        if (client_fd >= 0) ::shutdown(client_fd, SHUT_RDWR);
    }

    int port() const { return m_port; }
    ResponderState state;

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
            m_client_fd.store(client_fd);
            responderLoop(client_fd, state, true, true);
            m_client_fd.store(-1);
        }
    }

private:
    int m_listen_fd = -1;
    int m_port = 0;
    std::atomic<int> m_client_fd {-1};
    std::thread m_thread;
};

class PtyMspResponder
{
public:
    ~PtyMspResponder() { stop(); }

    bool start()
    {
        m_master_fd = ::posix_openpt(O_RDWR | O_NOCTTY);
        if (m_master_fd < 0) return false;
        if (::grantpt(m_master_fd) != 0 || ::unlockpt(m_master_fd) != 0)
        {
            ::close(m_master_fd);
            m_master_fd = -1;
            return false;
        }

        const char *slave_name = ::ptsname(m_master_fd);
        if (slave_name == nullptr)
        {
            ::close(m_master_fd);
            m_master_fd = -1;
            return false;
        }
        m_slave_path = slave_name;
        m_thread = std::thread([this]() {
            responderLoop(m_master_fd, state, false, false);
        });
        return true;
    }

    void stop()
    {
        state.stop.store(true);
        if (m_thread.joinable()) m_thread.join();
        if (m_master_fd >= 0)
        {
            ::close(m_master_fd);
            m_master_fd = -1;
        }
    }

    const std::string &slavePath() const { return m_slave_path; }
    ResponderState state;

private:
    int m_master_fd = -1;
    std::string m_slave_path;
    std::thread m_thread;
};

static BetaflightMspLinkConfig testConfig()
{
    BetaflightMspLinkConfig config;
    config.enabled = true;
    config.connect_timeout_ms = 100;
    config.reconnect_ms = 40;
    config.identity_poll_ms = 30;
    config.status_poll_ms = 20;
    config.request_timeout_ms = 80;
    config.control_deadline_ms = 20;
    return config;
}

static bool sameExpectedIdentity(const MspIdentity &identity)
{
    return identity.api_version_valid && identity.protocol_version == 0 &&
           identity.api_major == 1 && identity.api_minor == 49 &&
           identity.variant_valid && identity.variant == "BTFL" &&
           identity.fc_version_valid && identity.fc_major == 26 &&
           identity.fc_minor == 12 && identity.fc_patch == 2;
}

static bool sameExpectedStatus(const MspStatus &status)
{
    return status.cycle_time_us == 125 && status.i2c_errors == 2 &&
           status.sensor_mask == 0x0025 &&
           status.flight_mode_flags == 0x10203040 &&
           status.pid_profile == 1 &&
           status.system_load_valid && status.system_load_percent == 42 &&
           status.arming_disable_valid &&
           status.arming_disable_flags == 0xA1B2C3D4;
}

static bool testParser()
{
    bool ok = true;

    {
        CMspV1Parser parser;
        const std::vector<uint8_t> frame = responseFrame(MSP_CMD_STATUS);
        const std::vector<MspFrame> frames = parser.feed(frame.data(), frame.size());
        ok = ok && frames.size() == 1 && frames[0].command == MSP_CMD_STATUS;
        ok = ok && frames[0].payload == statusPayload();
    }

    {
        CMspV1Parser parser;
        const std::vector<uint8_t> frame = responseFrame(MSP_CMD_API_VERSION);
        bool empty_until_end = true;
        for (size_t index = 0; index < frame.size(); ++index)
        {
            const std::vector<MspFrame> frames = parser.feed(frame.data() + index, 1);
            if (index + 1 < frame.size() && !frames.empty()) empty_until_end = false;
            if (index + 1 == frame.size())
            {
                ok = ok && frames.size() == 1 &&
                     frames[0].command == MSP_CMD_API_VERSION;
            }
        }
        ok = ok && empty_until_end;
    }

    {
        CMspV1Parser parser;
        std::vector<uint8_t> joined = responseFrame(MSP_CMD_FC_VARIANT);
        const std::vector<uint8_t> second = responseFrame(MSP_CMD_FC_VERSION);
        joined.insert(joined.end(), second.begin(), second.end());
        const std::vector<MspFrame> frames = parser.feed(joined.data(), joined.size());
        ok = ok && frames.size() == 2 &&
             frames[0].command == MSP_CMD_FC_VARIANT &&
             frames[1].command == MSP_CMD_FC_VERSION;
    }

    {
        CMspV1Parser parser;
        std::vector<uint8_t> corrupt = responseFrame(MSP_CMD_STATUS);
        corrupt.back() ^= 0x55;
        const std::vector<uint8_t> valid = responseFrame(MSP_CMD_API_VERSION);
        corrupt.insert(corrupt.end(), valid.begin(), valid.end());
        const std::vector<MspFrame> frames = parser.feed(corrupt.data(), corrupt.size());
        ok = ok && frames.size() == 1 &&
             frames[0].command == MSP_CMD_API_VERSION &&
             parser.corruptFrames() == 1;
    }

    {
        CMspV1Parser parser;
        const uint8_t short_frame[] = {'$', 'M', '>', 9, MSP_CMD_STATUS, 1, 2};
        const std::vector<MspFrame> frames = parser.feed(short_frame, sizeof(short_frame));
        ok = ok && frames.empty() && parser.bufferedBytes() == sizeof(short_frame);
    }

    {
        CMspV1Parser parser;
        std::vector<uint8_t> noise(4096, 0x31);
        for (size_t offset = 0; offset < noise.size(); offset += 97) noise[offset] = '$';
        parser.feed(noise.data(), noise.size());
        ok = ok && parser.bufferedBytes() <= MSP_V1_PARSER_BUFFER_BYTES &&
             parser.droppedBytes() > 0;
    }

    return ok;
}

static bool testStatusDecode()
{
    MspStatus status;
    if (!decodeMspStatus(statusPayload(), status)) return false;
    if (!sameExpectedStatus(status)) return false;

    const std::vector<uint8_t> full_payload = statusPayload();
    const std::vector<uint8_t> short_payload(full_payload.begin(),
                                             full_payload.begin() + 10);
    return !decodeMspStatus(short_payload, status);
}

static bool testTransportIdentity(const std::string &transport_name)
{
    BetaflightMspLinkConfig config = testConfig();
    TcpMspResponder tcp_responder;
    PtyMspResponder pty_responder;

    if (transport_name == "tcp")
    {
        if (!tcp_responder.start()) return false;
        config.type = "tcp";
        config.ip = "127.0.0.1";
        config.tcp_port = tcp_responder.port();
    }
    else
    {
        if (!pty_responder.start()) return false;
        config.type = "serial";
        config.serial_port = pty_responder.slavePath();
        config.baudrate = 115200;
    }

    CBetaflightMspLink link;
    if (!link.start(config)) return false;

    MspIdentity identity;
    MspStatus status;
    const bool ready = waitUntil([&]() {
        return link.readIdentity(identity) && link.readStatus(status);
    }, 1500);

    bool ok = ready && sameExpectedIdentity(identity) && sameExpectedStatus(status);
    ok = ok && link.transportDescription().find(transport_name + ":") == 0;
    link.stop();
    return ok;
}

static bool testTimeoutAndReconnect()
{
    TcpMspResponder responder;
    if (!responder.start()) return false;

    BetaflightMspLinkConfig config = testConfig();
    config.type = "tcp";
    config.ip = "127.0.0.1";
    config.tcp_port = responder.port();

    CBetaflightMspLink link;
    if (!link.start(config)) return false;

    bool ok = waitUntil([&]() { return link.isConnected(); }, 500);
    MspStatus status;
    MspIdentity identity;

    responder.state.silent.store(true);
    ok = ok && waitUntil([&]() { return link.isConnected(); }, 500);
    ok = ok && waitUntil([&]() { return !link.readStatus(status); }, 500);

    responder.state.silent.store(false);
    ok = ok && waitUntil([&]() { return link.readStatus(status); }, 1000);
    ok = ok && sameExpectedStatus(status);

    responder.closeClient();
    ok = ok && waitUntil([&]() { return !link.isConnected(); }, 1000);
    ok = ok && !link.readIdentity(identity) && !link.readStatus(status);

    ok = ok && waitUntil([&]() {
        return link.isConnected() && link.readIdentity(identity) && link.readStatus(status);
    }, 1500);
    ok = ok && sameExpectedIdentity(identity) && sameExpectedStatus(status);

    link.stop();
    return ok;
}

static bool testControlDeadline()
{
    TcpMspResponder responder;
    if (!responder.start()) return false;

    BetaflightMspLinkConfig config = testConfig();
    config.type = "tcp";
    config.ip = "127.0.0.1";
    config.tcp_port = responder.port();
    config.control_deadline_ms = 20;

    responder.state.silent.store(true);

    CBetaflightMspLink link;
    if (!link.start(config)) return false;
    bool ok = waitUntil([&]() { return link.isConnected(); }, 500);

    const std::vector<uint16_t> channels = {
        1500, 1501, 1100, 1499, 1000, 2000, 1200, 1800
    };
    uint64_t worst_write_us = 0;
    for (int iteration = 0; iteration < 20; ++iteration)
    {
        const auto start = Clock::now();
        const bool sent = link.sendRcOverride(channels);
        const auto end = Clock::now();
        ok = ok && sent;
        worst_write_us = std::max<uint64_t>(
            worst_write_us,
            std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());
    }

    ok = ok && worst_write_us <
        static_cast<uint64_t>(config.control_deadline_ms) * 1000;
    ok = ok && waitUntil([&]() {
        return responderRequestCount(responder.state, MSP_CMD_SET_RAW_RC) >= 20;
    }, 500);
    ok = ok && responderLastRc(responder.state) == channels;

    std::cout << "info: worst control write " << worst_write_us << " us" << std::endl;
    link.stop();
    return ok;
}

static bool testConfigParse()
{
    nlohmann::json json_config;
    json_config["betaflight_msp"] = {
        {"enabled", true},
        {"type", "TCP"},
        {"ip", "127.0.0.1"},
        {"tcp_port", 5761},
        {"control_deadline_ms", 20}
    };

    const BetaflightMspLinkConfig config = betaflightMspLinkConfigFromJson(json_config);
    return config.enabled && config.type == "tcp" && config.tcp_port == 5761 &&
           config.control_deadline_ms == 20;
}

static bool testForbiddenInterfaces()
{
    const std::filesystem::path root =
        std::filesystem::path(DE_TEST_SOURCE_ROOT) / "src" / "betaflight";
    if (!std::filesystem::exists(root)) return false;

    const std::vector<std::string> forbidden = {
        "0x3013", "msp2_sensor", "truth", "udp_pilot", "fault_port",
        "sock_dgram"
    };

    bool ok = true;
    for (const auto &entry : std::filesystem::directory_iterator(root))
    {
        if (!entry.is_regular_file()) continue;
        const std::string extension = entry.path().extension().string();
        if (extension != ".cpp" && extension != ".hpp" && extension != ".h") continue;

        std::ifstream input(entry.path());
        std::stringstream buffer;
        buffer << input.rdbuf();
        std::string text = buffer.str();
        std::transform(text.begin(), text.end(), text.begin(),
                       [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
        for (const std::string &needle : forbidden)
        {
            if (text.find(needle) != std::string::npos)
            {
                std::cout << "forbidden token " << needle << " in "
                          << entry.path() << std::endl;
                ok = false;
            }
        }
    }
    return ok;
}

int main()
{
    CHECK(testParser(), "MSP parser: complete, fragmented, joined, short, corrupt and bounded input");
    CHECK(testStatusDecode(), "MSP_STATUS payload decodes identity-independent status fields");
    CHECK(testTransportIdentity("serial"), "serial transport: identity and status match the fixture");
    CHECK(testTransportIdentity("tcp"), "TCP transport: identity and status match the same fixture");
    CHECK(testTimeoutAndReconnect(), "timeout, disconnect state clear and reconnect over TCP");
    CHECK(testControlDeadline(), "silent polling does not delay an RC control write past 20 ms");
    CHECK(testConfigParse(), "betaflight_msp config parses and normalizes the transport type");
    CHECK(testForbiddenInterfaces(), "production MSP link uses no private sensor injection, truth, UDP pilot or fault interface");

    std::cout << (g_failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED")
              << " (" << (g_checks - g_failures) << "/" << g_checks << ")"
              << std::endl;
    return g_failures == 0 ? 0 : 1;
}
