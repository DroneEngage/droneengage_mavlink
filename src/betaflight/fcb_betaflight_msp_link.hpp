#ifndef FCB_BETAFLIGHT_MSP_LINK_H_
#define FCB_BETAFLIGHT_MSP_LINK_H_

/**
 * @file fcb_betaflight_msp_link.hpp
 * @brief transport-independent MSP link for the Betaflight module
 *  (MV-0072). The MAVLink link stays on fcb_connection_uri; this link is
 *  the separate standard MSP byte stream on serial or TCP.
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "fcb_betaflight_msp.hpp"

namespace de
{
namespace fcb
{
namespace betaflight
{

constexpr size_t MSP_LINK_READ_CHUNK_BYTES = 128;
constexpr size_t MSP_LINK_READ_CHUNKS_PER_CYCLE = 4;

struct BetaflightMspLinkConfig
{
    bool enabled = false;
    std::string type = "serial";
    std::string serial_port = "/dev/ttyUSB1";
    int baudrate = 115200;
    std::string ip = "127.0.0.1";
    int tcp_port = 5761;
    int connect_timeout_ms = 200;
    int reconnect_ms = 500;
    int identity_poll_ms = 1000;
    int status_poll_ms = 100;
    int request_timeout_ms = 200;
    int control_deadline_ms = 20;
};

BetaflightMspLinkConfig betaflightMspLinkConfigFromJson(
    const nlohmann::json &jsonConfig);

class IMspByteTransport
{
public:
    virtual ~IMspByteTransport() = default;

    virtual bool open() = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;
    virtual int readBytes(uint8_t *data, const size_t max_length) = 0;
    virtual bool writeBytes(const uint8_t *data,
                            const size_t length,
                            const int timeout_ms) = 0;
    virtual std::string describe() const = 0;
};

class CMspSerialTransport final : public IMspByteTransport
{
public:
    CMspSerialTransport(std::string port, const int baudrate);
    ~CMspSerialTransport() override;

    bool open() override;
    void close() override;
    bool isOpen() const override;
    int readBytes(uint8_t *data, const size_t max_length) override;
    bool writeBytes(const uint8_t *data,
                    const size_t length,
                    const int timeout_ms) override;
    std::string describe() const override;

private:
    std::string m_port;
    int m_baudrate;
    std::atomic<int> m_fd {-1};
    std::mutex m_io_mutex;
};

class CMspTcpTransport final : public IMspByteTransport
{
public:
    CMspTcpTransport(std::string ip, const int port, const int connect_timeout_ms);
    ~CMspTcpTransport() override;

    bool open() override;
    void close() override;
    bool isOpen() const override;
    int readBytes(uint8_t *data, const size_t max_length) override;
    bool writeBytes(const uint8_t *data,
                    const size_t length,
                    const int timeout_ms) override;
    std::string describe() const override;

private:
    std::string m_ip;
    int m_port;
    int m_connect_timeout_ms;
    std::atomic<int> m_fd {-1};
    std::mutex m_io_mutex;
};

class CBetaflightMspLink
{
public:
    static CBetaflightMspLink &getInstance()
    {
        static CBetaflightMspLink instance;
        return instance;
    }

    CBetaflightMspLink() = default;
    CBetaflightMspLink(const CBetaflightMspLink &) = delete;
    CBetaflightMspLink &operator=(const CBetaflightMspLink &) = delete;
    ~CBetaflightMspLink();

    bool start(const BetaflightMspLinkConfig &config,
               std::unique_ptr<IMspByteTransport> transport = nullptr);
    void stop();

    bool isConnected() const { return m_connected.load(); }
    bool readIdentity(MspIdentity &identity) const;
    bool readStatus(MspStatus &status) const;
    bool sendRcOverride(const std::vector<uint16_t> &channels_us);
    std::string transportDescription() const;

private:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    void workerLoop();
    void readAndDispatch();
    void runPolls(const TimePoint now);
    void expireRequests(const TimePoint now);
    void expireStatus(const TimePoint now);
    void handleFrame(const MspFrame &frame);
    void disconnectTransport();
    void clearState();
    bool sendPollRequest(const uint8_t command, const TimePoint now);
    bool writeMspFrame(const uint8_t command,
                       const std::vector<uint8_t> &payload,
                       const int timeout_ms,
                       bool *transport_failed = nullptr);
    int64_t elapsedMs(const TimePoint since, const TimePoint now) const;

private:
    BetaflightMspLinkConfig m_config;
    std::unique_ptr<IMspByteTransport> m_transport;
    std::thread m_worker;
    std::atomic<bool> m_stop {false};
    std::atomic<bool> m_connected {false};

    CMspV1Parser m_parser;
    mutable std::timed_mutex m_write_mutex;
    mutable std::mutex m_state_mutex;
    MspIdentity m_identity;
    MspStatus m_status;
    bool m_identity_valid = false;
    bool m_status_valid = false;
    uint64_t m_identity_rx_ms = 0;
    uint64_t m_status_rx_ms = 0;

    TimePoint m_next_connect_time {};
    TimePoint m_next_identity_poll {};
    TimePoint m_next_status_poll {};
    TimePoint m_api_version_sent_at {};
    TimePoint m_fc_variant_sent_at {};
    TimePoint m_fc_version_sent_at {};
    TimePoint m_status_sent_at {};
    bool m_api_version_waiting = false;
    bool m_fc_variant_waiting = false;
    bool m_fc_version_waiting = false;
    bool m_status_waiting = false;
};

} // namespace betaflight
} // namespace fcb
} // namespace de

#endif // FCB_BETAFLIGHT_MSP_LINK_H_
