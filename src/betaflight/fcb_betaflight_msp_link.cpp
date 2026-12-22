#include "fcb_betaflight_msp_link.hpp"

#include "../de_common/de_platform/de_clock.hpp"
#include "fcb_betaflight_telemetry.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace de
{
namespace fcb
{
namespace betaflight
{

namespace
{

uint64_t steadyMs(const std::chrono::steady_clock::time_point time)
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            time.time_since_epoch()).count());
}

std::string lowerCopy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

int positiveOr(const int value, const int fallback)
{
    return value > 0 ? value : fallback;
}

speed_t serialBaudConstant(const int baudrate)
{
    switch (baudrate)
    {
    case 1200: return B1200;
    case 1800: return B1800;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
#ifdef B230400
    case 230400: return B230400;
#endif
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B500000
    case 500000: return B500000;
#endif
#ifdef B576000
    case 576000: return B576000;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: return B0;
    }
}

bool configureSerialFd(const int fd, const int baudrate)
{
    const speed_t baud_constant = serialBaudConstant(baudrate);
    if (baud_constant == B0) return false;

    struct termios options {};
    if (tcgetattr(fd, &options) != 0) return false;

    options.c_iflag &= ~(IGNBRK | BRKINT | ICRNL | INLCR | PARMRK |
                         INPCK | ISTRIP | IXON);
    options.c_oflag &= ~(OCRNL | ONLCR | ONLRET | ONOCR | OFILL | OPOST);
#ifdef OLCUC
    options.c_oflag &= ~OLCUC;
#endif
#ifdef ONOEOT
    options.c_oflag &= ~ONOEOT;
#endif
    options.c_lflag &= ~(ECHO | ECHONL | ICANON | IEXTEN | ISIG);
    options.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    options.c_cflag |= CS8 | CLOCAL | CREAD;
#ifdef CRTSCTS
    options.c_cflag &= ~CRTSCTS;
#endif
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;

    if (cfsetispeed(&options, baud_constant) != 0) return false;
    if (cfsetospeed(&options, baud_constant) != 0) return false;
    if (tcsetattr(fd, TCSANOW, &options) != 0) return false;
    tcflush(fd, TCIOFLUSH);
    return true;
}

int remainingWriteMs(const std::chrono::steady_clock::time_point deadline)
{
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return 0;
    return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count()) + 1;
}

bool writeAllFd(const int fd,
                const uint8_t *data,
                const size_t length,
                const int timeout_ms,
                const bool use_send)
{
    if ((data == nullptr) || (fd < 0)) return false;

    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms);
    size_t written = 0;
    while (written < length)
    {
        ssize_t result;
        if (use_send)
        {
            result = ::send(fd, data + written, length - written, MSG_NOSIGNAL);
        }
        else
        {
            result = ::write(fd, data + written, length - written);
        }

        if (result > 0)
        {
            written += static_cast<size_t>(result);
            continue;
        }
        if ((result < 0) && (errno == EINTR)) continue;
        if ((result < 0) && ((errno == EAGAIN) || (errno == EWOULDBLOCK)))
        {
            const int wait_ms = remainingWriteMs(deadline);
            if (wait_ms <= 0) return false;

            struct pollfd poll_fd {};
            poll_fd.fd = fd;
            poll_fd.events = POLLOUT;
            const int poll_result = ::poll(&poll_fd, 1, wait_ms);
            if (poll_result < 0 && errno == EINTR) continue;
            if (poll_result <= 0) return false;
            if ((poll_fd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) return false;
            continue;
        }
        return false;
    }

    return true;
}

} // namespace

BetaflightMspLinkConfig betaflightMspLinkConfigFromJson(
    const nlohmann::json &jsonConfig)
{
    BetaflightMspLinkConfig config;
    if (!jsonConfig.is_object() || !jsonConfig.contains("betaflight_msp") ||
        !jsonConfig["betaflight_msp"].is_object())
    {
        return config;
    }

    const nlohmann::json &section = jsonConfig["betaflight_msp"];
    if (section.contains("enabled") && section["enabled"].is_boolean())
        config.enabled = section["enabled"].get<bool>();
    if (section.contains("type") && section["type"].is_string())
        config.type = lowerCopy(section["type"].get<std::string>());
    if (section.contains("serial_port") && section["serial_port"].is_string())
        config.serial_port = section["serial_port"].get<std::string>();
    else if (section.contains("port") && section["port"].is_string())
        config.serial_port = section["port"].get<std::string>();
    if (section.contains("baudrate") && section["baudrate"].is_number_integer())
        config.baudrate = section["baudrate"].get<int>();
    if (section.contains("ip") && section["ip"].is_string())
        config.ip = section["ip"].get<std::string>();
    if (section.contains("tcp_port") && section["tcp_port"].is_number_integer())
        config.tcp_port = section["tcp_port"].get<int>();
    else if (section.contains("port") && section["port"].is_number_integer())
        config.tcp_port = section["port"].get<int>();
    if (section.contains("connect_timeout_ms") && section["connect_timeout_ms"].is_number_integer())
        config.connect_timeout_ms = section["connect_timeout_ms"].get<int>();
    if (section.contains("reconnect_ms") && section["reconnect_ms"].is_number_integer())
        config.reconnect_ms = section["reconnect_ms"].get<int>();
    if (section.contains("identity_poll_ms") && section["identity_poll_ms"].is_number_integer())
        config.identity_poll_ms = section["identity_poll_ms"].get<int>();
    if (section.contains("status_poll_ms") && section["status_poll_ms"].is_number_integer())
        config.status_poll_ms = section["status_poll_ms"].get<int>();
    if (section.contains("request_timeout_ms") && section["request_timeout_ms"].is_number_integer())
        config.request_timeout_ms = section["request_timeout_ms"].get<int>();
    if (section.contains("control_deadline_ms") && section["control_deadline_ms"].is_number_integer())
        config.control_deadline_ms = section["control_deadline_ms"].get<int>();

    config.connect_timeout_ms = std::max(20, config.connect_timeout_ms);
    config.reconnect_ms = std::max(20, config.reconnect_ms);
    config.identity_poll_ms = std::max(10, config.identity_poll_ms);
    config.status_poll_ms = std::max(10, config.status_poll_ms);
    config.request_timeout_ms = std::max(20, config.request_timeout_ms);
    config.control_deadline_ms = std::max(5, config.control_deadline_ms);
    return config;
}

CMspSerialTransport::CMspSerialTransport(std::string port, const int baudrate)
    : m_port(std::move(port)), m_baudrate(baudrate)
{
}

CMspSerialTransport::~CMspSerialTransport()
{
    close();
}

bool CMspSerialTransport::open()
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    const int old_fd = m_fd.exchange(-1);
    if (old_fd >= 0) ::close(old_fd);

    const int fd = ::open(m_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    if (!configureSerialFd(fd, m_baudrate))
    {
        ::close(fd);
        return false;
    }

    m_fd.store(fd);
    return true;
}

void CMspSerialTransport::close()
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    const int fd = m_fd.exchange(-1);
    if (fd >= 0) ::close(fd);
}

bool CMspSerialTransport::isOpen() const
{
    return m_fd.load() >= 0;
}

int CMspSerialTransport::readBytes(uint8_t *data, const size_t max_length)
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    const int fd = m_fd.load();
    if ((data == nullptr) || (max_length == 0) || (fd < 0)) return -1;

    const ssize_t result = ::read(fd, data, max_length);
    if (result > 0) return static_cast<int>(result);
    if (result == 0) return 0;
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK) || (errno == EINTR)) return 0;
    return -1;
}

bool CMspSerialTransport::writeBytes(const uint8_t *data,
                                     const size_t length,
                                     const int timeout_ms)
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    return writeAllFd(m_fd.load(), data, length, positiveOr(timeout_ms, 1), false);
}

std::string CMspSerialTransport::describe() const
{
    return "serial:" + m_port + "@" + std::to_string(m_baudrate);
}

CMspTcpTransport::CMspTcpTransport(std::string ip,
                                   const int port,
                                   const int connect_timeout_ms)
    : m_ip(std::move(ip)), m_port(port), m_connect_timeout_ms(connect_timeout_ms)
{
}

CMspTcpTransport::~CMspTcpTransport()
{
    close();
}

bool CMspTcpTransport::open()
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    const int old_fd = m_fd.exchange(-1);
    if (old_fd >= 0) ::close(old_fd);

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0)
    {
        ::close(fd);
        return false;
    }

    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    struct sockaddr_in address {};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(m_port));
    if (::inet_pton(AF_INET, m_ip.c_str(), &address.sin_addr) != 1)
    {
        ::close(fd);
        return false;
    }

    int result = ::connect(fd, reinterpret_cast<struct sockaddr *>(&address), sizeof(address));
    if (result != 0)
    {
        if (errno != EINPROGRESS)
        {
            ::close(fd);
            return false;
        }

        struct pollfd poll_fd {};
        poll_fd.fd = fd;
        poll_fd.events = POLLOUT;
        result = ::poll(&poll_fd, 1, positiveOr(m_connect_timeout_ms, 1));
        if (result <= 0)
        {
            ::close(fd);
            return false;
        }

        int socket_error = 0;
        socklen_t error_length = sizeof(socket_error);
        if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &error_length) != 0 ||
            socket_error != 0)
        {
            ::close(fd);
            return false;
        }
    }

    m_fd.store(fd);
    return true;
}

void CMspTcpTransport::close()
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    const int fd = m_fd.exchange(-1);
    if (fd >= 0) ::close(fd);
}

bool CMspTcpTransport::isOpen() const
{
    return m_fd.load() >= 0;
}

int CMspTcpTransport::readBytes(uint8_t *data, const size_t max_length)
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    const int fd = m_fd.load();
    if ((data == nullptr) || (max_length == 0) || (fd < 0)) return -1;

    const ssize_t result = ::recv(fd, data, max_length, 0);
    if (result > 0) return static_cast<int>(result);
    if (result == 0) return -1;
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK) || (errno == EINTR)) return 0;
    return -1;
}

bool CMspTcpTransport::writeBytes(const uint8_t *data,
                                  const size_t length,
                                  const int timeout_ms)
{
    std::lock_guard<std::mutex> lock(m_io_mutex);
    return writeAllFd(m_fd.load(), data, length, positiveOr(timeout_ms, 1), true);
}

std::string CMspTcpTransport::describe() const
{
    return "tcp:" + m_ip + ":" + std::to_string(m_port);
}

CBetaflightMspLink::~CBetaflightMspLink()
{
    stop();
}

bool CBetaflightMspLink::start(const BetaflightMspLinkConfig &config,
                               std::unique_ptr<IMspByteTransport> transport)
{
    stop();
    if (!config.enabled) return false;

    m_config = config;
    m_config.type = lowerCopy(m_config.type);
    if (transport != nullptr)
    {
        m_transport = std::move(transport);
    }
    else if (m_config.type == "serial")
    {
        m_transport = std::make_unique<CMspSerialTransport>(
            m_config.serial_port, m_config.baudrate);
    }
    else if (m_config.type == "tcp")
    {
        m_transport = std::make_unique<CMspTcpTransport>(
            m_config.ip, m_config.tcp_port, m_config.connect_timeout_ms);
    }
    else
    {
        return false;
    }

    clearState();
    m_parser.reset();
    m_stop.store(false);
    m_connected.store(false);
    m_next_connect_time = Clock::now() - std::chrono::milliseconds(1);
    m_worker = std::thread(&CBetaflightMspLink::workerLoop, this);
    return true;
}

void CBetaflightMspLink::stop()
{
    m_stop.store(true);
    if (m_worker.joinable()) m_worker.join();

    m_connected.store(false);
    if (m_transport != nullptr)
    {
        std::lock_guard<std::timed_mutex> write_lock(m_write_mutex);
        m_transport->close();
    }
    clearState();
    m_transport.reset();
}

bool CBetaflightMspLink::readIdentity(MspIdentity &identity) const
{
    std::lock_guard<std::mutex> lock(m_state_mutex);
    if (!m_identity_valid) return false;
    identity = m_identity;
    return true;
}

bool CBetaflightMspLink::readStatus(MspStatus &status) const
{
    std::lock_guard<std::mutex> lock(m_state_mutex);
    if (!m_status_valid) return false;

    const uint64_t now_ms = steadyMs(Clock::now());
    const uint64_t freshness_ms = static_cast<uint64_t>(std::max(
        m_config.request_timeout_ms * 2, m_config.status_poll_ms * 3));
    if (now_ms - m_status_rx_ms > freshness_ms) return false;

    status = m_status;
    return true;
}

bool CBetaflightMspLink::sendRcOverride(const std::vector<uint16_t> &channels_us)
{
    if (channels_us.empty() || channels_us.size() > MSP_RC_CHANNEL_COUNT_MAX) return false;

    std::vector<uint8_t> payload;
    payload.reserve(channels_us.size() * 2);
    for (const uint16_t channel_us : channels_us)
    {
        payload.push_back(static_cast<uint8_t>(channel_us & 0xFF));
        payload.push_back(static_cast<uint8_t>((channel_us >> 8) & 0xFF));
    }

    return writeMspFrame(MSP_CMD_SET_RAW_RC, payload, m_config.control_deadline_ms);
}

std::string CBetaflightMspLink::transportDescription() const
{
    std::lock_guard<std::timed_mutex> lock(m_write_mutex);
    if (m_transport == nullptr) return std::string();
    return m_transport->describe();
}

int64_t CBetaflightMspLink::elapsedMs(const TimePoint since, const TimePoint now) const
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(now - since).count();
}

void CBetaflightMspLink::workerLoop()
{
    while (!m_stop.load())
    {
        const TimePoint now = Clock::now();
        if (m_transport == nullptr) break;

        if (!m_transport->isOpen())
        {
            if (now < m_next_connect_time)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }

            if (!m_transport->open())
            {
                m_next_connect_time = now + std::chrono::milliseconds(m_config.reconnect_ms);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }

            m_parser.reset();
            clearState();
            m_api_version_waiting = false;
            m_fc_variant_waiting = false;
            m_fc_version_waiting = false;
            m_status_waiting = false;
            m_next_identity_poll = Clock::now();
            m_next_status_poll = Clock::now();
            m_connected.store(true);
        }

        readAndDispatch();
        if (!m_transport->isOpen()) continue;

        const TimePoint poll_now = Clock::now();
        expireRequests(poll_now);
        expireStatus(poll_now);
        runPolls(poll_now);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

void CBetaflightMspLink::readAndDispatch()
{
    uint8_t buffer[MSP_LINK_READ_CHUNK_BYTES];
    for (size_t chunk = 0; chunk < MSP_LINK_READ_CHUNKS_PER_CYCLE; ++chunk)
    {
        const int read_count = m_transport->readBytes(buffer, sizeof(buffer));
        if (read_count < 0)
        {
            disconnectTransport();
            return;
        }
        if (read_count == 0) break;

        const std::vector<MspFrame> frames = m_parser.feed(
            buffer, static_cast<size_t>(read_count));
        for (const MspFrame &frame : frames) handleFrame(frame);

        if (static_cast<size_t>(read_count) < sizeof(buffer)) break;
    }
}

void CBetaflightMspLink::runPolls(const TimePoint now)
{
    if (now >= m_next_identity_poll)
    {
        sendPollRequest(MSP_CMD_API_VERSION, now);
        sendPollRequest(MSP_CMD_FC_VARIANT, now);
        sendPollRequest(MSP_CMD_FC_VERSION, now);
        m_next_identity_poll = now + std::chrono::milliseconds(m_config.identity_poll_ms);
    }

    if (now >= m_next_status_poll)
    {
        sendPollRequest(MSP_CMD_STATUS, now);
        m_next_status_poll = now + std::chrono::milliseconds(m_config.status_poll_ms);
    }

    const std::vector<uint8_t> telemetry_commands =
        betaflightTelemetryPollCommands(steadyMs(now));
    for (const uint8_t command : telemetry_commands)
    {
        bool transport_failed = false;
        const int poll_write_ms = std::min(m_config.control_deadline_ms, 5);
        if (!writeMspFrame(command, {}, poll_write_ms, &transport_failed) &&
            transport_failed)
        {
            disconnectTransport();
            return;
        }
    }
}

void CBetaflightMspLink::expireRequests(const TimePoint now)
{
    const int64_t timeout_ms = m_config.request_timeout_ms;
    if (m_api_version_waiting && elapsedMs(m_api_version_sent_at, now) > timeout_ms)
        m_api_version_waiting = false;
    if (m_fc_variant_waiting && elapsedMs(m_fc_variant_sent_at, now) > timeout_ms)
        m_fc_variant_waiting = false;
    if (m_fc_version_waiting && elapsedMs(m_fc_version_sent_at, now) > timeout_ms)
        m_fc_version_waiting = false;
    if (m_status_waiting && elapsedMs(m_status_sent_at, now) > timeout_ms)
        m_status_waiting = false;
}

void CBetaflightMspLink::expireStatus(const TimePoint now)
{
    std::lock_guard<std::mutex> lock(m_state_mutex);
    if (!m_status_valid) return;

    const uint64_t freshness_ms = static_cast<uint64_t>(std::max(
        m_config.request_timeout_ms * 2, m_config.status_poll_ms * 3));
    if (steadyMs(now) - m_status_rx_ms > freshness_ms)
    {
        m_status_valid = false;
        m_status = MspStatus();
    }
}

void CBetaflightMspLink::handleFrame(const MspFrame &frame)
{
    if (frame.direction == '<') return;

    if (!frame.error)
    {
        recordBetaflightTelemetry(frame.command, frame.payload,
                                  de::clock::simNowUsec());
    }

    const TimePoint now = Clock::now();
    switch (frame.command)
    {
    case MSP_CMD_API_VERSION:
        m_api_version_waiting = false;
        if (!frame.error)
        {
            uint8_t protocol_version = 0;
            uint8_t api_major = 0;
            uint8_t api_minor = 0;
            if (decodeMspApiVersion(frame.payload, protocol_version, api_major, api_minor))
            {
                std::lock_guard<std::mutex> lock(m_state_mutex);
                m_identity.protocol_version = protocol_version;
                m_identity.api_major = api_major;
                m_identity.api_minor = api_minor;
                m_identity.api_version_valid = true;
                m_identity_valid = m_identity.api_version_valid &&
                                   m_identity.variant_valid &&
                                   m_identity.fc_version_valid;
                m_identity_rx_ms = steadyMs(now);
            }
        }
        break;

    case MSP_CMD_FC_VARIANT:
        m_fc_variant_waiting = false;
        if (!frame.error)
        {
            std::string variant;
            if (decodeMspFcVariant(frame.payload, variant))
            {
                std::lock_guard<std::mutex> lock(m_state_mutex);
                m_identity.variant = variant;
                m_identity.variant_valid = true;
                m_identity_valid = m_identity.api_version_valid &&
                                   m_identity.variant_valid &&
                                   m_identity.fc_version_valid;
                m_identity_rx_ms = steadyMs(now);
            }
        }
        break;

    case MSP_CMD_FC_VERSION:
        m_fc_version_waiting = false;
        if (!frame.error)
        {
            uint8_t fc_major = 0;
            uint8_t fc_minor = 0;
            uint8_t fc_patch = 0;
            if (decodeMspFcVersion(frame.payload, fc_major, fc_minor, fc_patch))
            {
                std::lock_guard<std::mutex> lock(m_state_mutex);
                m_identity.fc_major = fc_major;
                m_identity.fc_minor = fc_minor;
                m_identity.fc_patch = fc_patch;
                m_identity.fc_version_valid = true;
                m_identity_valid = m_identity.api_version_valid &&
                                   m_identity.variant_valid &&
                                   m_identity.fc_version_valid;
                m_identity_rx_ms = steadyMs(now);
            }
        }
        break;

    case MSP_CMD_STATUS:
        m_status_waiting = false;
        if (!frame.error)
        {
            MspStatus status;
            if (decodeMspStatus(frame.payload, status))
            {
                std::lock_guard<std::mutex> lock(m_state_mutex);
                m_status = status;
                m_status_valid = true;
                m_status_rx_ms = steadyMs(now);
            }
        }
        break;

    default:
        break;
    }
}

void CBetaflightMspLink::disconnectTransport()
{
    m_connected.store(false);
    if (m_transport != nullptr)
    {
        std::lock_guard<std::timed_mutex> write_lock(m_write_mutex);
        m_transport->close();
    }

    m_parser.reset();
    clearState();
    m_api_version_waiting = false;
    m_fc_variant_waiting = false;
    m_fc_version_waiting = false;
    m_status_waiting = false;
    m_next_connect_time = Clock::now() + std::chrono::milliseconds(m_config.reconnect_ms);
}

void CBetaflightMspLink::clearState()
{
    clearBetaflightTelemetry();
    std::lock_guard<std::mutex> lock(m_state_mutex);
    m_identity = MspIdentity();
    m_status = MspStatus();
    m_identity_valid = false;
    m_status_valid = false;
    m_identity_rx_ms = 0;
    m_status_rx_ms = 0;
}

bool CBetaflightMspLink::sendPollRequest(const uint8_t command, const TimePoint now)
{
    bool *waiting = nullptr;
    TimePoint *sent_at = nullptr;
    switch (command)
    {
    case MSP_CMD_API_VERSION:
        waiting = &m_api_version_waiting;
        sent_at = &m_api_version_sent_at;
        break;
    case MSP_CMD_FC_VARIANT:
        waiting = &m_fc_variant_waiting;
        sent_at = &m_fc_variant_sent_at;
        break;
    case MSP_CMD_FC_VERSION:
        waiting = &m_fc_version_waiting;
        sent_at = &m_fc_version_sent_at;
        break;
    case MSP_CMD_STATUS:
        waiting = &m_status_waiting;
        sent_at = &m_status_sent_at;
        break;
    default:
        return false;
    }

    if (*waiting) return true;
    bool transport_failed = false;
    const int poll_write_ms = std::min(m_config.control_deadline_ms, 5);
    if (!writeMspFrame(command, {}, poll_write_ms, &transport_failed))
    {
        if (transport_failed) disconnectTransport();
        return false;
    }

    *waiting = true;
    *sent_at = now;
    return true;
}

bool CBetaflightMspLink::writeMspFrame(const uint8_t command,
                                       const std::vector<uint8_t> &payload,
                                       const int timeout_ms,
                                       bool *transport_failed)
{
    if (transport_failed != nullptr) *transport_failed = false;
    if (!isAllowedMspLinkCommand(command) &&
        !isBetaflightTelemetryCommand(command)) return false;
    if (!m_connected.load()) return false;

    const std::vector<uint8_t> frame = encodeMspV1Frame(command, payload, '<');
    if (frame.empty()) return false;

    const int bounded_timeout_ms = positiveOr(timeout_ms, 1);
    const auto deadline = Clock::now() + std::chrono::milliseconds(bounded_timeout_ms);
    if (!m_write_mutex.try_lock_until(deadline)) return false;
    std::unique_lock<std::timed_mutex> lock(m_write_mutex, std::adopt_lock);

    if (!m_connected.load() || (m_transport == nullptr) ||
        !m_transport->isOpen()) return false;
    const int remaining_ms = remainingWriteMs(deadline);
    if (remaining_ms <= 0) return false;

    const bool written = m_transport->writeBytes(
        frame.data(), frame.size(), remaining_ms);
    if (!written && (transport_failed != nullptr)) *transport_failed = true;
    return written;
}

} // namespace betaflight
} // namespace fcb
} // namespace de
