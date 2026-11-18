#include "ntrip_client.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>

#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"

using namespace de::fcb::gnss;

namespace
{
std::chrono::steady_clock::time_point nowMono()
{
    return std::chrono::steady_clock::now();
}

int msUntil(const std::chrono::steady_clock::time_point &deadline)
{
    return static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - nowMono())
            .count());
}
} // namespace

bool CNtripClient::Settings::same(const Settings &other) const
{
    return enable == other.enable && host == other.host &&
           port == other.port && mount == other.mount &&
           user == other.user && password == other.password &&
           send_gga == other.send_gga;
}

CNtripClient::Settings
CNtripClient::settingsFromConfig(const Json_de &json_config)
{
    Settings settings;

    // flat keys (the form the task and the phone's generated config use)
    if (validateField(json_config, "ntrip_enable",
                      Json_de::value_t::boolean))
        settings.enable = json_config["ntrip_enable"].get<bool>();
    if (validateField(json_config, "ntrip_host", Json_de::value_t::string))
        settings.host = json_config["ntrip_host"].get<std::string>();
    if (validateField(json_config, "ntrip_port",
                      Json_de::value_t::number_unsigned) ||
        validateField(json_config, "ntrip_port",
                      Json_de::value_t::number_integer))
        settings.port = json_config["ntrip_port"].get<int>();
    if (validateField(json_config, "ntrip_mount",
                      Json_de::value_t::string))
        settings.mount = json_config["ntrip_mount"].get<std::string>();
    if (validateField(json_config, "ntrip_user", Json_de::value_t::string))
        settings.user = json_config["ntrip_user"].get<std::string>();
    if (validateField(json_config, "ntrip_password",
                      Json_de::value_t::string))
        settings.password = json_config["ntrip_password"].get<std::string>();
    if (validateField(json_config, "ntrip_send_gga",
                      Json_de::value_t::boolean))
        settings.send_gga = json_config["ntrip_send_gga"].get<bool>();

    // the nested "ntrip" block (design doc + droneengage_studio);
    // each present field overrides the matching flat key
    if (json_config.contains("ntrip") && json_config["ntrip"].is_object())
    {
        const Json_de &ntrip = json_config["ntrip"];
        bool host_in_block = false;
        if (validateField(ntrip, "host", Json_de::value_t::string))
        {
            settings.host = ntrip["host"].get<std::string>();
            host_in_block = !settings.host.empty();
        }
        if (validateField(ntrip, "port", Json_de::value_t::number_unsigned) ||
            validateField(ntrip, "port", Json_de::value_t::number_integer))
            settings.port = ntrip["port"].get<int>();
        if (validateField(ntrip, "mount", Json_de::value_t::string))
            settings.mount = ntrip["mount"].get<std::string>();
        if (validateField(ntrip, "mountpoint", Json_de::value_t::string))
            settings.mount = ntrip["mountpoint"].get<std::string>();
        if (validateField(ntrip, "user", Json_de::value_t::string))
            settings.user = ntrip["user"].get<std::string>();
        if (validateField(ntrip, "password", Json_de::value_t::string))
            settings.password = ntrip["password"].get<std::string>();
        if (validateField(ntrip, "send_gga", Json_de::value_t::boolean))
            settings.send_gga = ntrip["send_gga"].get<bool>();
        if (validateField(ntrip, "enable", Json_de::value_t::boolean))
            settings.enable = ntrip["enable"].get<bool>();
        else if (host_in_block)
            settings.enable = true; // a written block means intent
    }

    return settings;
}

void CNtripClient::apply(const Settings &settings)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_running && m_settings.same(settings)) return;
    }

    stop();

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_settings = settings;
    }

    if (!settings.enable || settings.host.empty() || settings.mount.empty())
    {
        setState(State::OFF);
        return;
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "NTRIP: " << _INFO_CONSOLE_TEXT
              << "starting client " << settings.host << ":" << settings.port
              << "/" << settings.mount << _NORMAL_CONSOLE_TEXT_ << std::endl;

    m_stop = false;
    m_thread = std::thread{[this, settings]() { workerLoop(settings); }};
}

void CNtripClient::stop()
{
    if (!m_running && !m_thread.joinable())
    {
        setState(State::OFF);
        return;
    }

    m_stop = true;

    // shutdown releases a blocked read/poll at once; the worker owns
    // the close() so the fd number cannot be reused under it
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_fd >= 0) shutdown(m_fd, SHUT_RDWR);
    }

    if (m_thread.joinable()) m_thread.join();
    m_running = false;
    setState(State::OFF);
}

CNtripClient::State CNtripClient::state() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_state;
}

const char *CNtripClient::stateName(const State state)
{
    switch (state)
    {
    case State::CONNECTING:
        return "connecting";
    case State::CONNECTED:
        return "connected";
    case State::AUTH_ERROR:
        return "auth_error";
    case State::NODATA:
        return "no_data";
    case State::ERROR:
        return "error";
    case State::OFF:
    default:
        return "off";
    }
}

std::string CNtripClient::lastError() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_last_error;
}

int CNtripClient::bytesPerSecond()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    const auto now = nowMono();
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            now - m_bps_last_time)
            .count();
    if (elapsed_ms <= 0) return 0;
    const int bps = static_cast<int>(
        (m_bytes_in.load() - m_bps_last_bytes) * 1000 / elapsed_ms);
    m_bps_last_bytes = m_bytes_in.load();
    m_bps_last_time = now;
    return bps;
}

void CNtripClient::setState(const State state, const std::string &error)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (state == m_state && error == m_last_error) return;
        m_state = state;
        if (!error.empty() || state == State::OFF ||
            state == State::CONNECTED)
            m_last_error = error;
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "NTRIP: " << _INFO_CONSOLE_TEXT
              << stateName(state) << (error.empty() ? "" : " (" + error + ")")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CNtripClient::closeFd()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_fd >= 0)
    {
        close(m_fd);
        m_fd = -1;
    }
}

void CNtripClient::sleepInterruptible(const double seconds)
{
    const auto deadline =
        nowMono() + std::chrono::milliseconds(
                        static_cast<int>(seconds * 1000.0));
    while (!m_stop && msUntil(deadline) > 0)
        std::this_thread::sleep_for(  // wall-clock: ntrip network wait,
            std::chrono::milliseconds(std::min(100, msUntil(deadline))));
}

bool CNtripClient::waitFd(const int fd, const short events,
                          const int timeout_ms)
{
    const auto deadline =
        nowMono() + std::chrono::milliseconds(timeout_ms);
    while (!m_stop)
    {
        const int remaining = msUntil(deadline);
        if (remaining <= 0) return false;

        struct pollfd pfd = {fd, events, 0};
        const int ready = poll(&pfd, 1, std::min(remaining, 250));
        if (m_stop) return false;
        if (ready < 0)
        {
            if (errno == EINTR) continue;
            return false;
        }
        if (ready == 0) continue;
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
            return false;
        if ((pfd.revents & events) != 0) return true;
    }
    return false;
}

int CNtripClient::connectSocket(const Settings &settings)
{
    struct addrinfo hints {};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;

    struct addrinfo *addresses = nullptr;
    const std::string port_text = std::to_string(settings.port);
    if (getaddrinfo(settings.host.c_str(), port_text.c_str(), &hints,
                    &addresses) != 0)
        return -2; // dns failure

    int fd = -1;
    for (struct addrinfo *rp = addresses; rp != nullptr && fd < 0;
         rp = rp->ai_next)
    {
        fd = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
        if (fd < 0) continue;

        fcntl(fd, F_SETFL, O_NONBLOCK);
        if (connect(fd, rp->ai_addr, rp->ai_addrlen) < 0 &&
            errno != EINPROGRESS)
        {
            close(fd);
            fd = -1;
            continue;
        }
        if (!waitFd(fd, POLLOUT, CONNECT_TIMEOUT_MS))
        {
            close(fd);
            fd = -1;
            continue;
        }
        int so_error = 0;
        socklen_t length = sizeof(so_error);
        if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &length) != 0 ||
            so_error != 0)
        {
            close(fd);
            fd = -1;
        }
    }
    freeaddrinfo(addresses);
    return fd;
}

std::string CNtripClient::base64Encode(const std::string &text)
{
    static const char table[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    const size_t length = text.size();
    out.reserve(((length + 2) / 3) * 4);
    for (size_t i = 0; i < length; i += 3)
    {
        const uint32_t b0 = static_cast<uint8_t>(text[i]);
        const uint32_t b1 = (i + 1 < length)
                                ? static_cast<uint8_t>(text[i + 1])
                                : 0;
        const uint32_t b2 = (i + 2 < length)
                                ? static_cast<uint8_t>(text[i + 2])
                                : 0;
        const uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
        out += table[(triple >> 18) & 63];
        out += table[(triple >> 12) & 63];
        out += (i + 1 < length) ? table[(triple >> 6) & 63] : '=';
        out += (i + 2 < length) ? table[triple & 63] : '=';
    }
    return out;
}

std::string
CNtripClient::buildHttpRequest(const Settings &settings) const
{
    std::string mount = settings.mount;
    if (!mount.empty() && mount.front() == '/') mount.erase(0, 1);

    std::string request = "GET /" + mount + " HTTP/1.0\r\n";
    request += "User-Agent: NTRIP de_mavlink/1.0\r\n";
    if (!settings.user.empty() || !settings.password.empty())
        request += "Authorization: Basic " +
                   base64Encode(settings.user + ":" + settings.password) +
                   "\r\n";
    request += "Accept: */*\r\n";
    request += "Connection: close\r\n";
    request += "\r\n";
    return request;
}

bool CNtripClient::writeAll(const int fd, const uint8_t *data,
                            const int length)
{
    int sent = 0;
    while (sent < length && !m_stop)
    {
        const ssize_t n = send(fd, data + sent, length - sent, MSG_NOSIGNAL);
        if (n > 0)
        {
            sent += static_cast<int>(n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            if (!waitFd(fd, POLLOUT, CONNECT_TIMEOUT_MS)) return false;
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        return false;
    }
    return !m_stop && sent == length;
}

int CNtripClient::readResponseCode(const int fd, std::string &leftover)
{
    leftover.clear();
    std::string head;
    head.reserve(1024);
    const auto deadline =
        nowMono() + std::chrono::milliseconds(RESPONSE_TIMEOUT_MS);

    while (!m_stop && msUntil(deadline) > 0 &&
           head.find("\r\n\r\n") == std::string::npos && head.size() < 8192)
    {
        if (!waitFd(fd, POLLIN, msUntil(deadline))) break;
        char buffer[512];
        const ssize_t n = recv(fd, buffer, sizeof(buffer), 0);
        if (n <= 0) return -1;
        head.append(buffer, static_cast<size_t>(n));
    }

    const size_t head_end = head.find("\r\n\r\n");
    const size_t line_end = head.find("\r\n");
    if (line_end == std::string::npos) return -1;
    if (head_end != std::string::npos)
        leftover = head.substr(head_end + 4);
    const std::string line = head.substr(0, line_end);

    // "ICY 200 OK" or "HTTP/1.x <code> ..."
    if (line.rfind("ICY ", 0) == 0)
        return std::atoi(line.c_str() + 4);
    if (line.rfind("HTTP/", 0) == 0)
    {
        const size_t space = line.find(' ');
        if (space != std::string::npos)
            return std::atoi(line.c_str() + space + 1);
    }
    return -1;
}

void CNtripClient::streamLoop(const int fd, const std::string &pending,
                              bool &got_data)
{
    got_data = false;

    // stream bytes that arrived inside the response segment
    if (!pending.empty())
    {
        m_bytes_in += pending.size();
        got_data = true;
        DataSink sink;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            sink = m_data_sink;
        }
        if (sink)
            sink(reinterpret_cast<const uint8_t *>(pending.data()),
                 static_cast<int>(pending.size()));
        setState(State::CONNECTED);
    }

    uint8_t buffer[720];
    auto gga_due = nowMono() + std::chrono::milliseconds(
                                 static_cast<int>(m_gga_period_s * 1000.0));
    const auto session_start = nowMono();
    bool no_data_reported = false;

    while (!m_stop)
    {
        int wait_ms = msUntil(gga_due);
        if (wait_ms < 1) wait_ms = 1;
        if (wait_ms > 250) wait_ms = 250;

        struct pollfd pfd = {fd, POLLIN, 0};
        const int ready = poll(&pfd, 1, wait_ms);
        if (m_stop) return;
        if (ready < 0 && errno != EINTR) return;
        if (ready > 0)
        {
            if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
                return;
            if ((pfd.revents & POLLIN) != 0)
            {
                const ssize_t n = recv(fd, buffer, sizeof(buffer), 0);
                if (n <= 0) return; // eof or fatal read error
                m_bytes_in += static_cast<uint64_t>(n);
                got_data = true;
                {
                    DataSink sink;
                    {
                        std::lock_guard<std::mutex> lock(m_mutex);
                        sink = m_data_sink;
                    }
                    if (sink)
                        sink(buffer, static_cast<int>(n));
                }
                setState(State::CONNECTED);
            }
        }

        if (msUntil(gga_due) <= 0)
        {
            gga_due = nowMono() + std::chrono::milliseconds(
                                      static_cast<int>(m_gga_period_s *
                                                       1000.0));
            GgaProvider provider;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                provider = m_gga_provider;
            }
            if (m_settings.send_gga && provider)
            {
                const std::string gga = provider();
                if (!gga.empty() &&
                    !writeAll(fd,
                              reinterpret_cast<const uint8_t *>(
                                  gga.data()),
                              static_cast<int>(gga.size())))
                    return; // write failure: drop the link, reconnect
            }
        }

        if (!got_data && !no_data_reported &&
            std::chrono::duration_cast<std::chrono::seconds>(
                nowMono() - session_start)
                    .count() >= NO_DATA_TIMEOUT_S)
        {
            setState(State::NODATA, "no_rtcm");
            no_data_reported = true;
        }
    }
}

void CNtripClient::workerLoop(const Settings settings)
{
    m_running = true;
    int backoff_s = RECONNECT_BASE_S;

    while (!m_stop)
    {
        // the ready probe gates the connect: with no FC link any caster
        // bytes would die in the injector anyway (MV-0026)
        ReadyProbe probe;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            probe = m_ready_probe;
        }
        while (!m_stop && probe && !probe())
            sleepInterruptible(0.2 * m_backoff_scale);
        if (m_stop) break;

        ++m_attempts;
        setState(State::CONNECTING);

        const int fd = connectSocket(settings);
        if (fd < 0)
        {
            setState(State::ERROR, fd == -2 ? "dns" : "connect");
            sleepInterruptible(backoff_s * m_backoff_scale);
            backoff_s = std::min(backoff_s * 2, RECONNECT_MAX_S);
            continue;
        }

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_fd = fd;
        }

        const std::string request = buildHttpRequest(settings);
        int code = -1;
        std::string leftover;
        if (writeAll(fd, reinterpret_cast<const uint8_t *>(request.data()),
                     static_cast<int>(request.size())))
            code = readResponseCode(fd, leftover);

        if (m_stop) break;

        if (code == 401 || code == 403)
        {
            setState(State::AUTH_ERROR,
                     "http_" + std::to_string(code));
            closeFd();
            sleepInterruptible(RECONNECT_MAX_S * m_backoff_scale);
            continue;
        }
        if (code == 404)
        {
            setState(State::ERROR, "http_404");
            closeFd();
            sleepInterruptible(RECONNECT_MAX_S * m_backoff_scale);
            continue;
        }
        if (code != 200)
        {
            setState(State::ERROR,
                     code < 0 ? "read" : "http_" + std::to_string(code));
            closeFd();
            sleepInterruptible(backoff_s * m_backoff_scale);
            backoff_s = std::min(backoff_s * 2, RECONNECT_MAX_S);
            continue;
        }

        setState(State::CONNECTED);

        bool got_data = false;
        streamLoop(fd, leftover, got_data);
        closeFd();
        if (m_stop) break;

        // a session that delivered data is healthy: the wait resets
        if (got_data) backoff_s = RECONNECT_BASE_S;

        setState(State::CONNECTING);
        sleepInterruptible(backoff_s * m_backoff_scale);
        backoff_s = std::min(backoff_s * 2, RECONNECT_MAX_S);
    }

    closeFd();
    m_running = false;
}
