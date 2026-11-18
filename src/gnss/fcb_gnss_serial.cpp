#include "fcb_gnss_serial.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <plog/Log.h>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "fcb_gnss_inject.hpp"

using namespace de::fcb::gnss;

namespace
{
speed_t baudToConstant(const int baud)
{
    switch (baud)
    {
    case 4800:   return B4800;
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    default:     return B0; // unsupported
    }
}
} // namespace

std::string CGnssSerialSource::errorText() const
{
    std::lock_guard<std::mutex> lock(m_error_mutex);
    return m_error_text;
}

void CGnssSerialSource::reportError(const std::string &text)
{
    // every failed retry is logged - a silent port is the fault a user
    // goes looking for
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "GNSS serial: "
              << _ERROR_CONSOLE_BOLD_TEXT_ << text
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::warning) << "GNSS serial: " << text;
    {
        std::lock_guard<std::mutex> lock(m_error_mutex);
        m_error_text = text;
    }
    CGnssInjectManager::getInstance().setSourceError(text);
}

void CGnssSerialSource::reportOk()
{
    {
        std::lock_guard<std::mutex> lock(m_error_mutex);
        if (m_error_text.empty()) return;
        m_error_text.clear();
    }
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "GNSS serial: port "
              << _INFO_CONSOLE_TEXT << m_port << _SUCCESS_CONSOLE_BOLD_TEXT_
              << " open" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::info) << "GNSS serial: port " << m_port << " open";
    CGnssInjectManager::getInstance().clearSourceError();
}

void CGnssSerialSource::start(const std::string &port, const int baud)
{
    if (m_running && m_port == port && m_baud == baud) return;
    if (m_running) stop();

    m_port = port;
    m_baud = baud;
    m_stop = false;
    m_thread = std::thread{[&]() { readerLoop(); }};
}

void CGnssSerialSource::stop()
{
    if (!m_running && !m_thread.joinable()) return;

    m_stop = true;
    if (m_thread.joinable()) m_thread.join();
    m_running = false;
}

int CGnssSerialSource::openPort()
{
    const int fd = open(m_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;

    struct termios options;
    if (tcgetattr(fd, &options) != 0)
    {
        close(fd);
        return -1;
    }

    cfmakeraw(&options);
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~CRTSCTS;

    const speed_t speed = baudToConstant(m_baud);
    if (speed == B0 || cfsetispeed(&options, speed) != 0 ||
        cfsetospeed(&options, speed) != 0 ||
        tcsetattr(fd, TCSANOW, &options) != 0)
    {
        close(fd);
        return -1;
    }

    tcflush(fd, TCIOFLUSH);
    return fd;
}

void CGnssSerialSource::readerLoop()
{
    m_running = true;
    CNmeaParser parser;
    std::string line_buffer;
    char chunk[256];

    while (!m_stop)
    {
        if (m_fd < 0)
        {
            m_fd = openPort();
            if (m_fd < 0)
            {
                reportError("cannot open " + m_port + ": " +
                            std::strerror(errno));
                for (int i = 0; i < REOPEN_PERIOD_S * 10 && !m_stop; ++i)
                    std::this_thread::sleep_for(  // wall-clock: serial
                        std::chrono::milliseconds(100));  // reopen backoff
                continue;
            }
            reportOk();
        }

        struct pollfd pfd = {m_fd, POLLIN, 0};
        const int ready = poll(&pfd, 1, 200); // wake often for m_stop
        if (ready < 0)
        {
            if (errno == EINTR) continue;
            reportError(std::string("poll ") + m_port + ": " +
                        std::strerror(errno));
            close(m_fd);
            m_fd = -1;
            continue;
        }
        if (ready == 0) continue;

        const ssize_t count = read(m_fd, chunk, sizeof(chunk));
        if (count <= 0)
        {
            reportError(std::string("read ") + m_port + ": " +
                        (count < 0 ? std::strerror(errno) : "eof"));
            close(m_fd);
            m_fd = -1;
            continue;
        }

        for (ssize_t i = 0; i < count; ++i)
        {
            const char c = chunk[i];
            if (c == '\n')
            {
                if (parser.feedLine(line_buffer) && parser.hasFix())
                {
                    GnssFix fix = parser.takeFix();
                    fix.received_mono_ms = get_time_usec_monotonic() / 1000ULL;
                    fix.received_utc_ms =
                        static_cast<uint64_t>(
                            std::chrono::duration_cast<
                                std::chrono::milliseconds>(
                                std::chrono::system_clock::now()
                                    .time_since_epoch())
                                .count());
                    CGnssInjectManager::getInstance().onFix(fix);
                }
                line_buffer.clear();
            }
            else if (c != '\r')
            {
                if (line_buffer.size() > 96) line_buffer.clear(); // runaway
                line_buffer += c;
            }
        }
    }

    if (m_fd >= 0)
    {
        close(m_fd);
        m_fd = -1;
    }
    m_running = false;
}
