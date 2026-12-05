#ifndef FCB_GNSS_SERIAL_H_
#define FCB_GNSS_SERIAL_H_

/**
 * @brief GNSS source on a serial port (task MV-0027): a receiver wired
 *  to the Pi (USB UART, /dev/ttyAMA*, ...) streams NMEA 0183; this class
 *  reads it on its own thread - the main loop never blocks on it - and
 *  feeds each fix into the same injection path a bus fix takes.
 *
 *  A missing or busy port is not fatal: the reader retries the open
 *  every couple of seconds and reports the error text, which the 6549
 *  status carries in "err" while de_mavlink keeps running.
 */

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "gnss_nmea.hpp"

namespace de
{
namespace fcb
{
namespace gnss
{

class CGnssSerialSource
{
    public:
        static CGnssSerialSource& getInstance()
        {
            static CGnssSerialSource instance;
            return instance;
        }

        CGnssSerialSource(CGnssSerialSource const&) = delete;
        void operator=(CGnssSerialSource const&) = delete;

    private:
        CGnssSerialSource() {}

    public:
        ~CGnssSerialSource() {}

        /// start the reader on port/baud; no-op when already running the
        /// same settings; restarts when they changed
        void start(const std::string &port, const int baud);

        /// stop the reader thread and close the port
        void stop();

        bool isRunning() const { return m_running; }

        /// the last open/read error text ("" when the port is healthy)
        std::string errorText() const;

        /// seconds between open retries after a failure
        static constexpr int REOPEN_PERIOD_S = 2;

    private:
        void readerLoop();
        int openPort();
        void reportError(const std::string &text);
        void reportOk();

    private:
        std::string m_port;
        int m_baud = 38400;
        int m_fd = -1;

        std::thread m_thread;
        std::atomic<bool> m_stop{false};
        std::atomic<bool> m_running{false};

        std::string m_error_text;
        mutable std::mutex m_error_mutex;
};

} // namespace gnss
} // namespace fcb
} // namespace de

#endif // FCB_GNSS_SERIAL_H_
