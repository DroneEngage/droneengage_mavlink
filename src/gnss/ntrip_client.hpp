#ifndef GNSS_NTRIP_CLIENT_HPP_
#define GNSS_NTRIP_CLIENT_HPP_

/**
 * @brief NTRIP v1 client (task MV-0026): pulls an RTCM3 correction
 *  stream from a caster over TCP and feeds the same byte sink a 6548
 *  bus message feeds (CRtcmInjector). Runs on its own thread - the
 *  module main loop never blocks on it.
 *
 *  Config: flat keys ntrip_enable, ntrip_host, ntrip_port (2101),
 *  ntrip_mount, ntrip_user, ntrip_password, ntrip_send_gga. The same
 *  fields are also read from a nested "ntrip" block (enable, host,
 *  port, mount|mountpoint, user, password, send_gga) - the block wins
 *  per field; a block with a host enables the client by itself. Off by
 *  default either way.
 *
 *  Wire rules: 'GET /<mount> HTTP/1.0' + Basic auth; accepts
 *  'ICY 200 OK' or 'HTTP/1.x 200'. Reconnect waits 2, 4, 8 ... 60 s;
 *  a 401 or a 404 waits 60 s. Blocking socket reads - stop() closes
 *  the socket to release the read and always returns under a second.
 *  When send_gga is set and a provider is wired the client uploads a
 *  GGA sentence every GGA_PERIOD_S seconds (a VRS caster needs it).
 *
 *  The password is never written to the console, a log or a bus
 *  message; error texts hold short codes only.
 */

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace fcb
{
namespace gnss
{

class CNtripClient
{
    public:
        static CNtripClient& getInstance()
        {
            static CNtripClient instance;
            return instance;
        }

        CNtripClient(CNtripClient const&) = delete;
        void operator=(CNtripClient const&) = delete;

    private:
        CNtripClient() {}

    public:
        ~CNtripClient() { stop(); }

        /// ntrip_* keys, off by default (see header comment)
        struct Settings
        {
            bool enable = false;
            std::string host;
            int port = 2101;
            std::string mount;
            std::string user;
            std::string password;
            bool send_gga = true;

            bool same(const Settings &other) const;
        };

        /// reads the flat ntrip_* keys and the nested "ntrip" block
        static Settings settingsFromConfig(const Json_de &json_config);

        /// apply new settings: starts, stops or restarts the worker so
        /// the running state matches - no module restart needed
        void apply(const Settings &settings);

        /// stops the worker thread and closes the socket (under 1 s,
        /// also during a blocked read)
        void stop();

        /// ntrip field of 6549
        enum class State
        {
            OFF,          // disabled or missing host/mount
            CONNECTING,   // connect in progress or waiting for a retry
            CONNECTED,    // stream accepted, data flowing
            AUTH_ERROR,   // caster answered 401/403
            NODATA,      // stream accepted but no bytes yet
            ERROR         // any other failure (404, refused, dns, ...)
        };

        State state() const;
        static const char *stateName(const State state);

        /// short last-error code ("http_401", "connect", "read_eof", ...)
        std::string lastError() const;
        /// bytes/sec in from the caster since the last call (~1 Hz use)
        int bytesPerSecond();
        uint64_t bytesIn() const { return m_bytes_in; }
        /// TCP connect attempts so far (test observability)
        uint64_t attempts() const { return m_attempts; }
        bool isRunning() const { return m_running; }

        /// where the RTCM bytes go (fcb_main wires CRtcmInjector)
        using DataSink = std::function<void(const uint8_t *, int)>;
        void setDataSink(DataSink sink)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_data_sink = std::move(sink);
        }

        /// returns a full "$GNGGA,...*CS\r\n" or "" when no GGA is due
        /// (fcb_main builds it from the FC GPS_RAW_INT)
        using GgaProvider = std::function<std::string()>;
        void setGgaProvider(GgaProvider provider)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_gga_provider = std::move(provider);
        }

        /// gate for the connect step: the worker waits until the probe
        /// returns true before it opens the socket (fcb_main wires
        /// isFCBConnected so caster bytes never drop on a dead FC link)
        using ReadyProbe = std::function<bool()>;
        void setReadyProbe(ReadyProbe probe)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_ready_probe = std::move(probe);
        }

        /// test hooks - never touched by the module
        void setBackoffScale(const double scale) { m_backoff_scale = scale; }
        void setGgaPeriodSeconds(const double seconds)
        {
            m_gga_period_s = seconds;
        }

        static constexpr int RECONNECT_BASE_S = 2;
        static constexpr int RECONNECT_MAX_S = 60;
        static constexpr int GGA_PERIOD_S = 10;
        static constexpr int CONNECT_TIMEOUT_MS = 10000;
        static constexpr int RESPONSE_TIMEOUT_MS = 10000;
        /// accepted stream with zero bytes this long reads as "no_data"
        static constexpr int NO_DATA_TIMEOUT_S = 15;

    private:
        void workerLoop(const Settings settings);
        int connectSocket(const Settings &settings);
        std::string buildHttpRequest(const Settings &settings) const;
        bool writeAll(const int fd, const uint8_t *data, const int length);
        /// http code of the status line; bytes past "\r\n\r\n" of the
        /// same segment land in leftover so no stream byte is lost
        int readResponseCode(const int fd, std::string &leftover);
        void streamLoop(const int fd, const std::string &pending,
                        bool &got_data);
        bool waitFd(const int fd, const short events,
                    const int timeout_ms);
        void sleepInterruptible(const double seconds);
        void setState(const State state,
                      const std::string &error = std::string());
        void closeFd();
        static std::string base64Encode(const std::string &text);

    private:
        Settings m_settings;
        std::thread m_thread;
        std::atomic<bool> m_stop{false};
        std::atomic<bool> m_running{false};
        int m_fd = -1;

        State m_state = State::OFF;
        std::string m_last_error;
        std::atomic<uint64_t> m_bytes_in{0};
        std::atomic<uint64_t> m_attempts{0};

        DataSink m_data_sink;
        GgaProvider m_gga_provider;
        ReadyProbe m_ready_probe;
        double m_backoff_scale = 1.0;
        double m_gga_period_s = GGA_PERIOD_S;

        uint64_t m_bps_last_bytes = 0;
        std::chrono::steady_clock::time_point m_bps_last_time{};

        mutable std::mutex m_mutex;   // settings, fd, state, callbacks
};

} // namespace gnss
} // namespace fcb
} // namespace de

#endif // GNSS_NTRIP_CLIENT_HPP_
