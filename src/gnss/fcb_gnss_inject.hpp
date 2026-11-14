#ifndef FCB_GNSS_INJECT_H_
#define FCB_GNSS_INJECT_H_

/**
 * @brief GNSS injection into the FC: takes the newest fix a source gave
 *  (9103 on the bus; a serial source feeds the same entry point in
 *  MV-0027) and sends it to the FC as MAVLink GPS_INPUT at 10 Hz.
 *
 *  Wire rules live in gnss_fix.cpp (pure, unit-tested); this class owns
 *  the scheduler glue and the 6549 (TYPE_AndruavMessage_GNSS_INJECT_STATUS)
 *  report: 1 Hz while a source is recent, on each state change and on
 *  request (an incoming 6549 is a request).
 *
 *  Task MV-0024. Design: wiki/GNSS-Injection-Design.md.
 */

#include <cstdint>
#include <mutex>
#include <string>

#include "ntrip_client.hpp"

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "gnss_fix.hpp"

namespace de
{
namespace fcb
{
namespace gnss
{

/// "inj" field of 6549
enum class GNSS_INJECT_STATE
{
    IDLE,     // no fix seen, or the source went quiet long ago
    ACTIVE,   // sending GPS_INPUT
    TIMEOUT,  // fix older than 2 s: injection stopped, source still recent
    ERROR     // a source feeds fixes but the FC cannot take them
};

/// the gnss_source.type config value
enum class GNSS_SOURCE_TYPE
{
    NONE,    // no GNSS source: no injection at all (default)
    BUS,     // fixes arrive as 9103 on the module bus (phone, stub)
    SERIAL   // fixes come from a receiver on a local serial port
};

/// a bus/source fix still counts as "recent" for the 1 Hz 6549 report
constexpr uint64_t GNSS_SOURCE_RECENT_MS = 3000;
/// 6549 keep-alive rate while the FC link is up with no fresh source
constexpr uint64_t GNSS_STATUS_HEARTBEAT_MS = 10000;

class CGnssInjectManager
{
    public:
        static CGnssInjectManager& getInstance()
        {
            static CGnssInjectManager instance;
            return instance;
        }

        CGnssInjectManager(CGnssInjectManager const&) = delete;
        void operator=(CGnssInjectManager const&) = delete;

    private:
        CGnssInjectManager() {}

    public:
        ~CGnssInjectManager() {}

        /// read the "gnss_source" config block; call at init and on
        /// config reload. Starts/stops the serial source.
        void init(const Json_de &json_config);

        /// 9103 handler from the andruav parser (bus source)
        void onFixMessage(const Json_de &cmd);

        /// the serial source's entry point (a decoded fix, stamped)
        void onFix(const GnssFix &fix);

        /// the serial source reports its port state here for the 6549
        /// "err" field (empty text clears it)
        void setSourceError(const std::string &error_text);
        void clearSourceError() { setSourceError(std::string()); }

        /// 10 Hz resend + state machine - call each 100 ms scheduler tick
        void onTick();

        /// 1 Hz 6549 report while a source is recent - call each 1 s tick
        void onStatusTick();

        /// send one 6549 now (state change or on request)
        void sendStatus(const std::string &target_party_id = std::string());

    private:
        void refreshGpsParams();
        void setState(const GNSS_INJECT_STATE state,
                      const std::string &error_text = std::string());
        static const char *stateName(const GNSS_INJECT_STATE state);

    private:
        std::mutex m_mutex;
        GnssFix m_latest_fix;
        bool m_have_fix = false;

        uint64_t m_fixes_in = 0;
        uint64_t m_frames_out = 0;
        uint64_t m_last_fix_age_ms = 0;

        GNSS_INJECT_STATE m_state = GNSS_INJECT_STATE::IDLE;
        std::string m_error_text;
        std::string m_source_tag;   // fix's own src field ("phone", ...)

        /// last NTRIP state/error emitted in 6549 - onStatusTick emits on change
        CNtripClient::State m_last_ntrip_state = CNtripClient::State::OFF;
        std::string m_last_ntrip_error;

        /// the configured source (gnss_source.type); NONE ignores every fix
        GNSS_SOURCE_TYPE m_source_type = GNSS_SOURCE_TYPE::NONE;
        /// port error text a serial source reports; "" = healthy
        std::string m_source_error;

        /// FC GPS slot types seen in the parameter list; -1 = not read yet
        int m_fc_gps1_type = -1;
        int m_fc_gps2_type = -1;
        /// resolved GPS_INPUT gps_id; -1 = FC cannot take MAVLink input
        int m_gps_id = -1;

        /// monotonic ms of the last 6549 emit - drives the FC-link heartbeat
        uint64_t m_last_status_emit_ms = 0;
};

} // namespace gnss
} // namespace fcb
} // namespace de

#endif // FCB_GNSS_INJECT_H_
