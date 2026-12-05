#ifndef FCB_FC_IO_H_
#define FCB_FC_IO_H_

/**
 * @file fcb_fc_io.hpp
 * @brief B9 (MV-0020): the "fc_io" provider - the live half on top of
 * fc_io_events.hpp. Owns the resource state (live levels + generation
 * counters), the pulse workers, the event-command dedupe and the rc
 * input feed, and is the single write choke point: every path (invoke,
 * Sync_EventFire command, pulse restore, emergency) ends in applyOp()
 * which sends the MAV command and emits the edge facts.
 *
 * The MAVLink send and the fact egress are injected std::function
 * hooks, so the class is exercised by plain unit tests without a
 * vehicle or a bus (main.cpp wires the real ones).
 */

#include <atomic>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "fc_io_events.hpp"

struct __mavlink_command_long_t;
typedef struct __mavlink_command_long_t mavlink_command_long_t;
struct __mavlink_message;
typedef struct __mavlink_message mavlink_message_t;

namespace de
{
namespace fcb
{
namespace fcio
{

class CFCIOProvider
{
    public:

        static CFCIOProvider& getInstance()
        {
            static CFCIOProvider instance;
            return instance;
        }

        /** MAV send hook: encode+send one command_long to the vehicle. */
        typedef std::function<void(const mavlink_command_long_t& cmd)> SendCommandHook;
        /** fact egress hook: emit "<ns>.<name>" with the payload. */
        typedef std::function<void(const std::string& ns, const std::string& name,
                                   const Json_de& payload)> FireEventHook;

        CFCIOProvider() = default;
        CFCIOProvider(const CFCIOProvider&) = delete;
        CFCIOProvider& operator=(const CFCIOProvider&) = delete;

        /**
         * @brief configure from the module config; no fc_io_pins key ->
         * disabled, nothing else happens (advert, invokes, events).
         */
        void init (const Json_de& config,
                   SendCommandHook send_command,
                   FireEventHook fire_event);

        bool isEnabled() const { return m_enabled; }
        const std::vector<FCIO_SURFACE>& surfaces() const { return m_surfaces; }
        const std::vector<std::string>& warnings() const { return m_warnings; }

        /** advert JSON for setCapabilities(); empty when disabled. */
        Json_de buildAdvert (const std::string& version);

        /**
         * @brief capability invoke: the generic "write"/"pulse" actions
         * and one per-resource "<key>" action. Returns the result data
         * (empty on success), or sets err.
         */
        Json_de onCapabilityInvoke (const std::string& action,
                                    const Json_de& params, std::string& err);

        /**
         * @brief a locally delivered Sync_EventFire: d =
         * "fc_io.<key>.<verb>". Never blocks (the pulse wait runs on a
         * worker). Returns true when the name was ours.
         */
        bool onEvent (const std::string& d, const Json_de& payload,
                      const std::string& nonce);

        /**
         * @brief feed one RC_CHANNELS reading for channel `index`
         * (0-based) in µs. Debounces and emits went_on/went_off on a
         * stable edge; the first reading is the silent baseline.
         */
        void onRcChannelUs (const uint index, const uint chan_us, const uint64_t now_ms);

        /** raw mavlink feed - decodes RC_CHANNELS into onRcChannelUs. */
        void onMavlinkMessage (const mavlink_message_t& message);

        /** stop all pulse workers (module shutdown). */
        void shutdown();

    private:

        struct SURFACE_STATE
        {
            uint v = 0;                 // live level (relay wire level / servo width / rc level)
            uint64_t generation = 0;    // bumped on every applied write
            DEBOUNCE debounce;
            bool pulse_running = false;
        };

        int surfaceIndex (const std::string& key) const;

        /**
         * @brief THE write choke point. Applies an op on a surface with
         * a cause: records the change, bumps the generation, emits the
         * edge facts. The MAV send itself is done by applyOp() via the
         * injected hook. Returns false only on an internal error.
         */
        bool applyOp (const int surface_idx, const FCIO_WRITE_OP& op,
                      const ENUM_FCIO_CAUSE cause, std::string& err);

        /** send the MAV command for a level/pwm write. */
        void sendWrite (const FCIO_SURFACE& surface, const FCIO_WRITE_OP& op);

        /** emit one edge fact "<key>.<verb>" through the hook. */
        void fireFacts (const FCIO_SURFACE& surface,
                        const std::vector<std::pair<std::string, Json_de>>& facts);

        /** pulse worker: wait, then restore when the generation held. */
        void pulseWorker (const int surface_idx, const uint64_t gen_at_assert,
                          const uint pulse_ms);

        void applyPlanned (const int surface_idx, const FCIO_WRITE_OP& op,
                           const ENUM_FCIO_CAUSE cause, std::string& err);

    private:
        bool m_enabled = false;
        std::vector<FCIO_SURFACE> m_surfaces;
        std::vector<SURFACE_STATE> m_state;
        std::vector<std::string> m_warnings;
        std::string m_version;

        SendCommandHook m_send_command;
        FireEventHook m_fire_event;

        CNonceRing m_seen_commands{64};
        std::mutex m_mutex;             // surfaces + state
        std::atomic<uint32_t> m_pulse_workers{0};
};


}   // namespace fcio
}   // namespace fcb
}   // namespace de

#endif  // FCB_FC_IO_H_
