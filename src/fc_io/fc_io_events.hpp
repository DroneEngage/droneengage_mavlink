#ifndef FC_IO_EVENTS_H_
#define FC_IO_EVENTS_H_

/**
 * @file fc_io_events.hpp
 * @brief B9 (MV-0020): the pure half of the fc_io.<key>.<verb> event &
 * command surface - event name parsing, edge detection, command
 * planning, nonce dedupe and rc-input debounce. Ported from
 * droneengage_rpi_gpio's gpio_events.hpp; no MAVLink, no bus, covered by
 * src/test/test_fc_io.cpp.
 */

#include <deque>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "fc_io_caps.hpp"

namespace de
{
namespace fcb
{
namespace fcio
{

/**
 * @brief input debounce state (one per RC_IN surface). A new level must
 * hold for debounce_ms before it becomes the stable level; the first
 * sample establishes the baseline without an edge.
 */
typedef struct DEBOUNCE
{
    int stable = -1;
    int candidate = -1;
    uint64_t since_ms = 0;
} DEBOUNCE;


/**
 * @brief what one debounced input sample produced: NONE is no change,
 * BASELINE is the first sample that seeded the stable level (stored
 * silently, not an edge), EDGE is a debounced stable change.
 */
typedef enum {
    DEBOUNCE_NONE     = 0,
    DEBOUNCE_BASELINE = 1,
    DEBOUNCE_EDGE     = 2
} ENUM_DEBOUNCE_RESULT;


/**
 * @brief which surface caused a change - the fact payload "src".
 * Names per PROTOCOL.md ("src = legacy | invoke | event | pulse |
 * input | emergency").
 */
typedef enum {
    CAUSE_LEGACY    = 0,    // a legacy path wrote the same output
    CAUSE_INVOKE    = 1,    // a `do` action / capability invoke
    CAUSE_EVENT     = 2,    // an fc_io.<key>.<verb> event command
    CAUSE_PULSE     = 3,    // the restore half of a pulse
    CAUSE_INPUT     = 4,    // a debounced rc input edge
    CAUSE_EMERGENCY = 5     // an emergency/shutdown write
} ENUM_FCIO_CAUSE;


/**
 * @brief ENUM_FCIO_CAUSE -> the "src" string carried in notifications.
 */
inline const char* fcioCauseName (const ENUM_FCIO_CAUSE cause)
{
    switch (cause)
    {
        case CAUSE_INVOKE:    return "invoke";
        case CAUSE_EVENT:     return "event";
        case CAUSE_PULSE:     return "pulse";
        case CAUSE_INPUT:     return "input";
        case CAUSE_EMERGENCY: return "emergency";
        case CAUSE_LEGACY:
        default:              return "legacy";
    }
}


/**
 * @brief one applied level change: the abstract width for servos
 * (0..1024), the wire level for relays and the debounced level for rc
 * inputs.
 */
typedef struct FCIO_CHANGE
{
    uint old_v;
    uint new_v;
    ENUM_FCIO_CAUSE cause;
} FCIO_CHANGE;


/**
 * @brief edge-only notification rules. Given a surface and an applied
 * change, returns the (verb, payload) pairs to fire - empty when the
 * change is not an edge. "v" = wire/logical level for relays and rc,
 * abstract width for servos; "src" = the cause name.
 */
inline std::vector<std::pair<std::string, Json_de>> fcioEdgeEvents (
    const FCIO_SURFACE& surface, const FCIO_CHANGE& change)
{
    std::vector<std::pair<std::string, Json_de>> out;

    const bool is_pwm = (surface.kind == FCIO_SURFACE::SERVO_PWM);
    const bool was = fcioLogical(surface, change.old_v);
    const bool now = fcioLogical(surface, change.new_v);

    if (was != now)
    {
        Json_de payload =
        {
            {FCIO_CAP_V,   is_pwm ? (int) change.new_v : (now ? 1 : 0)},
            {FCIO_CAP_SRC, fcioCauseName(change.cause)}
        };
        out.push_back({now ? FCIO_CAP_VERB_WENT_ON : FCIO_CAP_VERB_WENT_OFF, payload});
    }
    else if (is_pwm && was && change.old_v != change.new_v)
    {
        Json_de payload =
        {
            {FCIO_CAP_V,   (int) change.new_v},
            {FCIO_CAP_SRC, fcioCauseName(change.cause)}
        };
        out.push_back({FCIO_CAP_VERB_CHANGED, payload});
    }

    return out;
}


/**
 * @brief one planned driver write from an fc_io.<key>.<verb> command.
 * WRITE_LEVEL: relay wire level in `value`. WRITE_PWM: abstract servo
 * width 0..1024 in `value`. PULSE: assert the relay on-level, wait
 * `pulse_ms`, restore (the worker owns the timing).
 */
typedef struct FCIO_WRITE_OP
{
    enum Op { WRITE_LEVEL, WRITE_PWM, PULSE } op;
    uint value;
    uint pulse_ms;
} FCIO_WRITE_OP;


/**
 * @brief abstract width the servo `on` command applies - the configured
 * on_width (µs) mapped back onto 0..1024; 0 when on_width is unset or
 * maps to nothing usable.
 */
inline uint fcioServoOnWidth (const FCIO_SURFACE& surface)
{
    if (surface.on_us == 0 || surface.min_us >= surface.max_us) return 0;
    if (surface.on_us <= surface.min_us) return 0;
    const uint64_t v = (uint64_t) (surface.on_us - surface.min_us) * FCIO_PWM_MAX
                       / (surface.max_us - surface.min_us);
    return v > FCIO_PWM_MAX ? FCIO_PWM_MAX : (uint) v;
}


/**
 * @brief command verb table: resolve an fc_io.<key>.<verb> command into
 * a driver write. Returns no value (why set) for inputs, notification
 * verbs, unknown verbs, bad payloads and unsupportable requests (servo
 * `on` with no configured on_width, missing set.v, bad pulse ms).
 * `current_v` is the surface's live abstract level (relay wire level /
 * servo width) - only toggle reads it.
 */
inline std::optional<FCIO_WRITE_OP> fcioPlanCommand (const FCIO_SURFACE& surface,
                                                   const uint current_v,
                                                   const std::string& verb,
                                                   const Json_de& payload,
                                                   std::string& why)
{
    if (surface.kind == FCIO_SURFACE::RC_IN)
    {
        why = "input resource takes no commands";
        return std::nullopt;
    }

    if (surface.kind == FCIO_SURFACE::RELAY_OUT)
    {
        if (verb == FCIO_CAP_VERB_ON || verb == FCIO_CAP_VERB_OFF)
        {
            return FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_LEVEL,
                                 fcioRelayWire(surface, verb == FCIO_CAP_VERB_ON), 0};
        }
        if (verb == FCIO_CAP_VERB_TOGGLE)
        {
            return FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_LEVEL,
                                 fcioRelayWire(surface,
                                     !fcioLogical(surface, current_v)), 0};
        }
        if (verb == FCIO_CAP_VERB_PULSE)
        {
            uint pulse_ms = surface.pulse_ms;
            if (payload.contains(FCIO_CAP_MS))
            {
                if (!payload[FCIO_CAP_MS].is_number_integer()
                    || payload[FCIO_CAP_MS].get<int>() < 1
                    || payload[FCIO_CAP_MS].get<int>() > (int) FCIO_PULSE_MS_MAX)
                {
                    why = "pulse ms must be 1.." + std::to_string(FCIO_PULSE_MS_MAX);
                    return std::nullopt;
                }
                pulse_ms = payload[FCIO_CAP_MS].get<uint>();
            }
            return FCIO_WRITE_OP{FCIO_WRITE_OP::PULSE, 0, pulse_ms};
        }
    }
    else
    {
        if (verb == FCIO_CAP_VERB_ON)
        {
            const uint width = fcioServoOnWidth(surface);
            if (width == 0)
            {
                why = "no configured on_width for servo on";
                return std::nullopt;
            }
            return FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_PWM, width, 0};
        }
        if (verb == FCIO_CAP_VERB_OFF)
        {
            return FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_PWM, 0, 0};
        }
        if (verb == FCIO_CAP_VERB_SET)
        {
            if (!payload.contains(FCIO_CAP_V) || !payload[FCIO_CAP_V].is_number_integer()
                || payload[FCIO_CAP_V].get<int>() < 0
                || payload[FCIO_CAP_V].get<int>() > (int) FCIO_PWM_MAX)
            {
                why = "set needs v 0.." + std::to_string(FCIO_PWM_MAX);
                return std::nullopt;
            }
            return FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_PWM,
                                 payload[FCIO_CAP_V].get<uint>(), 0};
        }
    }

    why = "unsupported verb";
    return std::nullopt;
}


/**
 * @brief a pulse restores only when no non-pulse write touched the
 * resource in between: equal generations mean nothing interrupted it
 * (GF-04).
 */
inline bool fcioPulseShouldRestore (const uint64_t gen_at_assert, const uint64_t gen_now)
{
    return gen_at_assert == gen_now;
}


/**
 * @brief feed one raw input level sample. The first sample returns
 * DEBOUNCE_BASELINE with the stable level set (stored silently, not an
 * edge); a new level must hold for debounce_ms (0 = immediate) before
 * it returns DEBOUNCE_EDGE.
 */
inline ENUM_DEBOUNCE_RESULT fcioDebounce (DEBOUNCE& debounce, const int raw,
                                          const uint64_t now_ms, const uint debounce_ms)
{
    const int level = (raw != 0) ? 1 : 0;

    if (debounce.stable < 0)
    {
        debounce.stable = level;
        debounce.candidate = -1;
        debounce.since_ms = now_ms;
        return DEBOUNCE_BASELINE;
    }

    if (level == debounce.stable)
    {
        debounce.candidate = -1;
        return DEBOUNCE_NONE;
    }

    if (level != debounce.candidate)
    {
        debounce.candidate = level;
        debounce.since_ms = now_ms;
    }

    if (debounce_ms > 0 && now_ms - debounce.since_ms < debounce_ms) return DEBOUNCE_NONE;

    debounce.stable = level;
    debounce.candidate = -1;
    return DEBOUNCE_EDGE;
}


/**
 * @brief parse "fc_io.<key>.<verb>" into key and verb; both segments
 * must be valid capability names. Anything else returns false.
 */
inline bool fcioParseEventName (const std::string& d, std::string& key, std::string& verb)
{
    static const std::string prefix = std::string(FCIO_CAP_NS) + ".";
    if (d.compare(0, prefix.size(), prefix) != 0) return false;

    const std::string rest = d.substr(prefix.size());
    const size_t dot = rest.find('.');
    if (dot == std::string::npos || dot == 0 || dot == rest.size() - 1)
        return false;

    const std::string k = rest.substr(0, dot);
    const std::string v = rest.substr(dot + 1);
    if (!de::comm::capIsValidName(k) || !de::comm::capIsValidName(v))
        return false;

    key = k;
    verb = v;
    return true;
}


/**
 * @brief dedupe key for the nonce rings: "d|n", never n alone - every
 * producer uses the same "<ms>-<counter>" nonce format with its own
 * counter, so two different events can share a nonce; a notification we
 * emitted never shadows a command carrying the same nonce either
 * (their d differ).
 */
inline std::string fcioDedupeKey (const std::string& d, const std::string& n)
{
    return d + "|" + n;
}


/**
 * @brief bounded nonce dedupe ring: seen() checks membership, add()
 * inserts and evicts the oldest entry past the capacity. Thread-safe.
 */
class CNonceRing
{
    public:

        explicit CNonceRing (const size_t capacity) : m_capacity(capacity) {}

        bool seen (const std::string& nonce)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_set.count(nonce) > 0;
        }

        void add (const std::string& nonce)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (nonce.empty() || m_set.count(nonce) > 0) return;
            m_set.insert(nonce);
            m_order.push_back(nonce);
            while (m_order.size() > m_capacity)
            {
                m_set.erase(m_order.front());
                m_order.pop_front();
            }
        }

    private:

        const size_t m_capacity;
        std::mutex m_mutex;
        std::set<std::string> m_set;
        std::deque<std::string> m_order;
};


}   // namespace fcio
}   // namespace fcb
}   // namespace de

#endif  // FC_IO_EVENTS_H_
