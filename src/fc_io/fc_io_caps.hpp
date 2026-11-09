#ifndef FC_IO_CAPS_H_
#define FC_IO_CAPS_H_

/**
 * @file fc_io_caps.hpp
 * @brief B9 (MV-0020): the "fc_io" namespace surface model - parsing of the
 * "fc_io_pins" config block into pin surfaces, and the de.cap/1 advert.
 * Same model as droneengage_rpi_gpio's gpio_caps.hpp / gpio_events.hpp;
 * pure (no MAVLink, no bus) and covered by src/test/test_fc_io.cpp.
 *
 * Resources (PROTOCOL.md "Android unit namespaces"):
 *   relay_<n>  (out) -> MAV_CMD_DO_SET_RELAY
 *   servo_<ch> (pwm) -> MAV_CMD_DO_SET_SERVO, set {v 0..1024} mapped onto
 *                     the configured microsecond range
 *   rc_<ch>    (in)  -> RC_CHANNELS chanN_raw above "threshold", debounced,
 *                     first reading is a silent baseline
 *
 * Config "fc_io_pins": [{name?, kind: "relay"|"servo"|"rc", index,
 *   active_low?, pulse_ms?, events?, on_width?, min_us?, max_us?,
 *   threshold?, debounce_ms?}]. The key is "name" when it is a valid
 * capability name, otherwise the kind fallback ("relay_0", "servo_9",
 *   "rc_7"). "write" and "pulse" are reserved action names (the generic
 *   actions): a resource keyed on one keeps its event surface but gets
 *   no per-resource action.
 */

#include <climits>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace fcb
{
namespace fcio
{

#define FCIO_PULSE_MS_DEFAULT   500
#define FCIO_PULSE_MS_MAX       4000
#define FCIO_DEBOUNCE_MS_DEFAULT 50
#define FCIO_DEBOUNCE_MS_MAX    10000
#define FCIO_RC_THRESHOLD_US_DEFAULT 1500
#define FCIO_SERVO_US_MIN_DEFAULT 1000
#define FCIO_SERVO_US_MAX_DEFAULT 2000
#define FCIO_PWM_MAX            1024


// "fc_io" capability wire names (de.cap/1): one definition shared by the
// advert, the invoke handler, the verb tables in fc_io_events.hpp and
// the fireEvent() paths - a free-text typo would compile and break the
// contract silently.
constexpr const char* FCIO_CAP_NS             = "fc_io";
constexpr const char* FCIO_CAP_ACTION_WRITE   = "write";
constexpr const char* FCIO_CAP_ACTION_PULSE   = "pulse";
constexpr const char* FCIO_CAP_PIN            = "pin";
constexpr const char* FCIO_CAP_VALUE          = "value";
constexpr const char* FCIO_CAP_LENGTH_MS      = "length_ms";
constexpr const char* FCIO_CAP_ON             = "on";
constexpr const char* FCIO_CAP_PULSE_MS       = "pulse_ms";
constexpr const char* FCIO_CAP_PWM            = "pwm";
constexpr const char* FCIO_CAP_VERB_WENT_ON   = "went_on";
constexpr const char* FCIO_CAP_VERB_WENT_OFF  = "went_off";
constexpr const char* FCIO_CAP_VERB_CHANGED   = "changed";
constexpr const char* FCIO_CAP_VERB_ON        = "on";
constexpr const char* FCIO_CAP_VERB_OFF       = "off";
constexpr const char* FCIO_CAP_VERB_TOGGLE    = "toggle";
constexpr const char* FCIO_CAP_VERB_PULSE     = "pulse";
constexpr const char* FCIO_CAP_VERB_SET       = "set";
constexpr const char* FCIO_CAP_V              = "v";
constexpr const char* FCIO_CAP_SRC            = "src";
constexpr const char* FCIO_CAP_MS             = "ms";
constexpr const char* FCIO_CAP_RES_OUT        = "out";
constexpr const char* FCIO_CAP_RES_PWM        = "pwm";
constexpr const char* FCIO_CAP_RES_IN         = "in";
constexpr const char* FCIO_CAP_RES_OTHER      = "other";


/**
 * @brief one configured fc_io resource. key == "" marks a resource whose
 * state key collided with an earlier one: it is skipped everywhere.
 */
typedef struct FCIO_SURFACE
{
    std::string key;        // configured name or the kind fallback
    std::string label;      // human label for descriptions
    uint index;             // relay number / servo channel / rc channel
    bool events;            // config "events"; default true
    bool active_low;        // relay: MAV param level for logical on
    uint pulse_ms;          // relay: default pulse length
    uint debounce_ms;       // rc: debounce window
    uint threshold_us;      // rc: chanN_raw >= threshold = logical high
    uint on_us;             // servo: microsecond width applied by `on`
    uint min_us;            // servo: µs at set {v:0}
    uint max_us;            // servo: µs at set {v:1024}
    enum Kind { RELAY_OUT, SERVO_PWM, RC_IN } kind;
} FCIO_SURFACE;


/**
 * @brief read a bool option from a fc_io_pins[] entry. Returns false (out
 * untouched) when the key is absent; true otherwise - `ok` reports
 * whether the value was usable.
 */
inline bool fcioCfgBool (const Json_de& entry, const char* name, bool& out, bool& ok)
{
    if (!entry.contains(name)) return false;
    ok = entry[name].is_boolean();
    if (ok) out = entry[name].get<bool>();
    return true;
}


/**
 * @brief read an int option from a fc_io_pins[] entry, clamped to a
 * range. Same contract as fcioCfgBool.
 */
inline bool fcioCfgUint (const Json_de& entry, const char* name,
                         const uint lo, const uint hi, uint& out, bool& ok)
{
    if (!entry.contains(name)) return false;
    ok = entry[name].is_number_integer();
    if (ok)
    {
        const long long v = entry[name].get<long long>();
        ok = (v >= (long long) lo) && (v <= (long long) hi);
        if (ok) out = (uint) v;
    }
    return true;
}


/**
 * @brief key validity for a configured name; mirrors the gpio rule
 * (capIsValidName + the name must not be a reserved action).
 */
inline bool fcioReservedKey (const std::string& key)
{
    return key == FCIO_CAP_ACTION_WRITE || key == FCIO_CAP_ACTION_PULSE;
}


/**
 * @brief default resource key for a kind/index when the configured name
 * is absent or not a usable capability name.
 */
inline std::string fcioFallbackKey (const FCIO_SURFACE::Kind kind, const uint index)
{
    switch (kind)
    {
        case FCIO_SURFACE::RELAY_OUT: return "relay_" + std::to_string(index);
        case FCIO_SURFACE::SERVO_PWM: return "servo_" + std::to_string(index);
        case FCIO_SURFACE::RC_IN:
        default:                      return "rc_"    + std::to_string(index);
    }
}


/**
 * @brief build the surfaces, in config order. An entry is skipped (with
 * a warning) when "kind" or "index" is missing/bad or its key collides
 * with an earlier resource. A bad option falls back to the default with
 * a warning; the entry is never dropped for that alone.
 */
inline std::vector<FCIO_SURFACE> fcioBuildSurfaces (const Json_de& pins_cfg,
                                                  std::vector<std::string>& warnings)
{
    std::vector<FCIO_SURFACE> surfaces;
    std::set<std::string> used_keys;
    if (!pins_cfg.is_array()) return surfaces;

    for (size_t i = 0; i < pins_cfg.size(); ++i)
    {
        const Json_de& entry = pins_cfg[i];
        const std::string label = "fc_io_pins[" + std::to_string(i) + "]";

        if (!entry.is_object()
            || !entry.contains("kind") || !entry["kind"].is_string())
        {
            warnings.push_back(label + " needs a string 'kind' "
                "(relay|servo|rc); skipped");
            continue;
        }
        const std::string kind_name = entry["kind"].get<std::string>();
        FCIO_SURFACE::Kind kind;
        if      (kind_name == "relay") kind = FCIO_SURFACE::RELAY_OUT;
        else if (kind_name == "servo") kind = FCIO_SURFACE::SERVO_PWM;
        else if (kind_name == "rc")    kind = FCIO_SURFACE::RC_IN;
        else
        {
            warnings.push_back(label + " unknown kind '" + kind_name
                + "'; skipped");
            continue;
        }

        if (!entry.contains("index") || !entry["index"].is_number_integer()
            || entry["index"].get<int>() < 0
            || (kind == FCIO_SURFACE::RC_IN && (entry["index"].get<int>() < 1
                || entry["index"].get<int>() > 18)))
        {
            warnings.push_back(label + " needs an integer 'index'"
                + std::string(kind == FCIO_SURFACE::RC_IN ? " 1..18" : " >= 0")
                + "; skipped");
            continue;
        }

        FCIO_SURFACE surface;
        surface.kind         = kind;
        surface.index        = entry["index"].get<uint>();
        surface.events       = true;
        surface.active_low   = false;
        surface.pulse_ms     = FCIO_PULSE_MS_DEFAULT;
        surface.debounce_ms  = FCIO_DEBOUNCE_MS_DEFAULT;
        surface.threshold_us = FCIO_RC_THRESHOLD_US_DEFAULT;
        surface.on_us        = 0;
        surface.min_us       = FCIO_SERVO_US_MIN_DEFAULT;
        surface.max_us       = FCIO_SERVO_US_MAX_DEFAULT;
        surface.label        = label;

        // key: configured "name" when usable, else the kind fallback
        std::string key;
        if (entry.contains("name"))
        {
            if (!entry["name"].is_string())
            {
                warnings.push_back(label + " bad 'name'; using the kind key");
            }
            else if (!de::comm::capIsValidName(entry["name"].get<std::string>()))
            {
                warnings.push_back(label + " name '"
                    + entry["name"].get<std::string>()
                    + "' is not a usable resource name; using the kind key");
            }
            else
            {
                key = entry["name"].get<std::string>();
                surface.label = "'" + key + "'";
            }
        }
        if (key.empty())
        {
            key = fcioFallbackKey(kind, surface.index);
            surface.label = "'" + key + "'";
        }
        surface.key = key;

        if (!used_keys.insert(key).second)
        {
            warnings.push_back(label + " key '" + key
                + "' collides with an earlier resource; skipped");
            continue;
        }
        if (fcioReservedKey(key))
        {
            warnings.push_back(label + " key '" + key
                + "' collides with the reserved fc_io." + key
                + " action; it keeps its events but gets no action");
        }

        bool ok = true, present = false;
        bool events = surface.events;
        present = fcioCfgBool(entry, "events", events, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'events'; using true");
        }
        else if (present)
        {
            surface.events = events;
        }

        bool active_low = false;
        present = fcioCfgBool(entry, "active_low", active_low, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'active_low'; using false");
        }
        else if (present)
        {
            surface.active_low = active_low;
        }

        uint pulse_ms = surface.pulse_ms;
        present = fcioCfgUint(entry, "pulse_ms", 1, FCIO_PULSE_MS_MAX, pulse_ms, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'pulse_ms'; using "
                + std::to_string(surface.pulse_ms));
        }
        else if (present)
        {
            surface.pulse_ms = pulse_ms;
        }

        uint debounce_ms = surface.debounce_ms;
        present = fcioCfgUint(entry, "debounce_ms", 0, FCIO_DEBOUNCE_MS_MAX,
                              debounce_ms, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'debounce_ms'; using "
                + std::to_string(surface.debounce_ms));
        }
        else if (present)
        {
            surface.debounce_ms = debounce_ms;
        }

        uint threshold_us = surface.threshold_us;
        present = fcioCfgUint(entry, "threshold", 1, 4000, threshold_us, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'threshold'; using "
                + std::to_string(surface.threshold_us));
        }
        else if (present)
        {
            surface.threshold_us = threshold_us;
        }

        uint on_us = surface.on_us;
        present = fcioCfgUint(entry, "on_width", 0, 4000, on_us, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'on_width'; using "
                + std::to_string(surface.on_us));
        }
        else if (present)
        {
            surface.on_us = on_us;
        }

        uint min_us = surface.min_us;
        present = fcioCfgUint(entry, "min_us", 0, 4000, min_us, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'min_us'; using "
                + std::to_string(surface.min_us));
        }
        else if (present)
        {
            surface.min_us = min_us;
        }

        uint max_us = surface.max_us;
        present = fcioCfgUint(entry, "max_us", 0, 4000, max_us, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'max_us'; using "
                + std::to_string(surface.max_us));
        }
        else if (present)
        {
            surface.max_us = max_us;
        }
        if (surface.min_us > surface.max_us)
        {
            warnings.push_back(label + " min_us > max_us; both reset to "
                + std::to_string(FCIO_SERVO_US_MIN_DEFAULT) + ".."
                + std::to_string(FCIO_SERVO_US_MAX_DEFAULT));
            surface.min_us = FCIO_SERVO_US_MIN_DEFAULT;
            surface.max_us = FCIO_SERVO_US_MAX_DEFAULT;
        }

        surfaces.push_back(surface);
    }

    return surfaces;
}


/**
 * @brief the resource class a surface's kind advertises in "resources" -
 * the wire names the event_patterns "res" lists use.
 */
inline const char* fcioResClass (const FCIO_SURFACE::Kind kind)
{
    switch (kind)
    {
        case FCIO_SURFACE::RELAY_OUT: return FCIO_CAP_RES_OUT;
        case FCIO_SURFACE::SERVO_PWM: return FCIO_CAP_RES_PWM;
        case FCIO_SURFACE::RC_IN:     return FCIO_CAP_RES_IN;
        default:                      return FCIO_CAP_RES_OTHER;
    }
}


/**
 * @brief logical on/off of a level for fact payload "v". Relays map the
 * raw relay level through active_low; servos are on while their set
 * width is non-zero; rc inputs carry their debounced level directly.
 */
inline bool fcioLogical (const FCIO_SURFACE& surface, const uint raw)
{
    if (surface.kind == FCIO_SURFACE::SERVO_PWM) return raw > 0;
    if (surface.kind == FCIO_SURFACE::RC_IN)     return raw != 0;
    return (raw != 0) != surface.active_low;
}


/**
 * @brief relay level to put on the wire (MAV_CMD_DO_SET_RELAY param2)
 * for a logical level - active_low aware.
 */
inline uint fcioRelayWire (const FCIO_SURFACE& surface, const bool on)
{
    return (on != surface.active_low) ? 1 : 0;
}


/**
 * @brief microsecond width on the wire (MAV_CMD_DO_SET_SERVO param2)
 * for an abstract width 0..1024, mapped onto [min_us, max_us].
 */
inline uint fcioServoUs (const FCIO_SURFACE& surface, const uint v)
{
    if (v >= FCIO_PWM_MAX) return surface.max_us;
    return surface.min_us
        + (surface.max_us - surface.min_us) * v / FCIO_PWM_MAX;
}


/**
 * @brief rc input level from a chanN_raw microsecond reading.
 */
inline uint fcioRcLevel (const FCIO_SURFACE& surface, const uint chan_us)
{
    return chan_us >= surface.threshold_us ? 1 : 0;
}


/**
 * @brief shrink a too-large fc_io advert in place (PF-02 pattern): the
 * per-resource actions go first (write/pulse stay - they are the base
 * surface), then "resources".
 * @return stages applied (0 = fits, 1 = actions dropped, 2 = +resources)
 */
inline uint fcioAdvertShrink (Json_de& advert, const size_t max_bytes)
{
    if (advert.dump().size() <= max_bytes) return 0;

    Json_de& actions = advert["actions"];
    if (actions.is_object())
    {
        for (auto it = actions.begin(); it != actions.end();)
        {
            if (it.key() == FCIO_CAP_ACTION_WRITE || it.key() == FCIO_CAP_ACTION_PULSE) ++it;
            else it = actions.erase(it);
        }
    }
    if (advert.dump().size() <= max_bytes) return 1;

    advert.erase("resources");
    return 2;
}


/**
 * @brief ns "fc_io" advert. The generic actions write {pin, value} and
 * pulse {pin, length_ms} address a resource by key ("pin" = the key);
 * one per-resource action fc_io.<key> is added per commandable surface
 * (claim:"action" - TASK-PF-01). "resources" + "event_patterns" make
 * the dynamic fc_io.<key>.<verb> surface machine-readable.
 */
inline Json_de fcioBuildAdvert (const std::vector<FCIO_SURFACE>& surfaces,
                                const std::string& ver,
                                std::vector<std::string>& warnings)
{
    de::comm::CCapAdvert advert;
    advert.reset(FCIO_CAP_NS, "droneengage_mavlink", ver);
    advert.desc("events: fc_io.<key>.went_on|went_off|changed {v,src}; commands: fc_io.<key>.on|off|toggle|pulse{ms}|set{v}");

    const de::comm::CCapParam pin_param = de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
        .desc("resource key (relay_0, servo_9, rc_7, or a configured name)");

    advert.action(FCIO_CAP_ACTION_WRITE, de::comm::CCapAction()
        .desc("set a relay (value 0/1) or a servo (value = width 0..1024)")
        .param(FCIO_CAP_PIN,   pin_param)
        .param(FCIO_CAP_VALUE, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .min(0).max(FCIO_PWM_MAX)));
    advert.action(FCIO_CAP_ACTION_PULSE, de::comm::CCapAction()
        .desc("assert a relay, wait length_ms, restore")
        .param(FCIO_CAP_PIN,       pin_param)
        .param(FCIO_CAP_LENGTH_MS, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .min(1).max(FCIO_PULSE_MS_MAX)));

    for (const FCIO_SURFACE& surface : surfaces)
    {
        advert.state(surface.key.c_str(), de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .desc(surface.kind == FCIO_SURFACE::SERVO_PWM
                  ? "servo set width 0..1024" : "level"));
    }

    // "event_patterns" mirrors the fcioPlanCommand / fcioEdgeEvents verb
    // tables - test_fc_io asserts they agree.
    const auto fact_pattern = []() {
        return de::comm::CCapEvent().kind(de::comm::CAP_KIND_FACT)
            .param(FCIO_CAP_V,   de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                .desc("level for relay/rc, width for servo"))
            .param(FCIO_CAP_SRC, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
                .desc("the change cause"));
    };
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_WENT_ON)).c_str(),  fact_pattern());
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_WENT_OFF)).c_str(), fact_pattern());
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_CHANGED)).c_str(),  fact_pattern().res({FCIO_CAP_RES_PWM}));
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_ON)).c_str(),       de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({FCIO_CAP_RES_OUT, FCIO_CAP_RES_PWM}));
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_OFF)).c_str(),      de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({FCIO_CAP_RES_OUT, FCIO_CAP_RES_PWM}));
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_TOGGLE)).c_str(),   de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({FCIO_CAP_RES_OUT}));
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_PULSE)).c_str(),    de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({FCIO_CAP_RES_OUT})
        .param(FCIO_CAP_MS, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional().min(1).max(FCIO_PULSE_MS_MAX)
            .desc("assert, wait, restore")));
    advert.eventPattern(("*." + std::string(FCIO_CAP_VERB_SET)).c_str(),      de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({FCIO_CAP_RES_PWM})
        .param(FCIO_CAP_V, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .min(0).max(FCIO_PWM_MAX)
            .desc("servo width, mapped onto min_us..max_us")));

    for (const FCIO_SURFACE& surface : surfaces)
    {
        if (!surface.events) continue;
        advert.resource(surface.key.c_str(), fcioResClass(surface.kind));
    }

    // one action per commandable surface; write/pulse keep the generic
    // actions, inputs get none
    for (const FCIO_SURFACE& surface : surfaces)
    {
        if (fcioReservedKey(surface.key)) continue;
        if (surface.kind != FCIO_SURFACE::RELAY_OUT && surface.kind != FCIO_SURFACE::SERVO_PWM)
            continue;

        if (surface.kind == FCIO_SURFACE::RELAY_OUT)
        {
            const std::string desc =
                "switch " + surface.label + " on/off, or pulse it";
            advert.action(surface.key.c_str(), de::comm::CCapAction()
                .desc(desc.c_str())
                .timeout_s(5)
                .claim(de::comm::CAP_CLAIM_ACTION)
                .param(FCIO_CAP_ON,       de::comm::CCapParam(de::comm::CAP_TYPE_BOOL)
                    .desc("logical level (active_low aware)"))
                .param(FCIO_CAP_PULSE_MS, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                    .optional().min(1).max(FCIO_PULSE_MS_MAX)
                    .desc("pulse instead: assert, wait, restore")));
        }
        else
        {
            const std::string desc =
                "set servo width of " + surface.label
                + " (0.." + std::to_string(FCIO_PWM_MAX)
                + ", mapped onto " + std::to_string(surface.min_us)
                + ".." + std::to_string(surface.max_us) + " us)";
            advert.action(surface.key.c_str(), de::comm::CCapAction()
                .desc(desc.c_str())
                .claim(de::comm::CAP_CLAIM_ACTION)
                .param(FCIO_CAP_PWM, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                    .min(0).max(FCIO_PWM_MAX)));
        }
    }

    Json_de out = advert.getJSON();
    fcioAdvertShrink(out, CAP_ADVERT_MAX_BYTES);
    return out;
}


}   // namespace fcio
}   // namespace fcb
}   // namespace de

#endif  // FC_IO_CAPS_H_
