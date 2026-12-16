/**
 * @file fcb_fc_io.cpp
 * @brief B9 (MV-0020): "fc_io" provider - see fcb_fc_io.hpp.
 */

#include "fcb_fc_io.hpp"

#include <chrono>
#include <thread>

#include "../de_common/de_platform/de_clock.hpp"

#include <all/mavlink.h>
#include <mavlink_sdk.h>
#include <mavlink_command.h>

namespace de
{
namespace fcb
{
namespace fcio
{

void CFCIOProvider::init (const Json_de& config,
                          SendCommandHook send_command,
                          FireEventHook fire_event)
{
    if (!config.is_object() || !config.contains("fc_io_pins")
        || !config["fc_io_pins"].is_array()
        || config["fc_io_pins"].empty())
    {
        m_enabled = false;
        return;
    }

    m_surfaces = fcioBuildSurfaces(config["fc_io_pins"], m_warnings);
    m_state.clear();
    m_state.resize(m_surfaces.size());
    m_send_command = std::move(send_command);
    m_fire_event   = std::move(fire_event);
    m_enabled      = true;
}


Json_de CFCIOProvider::buildAdvert (const std::string& version)
{
    m_version = version;
    return fcioBuildAdvert(m_surfaces, version, m_warnings);
}


int CFCIOProvider::surfaceIndex (const std::string& key) const
{
    for (size_t i = 0; i < m_surfaces.size(); ++i)
    {
        if (m_surfaces[i].key == key) return (int) i;
    }
    return -1;
}


/**
 * @brief apply one planned op with a cause. The choke point: relay and
 * servo writes go to the FC here, the live level updates here and the
 * edge facts emit here - the ordering every fact depends on.
 */
bool CFCIOProvider::applyOp (const int surface_idx, const FCIO_WRITE_OP& op,
                             const ENUM_FCIO_CAUSE cause, std::string& err)
{
    FCIO_SURFACE surface;
    FCIO_CHANGE change;
    bool is_pulse = false;

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        surface = m_surfaces[surface_idx];

        if (op.op == FCIO_WRITE_OP::PULSE)
        {
            // GF-04: a second pulse while one runs is rejected
            if (m_state[surface_idx].pulse_running)
            {
                err = "pulse already in progress";
                return false;
            }
            is_pulse = true;
        }

        const uint new_v =
            (op.op == FCIO_WRITE_OP::WRITE_LEVEL) ? op.value
          : (op.op == FCIO_WRITE_OP::WRITE_PWM)   ? op.value
          : fcioRelayWire(surface, true);          // PULSE asserts the on-level

        change = {m_state[surface_idx].v, new_v, cause};
        m_state[surface_idx].v = new_v;
        m_state[surface_idx].generation++;
        if (is_pulse) m_state[surface_idx].pulse_running = true;
    }

    sendWrite(surface, is_pulse
        ? FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_LEVEL,
                        fcioRelayWire(surface, true), 0}
        : op);
    fireFacts(surface, fcioEdgeEvents(surface, change));

    if (is_pulse)
    {
        uint64_t gen;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            gen = m_state[surface_idx].generation;
        }
        m_pulse_workers++;
        std::thread(&CFCIOProvider::pulseWorker, this,
                    surface_idx, gen, op.pulse_ms).detach();
    }

    return true;
}


void CFCIOProvider::sendWrite (const FCIO_SURFACE& surface, const FCIO_WRITE_OP& op)
{
    if (!m_send_command) return;

    mavlink_command_long_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    // target_system/component filled by the hook (it knows the vehicle);
    // param1 is the relay/servo index, param2 the level/width.
    if (surface.kind == FCIO_SURFACE::RELAY_OUT)
    {
        cmd.command = MAV_CMD_DO_SET_RELAY;
        cmd.param1  = (float) surface.index;
        cmd.param2  = (float) op.value;           // 0 off / 1 on (wire level)
    }
    else
    {
        cmd.command = MAV_CMD_DO_SET_SERVO;
        cmd.param1  = (float) surface.index;      // servo channel
        cmd.param2  = (float) fcioServoUs(surface, op.value);
    }
    m_send_command(cmd);
}


void CFCIOProvider::fireFacts (const FCIO_SURFACE& surface,
                               const std::vector<std::pair<std::string, Json_de>>& facts)
{
    if (!m_fire_event || !surface.events) return;
    for (const auto& fact : facts)
    {
        m_fire_event(FCIO_CAP_NS, surface.key + "." + fact.first, fact.second);
    }
}


void CFCIOProvider::pulseWorker (const int surface_idx, const uint64_t gen_at_assert,
                                 const uint pulse_ms)
{
    de::clock::sleepSimUsec(static_cast<uint64_t>(pulse_ms) * 1000); // pulse duration rides the sim clock

    FCIO_SURFACE surface;
    FCIO_CHANGE change;
    bool restore = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        surface = m_surfaces[surface_idx];
        m_state[surface_idx].pulse_running = false;

        if (fcioPulseShouldRestore(gen_at_assert, m_state[surface_idx].generation))
        {
            restore = true;
            const uint new_v = fcioRelayWire(surface, false);
            change = {m_state[surface_idx].v, new_v, CAUSE_PULSE};
            m_state[surface_idx].v = new_v;
        }
    }

    if (restore)
    {
        sendWrite(surface, FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_LEVEL,
                                         fcioRelayWire(surface, false), 0});
        fireFacts(surface, fcioEdgeEvents(surface, change));
    }

    m_pulse_workers--;
}


Json_de CFCIOProvider::onCapabilityInvoke (const std::string& action,
                                         const Json_de& params, std::string& err)
{
    if (!m_enabled)
    {
        err = "fc_io not configured";
        return Json_de::object();
    }

    // generic actions: write {pin, value} / pulse {pin, length_ms}
    if (action == FCIO_CAP_ACTION_WRITE || action == FCIO_CAP_ACTION_PULSE)
    {
        if (!params.is_object() || !params.contains(FCIO_CAP_PIN)
            || !params[FCIO_CAP_PIN].is_string())
        {
            err = action + " needs a string 'pin' (resource key)";
            return Json_de::object();
        }
        const int idx = surfaceIndex(params[FCIO_CAP_PIN].get<std::string>());
        if (idx < 0)
        {
            err = "unknown resource '" + params[FCIO_CAP_PIN].get<std::string>() + "'";
            return Json_de::object();
        }
        const FCIO_SURFACE& surface = m_surfaces[idx];

        FCIO_WRITE_OP op;
        if (action == FCIO_CAP_ACTION_WRITE)
        {
            if (!params.contains(FCIO_CAP_VALUE) || !params[FCIO_CAP_VALUE].is_number_integer())
            {
                err = "write needs an int 'value'";
                return Json_de::object();
            }
            const int value = params[FCIO_CAP_VALUE].get<int>();
            if (surface.kind == FCIO_SURFACE::RELAY_OUT)
            {
                if (value < 0 || value > 1)
                {
                    err = "relay write value must be 0/1";
                    return Json_de::object();
                }
                op = FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_LEVEL,
                                   fcioRelayWire(surface, value != 0), 0};
            }
            else if (surface.kind == FCIO_SURFACE::SERVO_PWM)
            {
                if (value < 0 || value > (int) FCIO_PWM_MAX)
                {
                    err = "servo write value must be 0.." + std::to_string(FCIO_PWM_MAX);
                    return Json_de::object();
                }
                op = FCIO_WRITE_OP{FCIO_WRITE_OP::WRITE_PWM, (uint) value, 0};
            }
            else
            {
                err = "input resource takes no writes";
                return Json_de::object();
            }
        }
        else
        {
            if (surface.kind != FCIO_SURFACE::RELAY_OUT)
            {
                err = "pulse applies to relay resources";
                return Json_de::object();
            }
            if (!params.contains(FCIO_CAP_LENGTH_MS) || !params[FCIO_CAP_LENGTH_MS].is_number_integer()
                || params[FCIO_CAP_LENGTH_MS].get<int>() < 1
                || params[FCIO_CAP_LENGTH_MS].get<int>() > (int) FCIO_PULSE_MS_MAX)
            {
                err = "pulse needs length_ms 1.." + std::to_string(FCIO_PULSE_MS_MAX);
                return Json_de::object();
            }
            op = FCIO_WRITE_OP{FCIO_WRITE_OP::PULSE, 0,
                               params[FCIO_CAP_LENGTH_MS].get<uint>()};
        }

        if (!applyOp(idx, op, CAUSE_INVOKE, err)) return Json_de::object();
        return Json_de::object();
    }

    // per-resource action "<key>": relay {on, pulse_ms?} / servo {pwm}
    const int idx = surfaceIndex(action);
    if (idx < 0)
    {
        err = "unknown fc_io action '" + action + "'";
        return Json_de::object();
    }
    const FCIO_SURFACE& surface = m_surfaces[idx];

    if (surface.kind == FCIO_SURFACE::RELAY_OUT)
    {
        if (params.is_object() && params.contains(FCIO_CAP_PULSE_MS))
        {
            if (!params[FCIO_CAP_PULSE_MS].is_number_integer()
                || params[FCIO_CAP_PULSE_MS].get<int>() < 1
                || params[FCIO_CAP_PULSE_MS].get<int>() > (int) FCIO_PULSE_MS_MAX)
            {
                err = "pulse_ms must be 1.." + std::to_string(FCIO_PULSE_MS_MAX);
                return Json_de::object();
            }
            const FCIO_WRITE_OP op{FCIO_WRITE_OP::PULSE, 0,
                                   params[FCIO_CAP_PULSE_MS].get<uint>()};
            if (!applyOp(idx, op, CAUSE_INVOKE, err)) return Json_de::object();
            return Json_de::object();
        }
        if (!params.is_object() || !params.contains(FCIO_CAP_ON)
            || !params[FCIO_CAP_ON].is_boolean())
        {
            err = action + " needs a bool 'on'";
            return Json_de::object();
        }
        const FCIO_WRITE_OP op{FCIO_WRITE_OP::WRITE_LEVEL,
                               fcioRelayWire(surface, params[FCIO_CAP_ON].get<bool>()), 0};
        if (!applyOp(idx, op, CAUSE_INVOKE, err)) return Json_de::object();
        return Json_de::object();
    }

    if (surface.kind == FCIO_SURFACE::SERVO_PWM)
    {
        if (!params.is_object() || !params.contains(FCIO_CAP_PWM)
            || !params[FCIO_CAP_PWM].is_number_integer()
            || params[FCIO_CAP_PWM].get<int>() < 0
            || params[FCIO_CAP_PWM].get<int>() > (int) FCIO_PWM_MAX)
        {
            err = action + " needs an int 'pwm' 0.." + std::to_string(FCIO_PWM_MAX);
            return Json_de::object();
        }
        const FCIO_WRITE_OP op{FCIO_WRITE_OP::WRITE_PWM,
                               params[FCIO_CAP_PWM].get<uint>(), 0};
        if (!applyOp(idx, op, CAUSE_INVOKE, err)) return Json_de::object();
        return Json_de::object();
    }

    err = "input resource takes no actions";
    return Json_de::object();
}


bool CFCIOProvider::onEvent (const std::string& d, const Json_de& payload,
                             const std::string& nonce)
{
    std::string key, verb;
    if (!fcioParseEventName(d, key, verb)) return false;
    if (!m_enabled) return true;

    const int idx = surfaceIndex(key);
    if (idx < 0) return true;   // ours but unknown - swallow, no error channel

    const FCIO_SURFACE& surface = m_surfaces[idx];
    if (!surface.events) return true;   // the "events:false" gate swallows commands

    // GF-06: command dedupe on d|n
    if (!nonce.empty())
    {
        const std::string ring_key = fcioDedupeKey(d, nonce);
        if (m_seen_commands.seen(ring_key)) return true;
        m_seen_commands.add(ring_key);
    }

    std::string why;
    const auto op = fcioPlanCommand(surface,
        [&]{
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_state[idx].v;
        }(),
        verb, payload.is_object() ? payload : Json_de::object(), why);
    if (!op.has_value()) return true;

    std::string err;
    applyOp(idx, op.value(), CAUSE_EVENT, err);
    return true;
}


void CFCIOProvider::onRcChannelUs (const uint index, const uint chan_us,
                                 const uint64_t now_ms)
{
    if (!m_enabled) return;

    FCIO_SURFACE surface;
    FCIO_CHANGE change;
    ENUM_DEBOUNCE_RESULT result;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        // the rc surface keyed on this channel index, if any
        int idx = -1;
        for (size_t i = 0; i < m_surfaces.size(); ++i)
        {
            if (m_surfaces[i].kind == FCIO_SURFACE::RC_IN
                && m_surfaces[i].index == index)
            {
                idx = (int) i;
                break;
            }
        }
        if (idx < 0) return;

        surface = m_surfaces[idx];
        result = fcioDebounce(m_state[idx].debounce,
                              (int) fcioRcLevel(surface, chan_us),
                              now_ms, surface.debounce_ms);
        if (result != DEBOUNCE_EDGE) return;
        change = {m_state[idx].v,
                  (uint) m_state[idx].debounce.stable, CAUSE_INPUT};
        m_state[idx].v = change.new_v;
    }

    fireFacts(surface, fcioEdgeEvents(surface, change));
}


void CFCIOProvider::onMavlinkMessage (const mavlink_message_t& message)
{
    if (!m_enabled || message.msgid != MAVLINK_MSG_ID_RC_CHANNELS) return;

    mavlink_rc_channels_t rc;
    mavlink_msg_rc_channels_decode(&message, &rc);

    // the RC debounce compare below uses this stamp - it rides the sim clock
    const uint64_t now_ms = de::clock::simNowUsec() / 1000;
    const uint16_t channels[] = {
        rc.chan1_raw,  rc.chan2_raw,  rc.chan3_raw,  rc.chan4_raw,
        rc.chan5_raw,  rc.chan6_raw,  rc.chan7_raw,  rc.chan8_raw,
        rc.chan9_raw,  rc.chan10_raw, rc.chan11_raw, rc.chan12_raw,
        rc.chan13_raw, rc.chan14_raw, rc.chan15_raw, rc.chan16_raw,
        rc.chan17_raw, rc.chan18_raw};

    for (uint i = 0; i < 18; ++i)
    {
        if (channels[i] != 0 && channels[i] != UINT16_MAX)
        {
            // index is the MAVLink channel number (chan1_raw -> 1)
            onRcChannelUs(i + 1, channels[i], now_ms);
        }
    }
}


void CFCIOProvider::shutdown()
{
    // pulse workers are detached and bounded (pulse_ms <= 4000);
    // wait briefly so an in-flight restore still lands.
    for (int i = 0; i < 50 && m_pulse_workers.load() > 0; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // wall-clock: shutdown drain, not sim timing
    }
}


}   // namespace fcio
}   // namespace fcb
}   // namespace de
