#include "fcb_gnss_inject.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <plog/Log.h>

#include <mavlink_command.h>
#include <mavlink_parameter_manager.h>
#include <mavlink_sdk.h>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_facade.hpp"
#include "fcb_gnss_serial.hpp"
#include "ntrip_client.hpp"

using namespace de::fcb::gnss;

namespace
{
uint64_t nowMonotonicMs()
{
    return get_time_usec_monotonic() / 1000ULL;
}

uint64_t nowUtcMs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count());
}
} // namespace

void CGnssInjectManager::init(const Json_de &json_config)
{
    // gnss_source: {type: none|bus|serial, port, baud}
    // only one source is ever active; a serial fix and a bus fix are
    // never mixed
    GNSS_SOURCE_TYPE source_type = GNSS_SOURCE_TYPE::NONE;
    std::string port;
    int baud = 38400;

    if (json_config.contains("gnss_source") &&
        json_config["gnss_source"].is_object())
    {
        const Json_de &gnss_source = json_config["gnss_source"];
        if (validateField(gnss_source, "type", Json_de::value_t::string))
        {
            std::string type = gnss_source["type"].get<std::string>();
            std::transform(type.begin(), type.end(), type.begin(),
                           ::tolower);
            if (type == "bus")
                source_type = GNSS_SOURCE_TYPE::BUS;
            else if (type == "serial")
                source_type = GNSS_SOURCE_TYPE::SERIAL;
        }
        if (validateField(gnss_source, "port", Json_de::value_t::string))
            port = gnss_source["port"].get<std::string>();
        if (validateField(gnss_source, "baud",
                          Json_de::value_t::number_unsigned) ||
            validateField(gnss_source, "baud",
                          Json_de::value_t::number_integer))
            baud = gnss_source["baud"].get<int>();
    }

    m_source_type = source_type;
    CGnssSerialSource &serial_source = CGnssSerialSource::getInstance();
    if ((source_type == GNSS_SOURCE_TYPE::SERIAL) && !port.empty())
        serial_source.start(port, baud);
    else
        serial_source.stop();

    if (source_type == GNSS_SOURCE_TYPE::NONE)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_have_fix = false;
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "GNSS source: "
              << _INFO_CONSOLE_TEXT
              << (source_type == GNSS_SOURCE_TYPE::BUS ? "bus"
                  : source_type == GNSS_SOURCE_TYPE::SERIAL
                      ? (std::string("serial ") + port)
                      : "none")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CGnssInjectManager::setSourceError(const std::string &error_text)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_source_error = error_text;
    }
    if (!error_text.empty()) setState(GNSS_INJECT_STATE::ERROR, error_text);
}

void CGnssInjectManager::onFixMessage(const Json_de &cmd)
{
    // never mix sources: a bus fix counts only when the bus is the
    // configured source
    if (m_source_type != GNSS_SOURCE_TYPE::BUS) return;

    GnssFix fix;
    if (!parseGnssFixJson(cmd, fix)) {
        std::cout << _INFO_CONSOLE_BOLD_TEXT << "GNSS inject: "
                  << _ERROR_CONSOLE_BOLD_TEXT_ << "bad 9103 fix dropped"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        PLOG(plog::warning) << "GNSS inject: 9103 fix dropped (missing "
                               "required field)";
        return;
    }

    fix.received_mono_ms = nowMonotonicMs();
    fix.received_utc_ms = nowUtcMs();
    onFix(fix);
}

void CGnssInjectManager::onFix(const GnssFix &fix)
{
    if (m_source_type == GNSS_SOURCE_TYPE::NONE) return;

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_latest_fix = fix;
        m_have_fix = true;
        m_fixes_in++;
        m_source_tag = fix.source_tag.empty()
                           ? (m_source_type == GNSS_SOURCE_TYPE::SERIAL
                                  ? "serial"
                                  : "bus")
                           : fix.source_tag;
    }
}

void CGnssInjectManager::refreshGpsParams()
{
    mavlinksdk::CMavlinkParameterManager &parameter_manager =
        mavlinksdk::CMavlinkParameterManager::getInstance();

    // ArduPilot 4.6 renamed GPS_TYPE/GPS_TYPE2 to GPS1_TYPE/GPS2_TYPE;
    // accept either name so pre-4.6 and 4.6+ firmware both work
    if (parameter_manager.isParameterExistsByName("GPS1_TYPE"))
        m_fc_gps1_type = static_cast<int>(
            parameter_manager.getParameterByName("GPS1_TYPE").param_value);
    else if (parameter_manager.isParameterExistsByName("GPS_TYPE"))
        m_fc_gps1_type = static_cast<int>(
            parameter_manager.getParameterByName("GPS_TYPE").param_value);

    if (parameter_manager.isParameterExistsByName("GPS2_TYPE"))
        m_fc_gps2_type = static_cast<int>(
            parameter_manager.getParameterByName("GPS2_TYPE").param_value);
    else if (parameter_manager.isParameterExistsByName("GPS_TYPE2"))
        m_fc_gps2_type = static_cast<int>(
            parameter_manager.getParameterByName("GPS_TYPE2").param_value);

    m_gps_id = resolveGpsInputId(m_fc_gps1_type, m_fc_gps2_type);
}

void CGnssInjectManager::onTick()
{
    GnssFix fix;
    bool have_fix;
    std::string source_error;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        fix = m_latest_fix;
        have_fix = m_have_fix;
        source_error = m_source_error;
    }

    if (!have_fix) {
        // a broken configured source (missing/busy serial port) keeps
        // the error state until the port opens and a fix arrives
        if (!source_error.empty())
            setState(GNSS_INJECT_STATE::ERROR, source_error);
        else if (m_state != GNSS_INJECT_STATE::IDLE)
            setState(GNSS_INJECT_STATE::IDLE);
        return;
    }

    const uint64_t fix_age_ms = nowMonotonicMs() - fix.received_mono_ms;
    m_last_fix_age_ms = fix_age_ms;

    refreshGpsParams();

    if (!isGnssFixFresh(fix_age_ms)) {
        setState(GNSS_INJECT_STATE::TIMEOUT);
        return;
    }

    // both slot types unread means the parameter list is not in yet:
    // not an FC fault, stay quiet until params arrive
    if ((m_fc_gps1_type < 0) && (m_fc_gps2_type < 0)) {
        if (m_state != GNSS_INJECT_STATE::IDLE)
            setState(GNSS_INJECT_STATE::IDLE);
        return;
    }

    if (m_gps_id < 0) {
        setState(GNSS_INJECT_STATE::ERROR, "fc gps type is not mav");
        return;
    }

    if (!mavlinksdk::CVehicle::getInstance().isFCBConnected()) return;

    mavlink_message_t mavlink_message;
    if (!buildGpsInputMessage(fix, fix_age_ms, nowUtcMs(), m_gps_id,
                              &mavlink_message))
        return;

    mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);
    m_frames_out++;
    setState(GNSS_INJECT_STATE::ACTIVE);
}

void CGnssInjectManager::onStatusTick()
{
    // an NTRIP transition is a status change in its own right: without it,
    // a unit with no recent fix would keep a stale ntrip= field in 6549
    // until the next source update (AN-0169 display path)
    CNtripClient &ntrip_client = CNtripClient::getInstance();
    const CNtripClient::State ntrip_state = ntrip_client.state();
    const std::string ntrip_error = ntrip_client.lastError();
    if ((ntrip_state != m_last_ntrip_state) || (ntrip_error != m_last_ntrip_error)) {
        m_last_ntrip_state = ntrip_state;
        m_last_ntrip_error = ntrip_error;
        sendStatus(std::string());
        return;
    }

    // a fix under ~3 s old counts as a recent source; a configured
    // serial source with a port error keeps reporting it at 1 Hz so
    // the state stays visible in 6549
    bool source_recent = false;
    std::string source_error;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_have_fix) {
            const uint64_t source_age_ms =
                nowMonotonicMs() - m_latest_fix.received_mono_ms;
            source_recent = source_age_ms <= GNSS_SOURCE_RECENT_MS;
        }
        source_error = m_source_error;
    }
    if (!source_recent && source_error.empty()) {
        // while the FC link is up, keep 6549 alive at 0.1 Hz: fc_gps answers
        // "is the FC set to receive injection?" and must stay fresh for the
        // display even when no GNSS source feeds (AN-0169)
        if (mavlinksdk::CVehicle::getInstance().isFCBConnected()
                && (nowMonotonicMs() - m_last_status_emit_ms
                        > GNSS_STATUS_HEARTBEAT_MS)) {
            sendStatus(std::string());
        }
        return;
    }

    sendStatus(std::string());
}

const char *CGnssInjectManager::stateName(const GNSS_INJECT_STATE state)
{
    switch (state) {
    case GNSS_INJECT_STATE::ACTIVE:
        return "active";
    case GNSS_INJECT_STATE::TIMEOUT:
        return "timeout";
    case GNSS_INJECT_STATE::ERROR:
        return "error";
    case GNSS_INJECT_STATE::IDLE:
    default:
        return "idle";
    }
}

void CGnssInjectManager::setState(const GNSS_INJECT_STATE state,
                                  const std::string &error_text)
{
    if ((state == m_state) && (error_text == m_error_text)) return;

    m_state = state;
    m_error_text = error_text;

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "GNSS inject: "
              << _INFO_CONSOLE_TEXT << stateName(state)
              << (error_text.empty() ? "" : " (" + error_text + ")")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::info) << "GNSS inject state: " << stateName(state)
                     << (error_text.empty() ? "" : " " + error_text);

    sendStatus(std::string());
}

void CGnssInjectManager::sendStatus(const std::string &target_party_id)
{
    m_last_status_emit_ms = nowMonotonicMs();

    Json_de message = Json_de::object();

    // 6549 wire fields (wiki/GNSS-Injection-Design.md):
    //   src/fix/ns/fc_gps/inj/err as designed; gid = GPS_INPUT gps_id,
    //   fin = fixes in, fout = GPS_INPUT frames out, age = last fix age ms
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        message["src"] =
            m_have_fix ? m_source_tag
                       : (m_source_type == GNSS_SOURCE_TYPE::SERIAL
                              ? "serial"
                              : m_source_type == GNSS_SOURCE_TYPE::BUS
                                    ? "bus"
                                    : "none");
        message["fix"] = m_have_fix ? m_latest_fix.fix_type : 0;
        if (m_have_fix) message["ns"] = m_latest_fix.satellites_visible;
    }

    // the type of the slot GPS_INPUT addresses; the primary when none
    if (m_gps_id == 1)
        message["fc_gps"] = m_fc_gps2_type;
    else if (m_fc_gps1_type >= 0)
        message["fc_gps"] = m_fc_gps1_type;
    else if (m_fc_gps2_type >= 0)
        message["fc_gps"] = m_fc_gps2_type;

    if (m_gps_id >= 0) message["gid"] = m_gps_id;
    message["inj"] = stateName(m_state);
    message["fin"] = m_fixes_in;
    message["fout"] = m_frames_out;
    message["age"] = m_last_fix_age_ms;
    // a source's own error (missing/busy serial port) wins over the
    // injection state text - both land in "err"
    std::string error_text;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        error_text =
            !m_source_error.empty() ? m_source_error : m_error_text;
    }
    if (!error_text.empty()) message["err"] = error_text;

    // MV-0026: the NTRIP chain rides the same 6549 status
    CNtripClient &ntrip_client = CNtripClient::getInstance();
    const CNtripClient::State ntrip_state = ntrip_client.state();
    message["ntrip"] = CNtripClient::stateName(ntrip_state);
    const std::string ntrip_error = ntrip_client.lastError();
    if (!ntrip_error.empty()) message["ntrip_err"] = ntrip_error;
    if (ntrip_state != CNtripClient::State::OFF)
        message["ntrip_bps"] = ntrip_client.bytesPerSecond();

    CFCBFacade::getInstance().sendGnssInjectStatus(target_party_id, message);
}
