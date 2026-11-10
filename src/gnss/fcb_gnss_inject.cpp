#include "fcb_gnss_inject.hpp"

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

void CGnssInjectManager::onFixMessage(const Json_de &cmd)
{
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

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_latest_fix = fix;
        m_have_fix = true;
        m_fixes_in++;
        m_source_tag = fix.source_tag.empty() ? "bus" : fix.source_tag;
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
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        fix = m_latest_fix;
        have_fix = m_have_fix;
    }

    if (!have_fix) {
        if (m_state != GNSS_INJECT_STATE::IDLE)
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
    if (!m_have_fix) return;

    const uint64_t source_age_ms =
        nowMonotonicMs() - m_latest_fix.received_mono_ms;
    if (source_age_ms > GNSS_SOURCE_RECENT_MS) return;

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
    Json_de message = Json_de::object();

    // 6549 wire fields (wiki/GNSS-Injection-Design.md):
    //   src/fix/ns/fc_gps/inj/err as designed; gid = GPS_INPUT gps_id,
    //   fin = fixes in, fout = GPS_INPUT frames out, age = last fix age ms
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        message["src"] = m_have_fix ? m_source_tag : "none";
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
    if (!m_error_text.empty()) message["err"] = m_error_text;

    CFCBFacade::getInstance().sendGnssInjectStatus(target_party_id, message);
}
