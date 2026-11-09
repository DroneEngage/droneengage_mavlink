#include <chrono>
#include <iostream>

#include <mavlink_command.h>
#include <vehicle.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_facade.hpp"
#include "fcb_gripper.hpp"
#include "gripper_advert.hpp"

using namespace de::fcb::payload;

/// wait for the gripper COMMAND_ACK
static constexpr std::chrono::milliseconds GRIPPER_ACK_TIMEOUT {3000};


void CGripperProvider::init (const Json_de& config)
{
    m_enabled = config.is_object()
        && config.contains("payload_provider")
        && config["payload_provider"].is_string()
        && config["payload_provider"].get<std::string>() == "fc_gripper";

    if (config.is_object() && config.contains("gripper_instance")
        && config["gripper_instance"].is_number_integer())
    {
        m_instance = config["gripper_instance"].get<int>();
    }

    // TASK-EV-PAY: "payload_bays" names the grippers (one MAV_CMD_DO_GRIPPER
    // instance each); absent -> the single "main" bay on gripper_instance
    std::vector<std::string> warnings;
    m_bays = gripperParseBays(config, m_instance, warnings);
    for (const std::string& warning : warnings)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "payload_bays: " << warning
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (m_enabled)
    {
        std::string list;
        for (const PAYLOAD_BAY& bay : m_bays)
        {
            if (!list.empty()) list += ", ";
            list += bay.key + "=gripper" + std::to_string(bay.instance);
        }
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "payload provider: FC gripper ("
                  << list << ")" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}


Json_de CGripperProvider::buildAdvert (const std::string& ver) const
{
    return gripperBuildAdvert(ver, m_bays);
}


void CGripperProvider::onAdvertised ()
{
    // armed_pin stays the first bay's pin (frozen state key)
    CFCBFacade::getInstance().publishState(PAYLOAD_CAP_NS,
        {{PAYLOAD_CAP_ARMED_PIN, "fc_gripper_" + std::to_string(m_bays.front().instance)}}, true);
}


Json_de CGripperProvider::onCapabilityInvoke (const std::string& act, const Json_de& params,
                                              std::string& err)
{
    if (act == PAYLOAD_CAP_ACTION_RELEASE)
    {
        std::string key;
        if (params.contains(PAYLOAD_CAP_BAY))
        {
            if (!params[PAYLOAD_CAP_BAY].is_string())
            {
                err = "payload.release 'bay' must be a string";
                return Json_de::object();
            }
            key = params[PAYLOAD_CAP_BAY].get<std::string>();
        }
        const int i = key.empty() ? 0 : gripperBayIndex(m_bays, key);
        if (i < 0)
        {
            err = "unknown bay '" + key + "'";
            return Json_de::object();
        }
        return release(m_bays[i], err);
    }

    const int i = gripperBayIndex(m_bays, act);
    if (i >= 0) return release(m_bays[i], err);

    err = "unknown action payload." + act;
    return Json_de::object();
}


void CGripperProvider::onAck (const int command, const int result)
{
    if (!m_enabled) return;
    m_ack.onAck(command, result);
}


/**
 * @brief DO_GRIPPER release of one bay, then wait up to 3 s for its
 * COMMAND_ACK; ok only on MAV_RESULT_ACCEPTED. Blocks the invoke worker
 * thread, never the receive thread. A successful release fires both
 * payload.released {t,bay} and payload.<bay>.released {t,src:"invoke"}.
 */
Json_de CGripperProvider::release (const PAYLOAD_BAY& bay, std::string& err)
{
    mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    if (!vehicle.isFCBConnected())
    {
        err = "flight controller not connected";
        return Json_de::object();
    }

    bool expected = false;
    if (!m_busy.compare_exchange_strong(expected, true))
    {
        err = "release already in progress";
        return Json_de::object();
    }

    mavlink_command_long_t cmd = {};
    cmd.target_system    = vehicle.getSysId();
    cmd.target_component = vehicle.getCompId();
    cmd.command          = MAV_CMD_DO_GRIPPER;
    cmd.param1           = (float) bay.instance;
    cmd.param2           = (float) GRIPPER_ACTION_RELEASE;   // GRIPPER_ACTIONS: 0 release

    mavlink_message_t mavlink_message;
    mavlink_msg_command_long_encode((uint8_t) vehicle.getSysId(), (uint8_t) MAV_COMP_ID_ONBOARD_COMPUTER,
                                    &mavlink_message, &cmd);

    m_ack.arm(MAV_CMD_DO_GRIPPER);
    mavlinksdk::CMavlinkCommand::getInstance().sendNative(mavlink_message);
    const int result = m_ack.wait(GRIPPER_ACK_TIMEOUT);

    m_busy = false;

    if (result == CAckWaiter::ACK_TIMEOUT)
    {
        err = "no COMMAND_ACK for DO_GRIPPER within 3 s";
        return Json_de::object();
    }
    if (result != MAV_RESULT_ACCEPTED)
    {
        err = "FC rejected DO_GRIPPER (MAV_RESULT " + std::to_string(result)
            + ") - check GRIP_ENABLE / GRIP_TYPE";
        return Json_de::object();
    }

    const double t = get_time_usec() / 1000000.0;
    CFCBFacade& facade = CFCBFacade::getInstance();
    facade.fireEvent(PAYLOAD_CAP_NS, PAYLOAD_CAP_EVENT_RELEASED,
                     {{PAYLOAD_CAP_T, t}, {PAYLOAD_CAP_BAY, bay.key}});
    facade.fireEvent(PAYLOAD_CAP_NS, bay.key + "." + PAYLOAD_CAP_EVENT_RELEASED,
                     {{PAYLOAD_CAP_T, t}, {PAYLOAD_CAP_SRC, "invoke"}});
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "payload.release: FC gripper '"
              << bay.key << "' released" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return {{PAYLOAD_CAP_EVENT_RELEASED, true}, {PAYLOAD_CAP_T, t}, {PAYLOAD_CAP_BAY, bay.key}};
}
