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

    if (m_enabled)
    {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "payload provider: FC gripper instance "
                  << m_instance << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}


Json_de CGripperProvider::buildAdvert (const std::string& ver) const
{
    return gripperBuildAdvert(ver);
}


void CGripperProvider::onAdvertised ()
{
    CFCBFacade::getInstance().publishState("payload",
        {{"armed_pin", "fc_gripper_" + std::to_string(m_instance)}}, true);
}


Json_de CGripperProvider::onCapabilityInvoke (const std::string& act, std::string& err)
{
    if (act == "release") return release(err);

    err = "unknown action payload." + act;
    return Json_de::object();
}


void CGripperProvider::onAck (const int command, const int result)
{
    if (!m_enabled) return;
    m_ack.onAck(command, result);
}


/**
 * @brief DO_GRIPPER release, then wait up to 3 s for its COMMAND_ACK; ok only
 * on MAV_RESULT_ACCEPTED. Blocks the invoke worker thread, never the
 * receive thread.
 */
Json_de CGripperProvider::release (std::string& err)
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
    cmd.param1           = (float) m_instance;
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
    CFCBFacade::getInstance().fireEvent("payload", "released", {{"t", t}});
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "payload.release: FC gripper released"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return {{"released", true}, {"t", t}};
}
