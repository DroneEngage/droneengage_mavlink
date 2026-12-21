#ifndef BETAFLIGHT_CAPABILITIES_H_
#define BETAFLIGHT_CAPABILITIES_H_

#include <cstdint>
#include <cmath>

#include <all/mavlink.h>

#include "../defines.hpp"

namespace de
{
namespace fcb
{
namespace betaflight
{

constexpr uint8_t AUTOPILOT_BETAFLIGHT_ID = 22;

constexpr uint32_t BETAFLIGHT_MODE_ACRO = 0;
constexpr uint32_t BETAFLIGHT_MODE_ANGLE = 1;
constexpr uint32_t BETAFLIGHT_MODE_HORIZON = 2;
constexpr uint32_t BETAFLIGHT_MODE_ALT_HOLD = 3;
constexpr uint32_t BETAFLIGHT_MODE_POS_HOLD = 4;
constexpr uint32_t BETAFLIGHT_MODE_AUTOPILOT = 5;
constexpr uint32_t BETAFLIGHT_MODE_RTL = 6;
constexpr uint32_t BETAFLIGHT_MODE_FAILSAFE = 7;

constexpr uint64_t MODE_COMMAND_TIMEOUT_US = 2000000ULL;

enum class ModuleFlightControllerFamily
{
    ARDUPILOT_PX4,
    BETAFLIGHT
};

enum class BetaflightIdentity
{
    BETAFLIGHT,
    GENERIC,
    INCOMPATIBLE,
    UNKNOWN
};

enum class ControlAuthorization
{
    LEGACY_ALLOWED,
    BETAFLIGHT_ALLOWED,
    AMBIGUOUS_IDENTITY,
    INCOMPATIBLE_CONTROLLER
};

enum class CommandCapability
{
    ARM,
    DISARM,
    SET_MODE,
    RETURN_TO_LAUNCH,
    SET_HOME,
    REBOOT,
    SET_MESSAGE_INTERVAL,
    MISSION_TRANSFER,
    GUIDED_POINT,
    ALTITUDE_CHANGE,
    YAW,
    NAVIGATION_SPEED,
    SERVO,
    REMOTE_CONTROL,
    DE_PILOT,
    SWARM_CONTROL,
    TRACKING_CONTROL,
    PRECISION_LANDING,
    GEOFENCE_CONTROL
};

inline BetaflightIdentity classifyBetaflightIdentity(const int autopilot)
{
    if (autopilot == AUTOPILOT_BETAFLIGHT_ID) return BetaflightIdentity::BETAFLIGHT;
    if (autopilot == MAV_AUTOPILOT::MAV_AUTOPILOT_GENERIC) return BetaflightIdentity::GENERIC;
    if ((autopilot > MAV_AUTOPILOT::MAV_AUTOPILOT_GENERIC) &&
        (autopilot < MAV_AUTOPILOT::MAV_AUTOPILOT_ENUM_END))
    {
        return BetaflightIdentity::INCOMPATIBLE;
    }
    return BetaflightIdentity::UNKNOWN;
}

inline ControlAuthorization authorizeControl(
    const ModuleFlightControllerFamily module_family,
    const int autopilot,
    const bool identity_known)
{
    if (module_family == ModuleFlightControllerFamily::BETAFLIGHT)
    {
        if (!identity_known) return ControlAuthorization::AMBIGUOUS_IDENTITY;

        switch (classifyBetaflightIdentity(autopilot))
        {
            case BetaflightIdentity::BETAFLIGHT:
                return ControlAuthorization::BETAFLIGHT_ALLOWED;
            case BetaflightIdentity::INCOMPATIBLE:
                return ControlAuthorization::INCOMPATIBLE_CONTROLLER;
            case BetaflightIdentity::GENERIC:
            case BetaflightIdentity::UNKNOWN:
                return ControlAuthorization::AMBIGUOUS_IDENTITY;
        }
    }

    if (!identity_known)
    {
        return ControlAuthorization::AMBIGUOUS_IDENTITY;
    }

    if ((autopilot == MAV_AUTOPILOT::MAV_AUTOPILOT_GENERIC) ||
        (autopilot == MAV_AUTOPILOT::MAV_AUTOPILOT_ARDUPILOTMEGA) ||
        (autopilot == MAV_AUTOPILOT::MAV_AUTOPILOT_PX4))
    {
        return ControlAuthorization::LEGACY_ALLOWED;
    }

    if (autopilot == AUTOPILOT_BETAFLIGHT_ID)
    {
        return ControlAuthorization::INCOMPATIBLE_CONTROLLER;
    }

    if (classifyBetaflightIdentity(autopilot) == BetaflightIdentity::UNKNOWN)
    {
        return ControlAuthorization::AMBIGUOUS_IDENTITY;
    }

    return ControlAuthorization::INCOMPATIBLE_CONTROLLER;
}

inline bool missionControlAllowed(
    const ModuleFlightControllerFamily module_family,
    const int autopilot,
    const bool identity_known)
{
    if (module_family == ModuleFlightControllerFamily::BETAFLIGHT) return false;
    if (!identity_known) return false;

    return (autopilot == MAV_AUTOPILOT::MAV_AUTOPILOT_GENERIC)
        || (autopilot == MAV_AUTOPILOT::MAV_AUTOPILOT_ARDUPILOTMEGA);
}

inline bool betaflightCommandSupported(const CommandCapability capability)
{
    switch (capability)
    {
        case CommandCapability::DISARM:
        case CommandCapability::SET_MODE:
        case CommandCapability::RETURN_TO_LAUNCH:
        case CommandCapability::SET_HOME:
        case CommandCapability::REBOOT:
        case CommandCapability::SET_MESSAGE_INTERVAL:
        case CommandCapability::REMOTE_CONTROL:
            return true;

        case CommandCapability::ARM:
        case CommandCapability::MISSION_TRANSFER:
        case CommandCapability::GUIDED_POINT:
        case CommandCapability::ALTITUDE_CHANGE:
        case CommandCapability::YAW:
        case CommandCapability::NAVIGATION_SPEED:
        case CommandCapability::SERVO:
        case CommandCapability::DE_PILOT:
        case CommandCapability::SWARM_CONTROL:
        case CommandCapability::TRACKING_CONTROL:
        case CommandCapability::PRECISION_LANDING:
        case CommandCapability::GEOFENCE_CONTROL:
            return false;
    }

    return false;
}

inline const char *commandCapabilityName(const CommandCapability capability)
{
    switch (capability)
    {
        case CommandCapability::ARM: return "arm";
        case CommandCapability::DISARM: return "disarm";
        case CommandCapability::SET_MODE: return "set mode";
        case CommandCapability::RETURN_TO_LAUNCH: return "return to launch";
        case CommandCapability::SET_HOME: return "set home";
        case CommandCapability::REBOOT: return "reboot";
        case CommandCapability::SET_MESSAGE_INTERVAL: return "set message interval";
        case CommandCapability::MISSION_TRANSFER: return "mission transfer";
        case CommandCapability::GUIDED_POINT: return "guided point";
        case CommandCapability::ALTITUDE_CHANGE: return "altitude change";
        case CommandCapability::YAW: return "yaw";
        case CommandCapability::NAVIGATION_SPEED: return "navigation speed";
        case CommandCapability::SERVO: return "servo";
        case CommandCapability::REMOTE_CONTROL: return "remote control";
        case CommandCapability::DE_PILOT: return "DroneEngage Pilot";
        case CommandCapability::SWARM_CONTROL: return "swarm control";
        case CommandCapability::TRACKING_CONTROL: return "tracking control";
        case CommandCapability::PRECISION_LANDING: return "precision landing";
        case CommandCapability::GEOFENCE_CONTROL: return "geofence control";
    }

    return "unknown command";
}

inline bool betaflightMavlinkMissionMessage(const uint32_t message_id)
{
    switch (message_id)
    {
        case MAVLINK_MSG_ID_MISSION_REQUEST_PARTIAL_LIST:
        case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST:
        case MAVLINK_MSG_ID_MISSION_ITEM:
        case MAVLINK_MSG_ID_MISSION_REQUEST:
        case MAVLINK_MSG_ID_MISSION_SET_CURRENT:
        case MAVLINK_MSG_ID_MISSION_CURRENT:
        case MAVLINK_MSG_ID_MISSION_REQUEST_LIST:
        case MAVLINK_MSG_ID_MISSION_COUNT:
        case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
        case MAVLINK_MSG_ID_MISSION_ITEM_REACHED:
        case MAVLINK_MSG_ID_MISSION_ACK:
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        case MAVLINK_MSG_ID_MISSION_ITEM_INT:
            return true;
        default:
            return false;
    }
}

inline bool mavlinkCommandParamToUint32(
    const float value,
    const uint32_t maximum,
    uint32_t& result)
{
    if (!std::isfinite(value) ||
        (value < 0.0f) ||
        (value > static_cast<float>(maximum)))
    {
        return false;
    }

    result = static_cast<uint32_t>(value);
    return value == static_cast<float>(result);
}

inline bool betaflightMavlinkCommandSupported(
    const uint16_t mavlink_command,
    const float param1,
    const float param2)
{
    switch (mavlink_command)
    {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            return param1 == 0.0f;
        case MAV_CMD_DO_SET_MODE:
        {
            uint32_t base_mode = 0;
            uint32_t betaflight_mode = 0;
            if (!mavlinkCommandParamToUint32(param1, 0xFF, base_mode) ||
                !mavlinkCommandParamToUint32(param2, BETAFLIGHT_MODE_FAILSAFE, betaflight_mode))
            {
                return false;
            }

            return ((base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) != 0)
                && (betaflight_mode != BETAFLIGHT_MODE_FAILSAFE);
        }
        case MAV_CMD_NAV_RETURN_TO_LAUNCH:
            return true;
        case MAV_CMD_DO_SET_HOME:
        {
            uint32_t use_current = 0;
            return mavlinkCommandParamToUint32(param1, 1, use_current);
        }
        case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
            return (param1 == 0.0f) || (param1 == 1.0f) || (param1 == 3.0f);
        case MAV_CMD_SET_MESSAGE_INTERVAL:
            return true;
        default:
            return false;
    }
}

inline ANDRUAV_UNIT_MODE andruavModeFromBetaflightMode(const uint32_t betaflight_mode)
{
    switch (betaflight_mode)
    {
        case BETAFLIGHT_MODE_ACRO:
            return VEHICLE_MODE_ACRO;
        case BETAFLIGHT_MODE_ANGLE:
            return VEHICLE_MODE_STABILIZE;
        case BETAFLIGHT_MODE_ALT_HOLD:
            return VEHICLE_MODE_ALT_HOLD;
        case BETAFLIGHT_MODE_POS_HOLD:
            return VEHICLE_MODE_POS_HOLD;
        case BETAFLIGHT_MODE_AUTOPILOT:
            return VEHICLE_MODE_AUTO;
        case BETAFLIGHT_MODE_RTL:
            return VEHICLE_MODE_RTL;
        case BETAFLIGHT_MODE_HORIZON:
        case BETAFLIGHT_MODE_FAILSAFE:
        default:
            return VEHICLE_MODE_UNKNOWN;
    }
}

inline bool betaflightModeFromAndruavMode(const int andruav_mode, uint32_t& betaflight_mode)
{
    switch (andruav_mode)
    {
        case VEHICLE_MODE_ACRO:
            betaflight_mode = BETAFLIGHT_MODE_ACRO;
            return true;
        case VEHICLE_MODE_STABILIZE:
            betaflight_mode = BETAFLIGHT_MODE_ANGLE;
            return true;
        case VEHICLE_MODE_ALT_HOLD:
            betaflight_mode = BETAFLIGHT_MODE_ALT_HOLD;
            return true;
        case VEHICLE_MODE_POS_HOLD:
            betaflight_mode = BETAFLIGHT_MODE_POS_HOLD;
            return true;
        case VEHICLE_MODE_AUTO:
            betaflight_mode = BETAFLIGHT_MODE_AUTOPILOT;
            return true;
        case VEHICLE_MODE_RTL:
            betaflight_mode = BETAFLIGHT_MODE_RTL;
            return true;
        default:
            betaflight_mode = E_UNDEFINED_MODE;
            return false;
    }
}

enum class ModeCommandStatus
{
    IDLE,
    WAITING_ACK,
    WAITING_READBACK,
    SUCCEEDED,
    REFUSED_AMBIGUOUS_IDENTITY,
    REFUSED_INCOMPATIBLE_CONTROLLER,
    REFUSED_UNSUPPORTED_MODE,
    FAILED_NEGATIVE_ACK,
    FAILED_TIMEOUT,
    FAILED_READBACK
};

inline bool modeCommandStatusTerminal(const ModeCommandStatus status)
{
    switch (status)
    {
        case ModeCommandStatus::SUCCEEDED:
        case ModeCommandStatus::REFUSED_AMBIGUOUS_IDENTITY:
        case ModeCommandStatus::REFUSED_INCOMPATIBLE_CONTROLLER:
        case ModeCommandStatus::REFUSED_UNSUPPORTED_MODE:
        case ModeCommandStatus::FAILED_NEGATIVE_ACK:
        case ModeCommandStatus::FAILED_TIMEOUT:
        case ModeCommandStatus::FAILED_READBACK:
            return true;
        case ModeCommandStatus::IDLE:
        case ModeCommandStatus::WAITING_ACK:
        case ModeCommandStatus::WAITING_READBACK:
            return false;
    }

    return false;
}

inline const char *modeCommandStatusText(const ModeCommandStatus status)
{
    switch (status)
    {
        case ModeCommandStatus::IDLE: return "no mode command";
        case ModeCommandStatus::WAITING_ACK: return "mode command waits for acknowledgement";
        case ModeCommandStatus::WAITING_READBACK: return "mode command waits for mode readback";
        case ModeCommandStatus::SUCCEEDED: return "mode command succeeded";
        case ModeCommandStatus::REFUSED_AMBIGUOUS_IDENTITY: return "Betaflight control refused: autopilot identity is ambiguous";
        case ModeCommandStatus::REFUSED_INCOMPATIBLE_CONTROLLER: return "Betaflight control refused: incompatible flight controller";
        case ModeCommandStatus::REFUSED_UNSUPPORTED_MODE: return "Betaflight mode refused: mode is not supported";
        case ModeCommandStatus::FAILED_NEGATIVE_ACK: return "Betaflight mode command failed: negative acknowledgement";
        case ModeCommandStatus::FAILED_TIMEOUT: return "Betaflight mode command failed: acknowledgement timeout";
        case ModeCommandStatus::FAILED_READBACK: return "Betaflight mode command failed: actual mode did not match";
    }

    return "unknown mode command state";
}

struct ModeCommandStart
{
    ModeCommandStatus status = ModeCommandStatus::IDLE;
    uint32_t betaflight_mode = E_UNDEFINED_MODE;
};

class BetaflightModeCommandTracker
{
public:
    ModeCommandStart start(const int autopilot,
                           const int andruav_mode,
                           const uint64_t now_us,
                           const uint64_t timeout_us = MODE_COMMAND_TIMEOUT_US)
    {
        ModeCommandStart result;
        m_active = false;
        m_expected_betaflight_mode = E_UNDEFINED_MODE;
        m_status = ModeCommandStatus::IDLE;

        const BetaflightIdentity identity = classifyBetaflightIdentity(autopilot);
        if (identity == BetaflightIdentity::GENERIC || identity == BetaflightIdentity::UNKNOWN)
        {
            m_status = ModeCommandStatus::REFUSED_AMBIGUOUS_IDENTITY;
            result.status = m_status;
            return result;
        }
        if (identity != BetaflightIdentity::BETAFLIGHT)
        {
            m_status = ModeCommandStatus::REFUSED_INCOMPATIBLE_CONTROLLER;
            result.status = m_status;
            return result;
        }

        uint32_t betaflight_mode = E_UNDEFINED_MODE;
        if (!betaflightModeFromAndruavMode(andruav_mode, betaflight_mode))
        {
            m_status = ModeCommandStatus::REFUSED_UNSUPPORTED_MODE;
            result.status = m_status;
            return result;
        }

        m_active = true;
        m_expected_betaflight_mode = betaflight_mode;
        m_deadline_us = now_us + timeout_us;
        m_timeout_us = timeout_us;
        m_status = ModeCommandStatus::WAITING_ACK;
        result.status = m_status;
        result.betaflight_mode = betaflight_mode;
        return result;
    }

    ModeCommandStatus onAck(const int acknowledged_command,
                            const int ack_result,
                            const uint64_t now_us)
    {
        if (!m_active || (m_status != ModeCommandStatus::WAITING_ACK)) return m_status;
        if (acknowledged_command != MAV_CMD_DO_SET_MODE) return m_status;

        if (ack_result == MAV_RESULT_IN_PROGRESS) return m_status;

        if (ack_result == MAV_RESULT_ACCEPTED)
        {
            m_status = ModeCommandStatus::WAITING_READBACK;
            m_deadline_us = now_us + m_timeout_us;
            return m_status;
        }

        m_active = false;
        m_status = ModeCommandStatus::FAILED_NEGATIVE_ACK;
        return m_status;
    }

    ModeCommandStatus onModeReadback(const uint32_t betaflight_mode)
    {
        if (!m_active || (m_status != ModeCommandStatus::WAITING_READBACK)) return m_status;

        if (betaflight_mode == m_expected_betaflight_mode)
        {
            m_active = false;
            m_status = ModeCommandStatus::SUCCEEDED;
        }

        return m_status;
    }

    ModeCommandStatus tick(const uint64_t now_us)
    {
        if (!m_active || (now_us < m_deadline_us)) return m_status;

        m_active = false;
        m_status = (m_status == ModeCommandStatus::WAITING_ACK)
            ? ModeCommandStatus::FAILED_TIMEOUT
            : ModeCommandStatus::FAILED_READBACK;
        return m_status;
    }

    ModeCommandStatus status() const
    {
        return m_status;
    }

    ModeCommandStatus consumeTerminalStatus()
    {
        if (!modeCommandStatusTerminal(m_status)) return ModeCommandStatus::IDLE;

        const ModeCommandStatus terminal_status = m_status;
        m_status = ModeCommandStatus::IDLE;
        m_active = false;
        return terminal_status;
    }

private:
    bool m_active = false;
    uint32_t m_expected_betaflight_mode = E_UNDEFINED_MODE;
    uint64_t m_deadline_us = 0;
    uint64_t m_timeout_us = MODE_COMMAND_TIMEOUT_US;
    ModeCommandStatus m_status = ModeCommandStatus::IDLE;
};

}
}
}

#endif
