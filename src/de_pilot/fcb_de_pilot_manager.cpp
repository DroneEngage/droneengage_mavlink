#include "fcb_de_pilot_manager.hpp"
#include "fcb_de_pilot_manager_logic.hpp"
#include "fcb_de_pilot_tracking_logic.hpp"
#include "fcb_de_pilot_vehicle_logic.hpp"
#include "fcb_de_pilot_hold_logic.hpp"
#include "fcb_de_pilot_hold_health.hpp"

#include "../de_common/helpers/colors.hpp"
#include "../de_common/de_databus/sync_fire_events.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_facade.hpp"
#include "../fcb_main.hpp"
#include "../fcb_modes.hpp"
#include "fcb_de_pilot_yaw_control.hpp"
#include "fcb_de_pilot_mission_guided.hpp"
#include "fcb_de_pilot_mission_hold.hpp"
#include "../de_common/de_databus/de_facade_base.hpp"
#include <iostream>
#include <mavlink_command.h>
#include <mavlink_sdk.h>
#include <vehicle.h>

namespace de {
namespace fcb {
namespace depilot {

// the pure tracking decisions share the DRONEENGAGE_PILOT_OPERATION enum
static_assert(TRACKING_STOP_OP_STABILIZATION == DEPILOT_OP_STABILIZATION);

// the pure vehicle gate shares the ANDRUAV_UNIT_TYPE, ANDRUAV_UNIT_MODE
// and DRONEENGAGE_PILOT_OPERATION enums
static_assert(DEPILOT_GATE_TYPE_UNKNOWN   == VEHICLE_TYPE_UNKNOWN);
static_assert(DEPILOT_GATE_TYPE_TRI       == VEHICLE_TYPE_TRI);
static_assert(DEPILOT_GATE_TYPE_QUAD      == VEHICLE_TYPE_QUAD);
static_assert(DEPILOT_GATE_TYPE_PLANE     == VEHICLE_TYPE_PLANE);
static_assert(DEPILOT_GATE_TYPE_ROVER     == VEHICLE_TYPE_ROVER);
static_assert(DEPILOT_GATE_TYPE_HELI      == VEHICLE_TYPE_HELI);
static_assert(DEPILOT_GATE_TYPE_BOAT      == VEHICLE_TYPE_BOAT);
static_assert(DEPILOT_GATE_TYPE_SUBMARINE == VEHICLE_TYPE_SUBMARINE);
static_assert(DEPILOT_GATE_TYPE_VTOL      == VEHICLE_TYPE_VTOL);
static_assert(DEPILOT_GATE_MODE_ALT_HOLD  == VEHICLE_MODE_ALT_HOLD);
static_assert(DEPILOT_GATE_MODE_GUIDED    == VEHICLE_MODE_GUIDED);
static_assert(DEPILOT_GATE_MODE_LAND      == VEHICLE_MODE_LAND);
static_assert(DEPILOT_GATE_MODE_BRAKE     == VEHICLE_MODE_BRAKE);
static_assert(DEPILOT_HOLD_MODE_GUIDED       == VEHICLE_MODE_GUIDED);
static_assert(DEPILOT_HOLD_MODE_LOITER       == VEHICLE_MODE_LOITER);
static_assert(DEPILOT_HOLD_MODE_FLOWHOLD     == VEHICLE_MODE_FLOWHOLD);
static_assert(DEPILOT_HOLD_MODE_GUIDED_NO_GPS == VEHICLE_MODE_GUIDED_NO_GPS);
static_assert(DEPILOT_GATE_OP_CHANGE_ALTITUDE == DEPILOT_OP_CHANGE_ALTITUDE);
static_assert(DEPILOT_GATE_OP_STABILIZATION   == DEPILOT_OP_STABILIZATION);
static_assert(DEPILOT_GATE_OP_TRACKING        == DEPILOT_OP_TRACKING);
static_assert(DEPILOT_GATE_OP_MISSION_GUIDED  == DEPILOT_OP_MISSION_GUIDED);
static_assert(DEPILOT_GATE_OP_MISSION_HOLD    == DEPILOT_OP_MISSION_HOLD);
static_assert(DEPILOT_GATE_OP_IDLE            == DEPILOT_OP_IDLE);
static_assert(DEPILOT_MANAGER_OP_DISABLED         == DEPILOT_OP_DISABLED);
static_assert(DEPILOT_MANAGER_OP_CHANGE_ALTITUDE  == DEPILOT_OP_CHANGE_ALTITUDE);
static_assert(DEPILOT_MANAGER_OP_STABILIZATION    == DEPILOT_OP_STABILIZATION);
static_assert(DEPILOT_MANAGER_OP_TRACKING         == DEPILOT_OP_TRACKING);
static_assert(DEPILOT_MANAGER_OP_MISSION_GUIDED   == DEPILOT_OP_MISSION_GUIDED);
static_assert(DEPILOT_MANAGER_OP_MISSION_HOLD     == DEPILOT_OP_MISSION_HOLD);
static_assert(DEPILOT_MANAGER_OP_IDLE             == DEPILOT_OP_IDLE);

void CDEPilotManager::init() {
  // Initialize all pilot operations
  CDEPilotStabilization::getInstance().init();
  CDEPilotChangeAltitude::getInstance().init();
  CDEPilotTracking::getInstance().init();
  CDEPilotYawControl::getInstance().init();
  CDEPilotMissionGuided::getInstance().setActive(false);
  CDEPilotMissionHold::getInstance().setActive(false);

  m_de_pilot_operation = DEPILOT_OP_DISABLED;
  m_allow_RCControl = true;
  m_operation_instance = nullptr;
  m_target_altitude = 0.0;
  clearOperationQueue();

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotManager: Initialized"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CDEPilotManager::reloadParametersIfConfigChanged() {

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotManager: " << _LOG_CONSOLE_BOLD_TEXT << "Parameters reloading..."
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  // Reload parameters for all de_pilot operations
  CDEPilotChangeAltitude::getInstance().reloadParametersIfConfigChanged();
  CDEPilotStabilization::getInstance().reloadParametersIfConfigChanged();
  CDEPilotTracking::getInstance().reloadParametersIfConfigChanged();
  CDEPilotYawControl::getInstance().reloadParametersIfConfigChanged();

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotManager: " << _LOG_CONSOLE_BOLD_TEXT << "Parameters reloading DONE"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

}

bool CDEPilotManager::isCompatibleMode(bool notify) {
  de::fcb::CFCBMain &fcbMain = de::fcb::CFCBMain::getInstance();
  const ANDRUAV_VEHICLE_INFO &vehicle_info = fcbMain.getAndruavVehicleInfo();
  const int flying_mode = vehicle_info.flying_mode;
  const DepilotHoldHealth hold_health = depilotReadHoldHealth();
  const bool depilot_compatible =
      depilotModeCompatibleWithHealth(flying_mode, hold_health);

  if (!depilot_compatible) {
    std::cout << "DE-Pilot: Current flight mode [" << flying_mode
              << "] is not compatible with DE pilot." << std::endl;
    if (notify) {
      de::comm::CFacade_Base::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
          ERROR_USER_DEFINED,
          ERROR_TYPE_ERROR_MODULE,
          NOTIFICATION_TYPE_WARNING,
          "DE-Pilot: Flight mode " + std::to_string(flying_mode) +
              " is not compatible with DE-Pilot");
    }
    return false;
  }

  return true;
}

void CDEPilotManager::OnFlightModeChanged() {
  // nothing to disable - and no "pilot operations disabled" notice on every
  // AUTO/LOITER switch while DE-Pilot is not flying the drone
  if (!getActive()) return;

  if (!isCompatibleMode(false)) {
    const int flying_mode = de::fcb::CFCBMain::getInstance()
        .getAndruavVehicleInfo().flying_mode;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_WARNING,
        "DE-Pilot: System disabled - incompatible flight mode " +
            std::to_string(flying_mode));
    setActive(false);
    return;
  }

  de::fcb::CFCBMain &fcbMain = de::fcb::CFCBMain::getInstance();
  const ANDRUAV_VEHICLE_INFO &vehicle_info = fcbMain.getAndruavVehicleInfo();
  const int flying_mode = vehicle_info.flying_mode;

  switch (flying_mode) {
    case VEHICLE_MODE_LAND:
      // a plan operation (mission hold / guided) must not leave DE-Pilot
      // enabled at op=IDLE: endMissionHold() would then early-return and
      // navLoadBlockReason would refuse every later nav load. Release it.
      if (m_de_pilot_operation == DEPILOT_OP_MISSION_HOLD ||
          m_de_pilot_operation == DEPILOT_OP_MISSION_GUIDED) {
        setActive(false);
      } else {
        setOperation(DEPILOT_OP_IDLE);
      }
    break;

    case VEHICLE_MODE_STABILIZE:
      setActive(false);
    break;

    default:
    break;
  }

}

void CDEPilotManager::setActive(bool active) {
  if (getActive() == active &&
      (active || m_operation_instance == nullptr)) {
    // P4B-11: enabling while a plan operation (mission guided / mission
    // hold) owns DE-Pilot is an operator takeover - switch to
    // STABILIZATION instead of silently ignoring the request
    if (active &&
        (m_de_pilot_operation == DEPILOT_OP_MISSION_GUIDED ||
         m_de_pilot_operation == DEPILOT_OP_MISSION_HOLD)) {
      setOperation(DEPILOT_OP_STABILIZATION);
    }
    return;
  }

  if (!active) {
    // shutdown: close the concrete operation first, then release every
    // control path it can own. The operation enum is the only enabled
    // state truth (B8); no parallel enabled flag can survive here.
    depilotShutdownOperation(m_operation_instance);
    m_operation_instance = nullptr;
    depilotManagerMarkShutdown(m_de_pilot_operation);
    m_allow_RCControl = true;
    m_target_altitude = 0.0;
    clearOperationQueue();
    CDEPilotYawControl &yaw_control = CDEPilotYawControl::getInstance();
    const bool yaw_target_was_active = yaw_control.isYawControlActive();
    yaw_control.clearYawTarget();
    if (yaw_target_was_active) {
      emitSubOperationEvent(yaw_control);
    }

    // ArduPilot releases an overridden channel when its RC override value
    // is 0; without this packet the last DE-Pilot stick values can remain
    // active until the FC override timeout (B9).
    mavlinksdk::CMavlinkCommand::getInstance().releaseRCChannels();

    CFCBFacade::getInstance().API_IC_sendID(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
    return;
  }

  // MV-0039: the vehicle family must own a DE-Pilot operation set -
  // copter throttle logic on a plane or a rover drives the wrong
  // surfaces, so the gate refuses before the flight mode is even read
  de::fcb::CFCBMain &fcbMain = de::fcb::CFCBMain::getInstance();
  const DepilotVehicleGateDecision vehicle_gate =
      depilotVehicleGate(fcbMain.getAndruavVehicleInfo().vehicle_type);
  if (!vehicle_gate.allowed) {
    std::cout << "DE-Pilot: " << vehicle_gate.reason << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        vehicle_gate.reason);
    CFCBFacade::getInstance().API_IC_sendID(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
    return;
  }

  // Check if mode is compatible
  if (!isCompatibleMode(false)) {
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: System disabled - incompatible flight mode detected");
    CFCBFacade::getInstance().API_IC_sendID(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
    return;
  }

  m_allow_RCControl = false;

  setOperation(DEPILOT_OP_STABILIZATION); // by default switch to
                                          // DEPILOT_OP_STABILIZATION

  std::cout << _SUCCESS_CONSOLE_TEXT_ << "DRONEENGAGE_PILOT: "
            << (getActive() ? "Enabled" : "Disabled")
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  CFCBFacade::getInstance().API_IC_sendID(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
}

bool CDEPilotManager::beginMissionGuided(std::string &reason) {
  const DepilotVehicleGateDecision vehicle_gate =
      depilotVehicleGate(de::fcb::CFCBMain::getInstance()
                             .getAndruavVehicleInfo()
                             .vehicle_type);
  if (!vehicle_gate.allowed) {
    reason = vehicle_gate.reason;
    return false;
  }
  if (!depilotMissionGuidedMayBegin(static_cast<int>(m_de_pilot_operation))) {
    reason = "DE-Pilot is busy with operation " +
             std::to_string(static_cast<int>(m_de_pilot_operation));
    return false;
  }
  if (!isCompatibleMode()) {
    reason = "flight mode not compatible with DE-Pilot";
    return false;
  }

  clearOperationQueue();
  m_allow_RCControl = false;   // RC override would fight the plan setpoints
  setOperation(DEPILOT_OP_MISSION_GUIDED);

  std::cout << _SUCCESS_CONSOLE_TEXT_
            << "DRONEENGAGE_PILOT: Enabled for a mission guided behaviour"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  return true;
}

void CDEPilotManager::endMissionGuided() {
  if (m_de_pilot_operation != DEPILOT_OP_MISSION_GUIDED) return;
  setActive(false);
}

bool CDEPilotManager::beginMissionHold(std::string &reason) {
  const DepilotVehicleGateDecision vehicle_gate =
      depilotVehicleGate(de::fcb::CFCBMain::getInstance()
                             .getAndruavVehicleInfo()
                             .vehicle_type);
  if (!vehicle_gate.allowed) {
    reason = vehicle_gate.reason;
    return false;
  }
  // allowed when DE-Pilot is off or already runs a plan operation; a
  // mission guided (op 4) -> hold transition switches op in place.
  // An operator operation keeps its ownership: the caller holds unowned.
  if (!depilotMissionHoldMayBegin(static_cast<int>(m_de_pilot_operation))) {
    reason = "DE-Pilot is busy with operation " +
             std::to_string(static_cast<int>(m_de_pilot_operation));
    return false;
  }
  if (!isCompatibleMode()) {
    reason = "flight mode not compatible with DE-Pilot";
    return false;
  }

  if (m_de_pilot_operation != DEPILOT_OP_MISSION_HOLD) {
    clearOperationQueue();
    m_allow_RCControl = false;   // RC override would fight the pinned target
    setOperation(DEPILOT_OP_MISSION_HOLD);
  }

  std::cout << _SUCCESS_CONSOLE_TEXT_
            << "DRONEENGAGE_PILOT: Enabled for a mission hold"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  return true;
}

void CDEPilotManager::endMissionHold() {
  if (m_de_pilot_operation != DEPILOT_OP_MISSION_HOLD) return;
  setActive(false);
}

void CDEPilotManager::updateOperations() {

  if (!getActive()) {
    return;
  }

  DRONEENGAGE_PILOT_OPERATION current_op = m_de_pilot_operation;

  // Log queue status at start of update
  static uint64_t last_queue_log_time = 0;
  const uint64_t now = get_time_usec_monotonic() / 1000;
  if (now - last_queue_log_time > 5000) { // Log every 5 seconds
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotManager: Queue status - "
              << m_operation_queue.size() << " operations queued"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    last_queue_log_time = now;
  }

  // Update the active operation
  CDEPilotOperationBase *operation = getOperationInstance(current_op);
  if (operation != nullptr) {
    CDEPilotYawControl &yaw_control = CDEPilotYawControl::getInstance();
    const int operation_phase_before = operation->getPhase();
    const bool operation_active_before = operation->getActive();
    const int yaw_phase_before = yaw_control.getPhase();
    const bool yaw_active_before = yaw_control.getActive();
    const DEPILOT_TASK_STATE yaw_state_before = yaw_control.getTaskState();

    // Step Execution
    operation->update();

    // Phase detail stays on the DE-Pilot events, not on operator text messages (GL-0404 D20)
    if ((operation->getPhase() != operation_phase_before) ||
        (operation->getActive() != operation_active_before)) {
      emitOperationEvent(*operation);
    }
    if ((yaw_control.getPhase() != yaw_phase_before) ||
        (yaw_control.getActive() != yaw_active_before) ||
        (yaw_control.getTaskState() != yaw_state_before)) {
      emitSubOperationEvent(yaw_control);
    }

    // No queued operation: keep legacy fallback behavior.
    // Completed TRACKING/CHANGE_ALTITUDE returns to STABILIZATION.
    if (m_operation_queue.empty()) {
      if (operation->isCompleted()) {
        std::cout << _INFO_CONSOLE_BOLD_TEXT
                  << "DEPilotManager: Operation " << operation->getName()
                  << " completed with no queue - checking fallback"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        if (current_op == DEPILOT_OP_TRACKING) {
          // GL-0404 A3: a stopped tracking hands control to a known owner -
          // fall back to STABILIZATION and give RC control back
          const TrackingStopDecision stop_decision = trackingStoppedFallback();
          setOperation(
              static_cast<DRONEENGAGE_PILOT_OPERATION>(stop_decision.next_operation));
          m_allow_RCControl = stop_decision.allow_rc_control;
        } else if (current_op == DEPILOT_OP_CHANGE_ALTITUDE) {
          setOperation(DEPILOT_OP_STABILIZATION);
        }
      }
      return;
    }

    // Check if we can advance to next queued operation
    if (!m_operation_queue.empty() && canAdvanceFromCurrentOperation()) {
      DepilotQueuedOperation next_op = m_operation_queue.front();
      CDEPilotOperationBase *next_operation = getOperationInstance(
          static_cast<DRONEENGAGE_PILOT_OPERATION>(next_op.operation));

      if (next_operation == nullptr) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "DEPilotManager: Invalid queued operation "
                  << next_op.operation << " - removing"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_operation_queue.pop();
        return;
      }

      // If yaw target is pending, allow transition only to yaw-supporting operations.
      if (!depilotMayAdvanceToQueuedOperation(isYawTargetPending(), next_operation)) {
        std::cout << _INFO_CONSOLE_BOLD_TEXT
                  << "DEPilotManager: Yaw target pending, delaying advance to "
                  << next_operation->getName()
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
      }

      m_operation_queue.pop();

      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "DEPilotManager: advancing from " << operation->getName()
                << " to queued operation " << next_operation->getName()
                << " (" << next_op.operation << ")"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;

      // Switch first, then start the parameter on the new active instance.
      // The virtual startWithParameter keeps the timed stabilization off the
      // old change-altitude object; no operation pointer is cast (B5).
      setOperation(static_cast<DRONEENGAGE_PILOT_OPERATION>(next_op.operation));
      depilotStartQueuedOperation(m_operation_instance, next_op);

      if (next_op.has_parameter) {
        if (next_op.operation == DEPILOT_OP_STABILIZATION) {
          std::cout << "  - Started stabilization with duration: "
                    << next_op.parameter << " ms" << std::endl;
        } else if (next_op.operation == DEPILOT_OP_CHANGE_ALTITUDE) {
          std::cout << "  - Started altitude change to "
                    << next_op.parameter << " m" << std::endl;
        }
      }
    } else if (!m_operation_queue.empty()) {
      // Log why we're not advancing
      static uint64_t last_block_log_time = 0;
      if (now - last_block_log_time > 10000) { // Log every 10 seconds
        std::cout << _INFO_CONSOLE_BOLD_TEXT
                  << "DEPilotManager: Queue has " << m_operation_queue.size()
                  << " operations but cannot advance - current operation "
                  << operation->getName() << " "
                  << (operation->isCompleted() ? "completed" : "active")
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        last_block_log_time = now;
      }
    }
  }
}

bool CDEPilotManager::rejectIfInactive(const char *operation_name) const {
  if (getActive()) return false;

  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "DE-Pilot: Not active, cannot run " << operation_name
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  de::comm::CFacade_Base::getInstance().sendErrorMessage(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
      ERROR_USER_DEFINED,
      ERROR_TYPE_ERROR_MODULE,
      NOTIFICATION_TYPE_INFO,
      std::string("DE-Pilot: ") + operation_name +
          " request rejected - pilot system not active");
  return true;
}

void CDEPilotManager::do_ChangeAltitude(double target_altitude, bool enqueue) {
  if (!isCompatibleMode(false)) {
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: Altitude change request rejected - incompatible flight mode");
    setActive(false);
    return;
  }

  if (rejectIfInactive("Altitude change")) return;

  if (enqueue) {
    DepilotQueuedOperation op;
    op.operation = DEPILOT_OP_CHANGE_ALTITUDE;
    op.parameter = target_altitude;
    op.has_parameter = true;
    m_operation_queue.push(op);
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Enqueued Change Altitude to " << target_altitude
              << "m (queue size: " << m_operation_queue.size() << ")"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  // Immediate path: clear queue and execute
  const size_t queue_size_before = m_operation_queue.size();
  clearOperationQueue();
  if (queue_size_before > 0) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Cleared " << queue_size_before
              << " queued operations for immediate Change Altitude"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  setTargetAltitude(target_altitude);
  setOperation(DEPILOT_OP_CHANGE_ALTITUDE);
  if (m_operation_instance == nullptr) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "DE-Pilot Failed to call Change Altitude - no instance"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ERROR,
        "DE-Pilot: Change altitude failed - operation system error");
    return;
  }

  if (m_operation_instance != nullptr && m_operation_instance->getActive()) {
    m_operation_instance->startWithParameter(target_altitude);
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "DE-Pilot: Started immediate Change Altitude to "
              << target_altitude << "m" << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
}

void CDEPilotManager::do_Stabilize(bool enqueue) {
  if (!isCompatibleMode(false)) {
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ERROR,
        "DE-Pilot: Cannot stabilize - incompatible flight mode");
    setActive(false);
    return;
  }

  if (rejectIfInactive("Stabilize")) return;

  if (enqueue) {
    DepilotQueuedOperation op;
    op.operation = DEPILOT_OP_STABILIZATION;
    op.parameter = 0.0;
    op.has_parameter = false;
    m_operation_queue.push(op);
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Enqueued Stabilize (queue size: "
              << m_operation_queue.size() << ")"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  // Immediate path: clear queue and execute
  const size_t queue_size_before = m_operation_queue.size();
  clearOperationQueue();
  if (queue_size_before > 0) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Cleared " << queue_size_before
              << " queued operations for immediate Stabilize"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  setOperation(DEPILOT_OP_STABILIZATION);
  if (m_operation_instance == nullptr) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "DE-Pilot Failed to call STABILIZE - no instance"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ERROR,
        "DE-Pilot: Stabilization failed - operation system error");
    return;
  }

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DE-Pilot: Started immediate Stabilize"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CDEPilotManager::do_Stabilize(uint64_t duration_ms, bool enqueue) {
  if (!isCompatibleMode(false)) {
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ERROR,
        "DE-Pilot: Cannot stabilize - incompatible flight mode");
    setActive(false);
    return;
  }

  if (rejectIfInactive("Timed stabilize")) return;

  if (enqueue) {
    DepilotQueuedOperation op;
    op.operation = DEPILOT_OP_STABILIZATION;
    op.parameter = static_cast<double>(duration_ms); // Reuse field for duration
    op.has_parameter = true;
    m_operation_queue.push(op);
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Enqueued Stabilize for " << duration_ms
              << "ms (queue size: " << m_operation_queue.size() << ")"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  // Immediate path: clear queue and execute
  const size_t queue_size_before = m_operation_queue.size();
  clearOperationQueue();
  if (queue_size_before > 0) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Cleared " << queue_size_before
              << " queued operations for immediate Stabilize"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  setOperation(DEPILOT_OP_STABILIZATION);
  if (m_operation_instance == nullptr) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "DE-Pilot Failed to call STABILIZE - no instance"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ERROR,
        "DE-Pilot: Stabilization failed - operation system error");
    return;
  }

  // Start stabilization with duration
  if (m_operation_instance != nullptr && m_operation_instance->getActive()) {
    m_operation_instance->startWithParameter(static_cast<double>(duration_ms));
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "DE-Pilot: Started immediate Stabilize for "
              << duration_ms << " ms" << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
}

void CDEPilotManager::do_Tracking(bool enqueue) {
  if (!isCompatibleMode(false)) {
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: Tracking request rejected - incompatible flight mode");
    setActive(false);
    return;
  }

  if (rejectIfInactive("Tracking")) return;

  if (enqueue) {
    DepilotQueuedOperation op;
    op.operation = DEPILOT_OP_TRACKING;
    op.parameter = 0.0;
    op.has_parameter = false;
    m_operation_queue.push(op);
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Enqueued Tracking (queue size: "
              << m_operation_queue.size() << ")"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  // Immediate path: clear queue and execute
  const size_t queue_size_before = m_operation_queue.size();
  clearOperationQueue();
  if (queue_size_before > 0) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Cleared " << queue_size_before
              << " queued operations for immediate Tracking"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  setOperation(DEPILOT_OP_TRACKING);
  if (m_operation_instance == nullptr) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "DE-Pilot Failed to call TRACKING - no instance"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_ERROR,
        "DE-Pilot: Tracking failed - operation system error");
    return;
  }

  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "DE-Pilot: Started immediate Tracking mode"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CDEPilotManager::do_Wait(uint64_t duration_ms, bool enqueue) {
  // Shadow function that calls do_Stabilize with duration
  do_Stabilize(duration_ms, enqueue);
}

void CDEPilotManager::do_SetYaw(double angle, double rate, bool is_clockwise,
                                bool is_relative) {
  if (!getActive()) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Not active, cannot set yaw" << _NORMAL_CONSOLE_TEXT_
              << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: Yaw control request rejected - pilot system not active");
    return;
  }

  if (!isCompatibleMode(false)) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DE-Pilot: Incompatible mode, cannot set yaw"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: Yaw control request rejected - incompatible flight mode");
    return;
  }

  // Set yaw target on YAW control service (works with any operation)
  CDEPilotYawControl::getInstance().setYawTarget(angle, rate, is_clockwise, is_relative);
  emitSubOperationEvent(CDEPilotYawControl::getInstance());

  CFCBFacade::getInstance().API_IC_sendID(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
}

void CDEPilotManager::do_Land(bool enqueue) {
  if (!isCompatibleMode(false)) {
    std::cout << "DE-PILOT: Failed to switch to LAND mode." << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: Landing request rejected - incompatible flight mode");
    setActive(false);
    return;
  }

  if (rejectIfInactive("Land")) return;

  if (enqueue) {
    DepilotQueuedOperation op;
    op.operation = DEPILOT_OP_IDLE;
    op.parameter = 0.0;
    op.has_parameter = false;
    m_operation_queue.push(op);
    std::cout << "DE-Pilot: Enqueued Land (mapped to IDLE)" << std::endl;
    return;
  }

  // Immediate path: clear queue and execute
  clearOperationQueue();
  de::fcb::CFCBMain &fcbMain = de::fcb::CFCBMain::getInstance();
  uint32_t ardupilot_mode, ardupilot_custom_mode, ardupilot_custom_sub_mode;
  CFCBModes::getArduPilotMode(
      VEHICLE_MODE_LAND, fcbMain.getAndruavVehicleInfo().vehicle_type,
      ardupilot_mode, ardupilot_custom_mode, ardupilot_custom_sub_mode);
  if (ardupilot_mode == E_UNDEFINED_MODE) {
    return;
  }
  mavlinksdk::CMavlinkCommand::getInstance().doSetMode(
      ardupilot_mode, ardupilot_custom_mode, ardupilot_custom_sub_mode);

  setOperation(DEPILOT_OP_IDLE);
}

void CDEPilotManager::setOperation(DRONEENGAGE_PILOT_OPERATION operation) {

  CDEPilotOperationBase *operation_instance = getOperationInstance(operation);
  if (operation_instance != nullptr &&
      operation_instance != m_operation_instance) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DEPilotManager: changing  m_de_pilot_operation from "
              << m_de_pilot_operation << " to " << operation
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    depilotShutdownOperation(m_operation_instance);

    m_de_pilot_operation = operation;
    m_operation_instance = operation_instance;
    depilotActivateOperation(m_operation_instance);

    emitOperationEvent(*m_operation_instance);

  }

  // Set default operation based on current state
  // This logic mirrors the original fcb_main.cpp behavior
  // Note: We would need access to vehicle info to determine if flying
  // For now, default to DISABLED - this can be enhanced later

  de::fcb::CFCBFacade::getInstance().API_IC_sendID(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL));
}

DRONEENGAGE_PILOT_OPERATION CDEPilotManager::getCurrentOperation() const {
  return m_de_pilot_operation;
}

bool CDEPilotManager::isOperationActive(
    DRONEENGAGE_PILOT_OPERATION operation) const {
  CDEPilotOperationBase *operation_instance = getOperationInstance(operation);
  if (operation_instance != nullptr) {
    return operation_instance->getActive();
  }
  return false;
}

double CDEPilotManager::getTargetAltitude() const { return m_target_altitude; }

void CDEPilotManager::deactivateAllOperations() {
  CDEPilotStabilization::getInstance().setActive(false);
  CDEPilotChangeAltitude::getInstance().setActive(false);
  CDEPilotTracking::getInstance().setActive(false);
  CDEPilotMissionGuided::getInstance().setActive(false);
  CDEPilotMissionHold::getInstance().setActive(false);
}

void CDEPilotManager::emitOperationEvent(CDEPilotOperationBase& operation) {
  Json_de event_message = Json_de::object();
  event_message["p"] = operation.getPhase();
  event_message["a"] = operation.getActive();
  event_message["o"] = operation.getOperation();
  m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_DEPILOT_MODE_ACTIVATED, event_message, false);
}

void CDEPilotManager::emitSubOperationEvent(const CDEPilotTaskBase& task) {
  Json_de event_message = Json_de::object();
  event_message["sub"] = task.getName();
  event_message["state"] = static_cast<int>(task.getTaskState());
  event_message["p"] = task.getPhase();
  event_message["a"] = task.getActive();
  event_message["o"] = m_de_pilot_operation;
  // Parse context JSON string into object
  try {
    Json_de ctx = Json_de::parse(task.getEventContext());
    event_message["ctx"] = ctx;
  } catch (...) {
    event_message["ctx"] = Json_de::object();
  }
  m_fcb_facade.sendSyncFireEvent(std::string(), DRONE_DEPILOT_SUBOPERATION_UPDATED, event_message, false);
}

void CDEPilotManager::clearOperationQueue() {
  const size_t cleared_count = m_operation_queue.size();
  while (!m_operation_queue.empty()) {
    m_operation_queue.pop();
  }
  if (cleared_count > 0) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DEPilotManager: Cleared " << cleared_count << " queued operations"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
}

size_t CDEPilotManager::getOperationQueueSize() const {
  return m_operation_queue.size();
}

bool CDEPilotManager::canAdvanceFromCurrentOperation() const {
  if (m_operation_instance == nullptr) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DEPilotManager: Can advance - no current operation"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true; // No current operation, can advance
  }

  // Check if current operation is completed
  const bool is_completed = m_operation_instance->isCompleted();
  if (!is_completed) {
    static uint64_t last_advance_log_time = 0;
    const uint64_t now = get_time_usec_monotonic() / 1000;
    if (now - last_advance_log_time > 15000) { // Log every 15 seconds
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "DEPilotManager: Cannot advance - "
                << m_operation_instance->getName() << " is still active"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      last_advance_log_time = now;
    }
    return false;
  }

  std::cout << _INFO_CONSOLE_BOLD_TEXT
            << "DEPilotManager: Can advance - "
            << m_operation_instance->getName() << " is completed"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  return true;
}

bool CDEPilotManager::isYawTargetPending() const {
  return CDEPilotYawControl::getInstance().isYawControlActive();
}


CDEPilotOperationBase *CDEPilotManager::getOperationInstance(
    DRONEENGAGE_PILOT_OPERATION operation) const {
  // MV-0039: the operation comes from the set of the current vehicle
  // family - only the copter set exists today, so any other family
  // resolves to no instance
  const DEPILOT_VEHICLE_FAMILY vehicle_family =
      depilotVehicleFamily(de::fcb::CFCBMain::getInstance()
                               .getAndruavVehicleInfo()
                               .vehicle_type);
  if (!depilotFamilyHasOperation(vehicle_family,
                                 static_cast<int>(operation))) {
    return nullptr;
  }

  switch (operation) {
  case DEPILOT_OP_CHANGE_ALTITUDE:
    return &CDEPilotChangeAltitude::getInstance();
  case DEPILOT_OP_STABILIZATION:
    return &CDEPilotStabilization::getInstance();
  case DEPILOT_OP_TRACKING:
    return &CDEPilotTracking::getInstance();
  case DEPILOT_OP_MISSION_GUIDED:
    return &CDEPilotMissionGuided::getInstance();
  case DEPILOT_OP_MISSION_HOLD:
    return &CDEPilotMissionHold::getInstance();
  case DEPILOT_OP_IDLE:
    return &CDEPilotIdle::getInstance();;
  case DEPILOT_OP_DISABLED:
  default:
    return nullptr;
  }
}

} // namespace depilot
} // namespace fcb
} // namespace de
