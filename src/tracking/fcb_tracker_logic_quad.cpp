#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include <algorithm>

#include "fcb_tracker_logic_quad.hpp"
#include "fcb_tracking_manager.hpp"

#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "../defines.hpp"
#include "../fcb_main.hpp"
#include "../de_pilot/fcb_de_pilot_manager.hpp"
#include "../de_pilot/fcb_de_pilot_stick_params.hpp"

using Json_de = nlohmann::json;
using namespace de::fcb::tracking;

#define TRACK_COPTER_STATUS_NONE 0b00000000
#define TRACK_COPTER_STATUS_VERTICAL_CENTER_REACHED 0b00000001
#define TRACK_COPTER_STATUS_HORIZONTAL_CENTER_REACHED 0b00000010

static de::fcb::CFCBMain &m_fcbMain2 = de::fcb::CFCBMain::getInstance();

void CTrackerQuadLogic::onStatusChanged(const int status, const uint8_t tracking_camera_direction, const bool ai_priority) {
  CTrackerLogic::onStatusChanged(status, tracking_camera_direction, ai_priority);

  switch (status) {
  case TrackingTarget_STATUS_TRACKING_LOST: {
    // the gate reads the session state BEFORE the reset clears it:
    // only a session that really drove the sticks earns the neutral
    // pulse
    const bool down_session_drove_sticks = m_down_track_state.initialized;
    const bool front_session_drove_sticks =
        m_front_track_state.initialized;
    resetTrackerCopterStatus();
    // MV-0035: with a down camera the output goes to neutral in one
    // cycle - then the `tracking safety` fallback takes control.
    // MV-0035 review: only while DE-Pilot tracking owns the vehicle -
    // a LOST during manual flight or another operation must not emit
    // an RC override at all
    const bool depilot_tracking_current =
        de::fcb::depilot::CDEPilotManager::getInstance()
            .getCurrentOperation() == DEPILOT_OP_TRACKING;
    if (downLostNeutralMaySend(
            m_tracking_camera_direction,
            depilot_tracking_current,
            down_session_drove_sticks,
            isTrackingActive())) {
      sendDownTrackSticks(DownTrackDemand());
    }
    // MV-0036: the same pulse for the front mount - a lost target must
    // not leave the last forward/yaw demand on the sticks
    if (frontLostNeutralMaySend(
            m_tracking_camera_direction,
            depilot_tracking_current,
            front_session_drove_sticks,
            isTrackingActive())) {
      sendFrontTrackSticks(FrontTrackDemand());
    }
    break;
  }

  case TrackingTarget_STATUS_TRACKING_DETECTED:
    break;

  case TrackingTarget_STATUS_TRACKING_ENABLED:
    resetTrackerCopterStatus();
    // MV-0036: a new session starts on the KEEP default - the setpoint
    // captures from the first box the tracker reports
    frontTrackSessionReset(m_front_track_state);
    break;

  case TrackingTarget_STATUS_TRACKING_STOPPED:
    resetTrackerCopterStatus();
    frontTrackSessionReset(m_front_track_state);
    break;

  default:
    break;
  }
}

/**
 * The operator's aim + setpoint command on DEPilot_Control 1081
 * (MV-0036). Only the operator path calls this - a detection or the
 * auto_enable_on_detection path never carries an aim, so FLY_TO can
 * engage only from the GCS (frontTrackApplyAim still enforces it).
 */
void CTrackerQuadLogic::onTrackingAimCommand(const int aim, const int setpoint_steps) {
  if (aim >= 0) {
    frontTrackApplyAim(m_front_track_state, aim,
                       /*operator_command*/ true);
  }
  if (setpoint_steps != 0) {
    frontTrackApplySetpointSteps(m_front_track_state, setpoint_steps,
                                 m_front_track_params);
  }
}
void CTrackerQuadLogic::readConfigParameters() {
  de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
  const Json_de &jsonConfig = cConfigFile.GetConfigJSON();

  if (jsonConfig.contains("de_pilot")) {
    const Json_de &de_pilot_root = jsonConfig["de_pilot"];

    if (de_pilot_root.contains("tracking")) {
      const Json_de &tracking_root = de_pilot_root["tracking"];

      if (tracking_root.contains("quad")) {
        const Json_de &quad_config = tracking_root["quad"];

        // Front-camera tracking configuration (MV-0036): the aim and
        // range loop on the box-size ratio - replaces the intercept
        // "forward" PID block
        if (quad_config.contains("front")) {
          const Json_de &front_config = quad_config["front"];

          if (front_config.contains("yaw_gain_per_deg")) {
            m_front_track_params.yaw_gain_per_deg = front_config["yaw_gain_per_deg"].get<double>();
          }
          if (front_config.contains("max_yaw_rate_degs")) {
            m_front_track_params.max_yaw_rate_degs = front_config["max_yaw_rate_degs"].get<double>();
          }
          if (front_config.contains("azimuth_deadband_deg")) {
            m_front_track_params.azimuth_deadband_deg = front_config["azimuth_deadband_deg"].get<double>();
          }
          if (front_config.contains("elevation_enabled")) {
            m_front_track_params.elevation_enabled = front_config["elevation_enabled"].get<bool>();
          }
          if (front_config.contains("climb_gain_per_deg")) {
            m_front_track_params.climb_gain_per_deg = front_config["climb_gain_per_deg"].get<double>();
          }
          if (front_config.contains("max_climb_rate_ms")) {
            m_front_track_params.max_climb_rate_ms = front_config["max_climb_rate_ms"].get<double>();
          }
          if (front_config.contains("elevation_deadband_deg")) {
            m_front_track_params.elevation_deadband_deg = front_config["elevation_deadband_deg"].get<double>();
          }
          if (front_config.contains("range_gain")) {
            m_front_track_params.range_gain = front_config["range_gain"].get<double>();
          }
          if (front_config.contains("range_deadband_frac")) {
            m_front_track_params.range_deadband_frac = front_config["range_deadband_frac"].get<double>();
          }
          if (front_config.contains("err_tau_s")) {
            m_front_track_params.err_tau_s = front_config["err_tau_s"].get<double>();
          }
          if (front_config.contains("rate_tau_s")) {
            m_front_track_params.rate_tau_s = front_config["rate_tau_s"].get<double>();
          }
          if (front_config.contains("rate_ff_gain")) {
            m_front_track_params.rate_ff_gain = front_config["rate_ff_gain"].get<double>();
          }
          if (front_config.contains("max_speed_mps")) {
            m_front_track_params.max_speed_mps = front_config["max_speed_mps"].get<double>();
          }
          if (front_config.contains("closing_speed_mps")) {
            m_front_track_params.closing_speed_mps = front_config["closing_speed_mps"].get<double>();
          }
          if (front_config.contains("lean_deg_per_mps")) {
            m_front_track_params.lean_deg_per_mps = front_config["lean_deg_per_mps"].get<double>();
          }
          if (front_config.contains("max_lean_deg")) {
            m_front_track_params.max_lean_deg = front_config["max_lean_deg"].get<double>();
          }
          if (front_config.contains("setpoint_step_factor")) {
            m_front_track_params.setpoint_step_factor = front_config["setpoint_step_factor"].get<double>();
          }
          if (front_config.contains("away_setpoint_ratio")) {
            m_front_track_params.away_setpoint_ratio = front_config["away_setpoint_ratio"].get<double>();
          }
          if (front_config.contains("min_setpoint_ratio")) {
            m_front_track_params.min_setpoint_ratio = front_config["min_setpoint_ratio"].get<double>();
          }
          if (front_config.contains("full_frame_ratio")) {
            m_front_track_params.full_frame_ratio = front_config["full_frame_ratio"].get<double>();
          }
        }

        // Standing (down/up-looking camera) tracking configuration
        if (quad_config.contains("standing")) {
          const Json_de &standing_config = quad_config["standing"];

          // X-axis configuration
          if (standing_config.contains("x_axis")) {
            const Json_de &x_config = standing_config["x_axis"];

            if (x_config.contains("pid_p")) {
              m_standing_pid_p_x = x_config["pid_p"].get<double>();
            }
            if (x_config.contains("pid_i")) {
              m_standing_pid_i_x = x_config["pid_i"].get<double>();
            }
            if (x_config.contains("pid_d")) {
              m_standing_pid_d_x = x_config["pid_d"].get<double>();
            }
            if (x_config.contains("ff_scale")) {
              m_standing_ff_scale_x = x_config["ff_scale"].get<double>();
            }
            if (x_config.contains("max_accel")) {
              m_standing_max_accel_x = x_config["max_accel"].get<double>();
            }
            if (x_config.contains("max_rate")) {
              m_standing_max_rate_x = x_config["max_rate"].get<double>();
            }
            if (x_config.contains("deadband")) {
              m_standing_deadband_x = x_config["deadband"].get<double>();
            }
            if (x_config.contains("integral_limit")) {
              m_standing_integral_limit_x = x_config["integral_limit"].get<double>();
            }
            if (x_config.contains("output_limit")) {
              m_standing_output_limit_x = x_config["output_limit"].get<double>();
            }
          }

          // YZ-axis configuration
          if (standing_config.contains("yz_axis")) {
            const Json_de &yz_config = standing_config["yz_axis"];

            if (yz_config.contains("pid_p")) {
              m_standing_pid_p_yz = yz_config["pid_p"].get<double>();
            }
            if (yz_config.contains("pid_i")) {
              m_standing_pid_i_yz = yz_config["pid_i"].get<double>();
            }
            if (yz_config.contains("pid_d")) {
              m_standing_pid_d_yz = yz_config["pid_d"].get<double>();
            }
            if (yz_config.contains("ff_scale")) {
              m_standing_ff_scale_yz = yz_config["ff_scale"].get<double>();
            }
            if (yz_config.contains("max_accel")) {
              m_standing_max_accel_yz = yz_config["max_accel"].get<double>();
            }
            if (yz_config.contains("max_rate")) {
              m_standing_max_rate_yz = yz_config["max_rate"].get<double>();
            }
            if (yz_config.contains("deadband")) {
              m_standing_deadband_yz = yz_config["deadband"].get<double>();
            }
            if (yz_config.contains("integral_limit")) {
              m_standing_integral_limit_yz = yz_config["integral_limit"].get<double>();
            }
            if (yz_config.contains("output_limit")) {
              m_standing_output_limit_yz = yz_config["output_limit"].get<double>();
            }
          }

          // Read throttle control parameters
          if (standing_config.contains("throttle")) {
            const Json_de &throttle_config = standing_config["throttle"];

            if (throttle_config.contains("throttle_max")) {
              m_standing_throttle_max = throttle_config["throttle_max"].get<double>();
            }
            if (throttle_config.contains("throttle_min")) {
              m_standing_throttle_min = throttle_config["throttle_min"].get<double>();
            }
            if (throttle_config.contains("throttle_boundary_threshold")) {
              m_standing_throttle_boundary_threshold = throttle_config["throttle_boundary_threshold"].get<double>();
            }
            if (throttle_config.contains("throttle_boundary_reduction")) {
              m_standing_throttle_boundary_reduction = throttle_config["throttle_boundary_reduction"].get<double>();
            }
          }
        }

        // Down-camera tracking configuration (MV-0035)
        if (quad_config.contains("down")) {
          const Json_de &down_config = quad_config["down"];

          if (down_config.contains("pos_gain_per_s")) {
            m_down_track_params.pos_gain_per_s = down_config["pos_gain_per_s"].get<double>();
          }
          if (down_config.contains("max_speed_mps")) {
            m_down_track_params.max_speed_mps = down_config["max_speed_mps"].get<double>();
          }
          if (down_config.contains("rate_ff_gain")) {
            m_down_track_params.rate_ff_gain = down_config["rate_ff_gain"].get<double>();
          }
          if (down_config.contains("rate_tau_s")) {
            m_down_track_params.rate_tau_s = down_config["rate_tau_s"].get<double>();
          }
          if (down_config.contains("err_tau_s")) {
            m_down_track_params.err_tau_s = down_config["err_tau_s"].get<double>();
          }
          if (down_config.contains("lean_deg_per_mps")) {
            m_down_track_params.lean_deg_per_mps = down_config["lean_deg_per_mps"].get<double>();
          }
          if (down_config.contains("max_lean_deg")) {
            m_down_track_params.max_lean_deg = down_config["max_lean_deg"].get<double>();
          }
          if (down_config.contains("deadband_m")) {
            m_down_track_params.deadband_m = down_config["deadband_m"].get<double>();
          }
          if (down_config.contains("range_min_m")) {
            m_down_track_params.range_min_m = down_config["range_min_m"].get<double>();
          }
          if (down_config.contains("range_max_m")) {
            m_down_track_params.range_max_m = down_config["range_max_m"].get<double>();
          }
        }
      }
    }
  }

  // Configure advanced PID controllers with loaded parameters
  m_standing_pid_x.setPID(m_standing_pid_p_x, m_standing_pid_i_x, m_standing_pid_d_x);
  m_standing_pid_x.setFeedforwardGain(m_standing_ff_scale_x);
  // Delta time will be set dynamically during tracking based on actual update rate
  m_standing_pid_x.setIntegralLimit(m_standing_integral_limit_x);
  m_standing_pid_x.setOutputLimit(m_standing_output_limit_x);

  m_standing_pid_yz.setPID(m_standing_pid_p_yz, m_standing_pid_i_yz, m_standing_pid_d_yz);
  m_standing_pid_yz.setFeedforwardGain(m_standing_ff_scale_yz);
  // Delta time will be set dynamically during tracking based on actual update rate
  m_standing_pid_yz.setIntegralLimit(m_standing_integral_limit_yz);
  m_standing_pid_yz.setOutputLimit(m_standing_output_limit_yz);
}

void CTrackerQuadLogic::onTrack(const double x, const double yz) {
  if (!isTrackingActive()) {
    return;
  }

  switch(m_tracking_camera_direction)
  {
    case TRACKING_CAMERA_DIRECTION_FRONT:
    {
      // MV-0036: the level-frame bearing computed from this message
      // plus the box size drive the aim/range behaviour - the image
      // deltas alone carry no range. Consume both: a cue the current
      // message did not refresh must not keep driving the drone - the
      // behaviour goes neutral on an invalid bearing (same contract
      // as the down mount, MV-0035 review)
      const TrackingBearing bearing = m_last_bearing;
      const double box_w = m_last_box_width;
      const double box_h = m_last_box_height;
      m_last_bearing.ok = false;
      m_last_box_width = 0.0;
      m_last_box_height = 0.0;
      trackingDroneFront(bearing, box_w, box_h);
    }
    break;

    case TRACKING_CAMERA_DIRECTION_UP:
    {
      m_tracking_type = TRACKING_STANDING;
      trackingStanding(x, yz);
    }
    break;

    case TRACKING_CAMERA_DIRECTION_DOWN:
    {
      // MV-0035: the level-frame bearing computed from this message
      // drives the behaviour - the image deltas alone cannot describe
      // a mount-corrected ground offset. Consume it: a cue the current
      // message did not refresh (bad offset, no camera, or a cleared
      // LOST/STOPPED state) must not keep driving the drone - the
      // behaviour goes neutral on an invalid bearing (MV-0035 review)
      m_tracking_type = TRACKING_STANDING;
      const TrackingBearing bearing = m_last_bearing;
      m_last_bearing.ok = false;
      trackingDroneDown(bearing);
    }
    break;
  }
}

/**
 * Tracking behaviour for the camera looking forward (MV-0036): a
 * range loop plus an aim replaces the old intercept logic. The
 * level-frame bearing steers the yaw (azimuth to 0) and the climb
 * (elevation to 0); the tracked box's frame fraction is the range
 * measurement the pitch holds at the aim's setpoint - KEEP at the box
 * size seen when tracking starts, FLY_TO to contact at the configured
 * closing-speed limit, FLY_AWAY back to the far setpoint. The demands
 * go out through the one ALT_HOLD stick mapping (MV-0042/53/54).
 */
void CTrackerQuadLogic::trackingDroneFront(const TrackingBearing &bearing,
                                           const double box_w,
                                           const double box_h) {
#ifdef DEBUG
  std::cout << "trackingDroneFront" << std::endl;
#endif

  // measured update interval (GL-0404 C15): the behaviour integrates
  // and filters against the real elapsed time, not a fixed period
  const uint64_t now = get_time_usec_monotonic();
  const double dt = de::fcb::depilot::measuredPidDt(
      now, m_front_last_update_us, 0.1, 1.0);
  m_front_last_update_us = now;

  const FrontTrackDemand demand =
      frontTrackUpdate(bearing, box_w, box_h, dt, m_front_track_params,
                       m_front_track_state);

  sendFrontTrackSticks(demand);
}

/**
 * The same ALT_HOLD mapping the down behaviour uses (MV-0035), on the
 * front behaviour output: roll always neutral (a copter yaws onto the
 * target, it does not translate sideways), pitch from the forward
 * lean demand, yaw from the yaw-rate demand, throttle from the climb
 * demand - a zero demand lands all four channels on their neutrals,
 * the "output goes to neutral" of the lost-target case.
 */
void CTrackerQuadLogic::sendFrontTrackSticks(const FrontTrackDemand &demand) {
  const RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map =
      m_fcbMain2.getRCChannelsMapInfo();
  const ANDRUAV_VEHICLE_INFO &vehicle_info =
      m_fcbMain2.getAndruavVehicleInfo();

  const de::fcb::depilot::AltHoldStickParams &stick_params =
      de::fcb::depilot::altHoldStickConfig().stick_params;

  uint16_t roll_pwm, pitch_pwm;
  de::fcb::depilot::rollPitchPwmForLeanAngles(
      stick_params, 0.0, demand.pitch_deg, roll_pwm, pitch_pwm);
  const uint16_t yaw_pwm =
      de::fcb::depilot::yawPwmForYawRate(stick_params,
                                       demand.yaw_rate_degs);
  const uint16_t throttle_pwm =
      de::fcb::depilot::throttlePwmForClimbRate(stick_params,
                                              demand.climb_rate_ms);

  // values: [0,1000] with 500 neutral - trackingChannelValueFromPwm is
  // the inverse of the wire scale updateTrackingControlChannels
  // applies, so the FC receives exactly the stick PWMs above
  int16_t rc_channels[RC_CHANNEL_TRACKING_COUNT];
  rc_channels[RC_CHANNEL_TRACKING_ROLL] = trackingChannelValueFromPwm(
      roll_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_roll],
      vehicle_info.rc_channels_max[rc_map.rcmap_roll],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_roll]);
  rc_channels[RC_CHANNEL_TRACKING_PITCH] = trackingChannelValueFromPwm(
      pitch_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_pitch],
      vehicle_info.rc_channels_max[rc_map.rcmap_pitch],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_pitch]);
  rc_channels[RC_CHANNEL_TRACKING_YAW] = trackingChannelValueFromPwm(
      yaw_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_yaw],
      vehicle_info.rc_channels_max[rc_map.rcmap_yaw],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_yaw]);
  rc_channels[RC_CHANNEL_TRACKING_THROTTLE] = trackingChannelValueFromPwm(
      throttle_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_throttle],
      vehicle_info.rc_channels_max[rc_map.rcmap_throttle],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_throttle]);

#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT << "trackingDroneFront >> "
            << _LOG_CONSOLE_BOLD_TEXT
            << " yaw_rate:" << _INFO_CONSOLE_BOLD_TEXT << demand.yaw_rate_degs
            << _LOG_CONSOLE_BOLD_TEXT
            << " climb_rate:" << _INFO_CONSOLE_BOLD_TEXT << demand.climb_rate_ms
            << _LOG_CONSOLE_BOLD_TEXT
            << " vel_fwd:" << _INFO_CONSOLE_BOLD_TEXT << demand.vel_fwd_mps
            << _LOG_CONSOLE_BOLD_TEXT
            << " pitch_deg:" << _INFO_CONSOLE_BOLD_TEXT << demand.pitch_deg
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  m_fcbMain2.updateTrackingControlChannels(rc_channels);
}

/**
  x,y: original data (-0.5,0.5)
*/
void CTrackerQuadLogic::trackingStanding(const double x, const double yz) {
#ifdef DEBUG
  std::cout << "trackingStanding (Advanced PID)" << std::endl;
#endif

  // Update rate tracking for feedback
  const uint64_t now = get_time_usec_monotonic();
  if (m_last_rate_time > 0) {
    const double dt = (now - m_last_rate_time) / 1000000.0; // seconds
    if (dt <= 0.05) {  // If dt is too small, skip update and keep last RC values
      return;
    }
    
    // Set dynamic delta time for PID controllers based on actual update rate
    m_standing_pid_x.setDeltaTime(dt);
    m_standing_pid_yz.setDeltaTime(dt);
    
    m_current_rate_x = (x - m_last_x_for_rate) / dt;
    m_current_rate_yz = (yz - m_last_yz_for_rate) / dt;
    m_last_x_for_rate = x;
    m_last_yz_for_rate = yz;
    m_last_rate_time = now;
  } else {
    // Initialize rate tracking
    m_last_x_for_rate = x;
    m_last_yz_for_rate = yz;
    m_last_rate_time = now;
    m_current_rate_x = 0.0;
    m_current_rate_yz = 0.0;
    
    // Set initial delta time for PID controllers (use reasonable default)
    const double initial_dt = 0.01; // 10ms default
    m_standing_pid_x.setDeltaTime(initial_dt);
    m_standing_pid_yz.setDeltaTime(initial_dt);
  }

  // Calculate position errors (target is center: 0,0)
  const double error_x = x; // Negative because drone needs to move opposite to detected position
  const double error_yz = yz;

  // Apply deadband
  const double filtered_error_x = (std::abs(error_x) < m_standing_deadband_x) ? 0.0 : error_x;
  const double filtered_error_yz = (std::abs(error_yz) < m_standing_deadband_yz) ? 0.0 : error_yz;

  // Use sqrt_controller to compute desired rates
  const double desired_rate_x = de::fcb::depilot::CAdvancedPIDController::sqrt_controller(
      filtered_error_x, m_standing_pid_p_x, m_standing_max_accel_x, m_standing_max_rate_x);
  const double desired_rate_yz = de::fcb::depilot::CAdvancedPIDController::sqrt_controller(
      filtered_error_yz, m_standing_pid_p_yz, m_standing_max_accel_yz, m_standing_max_rate_yz);

  // Calculate rate errors (desired vs actual)
  const double rate_error_x = desired_rate_x - m_current_rate_x;
  const double rate_error_yz = desired_rate_yz - m_current_rate_yz;

  // Use advanced PID controllers to compute control outputs
  // Pass desired rate as feedforward for better responsiveness
  const double control_x = m_standing_pid_x.calculate(rate_error_x, desired_rate_x);
  const double control_yz = m_standing_pid_yz.calculate(rate_error_yz, desired_rate_yz);

  // Convert control outputs (+-output_limit) into RC_CHANNEL_TRACKING space
  // [0,1000] with 500 as neutral, same convention used everywhere else.
  const int tracking_x = static_cast<int>(std::clamp(500.0 + control_x, 0.0, 1000.0));
  const int tracking_yz = static_cast<int>(std::clamp(500.0 + control_yz, 0.0, 1000.0));

  // Calculate throttle based on target position
  // Use maximum absolute position to determine if target is near boundaries
  const double max_position = std::max(std::abs(x), std::abs(yz));

  double throttle_scale;
  if (max_position > m_standing_throttle_boundary_threshold) {
    // Target near edge - reduce throttle to allow centering
    throttle_scale = m_standing_throttle_boundary_reduction;
  } else {
    // Target centered - full throttle to approach
    throttle_scale = 1.0;
  }

  // Calculate throttle value (RC_CHANNEL_TRACKING space [0,1000]) and clamp
  // to configured range.
  double throttle = m_standing_throttle_min +
    (m_standing_throttle_max - m_standing_throttle_min) * throttle_scale;
  throttle = std::clamp(throttle, m_standing_throttle_min, m_standing_throttle_max);
  const int tracking_throttle = static_cast<int>(std::clamp(throttle, 0.0, 1000.0));

  // value: [0,1000] IMPORTANT: SKIP_RC_CHANNEL (-999) means channel release
  // 'R': Rudder, 'T': Throttle, 'A': Aileron, 'E': Elevator
  int16_t rc_channels[RC_CHANNEL_TRACKING_COUNT];
  std::fill_n(rc_channels, RC_CHANNEL_TRACKING_COUNT, SKIP_RC_CHANNEL);
  rc_channels[RC_CHANNEL_TRACKING_ROLL] = tracking_x;
  rc_channels[RC_CHANNEL_TRACKING_PITCH] = tracking_yz;
  rc_channels[RC_CHANNEL_TRACKING_YAW] = 500;
  rc_channels[RC_CHANNEL_TRACKING_THROTTLE] = tracking_throttle;

#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT << "trackingStanding (Advanced PID) >> "  << std::endl
            << _LOG_CONSOLE_BOLD_TEXT
            << " error_x:" << _INFO_CONSOLE_BOLD_TEXT << error_x
            << _LOG_CONSOLE_BOLD_TEXT
            << " error_yz:" << _INFO_CONSOLE_BOLD_TEXT << error_yz << std::endl
            << _LOG_CONSOLE_BOLD_TEXT
            << "m_current_rate_x:" << _INFO_CONSOLE_BOLD_TEXT << m_current_rate_x 
            << _LOG_CONSOLE_BOLD_TEXT
            << " desired_rate_x:" << _INFO_CONSOLE_BOLD_TEXT << desired_rate_x << std::endl
            << _LOG_CONSOLE_BOLD_TEXT
            << " desired_rate_yz:" << _INFO_CONSOLE_BOLD_TEXT << desired_rate_yz << std::endl
            << _LOG_CONSOLE_BOLD_TEXT
            << " control_x:" << _INFO_CONSOLE_BOLD_TEXT << control_x
            << _LOG_CONSOLE_BOLD_TEXT
            << " control_yz:" << _INFO_CONSOLE_BOLD_TEXT << control_yz
            << _LOG_CONSOLE_BOLD_TEXT
            << " max_position:" << _INFO_CONSOLE_BOLD_TEXT << max_position  << std::endl
            << _LOG_CONSOLE_BOLD_TEXT
            << " throttle_scale:" << _INFO_CONSOLE_BOLD_TEXT << throttle_scale
            << _LOG_CONSOLE_BOLD_TEXT
            << " tracking_roll:" << _INFO_CONSOLE_BOLD_TEXT << tracking_x
            << _LOG_CONSOLE_BOLD_TEXT
            << " tracking_pitch:" << _INFO_CONSOLE_BOLD_TEXT << tracking_yz
            << _LOG_CONSOLE_BOLD_TEXT
            << " tracking_throttle:" << _INFO_CONSOLE_BOLD_TEXT << tracking_throttle
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  m_fcbMain2.updateTrackingControlChannels(rc_channels);
}
/**
 * Tracking behaviour for the camera looking down (MV-0035): keeps the
 * drone above the target in ALT_HOLD. The level-frame bearing plus the
 * altitude gives the horizontal error in the body frame; the behaviour
 * unit (fcb_tracking_down_logic.hpp) turns it into body velocity
 * demands and lean angles, and the single ALT_HOLD stick mapping
 * (MV-0042/53/54) changes them into sticks. Throttle and yaw stay
 * neutral so ALT_HOLD holds the altitude and the heading.
 */
void CTrackerQuadLogic::trackingDroneDown(const TrackingBearing &bearing) {
#ifdef DEBUG
  std::cout << "trackingDroneDown" << std::endl;
#endif

  // measured update interval (GL-0404 C15): the behaviour integrates
  // and filters against the real elapsed time, not a fixed period
  const uint64_t now = get_time_usec_monotonic();
  const double dt = de::fcb::depilot::measuredPidDt(
      now, m_down_last_update_us, 0.1, 1.0);
  m_down_last_update_us = now;

  // the range of this mount is the altitude above the ground
  const double altitude_m = mavlinksdk::CVehicle::getInstance()
                                .getMsgGlobalPositionInt()
                                .relative_alt /
                            1000.0;

  const DownTrackDemand demand =
      downTrackUpdate(bearing, altitude_m, dt, m_down_track_params,
                      m_down_track_state);

  sendDownTrackSticks(demand);
}

/**
 * One ALT_HOLD mapping for the down behaviour output (MV-0035): the
 * velocity demands already became lean angles in the behaviour unit;
 * rollPitchPwmForLeanAngles is the exact combined inverse for the two
 * coupled axes, and a zero demand lands all four channels on their
 * neutrals - the "output goes to neutral" of the lost-target case.
 */
void CTrackerQuadLogic::sendDownTrackSticks(const DownTrackDemand &demand) {
  const RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map =
      m_fcbMain2.getRCChannelsMapInfo();
  const ANDRUAV_VEHICLE_INFO &vehicle_info =
      m_fcbMain2.getAndruavVehicleInfo();

  const de::fcb::depilot::AltHoldStickParams &stick_params =
      de::fcb::depilot::altHoldStickConfig().stick_params;

  uint16_t roll_pwm, pitch_pwm;
  de::fcb::depilot::rollPitchPwmForLeanAngles(
      stick_params, demand.roll_deg, demand.pitch_deg, roll_pwm,
      pitch_pwm);
  const uint16_t yaw_pwm =
      de::fcb::depilot::yawPwmForYawRate(stick_params, 0.0);
  const uint16_t throttle_pwm =
      de::fcb::depilot::throttlePwmForClimbRate(stick_params, 0.0);

  // values: [0,1000] with 500 neutral - trackingChannelValueFromPwm is
  // the inverse of the wire scale updateTrackingControlChannels
  // applies, so the FC receives exactly the stick PWMs above
  int16_t rc_channels[RC_CHANNEL_TRACKING_COUNT];
  rc_channels[RC_CHANNEL_TRACKING_ROLL] = trackingChannelValueFromPwm(
      roll_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_roll],
      vehicle_info.rc_channels_max[rc_map.rcmap_roll],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_roll]);
  rc_channels[RC_CHANNEL_TRACKING_PITCH] = trackingChannelValueFromPwm(
      pitch_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_pitch],
      vehicle_info.rc_channels_max[rc_map.rcmap_pitch],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_pitch]);
  rc_channels[RC_CHANNEL_TRACKING_YAW] = trackingChannelValueFromPwm(
      yaw_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_yaw],
      vehicle_info.rc_channels_max[rc_map.rcmap_yaw],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_yaw]);
  rc_channels[RC_CHANNEL_TRACKING_THROTTLE] = trackingChannelValueFromPwm(
      throttle_pwm, vehicle_info.rc_channels_min[rc_map.rcmap_throttle],
      vehicle_info.rc_channels_max[rc_map.rcmap_throttle],
      vehicle_info.rc_channels_reverse[rc_map.rcmap_throttle]);

#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT << "trackingDroneDown >> "
            << _LOG_CONSOLE_BOLD_TEXT
            << " vel_fwd:" << _INFO_CONSOLE_BOLD_TEXT << demand.vel_fwd_mps
            << _LOG_CONSOLE_BOLD_TEXT
            << " vel_right:" << _INFO_CONSOLE_BOLD_TEXT
            << demand.vel_right_mps << _LOG_CONSOLE_BOLD_TEXT
            << " pitch_deg:" << _INFO_CONSOLE_BOLD_TEXT << demand.pitch_deg
            << _LOG_CONSOLE_BOLD_TEXT
            << " roll_deg:" << _INFO_CONSOLE_BOLD_TEXT << demand.roll_deg
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif

  m_fcbMain2.updateTrackingControlChannels(rc_channels);
}
