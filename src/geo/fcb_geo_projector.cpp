#include <chrono>
#include <cmath>
#include <iostream>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../defines.hpp"
#include "../fcb_facade.hpp"
#include "../version.h"
#include "fcb_geo_projector.hpp"

using namespace de::fcb::geo;

/// pose ring buffer depth (us) - covers latency_ms with margin
static constexpr uint64_t POSE_WINDOW_US   = 2000000;
/// don't store more than one sample per 20 ms
static constexpr uint64_t SAMPLE_PERIOD_US = 20000;
/// re-report a steady detection after this gap (us)
static constexpr uint64_t STEADY_RESEND_US = 5000000;


void CGeoProjector::init (const Json_de& config)
{
    if (!config.is_object()) return;

    m_config.enabled         = config.value("enabled",         m_config.enabled);
    m_config.hfov_deg        = config.value("hfov_deg",        m_config.hfov_deg);
    m_config.vfov_deg        = config.value("vfov_deg",        m_config.vfov_deg);
    m_config.mount_pitch_deg = config.value("mount_pitch_deg", m_config.mount_pitch_deg);
    m_config.mount_yaw_deg   = config.value("mount_yaw_deg",   m_config.mount_yaw_deg);
    m_config.mount_roll_deg  = config.value("mount_roll_deg",  m_config.mount_roll_deg);
    m_config.latency_ms      = config.value("latency_ms",      m_config.latency_ms);
    m_config.min_conf        = config.value("min_conf",        m_config.min_conf);
    m_config.rate_hz         = config.value("rate_hz",         m_config.rate_hz);
    m_config.sigma_att_deg   = config.value("sigma_att_deg",   m_config.sigma_att_deg);
    m_config.sigma_alt_m     = config.value("sigma_alt_m",     m_config.sigma_alt_m);
}


void CGeoProjector::setupCapabilities ()
{
    CFCBFacade& facade = CFCBFacade::getInstance();

    const Json_de actions =
    {
        {"enable",  {{"desc", "Turn the AI-detection ground projector on"}}},
        {"disable", {{"desc", "Turn the AI-detection ground projector off"}}}
    };

    const Json_de events =
    {
        {"detected", {
            {"desc", "An AI detection was projected to the ground"},
            {"payload", {
                {"class",   {{"type", "string"}, {"optional", true},
                             {"desc", "selected class name or null"}}},
                {"conf",    {{"type", "number"}}},
                {"pos",     {{"type", "geo"}, {"desc", "[lat,lng,0]"}}},
                {"unc_m",   {{"type", "number"}, {"desc", "~95% radius (m)"}}},
                {"range_m", {{"type", "number"}, {"desc", "horizontal distance (m)"}}},
                {"src",     {{"type", "enum"}, {"values", {"ai"}}}}
            }}
        }}
    };

    const Json_de state =
    {
        {"enabled",        {{"type", "bool"}}},
        {"ai",             {{"type", "enum"},
                            {"values", {"lost", "detected", "enabled", "disabled"}},
                            {"optional", true},
                            {"desc", "last AI_Recognition_STATUS seen"}}},
        {"last_fix_age_s", {{"type", "number"},
                            {"desc", "seconds since the last projected detection"}}}
    };

    const Json_de advert =
    {
        {"schema",  "de.cap/1"},
        {"ns",      "detect"},
        {"module",  "droneengage_mavlink"},
        {"ver",     std::string(version_string)},
        {"actions", actions},
        {"events",  events},
        {"state",   state}
    };

    if (!facade.setCapabilities({advert.dump()}))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "capability advert rejected for ns detect" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }

    facade.onInvoke([this](const std::string& id, const std::string& ns,
                           const std::string& act, const Json_de& params,
                           std::string& err) -> Json_de
    {
        return onCapabilityInvoke(id, ns, act, params, err);
    });

    m_caps_advertised = true;
}


Json_de CGeoProjector::onCapabilityInvoke (const std::string& id,
                                           const std::string& ns,
                                           const std::string& act,
                                           const Json_de& params,
                                           std::string& err)
{
    (void) id; (void) params;

    if (ns != "detect")
    {
        err = "unknown namespace " + ns;
        return Json_de::object();
    }

    if (act == "enable")
    {
        setEnabled(true);
        return {{"enabled", true}};
    }

    if (act == "disable")
    {
        setEnabled(false);
        return {{"enabled", false}};
    }

    err = "unknown action " + ns + "." + act;
    return Json_de::object();
}


void CGeoProjector::setEnabled (const bool enabled)
{
    if (m_config.enabled == enabled) return;
    m_config.enabled = enabled;

    if (m_caps_advertised)
    {
        CFCBFacade::getInstance().publishState("detect", {{"enabled", enabled}});
    }

    std::cout << _INFO_CONSOLE_BOLD_TEXT << "geo_projection: "
              << (enabled ? "enabled" : "disabled") << _NORMAL_CONSOLE_TEXT_
              << std::endl;
}


void CGeoProjector::onMavlinkMessage (const mavlink_message_t& mavlink_message)
{
    if (!m_config.enabled) return;

    if ((mavlink_message.msgid != MAVLINK_MSG_ID_ATTITUDE) &&
        (mavlink_message.msgid != MAVLINK_MSG_ID_GLOBAL_POSITION_INT))
        return;

    const uint64_t now = get_time_usec_monotonic();
    if (now - m_last_sample_us < SAMPLE_PERIOD_US) return;
    m_last_sample_us = now;

    const mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    const mavlink_attitude_t& att = vehicle.getMsgAttitude();
    const mavlink_global_position_int_t& pos = vehicle.getMsgGlobalPositionInt();

    GeoPoseSample s;
    s.t_mono_us     = now;
    s.att.roll_rad  = att.roll;
    s.att.pitch_rad = att.pitch;
    s.att.yaw_rad   = att.yaw;
    s.pose.lat_deg  = pos.lat / 1e7;
    s.pose.lng_deg  = pos.lon / 1e7;
    s.pose.rel_alt_m = pos.relative_alt / 1000.0;

    m_samples.push_back(s);
    while (!m_samples.empty() &&
           (now - m_samples.front().t_mono_us > POSE_WINDOW_US))
    {
        m_samples.pop_front();
    }
}


/**
 * ~1 Hz housekeeping from CFCBMain::loopScheduler: keep "last_fix_age_s"
 * current so the GCS sees the fix age growing between events.
 */
void CGeoProjector::tick ()
{
    if (!m_caps_advertised || !m_config.enabled) return;

    const uint64_t now = get_time_usec_monotonic();
    if (now - m_last_state_pub_us < 1000000) return;
    m_last_state_pub_us = now;

    if (m_last_fix_us == 0) return;

    CFCBFacade::getInstance().publishState(
        "detect", {{"last_fix_age_s", (now - m_last_fix_us) / 1e6}});
}


const GeoPoseSample* CGeoProjector::sampleAt (const uint64_t t_mono_us) const
{
    if (m_samples.empty()) return nullptr;

    const GeoPoseSample* best = &m_samples.front();
    uint64_t best_d = (t_mono_us > best->t_mono_us)
        ? t_mono_us - best->t_mono_us : best->t_mono_us - t_mono_us;

    for (const GeoPoseSample& s : m_samples)
    {
        const uint64_t d = (t_mono_us > s.t_mono_us)
            ? t_mono_us - s.t_mono_us : s.t_mono_us - t_mono_us;
        if (d < best_d)
        {
            best = &s;
            best_d = d;
        }
    }

    return best;
}


const char* CGeoProjector::aiStateName (const int status)
{
    switch (status)
    {
        case TrackingTarget_STATUS_AI_Recognition_LOST:      return "lost";
        case TrackingTarget_STATUS_AI_Recognition_DETECTED:  return "detected";
        case TrackingTarget_STATUS_AI_Recognition_ENABLED:   return "enabled";
        case TrackingTarget_STATUS_AI_Recognition_DISABLED:  return "disabled";
        default:                                             return "disabled";
    }
}


void CGeoProjector::onAIAction (const Json_de& cmd)
{
    // learn the selected classes: AI_Recognition_ACTION a=SEARCH, i=[indices]
    if (!cmd.contains("a") || !cmd["a"].is_number_integer()) return;
    if (cmd["a"].get<int>() != TrackingTarget_ACTION_AI_Recognition_SEARCH) return;
    if (!cmd.contains("i") || !cmd["i"].is_array()) return;

    m_selected_indices.clear();
    for (const Json_de& idx : cmd["i"])
    {
        if (idx.is_number_integer()) m_selected_indices.push_back(idx.get<int>());
    }
}


void CGeoProjector::onAIStatus (const Json_de& cmd)
{
    if (!cmd.contains("a") || !cmd["a"].is_number_integer()) return;
    const int a = cmd["a"].get<int>();

    if (a == TrackingTarget_STATUS_AI_Recognition_CLASS_LIST)
    {
        m_class_names.clear();
        if (cmd.contains("c") && cmd["c"].is_array())
        {
            for (const Json_de& n : cmd["c"])
            {
                if (n.is_string()) m_class_names.push_back(n.get<std::string>());
            }
        }
        return;
    }

    if (a == m_ai_status) return;
    m_ai_status = a;

    if (m_caps_advertised)
    {
        CFCBFacade::getInstance().publishState(
            "detect", {{"ai", aiStateName(a)}});
    }
}


void CGeoProjector::onAITargetLocation (const Json_de& cmd)
{
    if (!m_config.enabled) return;

    // best object box: b {x,y,w,h} 0..1 top-left corner; optional conf, tm
    if (!cmd.contains("b") || !cmd["b"].is_object()) return;
    const Json_de& b = cmd["b"];

    if (!b.contains("x") || !b["x"].is_number()) return;
    if (!b.contains("y") || !b["y"].is_number()) return;
    if (!b.contains("w") || !b["w"].is_number()) return;
    if (!b.contains("h") || !b["h"].is_number()) return;

    const double conf = b.value("conf", 1.0);
    if (conf < m_config.min_conf) return;

    const double bw = b["w"].get<double>();
    const double bh = b["h"].get<double>();
    const double u = geoBoxToCentered(b["x"].get<double>()) + bw / 2.0;
    const double v = geoBoxToCentered(b["y"].get<double>()) + bh / 2.0;

    const uint64_t now = get_time_usec_monotonic();
    uint64_t t_frame = now - (uint64_t) m_config.latency_ms * 1000;
    bool has_tm = false;
    if (b.contains("tm") && b["tm"].is_number())
    {
        t_frame = b["tm"].get<uint64_t>();
        has_tm = true;
    }

    emitDetection(u, v, bw, bh, conf, t_frame, has_tm);
}


void CGeoProjector::emitDetection (const double u, const double v,
                                   const double bw, const double bh,
                                   const double conf,
                                   const uint64_t t_frame_us,
                                   const bool has_tm)
{
    const GeoPoseSample* sample = sampleAt(t_frame_us);
    if (sample == nullptr)
    {
        #ifdef DDEBUG
        std::cout << "geo_projection: no pose sample for detection" << std::endl;
        #endif
        return;
    }

    // downward rangefinder when the ray is near vertical (handled inside
    // geoProjectToGround); getLidarAltitude reports cm
    double rangefinder_m = -1.0;
    mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    if (vehicle.hasLidarAltitude())
    {
        const mavlink_distance_sensor_t& lidar = vehicle.getLidarAltitude();
        if ((lidar.current_distance > lidar.min_distance) &&
            (lidar.current_distance < lidar.max_distance))
        {
            rangefinder_m = lidar.current_distance / 100.0;
        }
    }

    const GeoCameraParams cam  = {m_config.hfov_deg, m_config.vfov_deg};
    const GeoMountParams mount = {m_config.mount_pitch_deg,
                                  m_config.mount_yaw_deg,
                                  m_config.mount_roll_deg};

    const GeoProjectionResult r = geoProjectToGround(
        u, v, bw, bh, cam, mount, sample->att, sample->pose,
        m_config.sigma_att_deg, m_config.sigma_alt_m, rangefinder_m);
    if (!r.ok) return;

    // a successful projection counts as a fix even if the event is throttled
    const uint64_t now = get_time_usec_monotonic();
    m_last_fix_us = now;

    // per-class throttle: rate_hz cap + moved-or-5s gate
    const std::string cls = selectedClassName();
    ThrottleEntry& te = m_throttle[cls.empty() ? "*" : cls];

    const uint64_t period_us = (m_config.rate_hz > 0.0)
        ? (uint64_t) (1000000.0 / m_config.rate_hz) : 0;
    // re-emit when the fix moved by more than the PREVIOUS uncertainty
    const double move_gate_m = (te.last_unc_m > 0.0) ? te.last_unc_m : r.unc_m;
    const bool moved =
        geoDistanceM(te.last_lat, te.last_lng, r.lat, r.lng) > move_gate_m;
    const bool steady_timeout = (now - te.last_sent_us) >= STEADY_RESEND_US;

    if ((te.last_sent_us != 0) &&
        ((now - te.last_sent_us < period_us) || (!moved && !steady_timeout)))
    {
        return;
    }

    te.last_sent_us = now;
    te.last_lat = r.lat;
    te.last_lng = r.lng;
    te.last_unc_m = r.unc_m;

    Json_de payload =
    {
        {"conf",    conf},
        {"pos",     {r.lat, r.lng, 0}},
        {"unc_m",   r.unc_m},
        {"range_m", r.ground_range_m},
        {"src",     "ai"}
    };
    if (!cls.empty())
    {
        payload["class"] = cls;
    }
    else
    {
        payload["class"] = nullptr;
    }

    CFCBFacade::getInstance().fireEvent("detect", "detected", payload);
    m_last_state_pub_us = now;

    #ifdef DEBUG
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "detect.detected "
              << (cls.empty() ? "?" : cls) << " @ " << r.lat << "," << r.lng
              << " range=" << r.ground_range_m << " unc=" << r.unc_m
              << (has_tm ? " (tm)" : "") << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
}


std::string CGeoProjector::selectedClassName () const
{
    // the class name only when exactly one class is selected and its name
    // is known from the class-list traffic
    if (m_selected_indices.size() != 1) return std::string();
    const int idx = m_selected_indices[0];
    if ((idx < 0) || (idx >= (int) m_class_names.size())) return std::string();
    return m_class_names[idx];
}
