#include <iostream>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_facade.hpp"
#include "../version.h"
#include "fcb_geo_projector.hpp"

using namespace de::fcb::geo;

/// pose ring buffer depth (us) - covers the frame time window with margin
static constexpr uint64_t POSE_WINDOW_US   = 2000000;
/// don't store more than one sample per 20 ms
static constexpr uint64_t SAMPLE_PERIOD_US = 20000;


CGeoProjector::CGeoProjector ()
{
    m_core.fn_now_us        = []() { return get_time_usec_monotonic(); };
    m_core.fn_publish_state = [](const Json_de& s) { CFCBFacade::getInstance().publishState(de::geo::GEO_CAP_NS, s); };
    m_core.fn_fire_event    = [](const Json_de& p) { CFCBFacade::getInstance().fireEvent(de::geo::GEO_CAP_NS, de::geo::GEO_CAP_EVENT_DETECTED, p); };
    m_core.fn_log_error     = [](const std::string& line)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << line << _NORMAL_CONSOLE_TEXT_ << std::endl;
    };
}


Json_de CGeoProjector::buildAdvert () const
{
    return m_core.buildAdvert("droneengage_mavlink", std::string(version_string));
}


Json_de CGeoProjector::onCapabilityInvoke (const std::string&, const std::string& ns,
                                           const std::string& act, const Json_de&, std::string& err)
{
    const bool was = m_core.isEnabled();
    const Json_de result = m_core.invoke(ns, act, err);

    if (err.empty() && (was != m_core.isEnabled()))
    {
        std::cout << _INFO_CONSOLE_BOLD_TEXT << "geo_projection: "
                  << (m_core.isEnabled() ? "enabled" : "disabled") << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    return result;
}


void CGeoProjector::onMavlinkMessage (const mavlink_message_t& mavlink_message)
{
    if (!m_core.isEnabled()) return;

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
    s.t_mono_us      = now;
    s.att            = {att.roll, att.pitch, att.yaw};
    s.pose           = {pos.lat / 1e7, pos.lon / 1e7, pos.relative_alt / 1000.0};

    m_samples.push_back(s);
    while (!m_samples.empty() && (now - m_samples.front().t_mono_us > POSE_WINDOW_US))
    {
        m_samples.pop_front();
    }
}


bool CGeoProjector::poseAt (const uint64_t t_frame_us, de::geo::GeoPoseFix& out)
{
    if (m_samples.empty()) return false;

    // the sample closest in time to the frame
    const GeoPoseSample* best = &m_samples.front();
    uint64_t best_d = UINT64_MAX;
    for (const GeoPoseSample& s : m_samples)
    {
        const uint64_t d = (t_frame_us > s.t_mono_us) ? t_frame_us - s.t_mono_us : s.t_mono_us - t_frame_us;
        if (d < best_d) { best = &s; best_d = d; }
    }
    out.att  = best->att;
    out.pose = best->pose;

    // downward rangefinder when the ray is near vertical (used inside geoProjectToGround); lidar reports cm
    out.rangefinder_m = -1.0;
    mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    if (vehicle.hasLidarAltitude())
    {
        const mavlink_distance_sensor_t& lidar = vehicle.getLidarAltitude();
        if ((lidar.current_distance > lidar.min_distance) && (lidar.current_distance < lidar.max_distance))
        {
            out.rangefinder_m = lidar.current_distance / 100.0;
        }
    }
    return true;
}
