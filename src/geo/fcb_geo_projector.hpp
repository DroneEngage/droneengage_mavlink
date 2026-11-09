#ifndef FCB_GEO_PROJECTOR_H_
#define FCB_GEO_PROJECTOR_H_

/**
 * @brief Geo-referenced detections (P3-07), now a thin PoseSource over the
 * shared projector core (de_common de_libs/geo_projector_core.hpp).
 *
 * Subscribes to the perceivers' observation frames (obs, TYPE_AndruavMessage_AI_OBSERVATIONS,
 * 6546) and lets the core project every observation onto the ground and
 * fire "detect.detected". Advertises the "detect" namespace via the P3-01
 * CModule helpers. What is specific to a vehicle is the pose, supplied here:
 * a short ring buffer of MAVLink ATTITUDE / GLOBAL_POSITION_INT snapshots
 * aligned to the frame's capture time (obs "tm_capture", same monotonic
 * clock), plus the downward rangefinder when the ray is near vertical.
 */

#include <cstdint>
#include <deque>
#include <string>

#include <mavlink_sdk.h>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/de_libs/geo_projector_core.hpp"

namespace de
{
namespace fcb
{
namespace geo
{

    /// vehicle snapshot kept for latency-aligned projection
    struct GeoPoseSample
    {
        uint64_t t_mono_us = 0;
        de::geo::GeoAttitude att;
        de::geo::GeoPose     pose;
    };

    class CGeoProjector : public de::geo::IPoseSource
    {
        public:
            static CGeoProjector& getInstance()
            {
                static CGeoProjector instance;
                return instance;
            }

            CGeoProjector(CGeoProjector const&)        = delete;
            void operator=(CGeoProjector const&)       = delete;

        private:
            CGeoProjector();

        public:
            /// read the "geo_projection" config block; call once at init
            void init (const Json_de& config) { m_core.init(config); }

            /// ns "detect" advert; main.cpp registers it with the other
            /// de_mavlink adverts (one setCapabilities call per module)
            Json_de buildAdvert () const;

            /// call once the advert is registered (enables state publishing)
            void onAdvertised () { m_core.onAdvertised(true); }

            /// CAPABILITY_INVOKE for ns "detect" (invoke worker thread)
            Json_de onCapabilityInvoke (const std::string& id, const std::string& ns,
                                        const std::string& act, const Json_de& params,
                                        std::string& err);

            /// feed the pose ring buffer; call from CFCBMain::OnMessageReceived
            void onMavlinkMessage (const mavlink_message_t& mavlink_message);

            /// ~1 Hz housekeeping; call from CFCBMain::loopScheduler
            void tick () { m_core.tick(); }

            /// perception bus messages routed from the andruav parser
            void onAIStatus     (const Json_de& cmd) { m_core.onAIStatus(cmd); }       // 1077
            void onObservations (const Json_de& cmd) { m_core.onObservations(cmd, *this); }   // 6546

            bool isEnabled () const { return m_core.isEnabled(); }

            // de::geo::IPoseSource
            bool poseAt (const uint64_t t_frame_us, de::geo::GeoPoseFix& out) override;

        private:
            de::geo::CGeoProjectorCore m_core;

            /// 2 s window of pose snapshots
            std::deque<GeoPoseSample> m_samples;
            uint64_t m_last_sample_us = 0;
    };

} // namespace geo
} // namespace fcb
} // namespace de

#endif
