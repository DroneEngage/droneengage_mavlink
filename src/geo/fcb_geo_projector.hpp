#ifndef FCB_GEO_PROJECTOR_H_
#define FCB_GEO_PROJECTOR_H_

/**
 * @brief Geo-referenced AI detections (P3-07).
 *
 * Subscribes to the AI module's best-object stream
 * (TYPE_AndruavMessage_AI_Recognition_TargetLocation, 1078), projects the
 * bounding box onto the ground with geo_projection.hpp, and fires the
 * capability event "detect.detected". Advertises the "detect" namespace
 * (actions enable/disable, state enabled/last_fix_age_s) via the P3-01
 * CModule helpers.
 *
 * The vehicle attitude/position used for projection comes from a short
 * ring buffer of MAVLink snapshots so the pose matches the frame time
 * (1078 optional "tm" monotonic-us, else now - latency_ms).
 */

#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <mavlink_sdk.h>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

// shared pure projector (SU-04: moved into de_common)
#include "../de_common/helpers/geo_projection.hpp"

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

    class CGeoProjector
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CGeoProjector& getInstance()
            {
                static CGeoProjector instance;
                return instance;
            }

            CGeoProjector(CGeoProjector const&)        = delete;
            void operator=(CGeoProjector const&)       = delete;

        private:
            CGeoProjector() {}

        public:
            ~CGeoProjector() {}

        public:

            /// read the "geo_projection" config block; call once at init
            void init (const Json_de& config);

            /// ns "detect" advert; main.cpp registers it with the other
            /// de_mavlink adverts (one setCapabilities call per module)
            Json_de buildAdvert () const;

            /// call once the advert is registered (enables state publishing)
            inline void onAdvertised () { m_caps_advertised = true; }

            /// CAPABILITY_INVOKE for ns "detect" (invoke worker thread)
            Json_de onCapabilityInvoke (const std::string& id,
                                        const std::string& ns,
                                        const std::string& act,
                                        const Json_de& params,
                                        std::string& err);

            /// feed the pose ring buffer; call from CFCBMain::OnMessageReceived
            void onMavlinkMessage (const mavlink_message_t& mavlink_message);

            /// ~1 Hz housekeeping; call from CFCBMain::loopScheduler
            void tick ();

            /// AI bus messages routed from the andruav parser
            void onAIAction         (const Json_de& cmd);   // 1076
            void onAIStatus         (const Json_de& cmd);   // 1077
            void onAITargetLocation (const Json_de& cmd);   // 1078

            inline bool isEnabled () const { return m_config.enabled; }

        private:

            const GeoPoseSample* sampleAt (const uint64_t t_mono_us) const;
            void emitDetection (const double u, const double v,
                                const double bw, const double bh,
                                const double conf, const std::string& cls,
                                const uint64_t t_frame_us,
                                const bool has_tm);
            void setEnabled (const bool enabled);
            std::string selectedClassName () const;
            static const char* aiStateName (const int status);

        private:

            struct GeoProjectorConfig
            {
                bool   enabled        = false;
                double hfov_deg       = 62.2;
                double vfov_deg       = 48.8;
                double k1             = 0.0;
                double k2             = 0.0;
                double mount_pitch_deg = -90.0;
                double mount_yaw_deg  = 0.0;
                double mount_roll_deg = 0.0;
                int    latency_ms     = 150;
                double min_conf       = 0.6;
                double rate_hz        = 1.0;
                double sigma_att_deg  = 2.0;
                double sigma_alt_m    = 2.0;
            };

            GeoProjectorConfig m_config;

            /// 2 s window of pose snapshots
            std::deque<GeoPoseSample> m_samples;
            uint64_t m_last_sample_us = 0;

            /// class list learned from AI_Recognition_STATUS (a=4, c=names)
            std::vector<std::string> m_class_names;
            /// indices selected by AI_Recognition_ACTION (a=1, i=indices)
            std::vector<int> m_selected_indices;
            int  m_ai_status = -1;

            /// per-class throttle: rate + moved-or-5s gate
            struct ThrottleEntry
            {
                uint64_t last_sent_us = 0;
                double   last_lat = 0.0;
                double   last_lng = 0.0;
                double   last_unc_m = 0.0;
            };
            std::map<std::string, ThrottleEntry> m_throttle;

            uint64_t m_last_fix_us = 0;
            uint64_t m_last_state_pub_us = 0;
            bool     m_caps_advertised = false;
    };

} // namespace geo
} // namespace fcb
} // namespace de

#endif
