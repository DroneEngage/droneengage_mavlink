#ifndef FCB_TRACKING_CAMERA_STORE_H_
#define FCB_TRACKING_CAMERA_STORE_H_

/**
 * @file fcb_tracking_camera_store.hpp
 * @brief thread-safe holder for the tracking camera resolution state
 *  (MV-0052).
 *
 *  Two threads touch this state in CTrackingManager:
 *   - the scheduler thread (CFCBMain::loopScheduler, ~5 s cadence):
 *     reloadParametersIfConfigChanged re-reads the module JSON and
 *     reloads the registry file - CCameraRegistry::load clears and
 *     refills the camera map and the active key is reset;
 *   - the bus receive thread (de_comm onReceive ->
 *     fcb_andruav_message_parser): onTrackMessage / onStatusChanged
 *     resolve cam_id through updateTrackingCamera, which reads the
 *     registry map, the direction and the active key.
 *  onStatusChanged can also run on the scheduler thread
 *  (CDEPilotTracking::stopTracking), so the direction store is guarded
 *  too.
 *
 *  Before MV-0052 none of this was synchronized: a std::map::find on
 *  the bus thread during load()'s clear()+refill, or a read of the
 *  active key during clear(), is undefined behaviour (a ThreadSanitizer
 *  run on the pre-fix pattern reports the races). The store puts one
 *  mutex around the whole state; resolve + key-compare + key-adopt run
 *  inside the same critical section so a reload cannot slip between a
 *  resolve and the active-key update (that interleave would leave the
 *  key marked current while the mount it names came from the old
 *  registry).
 *
 *  The config reload semantics are unchanged: the registry file and
 *  the default FOV are re-read on every reload and the active key is
 *  invalidated so the next resolve re-pushes the camera - an edited
 *  mount/FOV applies without a cam change.
 *
 *  Pure header: no bus, no module state - unit-testable standalone.
 */

#include <mutex>
#include <string>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_libs/camera_registry.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"

#include "fcb_tracking_camera.hpp"

namespace de
{
namespace fcb
{
namespace tracking
{

    class CTrackingCameraStore
    {
    public:
        /**
         * @brief re-read the tracking camera config (registry path +
         *  default FOV) and reload the registry file; the active key is
         *  invalidated so the next resolveForPush re-pushes the camera.
         *  Runs under the lock - a concurrent resolveForPush sees the
         *  state either fully before or fully after the reload.
         * @param jsonConfig the module config JSON
         * @param err        out: the registry load error text
         * @return m_registry_loaded - false when no registry path is
         *  configured or the file failed to load (the direction preset
         *  keeps tracking working then)
         */
        bool reloadFromConfig (const nlohmann::json& jsonConfig, std::string& err)
        {
            std::lock_guard<std::mutex> lock(m_mutex);

            std::string registry_path;
            trackingCameraConfigFromJson(jsonConfig, registry_path, m_default_camera);

            // the registry file and the default FOV may have changed:
            // forget the active key so the next resolve re-resolves and
            // re-pushes - an edited mount/FOV applies without a cam change
            m_active_key.clear();

            if (registry_path.empty())
            {
                m_registry_loaded = false;
                m_registry_path.clear();
                err.clear();
                return false;
            }

            m_registry_path = registry_path;
            m_registry_loaded = m_registry.load(registry_path, err);
            return m_registry_loaded;
        }

        /// bus-side store of the last direction field b (1044); also
        /// reachable from the scheduler thread via stopTracking, so it
        /// takes the lock like everything else
        void setDirection (const uint8_t direction)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_direction = direction;
        }

        uint8_t direction () const
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_direction;
        }

        /**
         * @brief resolve cam_id to a camera+mount source and update the
         *  active key, atomically.
         * @param key_changed out: true when the resolved key differs
         *  from the active key (which it then replaces) - the caller
         *  must push the source to the tracker logic
         */
        TrackingCameraSource resolveForPush (const std::string& cam_id, bool& key_changed)
        {
            std::lock_guard<std::mutex> lock(m_mutex);

            const TrackingCameraSource source = resolveTrackingCamera(
                cam_id, m_direction,
                m_registry_loaded ? &m_registry.cameras() : nullptr,
                m_default_camera);

            key_changed = source.ok && (source.key != m_active_key);
            if (key_changed)
            {
                m_active_key = source.key;
            }
            return source;
        }

    private:
        /// one lock for the whole camera-resolution state: the reload
        /// path (scheduler thread) and the message path (bus receive
        /// thread) both take it - MV-0052
        mutable std::mutex m_mutex;

        de::camera::CCameraRegistry m_registry;
        bool m_registry_loaded = false;
        std::string m_registry_path;
        de::geo::GeoCameraParams m_default_camera;
        uint8_t m_direction = TRACKING_CAMERA_DIRECTION_FRONT;
        std::string m_active_key;
    };

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
