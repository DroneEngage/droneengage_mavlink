#ifndef FCB_TRACKING_CAMERA_H_
#define FCB_TRACKING_CAMERA_H_

/**
 * @file fcb_tracking_camera.hpp
 * @brief bus-free camera resolution for tracking (MV-0033): turns the
 *  `cam` id the tracker stamps on 1043/1044 into the intrinsics and mount
 *  the geometry unit (fcb_tracking_geometry.hpp) needs.
 *
 *  Resolution order:
 *   1. `cam` names an entry in the per-unit camera registry (de_common
 *      de_libs/camera_registry.hpp - the same table geo_projection uses):
 *      intrinsics and mount come from that entry.
 *   2. no `cam`, no registry, or an unknown cam_id: a legacy preset from
 *      the direction field b (front = pitch 0, back = yaw 180,
 *      down = pitch -90, up = pitch +90) with a default FOV from the
 *      config - an old de_tracker keeps working unchanged.
 *
 *  TrackingCameraSource::key identifies "what drives the geometry" - the
 *  manager compares it between messages: a different key means the mount
 *  changed and the controllers reset. A registry hit keys on the cam_id;
 *  a preset keys on the direction (plus the unresolved cam_id when one
 *  was sent, so a cam switch between two unknown cameras still resets).
 *
 *  Wire helpers recover the image offset the geometry wants (camera
 *  frame, x right, y down, centred -0.5..0.5). The `box` field carries
 *  the RAW sensor rectangle [x,y,w,h] top-left 0..1; the deltas in `t`
 *  are already mount-corrected by de_tracker for camera_orientation,
 *  camera_flipped and the direction mapping (tracker_main.cpp onTrack).
 *  The frame rule (MV-0050): a registry mount owns the whole camera
 *  attitude incl. roll, so the raw box centre is its input and no
 *  tracker-side correction may be applied on top; a direction preset
 *  cannot express sensor rotation, so the deltas carry the position and
 *  the box supplies only the size.
 *
 *  The FOV axis rule (MV-0057): the FOV applied to an offset must be
 *  measured in the same frame as the offset. The deltas live in the
 *  corrected frame - for camera_orientation 90/270 (wire `o`) the
 *  corrected x axis is the raw sensor vertical, so the sensor vfov
 *  spans it, not the hfov. The deltas path then reports
 *  fov_axes_swapped and hands the box size back in the corrected frame
 *  (w/h exchanged); the raw box centre a registry mount uses stays in
 *  sensor axes.
 *
 *  Pure header: no bus, no module state - unit-testable standalone.
 */

#include <algorithm>
#include <map>
#include <string>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_libs/camera_registry.hpp"
#include "../de_common/de_libs/geo_projection.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"

namespace de
{
namespace fcb
{
namespace tracking
{

    /// the camera+mount a tracking stream currently resolves to
    struct TrackingCameraSource
    {
        bool ok = false;
        /// true when intrinsics+mount came from a registry entry
        bool from_registry = false;
        /// cam_id on the wire ("" when none was sent)
        std::string cam_id;
        /// identity of the resolved source - a change means a new mount
        std::string key;
        de::geo::GeoCameraParams camera;
        de::geo::GeoMountParams  mount;
    };

    /// legacy mount preset for a TRACKING_CAMERA_DIRECTION_* value;
    /// unknown/none falls back to front (the tracker's default direction)
    inline de::geo::GeoMountParams trackingMountPreset (const uint8_t direction)
    {
        de::geo::GeoMountParams mount;
        switch (direction)
        {
            case TRACKING_CAMERA_DIRECTION_FRONT: mount.pitch_deg =   0.0; break;
            case TRACKING_CAMERA_DIRECTION_BACK:  mount.yaw_deg   = 180.0;
                                                  mount.pitch_deg =   0.0; break;
            case TRACKING_CAMERA_DIRECTION_DOWN:  mount.pitch_deg = -90.0; break;
            case TRACKING_CAMERA_DIRECTION_UP:    mount.pitch_deg =  90.0; break;
            default:                              mount.pitch_deg =   0.0; break;
        }
        return mount;
    }

    /// registry entry -> source: hfov from the stored value or fx, vfov
    /// from fy, k1/k2 from the first OpenCV distortion coefficients
    /// (same mapping geo_projector_core::entryFromRegistry applies)
    inline TrackingCameraSource trackingCameraFromRegistry (
        const std::string& cam_id, const de::camera::CameraRegistryEntry& entry)
    {
        TrackingCameraSource source;
        source.ok = true;
        source.from_registry = true;
        source.cam_id = cam_id;
        source.key = "cam:" + cam_id;
        source.camera.hfov_deg = entry.hfovDeg();
        source.camera.vfov_deg = entry.vfovDeg();
        if (entry.distortion.size() > 0) source.camera.k1 = entry.distortion[0];
        if (entry.distortion.size() > 1) source.camera.k2 = entry.distortion[1];
        source.mount.pitch_deg = entry.mount_pitch_deg;
        source.mount.yaw_deg   = entry.mount_yaw_deg;
        source.mount.roll_deg  = entry.mount_roll_deg;
        return source;
    }

    /// direction preset -> source: default FOV camera on the legacy mount
    inline TrackingCameraSource trackingCameraPreset (
        const uint8_t direction, const std::string& cam_id,
        const de::geo::GeoCameraParams& default_cam)
    {
        TrackingCameraSource source;
        source.ok = true;
        source.from_registry = false;
        source.cam_id = cam_id;
        source.key = "preset:" + std::to_string(direction)
                   + (cam_id.empty() ? std::string() : ":" + cam_id);
        source.camera = default_cam;
        source.mount = trackingMountPreset(direction);
        return source;
    }

    /**
     * @brief resolve the camera+mount for one tracking message.
     * @param cam_id      `cam` field value ("" when absent)
     * @param direction   last known direction b
     * @param cameras     registry table (CCameraRegistry::cameras()) or
     *                    nullptr when no registry is configured
     * @param default_cam default FOV used by the preset path
     */
    inline TrackingCameraSource resolveTrackingCamera (
        const std::string& cam_id, const uint8_t direction,
        const std::map<std::string, de::camera::CameraRegistryEntry>* cameras,
        const de::geo::GeoCameraParams& default_cam)
    {
        if (!cam_id.empty() && (cameras != nullptr))
        {
            const auto it = cameras->find(cam_id);
            if (it != cameras->end())
            {
                return trackingCameraFromRegistry(cam_id, it->second);
            }
        }
        return trackingCameraPreset(direction, cam_id, default_cam);
    }

    /**
     * @brief read the tracking camera config from the module JSON.
     *
     *  Registry path: de_pilot.tracking.camera_registry overrides
     *  geo_projection.camera_registry (the same table geo_projection
     *  uses). Default FOV: de_pilot.tracking.default_hfov_deg /
     *  default_vfov_deg override geo_projection.hfov_deg / vfov_deg.
     *
     *  A missing or non-object geo_projection block is legal: the keys
     *  are read only when the block is an object (value() on a null
     *  JSON throws), and the built-in defaults then apply - an old
     *  config keeps tracking working.
     *
     * @param jsonConfig     the module config JSON
     * @param registry_path  out: resolved registry file path ("" = none)
     * @param default_cam    in/out: FOV defaults, updated by the keys found
     */
    inline void trackingCameraConfigFromJson (
        const nlohmann::json& jsonConfig,
        std::string& registry_path,
        de::geo::GeoCameraParams& default_cam)
    {
        registry_path.clear();

        if (jsonConfig.contains("geo_projection") && jsonConfig["geo_projection"].is_object())
        {
            const nlohmann::json& geo_projection = jsonConfig["geo_projection"];
            if (geo_projection.contains("camera_registry") && geo_projection["camera_registry"].is_string())
            {
                registry_path = geo_projection["camera_registry"].get<std::string>();
            }
            default_cam.hfov_deg = geo_projection.value("hfov_deg", default_cam.hfov_deg);
            default_cam.vfov_deg = geo_projection.value("vfov_deg", default_cam.vfov_deg);
        }

        if (jsonConfig.contains("de_pilot") && jsonConfig["de_pilot"].is_object())
        {
            const nlohmann::json& de_pilot_root = jsonConfig["de_pilot"];
            if (de_pilot_root.contains("tracking") && de_pilot_root["tracking"].is_object())
            {
                const nlohmann::json& tracking_root = de_pilot_root["tracking"];
                if (tracking_root.contains("camera_registry") && tracking_root["camera_registry"].is_string())
                {
                    registry_path = tracking_root["camera_registry"].get<std::string>();
                }
                default_cam.hfov_deg = tracking_root.value("default_hfov_deg", default_cam.hfov_deg);
                default_cam.vfov_deg = tracking_root.value("default_vfov_deg", default_cam.vfov_deg);
            }
        }
    }

    /**
     * @brief parse the `box` field of 1043: [x,y,w,h] normalized,
     *  top-left, 0..1 -> image offset of the box centre (camera frame,
     *  x right, y down, -0.5..0.5) plus the box size (0..1).
     * @return false when the field is absent or malformed
     */
    inline bool trackingBoxFromMessage (
        const nlohmann::json& cmd,
        double& offset_x, double& offset_y, double& box_w, double& box_h)
    {
        if (!cmd.contains("box") || !cmd["box"].is_array()) return false;
        const nlohmann::json& box = cmd["box"];
        if (box.size() < 4) return false;
        for (size_t i = 0; i < 4; ++i)
        {
            if (!box[i].is_number()) return false;
        }

        const auto c01 = [](const double v) { return std::clamp(v, 0.0, 1.0); };
        const double x = c01(box[0].get<double>());
        const double y = c01(box[1].get<double>());
        box_w = c01(box[2].get<double>());
        box_h = c01(box[3].get<double>());

        offset_x = std::clamp(x + box_w * 0.5 - 0.5, -0.5, 0.5);
        offset_y = std::clamp(y + box_h * 0.5 - 0.5, -0.5, 0.5);
        return true;
    }

    /**
     * @brief invert the per-direction mapping de_tracker applies to the
     *  wire deltas in `t` to recover the image offset (camera frame,
     *  x right, y down):
     *    front  wire_x = +img_x, wire_y = -img_y
     *    back   wire_x = -img_x, wire_y = +img_y
     *    down   wire_x = +img_x, wire_y = +img_y
     *    up     wire_x = +img_x, wire_y = -img_y
     * @return false for TRACKING_CAMERA_DIRECTION_NONE (de_tracker sends
     *  nothing then); unknown values fall back to the front mapping
     */
    inline bool trackingImageOffsetFromDeltas (
        const double wire_x, const double wire_y, const uint8_t direction,
        double& offset_x, double& offset_y)
    {
        if (direction == TRACKING_CAMERA_DIRECTION_NONE) return false;

        offset_x = wire_x;
        switch (direction)
        {
            case TRACKING_CAMERA_DIRECTION_BACK:
                offset_x = -wire_x;
                offset_y =  wire_y;
                break;
            case TRACKING_CAMERA_DIRECTION_DOWN:
                offset_y =  wire_y;
                break;
            default:    // front, up and unknown share the front mapping
                offset_y = -wire_y;
                break;
        }
        return true;
    }

    /**
     * @brief the camera_orientation index the tracker stamped on 1043
     *  (`o` - the DEF_TRACK_ORIENTATION_DEG_* value the deltas were
     *  corrected with: 0,1,2,3 for 0,90,180,270 deg; de_tracker
     *  camera_orientation.hpp). Absent or malformed -> 0: an old
     *  tracker keeps the unswapped-axes behaviour.
     */
    inline uint8_t trackingOrientationFromMessage (const nlohmann::json& cmd)
    {
        if (!cmd.contains("o") || !cmd["o"].is_number_integer()) return 0;
        const int orientation = cmd["o"].get<int>();
        return ((orientation >= 0) && (orientation <= 3))
                 ? static_cast<uint8_t>(orientation) : 0;
    }

    /// true when the corrected frame swaps the sensor axes: orientation
    /// index 1 (90 deg) and 3 (270 deg) put the raw image height on the
    /// corrected x axis - a corrected x offset spans the sensor vfov
    inline bool trackingOrientationSwapsAxes (const uint8_t orientation)
    {
        return (orientation == 1) || (orientation == 3);
    }

    /**
     * @brief resolve the image offset for the geometry (MV-0050 frame
     *  rule, MV-0057 FOV axis rule).
     *
     *  - a registry mount owns the whole camera attitude including the
     *    sensor roll: the raw box centre is the right input and no
     *    tracker-side correction may be applied on top - the rotation
     *    would be applied two times;
     *  - a direction preset cannot express sensor rotation: the deltas
     *    carry the corrected position, the box only supplies the size;
     *  - fallbacks: no box -> deltas; unusable deltas (direction NONE)
     *    -> the box centre as a last resort; a registry stream without
     *    a box -> deltas (an old tracker).
     *
     *  The deltas live in the corrected frame. For camera_orientation
     *  90/270 (wire `o`) the corrected x axis is the raw sensor
     *  vertical: fov_axes_swapped is set so the caller applies the
     *  sensor vfov to offset_x and the hfov to offset_y, and the box
     *  size is exchanged into the same frame. A raw box centre
     *  (registry mount, or the direction-NONE fallback) stays in
     *  sensor axes - no swap.
     *
     * @param cmd           the 1043 message
     * @param wire_x,wire_y the `t` deltas as received
     * @param direction     last known direction b
     * @param from_registry the resolved source came from the registry
     *                      (TrackingCameraSource::from_registry)
     * @param fov_axes_swapped  out: the resolved offset is in the
     *                      corrected frame with the sensor axes swapped
     *                      - apply cam.vfov to x and cam.hfov to y
     * @return false when no usable position exists
     */
    inline bool trackingImageOffsetFromMessage (
        const nlohmann::json& cmd,
        const double wire_x, const double wire_y,
        const uint8_t direction,
        const bool from_registry,
        double& offset_x, double& offset_y,
        double& box_w, double& box_h,
        bool& fov_axes_swapped)
    {
        fov_axes_swapped = false;
        const bool have_box =
            trackingBoxFromMessage(cmd, offset_x, offset_y, box_w, box_h);
        if (from_registry && have_box) return true;

        if (trackingImageOffsetFromDeltas(wire_x, wire_y, direction,
                                        offset_x, offset_y))
        {
            if (trackingOrientationSwapsAxes(trackingOrientationFromMessage(cmd)))
            {
                fov_axes_swapped = true;
                std::swap(box_w, box_h);   // the box is in raw sensor axes
            }
            return true;
        }
        return have_box;
    }

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
