#ifndef FCB_TRACKING_GEOMETRY_H_
#define FCB_TRACKING_GEOMETRY_H_

/**
 * @file fcb_tracking_geometry.hpp
 * @brief bus-free tracking geometry (MV-0032): changes a normalized
 *  image offset into the bearing of the target in the level body frame.
 *
 *  The tracker reports the target position as an image offset
 *  (x, y in -0.5..0.5, x right, y down). This unit turns that offset
 *  into azimuth and elevation relative to a body frame that is rolled
 *  and pitched level but keeps the vehicle heading - so a behaviour can
 *  command "yaw right" or "descend toward" without knowing where the
 *  camera sits.
 *
 *  Steps: offset -> unit ray in the camera frame (rectilinear lens,
 *  geoRayCamera), camera -> body FRD through the mount attitude
 *  (geoRayBody), then out of the vehicle roll and pitch (the body->NED
 *  rotation with yaw 0 leaves the vector in the level frame).
 *
 *  All frame and sign conventions come from de_common
 *  de_libs/geo_projection.hpp - this header adds no second convention:
 *   camera frame  x right, y down, z forward
 *   body FRD      x fwd, y right, z down
 *   mount pitch -90 deg = camera looking straight down
 *
 *  The mount angles are a parameter of each call so a live gimbal angle
 *  can replace the fixed registry mount later (camera_registry.hpp).
 *
 *  Pure header: <cmath> + the de_common geometry helpers only.
 */

#include <cmath>

#include "../de_common/de_libs/geo_projection.hpp"

namespace de
{
namespace fcb
{
namespace tracking
{

    /// bearing of a tracked target in the level body frame.
    /// azimuth_deg:   0 = straight ahead, + = right (starboard),
    ///                +-180 = behind; undefined (~0) when the target is
    ///                straight up or down.
    /// elevation_deg: 0 = on the horizon, + = above, - = below.
    struct TrackingBearing
    {
        bool   ok = false;
        double azimuth_deg = 0.0;
        double elevation_deg = 0.0;
    };

    /**
     * @brief change a normalized image offset into a level-frame bearing.
     *
     * @param offset_x, offset_y  image offset in -0.5..0.5
     *                            (x right, y down; use
     *                            geo::geoBoxToCentered for 0..1 boxes)
     * @param cam                 camera FOV / intrinsics
     *                            (geo::GeoCameraParams)
     * @param mount               mount attitude relative to the body in
     *                            deg (geo::GeoMountParams); pitch -90
     *                            looks straight down
     * @param drone_roll_rad, drone_pitch_rad  vehicle roll and pitch,
     *        aerospace convention in radians (the same fields
     *        geo::GeoAttitude carries). Yaw is not needed - the level
     *        frame keeps the vehicle heading.
     */
    inline TrackingBearing offsetToBearing (
        const double offset_x, const double offset_y,
        const de::geo::GeoCameraParams& cam,
        const de::geo::GeoMountParams& mount,
        const double drone_roll_rad, const double drone_pitch_rad)
    {
        TrackingBearing bearing;

        const de::geo::GeoVec3 ray_cam  = de::geo::geoRayCamera(offset_x, offset_y, cam);
        const de::geo::GeoVec3 ray_body = de::geo::geoRayBody(ray_cam, mount);

        // remove the vehicle roll and pitch: geoRayNED applies the
        // body->NED rotation; with yaw 0 the result is the level frame
        // that still points along the vehicle heading
        const de::geo::GeoAttitude level_att = {drone_roll_rad, drone_pitch_rad, 0.0};
        const de::geo::GeoVec3 ray_level = de::geo::geoRayNED(ray_body, level_att);

        const double n = std::sqrt(ray_level[0] * ray_level[0]
                                 + ray_level[1] * ray_level[1]
                                 + ray_level[2] * ray_level[2]);
        if (n < 1e-9) return bearing;

        const double fx = ray_level[0] / n;
        const double fy = ray_level[1] / n;
        const double fz = ray_level[2] / n;   // FRD: +z is down

        bearing.azimuth_deg   = std::atan2(fy, fx) * 180.0 / M_PI;
        bearing.elevation_deg = std::atan2(-fz, std::sqrt(fx * fx + fy * fy))
                                * 180.0 / M_PI;
        bearing.ok = true;
        return bearing;
    }

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
