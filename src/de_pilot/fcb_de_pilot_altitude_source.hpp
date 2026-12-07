#ifndef FCB_DE_PILOT_ALTITUDE_SOURCE_H_
#define FCB_DE_PILOT_ALTITUDE_SOURCE_H_

/**
 * @file fcb_de_pilot_altitude_source.hpp
 * @brief the single DE-Pilot boundary that reads the vehicle altitude
 *  inputs (GL-0404 C18, MV-0062). The pure freshness, sanity and source
 *  decisions stay in fcb_de_pilot_altitude_logic.hpp so unit tests can
 *  exercise them without the MAVLink SDK; this header only copies the
 *  vehicle snapshot into those decisions.
 */

#include <cstdint>

#include <mavlink_sdk.h>
#include <vehicle.h>

#include "../de_common/helpers/helpers.hpp"
#include "fcb_de_pilot_altitude_logic.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

static_assert(DOWNWARD_DISTANCE_SENSOR_ORIENTATION == MAV_SENSOR_ROTATION_PITCH_270,
              "downward rangefinder orientation literal out of sync with MAVLink");

/**
 * @brief read the home-relative altitude from GLOBAL_POSITION_INT.
 *  The message receive stamp, not the GPS fields, decides freshness.
 *  GLOBAL_POSITION_INT.lat/lon/alt may all be zero with GPS off while
 *  relative_alt still holds the correct height above home.
 */
inline HomeRelativeAltitudeReading readHomeRelativeAltitude ()
{
    mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();
    const mavlink_global_position_int_t &position =
        vehicle.getMsgGlobalPositionInt();

    GlobalPositionAltitudeFields fields;
    fields.lat_degE7 = position.lat;          // wire: GLOBAL_POSITION_INT.lat
    fields.lon_degE7 = position.lon;          // wire: GLOBAL_POSITION_INT.lon
    fields.alt_msl_mm = position.alt;         // wire: GLOBAL_POSITION_INT.alt
    fields.relative_alt_mm = position.relative_alt; // wire: GLOBAL_POSITION_INT.relative_alt

    return evaluateHomeRelativeAltitude(
        fields,
        vehicle.getMessageTime(MAVLINK_MSG_ID_GLOBAL_POSITION_INT),
        get_time_usec_monotonic());
}

/**
 * @brief copy the stored downward DISTANCE_SENSOR into the pure input
 *  shape. The orientation in the stored message is checked here, not
 *  CVehicle::hasLidarAltitude(): that flag is rewritten by every
 *  DISTANCE_SENSOR orientation the vehicle receives.
 */
inline DownwardDistanceSensorFields readDownwardDistanceSensorFields ()
{
    mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();
    const mavlink_distance_sensor_t &distance_sensor =
        vehicle.getLidarAltitude();

    DownwardDistanceSensorFields fields;
    fields.orientation = distance_sensor.orientation;
    fields.min_distance_cm = distance_sensor.min_distance;
    fields.max_distance_cm = distance_sensor.max_distance;
    fields.current_distance_cm = distance_sensor.current_distance;
    return fields;
}

/**
 * @brief valid downward rangefinder surface clearance, metres.
 *  This is height above the surface below the copter only. It is not a
 *  home-relative altitude and must not replace one.
 */
inline bool readDownwardRangefinderRange (double &surface_range_m)
{
    const DownwardDistanceSensorFields fields =
        readDownwardDistanceSensorFields();
    if (!downwardDistanceSensorValid(fields)) return false;

    surface_range_m = downwardDistanceSensorRangeM(fields);
    return true;
}

/**
 * @brief the down-camera surface range at this instant: a valid downward
 *  rangefinder first, otherwise the home-relative altitude as the
 *  flat-ground fallback. The fallback assumes the ground is level with
 *  home; it is not a true terrain-clearance measurement.
 */
inline DownCameraSurfaceRange readDownCameraSurfaceRange ()
{
    return selectDownCameraSurfaceRange(
        readDownwardDistanceSensorFields(),
        readHomeRelativeAltitude());
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_ALTITUDE_SOURCE_H_
