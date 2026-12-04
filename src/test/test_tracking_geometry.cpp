/**
 * @file test_tracking_geometry.cpp
 * @brief tests for tracking/fcb_tracking_geometry.hpp (MV-0032): a
 *  normalized image offset becomes a bearing of the target in the level
 *  body frame (azimuth + elevation).
 *
 *  Acceptance scenarios: a centred target through a front mount reads
 *  0/0; down and up mounts read -90/+90 elevation; a 45 deg down mount
 *  reads -45; and with a down mount on a drone pitched 10 deg, the image
 *  offset of a target directly below the drone still reads elevation -90.
 *  Two extra checks pin the azimuth convention (right = positive) and
 *  the down-mount axis mapping (image u+ maps to body +y, to the right).
 *
 *  Same style as the other tests in this dir: primitives only, no
 *  MAVLink SDK, no module state.
 */
#include <cmath>
#include <iostream>
#include "../tracking/fcb_tracking_geometry.hpp"

using namespace de::fcb::tracking;
using namespace de::geo;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_NEAR(val1, val2, tol) ASSERT_TRUE(std::fabs((val1) - (val2)) <= (tol))

static const GeoCameraParams CAM;            // 62.2 x 48.8 deg

static double deg2rad (const double deg) { return deg * M_PI / 180.0; }

bool test_front_mount_centre ()
{
    std::cout << "Testing: front mount, level drone, centre target -> az 0, el 0" << std::endl;

    const GeoMountParams front = {0.0, 0.0, 0.0};

    const TrackingBearing b = offsetToBearing(0.0, 0.0, CAM, front, 0.0, 0.0);

    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.azimuth_deg, 0.0, 1e-9);
    ASSERT_NEAR(b.elevation_deg, 0.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_down_mount_centre ()
{
    std::cout << "Testing: down mount (pitch -90), level drone, centre target -> el -90" << std::endl;

    const GeoMountParams down = {-90.0, 0.0, 0.0};

    const TrackingBearing b = offsetToBearing(0.0, 0.0, CAM, down, 0.0, 0.0);

    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.elevation_deg, -90.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_up_mount_centre ()
{
    std::cout << "Testing: up mount (pitch +90), level drone, centre target -> el +90" << std::endl;

    const GeoMountParams up = {90.0, 0.0, 0.0};

    const TrackingBearing b = offsetToBearing(0.0, 0.0, CAM, up, 0.0, 0.0);

    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.elevation_deg, 90.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_down_mount_pitched_drone_target_below ()
{
    std::cout << "Testing: down mount, drone pitched 10 deg, target directly below -> el -90" << std::endl;

    const GeoMountParams down = {-90.0, 0.0, 0.0};
    const double drone_pitch_rad = deg2rad(10.0);   // nose up

    // a nose-up pitch moves the straight-down point behind the camera
    // boresight: it shows up v+ (down in the image) at the angle the
    // rectilinear lens maps to 10 deg off-axis
    const double offset_y = std::tan(drone_pitch_rad)
                          / (2.0 * std::tan(0.5 * deg2rad(CAM.vfov_deg)));

    const TrackingBearing b = offsetToBearing(0.0, offset_y, CAM, down,
                                              0.0, drone_pitch_rad);

    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.elevation_deg, -90.0, 0.5);

    std::cout << "  offset_y=" << offset_y << " el=" << b.elevation_deg << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_45_down_mount_centre ()
{
    std::cout << "Testing: 45 deg down mount, level drone, centre target -> el -45" << std::endl;

    const GeoMountParams fwd45 = {-45.0, 0.0, 0.0};

    const TrackingBearing b = offsetToBearing(0.0, 0.0, CAM, fwd45, 0.0, 0.0);

    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.elevation_deg, -45.0, 1e-9);
    ASSERT_NEAR(b.azimuth_deg, 0.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_front_mount_right_edge_azimuth ()
{
    std::cout << "Testing: front mount, target right of centre -> positive azimuth" << std::endl;

    const GeoMountParams front = {0.0, 0.0, 0.0};

    // rectilinear: the azimuth of u is atan(2u tan(hfov/2))
    const double u = 0.25;
    const double expect_az = std::atan(2.0 * u * std::tan(0.5 * deg2rad(CAM.hfov_deg)))
                             * 180.0 / M_PI;

    const TrackingBearing b = offsetToBearing(u, 0.0, CAM, front, 0.0, 0.0);

    ASSERT_TRUE(b.ok);
    ASSERT_TRUE(b.azimuth_deg > 0.0);           // right of forward is positive
    ASSERT_NEAR(b.azimuth_deg, expect_az, 1e-6);
    ASSERT_NEAR(b.elevation_deg, 0.0, 1e-9);

    std::cout << "  az=" << b.azimuth_deg << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_down_mount_right_edge_maps_to_body_right ()
{
    std::cout << "Testing: down mount, image u+ -> azimuth +90 (body right)" << std::endl;

    const GeoMountParams down = {-90.0, 0.0, 0.0};

    // geo_projection convention: with a -90 mount, image u+ maps to
    // body +y (right) - a right-edge target reads az ~+90
    const TrackingBearing b = offsetToBearing(0.25, 0.0, CAM, down, 0.0, 0.0);

    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.azimuth_deg, 90.0, 1e-6);
    ASSERT_TRUE(b.elevation_deg < 0.0);         // still below the horizon

    std::cout << "  az=" << b.azimuth_deg << " el=" << b.elevation_deg << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failures = 0;

    if (!test_front_mount_centre()) ++failures;
    if (!test_down_mount_centre()) ++failures;
    if (!test_up_mount_centre()) ++failures;
    if (!test_down_mount_pitched_drone_target_below()) ++failures;
    if (!test_45_down_mount_centre()) ++failures;
    if (!test_front_mount_right_edge_azimuth()) ++failures;
    if (!test_down_mount_right_edge_maps_to_body_right()) ++failures;

    if (failures == 0)
    {
        std::cout << "All tracking geometry tests passed!" << std::endl;
        return 0;
    }

    std::cerr << failures << " test(s) failed" << std::endl;
    return 1;
}
