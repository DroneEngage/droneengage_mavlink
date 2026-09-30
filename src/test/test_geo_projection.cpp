/**
 * @file test_geo_projection.cpp
 * @brief tests for geo_projection.hpp (P3-07 pixel -> ground projection).
 *
 * Scenarios from the task spec: straight down -> vehicle position; 45 deg
 * forward at 100 m -> ~100 m ahead; yaw rotation; above-horizon -> ok=false;
 * uncertainty grows with range; 0..1 box normalization.
 */
#include <cmath>
#include <iostream>
// shared pure projector (SU-04: moved into de_common)
#include "../de_common/helpers/geo_projection.hpp"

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
static const double LAT = 30.0444;
static const double LNG = 31.2357;

// mount pointing straight down (nadir)
static GeoMountParams nadir()  { return {-90.0, 0.0, 0.0}; }
// mount pitched 45 deg below horizontal, looking forward
static GeoMountParams fwd45()  { return {-45.0, 0.0, 0.0}; }

bool test_nadir_center_hits_vehicle ()
{
    std::cout << "Testing: nadir mount, box center -> vehicle position" << std::endl;

    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoPose pose = {LAT, LNG, 60.0};

    const GeoProjectionResult r = geoProjectToGround(0.0, 0.0, 0.1, 0.1,
                                                   CAM, nadir(), level, pose,
                                                   2.0, 2.0);
    ASSERT_TRUE(r.ok);
    ASSERT_NEAR(r.lat, LAT, 1e-6);
    ASSERT_NEAR(r.lng, LNG, 1e-6);
    ASSERT_NEAR(r.ground_range_m, 0.0, 0.5);
    ASSERT_TRUE(r.unc_m > 0.0);

    std::cout << "  range=" << r.ground_range_m << " unc=" << r.unc_m << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_forward_45_at_100m ()
{
    std::cout << "Testing: 45 deg forward mount at 100 m -> ~100 m ahead" << std::endl;

    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoPose pose = {LAT, LNG, 100.0};

    // image center through a -45 deg mount: ray is 45 deg below horizontal,
    // horizontal ground distance ~ altitude = 100 m
    const GeoProjectionResult r = geoProjectToGround(0.0, 0.0, 0.1, 0.1,
                                                   CAM, fwd45(), level, pose,
                                                   2.0, 2.0);
    ASSERT_TRUE(r.ok);
    ASSERT_NEAR(r.ground_range_m, 100.0, 1.0);

    // the point should be north of the vehicle (yaw 0 -> north)
    ASSERT_TRUE(r.lat > LAT);
    ASSERT_NEAR(r.lng, LNG, 1e-6);

    std::cout << "  range=" << r.ground_range_m << " lat=" << r.lat << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_yaw_rotates_the_ground_point ()
{
    std::cout << "Testing: vehicle yaw rotates the projected point" << std::endl;

    const GeoPose pose = {LAT, LNG, 100.0};

    const GeoProjectionResult north = geoProjectToGround(0.0, 0.0, 0.1, 0.1,
        CAM, fwd45(), {0.0, 0.0, 0.0}, pose, 2.0, 2.0);
    const GeoProjectionResult east = geoProjectToGround(0.0, 0.0, 0.1, 0.1,
        CAM, fwd45(), {0.0, 0.0, M_PI_2}, pose, 2.0, 2.0);

    ASSERT_TRUE(north.ok && east.ok);
    // yaw +90 deg: the point swings from north to east
    ASSERT_TRUE(east.lng > LNG);
    ASSERT_NEAR(east.lat, LAT, 2e-5);
    ASSERT_NEAR(east.ground_range_m, north.ground_range_m, 1.0);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_above_horizon_fails ()
{
    std::cout << "Testing: ray above/near horizon -> ok=false" << std::endl;

    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoPose pose = {LAT, LNG, 100.0};

    // mount level (0 deg) -> the center ray is horizontal
    GeoMountParams horizon = {0.0, 0.0, 0.0};
    ASSERT_FALSE(geoProjectToGround(0.0, 0.0, 0.1, 0.1, CAM, horizon,
                                    level, pose, 2.0, 2.0).ok);

    // mount -15 deg: the upper half of the image climbs toward the horizon.
    // v = -0.1 -> net depression 15 - 4.9 = 10.1 deg -> ok
    GeoMountParams tilt = {-15.0, 0.0, 0.0};
    ASSERT_TRUE(geoProjectToGround(0.0, -0.1, 0.1, 0.1, CAM, tilt,
                                   level, pose, 2.0, 2.0).ok);
    // v = -0.25 -> net depression 15 - 12.2 = 2.8 deg -> below the 5 deg gate
    ASSERT_FALSE(geoProjectToGround(0.0, -0.25, 0.1, 0.1, CAM, tilt,
                                    level, pose, 2.0, 2.0).ok);
    // v = -0.35 -> net depression 15 - 17.1 = -2.1 deg -> above the horizon
    ASSERT_FALSE(geoProjectToGround(0.0, -0.35, 0.1, 0.1, CAM, tilt,
                                    level, pose, 2.0, 2.0).ok);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_uncertainty_grows_with_range ()
{
    std::cout << "Testing: uncertainty grows with slant range" << std::endl;

    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoMountParams m = {-60.0, 0.0, 0.0};

    const GeoProjectionResult near_r = geoProjectToGround(0.0, 0.0, 0.1, 0.1,
        CAM, m, level, {LAT, LNG, 30.0}, 2.0, 2.0);
    const GeoProjectionResult far_r = geoProjectToGround(0.0, 0.0, 0.1, 0.1,
        CAM, m, level, {LAT, LNG, 120.0}, 2.0, 2.0);

    ASSERT_TRUE(near_r.ok && far_r.ok);
    ASSERT_TRUE(far_r.ground_range_m > near_r.ground_range_m);
    ASSERT_TRUE(far_r.unc_m > near_r.unc_m);

    // a bigger box is a bigger uncertainty
    const GeoProjectionResult big = geoProjectToGround(0.0, 0.0, 0.6, 0.6,
        CAM, m, level, {LAT, LNG, 120.0}, 2.0, 2.0);
    ASSERT_TRUE(big.unc_m > far_r.unc_m);

    std::cout << "  near unc=" << near_r.unc_m << " far unc=" << far_r.unc_m
              << " bigbox unc=" << big.unc_m << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_image_offset_from_center ()
{
    std::cout << "Testing: image offsets land on the documented body axes" << std::endl;

    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoPose pose = {LAT, LNG, 60.0};

    // nadir convention (geo_projection.hpp): u+ -> body +y (east at yaw 0),
    // v+ -> body -x (south at yaw 0 - the camera pitched down about its
    // right axis, so image-down points behind the vehicle).
    const GeoProjectionResult ru = geoProjectToGround(0.3, 0.0, 0.1, 0.1,
                                                    CAM, nadir(), level, pose,
                                                    2.0, 2.0);
    ASSERT_TRUE(ru.ok);
    const double expected_u = std::tan(0.3 * geoDeg2Rad(CAM.hfov_deg)) * 60.0;
    ASSERT_NEAR(ru.ground_range_m, expected_u, 1.0);
    ASSERT_TRUE(ru.lng > LNG);
    ASSERT_NEAR(ru.lat, LAT, 1e-5);

    const GeoProjectionResult rv = geoProjectToGround(0.0, 0.3, 0.1, 0.1,
                                                    CAM, nadir(), level, pose,
                                                    2.0, 2.0);
    ASSERT_TRUE(rv.ok);
    const double expected_v = std::tan(0.3 * geoDeg2Rad(CAM.vfov_deg)) * 60.0;
    ASSERT_NEAR(rv.ground_range_m, expected_v, 1.0);
    ASSERT_TRUE(rv.lat < LAT);
    ASSERT_NEAR(rv.lng, LNG, 1e-5);

    std::cout << "  u range=" << ru.ground_range_m << " v range="
              << rv.ground_range_m << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_box_normalization ()
{
    std::cout << "Testing: 0..1 box corner -> -0.5..0.5 center" << std::endl;

    // 1078 b{x,y,w,h}: x,y is the 0..1 top-left corner.
    // corner (0.4,0.5) size (0.2,0.1) -> center (0.5,0.55) -> (0.0,+0.05)
    const double x = 0.4, y = 0.5, w = 0.2, h = 0.1;
    const double u = geoBoxToCentered(x) + w / 2.0;
    const double v = geoBoxToCentered(y) + h / 2.0;
    ASSERT_NEAR(u, 0.0, 1e-9);
    ASSERT_NEAR(v, 0.05, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_rangefinder_overrides_altitude ()
{
    std::cout << "Testing: rangefinder used when ray near vertical" << std::endl;

    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoPose pose = {LAT, LNG, 100.0};

    // slightly off-nadir ray: still within 15 deg of vertical
    const GeoProjectionResult no_rf = geoProjectToGround(0.1, 0.0, 0.1, 0.1,
        CAM, nadir(), level, pose, 2.0, 2.0);
    const GeoProjectionResult with_rf = geoProjectToGround(0.1, 0.0, 0.1, 0.1,
        CAM, nadir(), level, pose, 2.0, 2.0, 50.0);

    ASSERT_TRUE(no_rf.ok && with_rf.ok);
    // rangefinder says the ground is only 50 m below: half the distance
    ASSERT_TRUE(with_rf.ground_range_m < no_rf.ground_range_m * 0.6);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failed = 0;
    if (!test_nadir_center_hits_vehicle())      failed++;
    if (!test_forward_45_at_100m())             failed++;
    if (!test_yaw_rotates_the_ground_point())   failed++;
    if (!test_above_horizon_fails())            failed++;
    if (!test_uncertainty_grows_with_range())   failed++;
    if (!test_image_offset_from_center())       failed++;
    if (!test_box_normalization())              failed++;
    if (!test_rangefinder_overrides_altitude()) failed++;

    if (failed == 0) {
        std::cout << "All geo-projection tests PASSED!" << std::endl;
        return 0;
    }
    std::cerr << failed << " test(s) FAILED!" << std::endl;
    return 1;
}
