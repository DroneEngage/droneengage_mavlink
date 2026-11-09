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
#include <vector>
// shared pure projector (SU-04: moved into de_common)
#include "../de_common/de_libs/geo_projection.hpp"
// shared projector core (obs -> detect.detected) used by de_mavlink's CGeoProjector
#include "../de_common/de_libs/geo_projector_core.hpp"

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

    // mount -15 deg: the upper half of the image climbs toward the
    // horizon. Rectilinear v-angles (atan(2v tan(vfov/2))): v = -0.1 ->
    // net depression 15 - 5.2 = 9.8 deg -> ok
    GeoMountParams tilt = {-15.0, 0.0, 0.0};
    ASSERT_TRUE(geoProjectToGround(0.0, -0.1, 0.1, 0.1, CAM, tilt,
                                   level, pose, 2.0, 2.0).ok);
    // v = -0.25 -> net depression 15 - 12.8 = 2.2 deg -> below the 5 deg gate
    ASSERT_FALSE(geoProjectToGround(0.0, -0.25, 0.1, 0.1, CAM, tilt,
                                    level, pose, 2.0, 2.0).ok);
    // v = -0.35 -> net depression 15 - 17.6 = -2.6 deg -> above the horizon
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
    // rectilinear (P5-18): the ray's ground offset is alt * 2u tan(hfov/2)
    const double expected_u = 2.0 * 0.3
        * std::tan(0.5 * geoDeg2Rad(CAM.hfov_deg)) * 60.0;
    ASSERT_NEAR(ru.ground_range_m, expected_u, 1.0);
    ASSERT_TRUE(ru.lng > LNG);
    ASSERT_NEAR(ru.lat, LAT, 1e-5);

    const GeoProjectionResult rv = geoProjectToGround(0.0, 0.3, 0.1, 0.1,
                                                    CAM, nadir(), level, pose,
                                                    2.0, 2.0);
    ASSERT_TRUE(rv.ok);
    const double expected_v = 2.0 * 0.3
        * std::tan(0.5 * geoDeg2Rad(CAM.vfov_deg)) * 60.0;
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

bool test_pinhole_reference ()
{
    // P5-18: an independent pinhole-K implementation must agree with
    // geoProjectToGround to < 1 cm across a 9x9 normalized-image grid at
    // mounts -90/-60/-45. K is the definition of rectilinear: with
    // fx = W/(2 tan(hfov/2)) a pixel back-projects to
    // X/Z = u * W/fx = 2u tan(hfov/2). Only the ray derivation is
    // independent here - the camera->NED plumbing and ground intersect
    // are shared (they are not what the lens fix changed).
    std::cout << "Testing: independent pinhole-K reference grid" << std::endl;

    const double IMG_W = 1280.0, IMG_H = 720.0;
    const GeoAttitude level = {0.0, 0.0, 0.0};
    const GeoPose pose = {LAT, LNG, 60.0};
    const double fx = IMG_W
        / (2.0 * std::tan(0.5 * geoDeg2Rad(CAM.hfov_deg)));
    const double fy = IMG_H
        / (2.0 * std::tan(0.5 * geoDeg2Rad(CAM.vfov_deg)));
    const GeoMountParams mounts[3] = {{-90.0, 0.0, 0.0},
                                     {-60.0, 0.0, 0.0},
                                     {-45.0, 0.0, 0.0}};
    int checked = 0;

    for (const GeoMountParams& m : mounts)
        for (int iu = 0; iu < 9; ++iu)
            for (int iv = 0; iv < 9; ++iv)
            {
                const double u = -0.4 + 0.1 * iu;
                const double v = -0.4 + 0.1 * iv;
                // pixel back-projection through K - the independent
                // camera ray
                const double px = (u + 0.5) * IMG_W;
                const double py = (v + 0.5) * IMG_H;
                const GeoVec3 ray_cam = {(px - 0.5 * IMG_W) / fx,
                                         (py - 0.5 * IMG_H) / fy, 1.0};
                const GeoVec3 ray_ned = geoRayNED(
                    geoRayBody(ray_cam, m), level);
                const double len = std::sqrt(ray_ned[0] * ray_ned[0]
                    + ray_ned[1] * ray_ned[1] + ray_ned[2] * ray_ned[2]);
                const double rd = ray_ned[2] / len;
                const GeoProjectionResult r = geoProjectToGround(
                    u, v, 0.1, 0.1, CAM, m, level, pose, 2.0, 2.0);
                if (rd < 0.0871557427)   // the 5 deg horizon gate
                {
                    ASSERT_FALSE(r.ok);
                    continue;
                }
                ASSERT_TRUE(r.ok);
                const double slant = pose.rel_alt_m / rd;
                double exp_lat, exp_lng;
                geoOffsetToLatLng(pose.lat_deg, pose.lng_deg,
                                  slant * ray_ned[0] / len,
                                  slant * ray_ned[1] / len,
                                  exp_lat, exp_lng);
                const double err = geoDistanceM(r.lat, r.lng,
                                                exp_lat, exp_lng);
                ASSERT_TRUE(err < 0.01);
                ++checked;
            }
    ASSERT_TRUE(checked > 0);
    std::cout << "  grid points checked=" << checked << std::endl;
    std::cout << "passed" << std::endl;
    return true;
}

bool test_k1_k2_distortion ()
{
    std::cout << "Testing: optional Brown k1/k2 radial distortion" << std::endl;

    // undistorted reference at an off-axis point
    const GeoVec3 ideal = geoRayCamera(0.3, 0.2, CAM);
    GeoCameraParams cam_k1 = CAM;  cam_k1.k1 = 0.1;
    GeoCameraParams cam_k2 = CAM;  cam_k2.k2 = 0.1;
    const GeoVec3 d1 = geoRayCamera(0.3, 0.2, cam_k1);
    const GeoVec3 d2 = geoRayCamera(0.3, 0.2, cam_k2);
    // positive coefficients push the ray outward (barrel direction)
    const double r2 = ideal[0] * ideal[0] + ideal[1] * ideal[1];
    ASSERT_NEAR(d1[0], ideal[0] * (1.0 + 0.1 * r2), 1e-12);
    ASSERT_NEAR(d2[0], ideal[0] * (1.0 + 0.1 * r2 * r2), 1e-12);
    // centre is never distorted
    const GeoVec3 c = geoRayCamera(0.0, 0.0, cam_k1);
    ASSERT_NEAR(c[0], 0.0, 1e-12);
    ASSERT_NEAR(c[1], 0.0, 1e-12);

    std::cout << "passed" << std::endl;
    return true;
}

/**
 * TASK-B4-01: a generic-shaped box (class_id/class_name/confidence +
 * pixel keys) parses to the same u/v as the legacy box - the class keys
 * must not move the projection - and resolves its own class name while
 * a legacy box falls back to the selected class.
 */
/// a vehicle-style pose source: pitched/yawed vehicle, optional rangefinder
struct VehiclePose : IPoseSource
{
    GeoPoseFix fix;
    bool poseAt (const uint64_t, GeoPoseFix& out) override { out = fix; return true; }
};

/// the shared core must project exactly what geoProjectToGround does for the
/// same inputs, and pick the camera (mount) by the frame's cam_id
bool test_core_projects_obs_through_pose_source ()
{
    std::cout << "Testing: shared core == geoProjectToGround; mount picked by cam_id; rangefinder passed" << std::endl;

    CGeoProjectorCore core;
    uint64_t now = 100000000;
    std::vector<nlohmann::json> events;
    core.fn_now_us = [&now]() { return now; };
    core.fn_fire_event = [&events](const nlohmann::json& p) { events.push_back(p); };
    core.init(nlohmann::json::parse(R"({"enabled":true,"min_conf":0.5,
        "cameras":{"DOWN":{"mount_pitch_deg":-90},"FWD":{"mount_pitch_deg":-45}}})"));

    VehiclePose vp;
    vp.fix.att  = {0.05, 0.1, 1.0};
    vp.fix.pose = {LAT, LNG, 80.0};

    auto frame = [&](const std::string& cam, const int trk) {
        return nlohmann::json{{"cam_id", cam}, {"tm_capture", now}, {"obs", {
            {{"cls", "person"}, {"conf", 0.8}, {"trk", trk}, {"box", {0.55, 0.50, 0.1, 0.1}}}}}};
    };

    // reference computed with the math directly
    const GeoCameraParams cam;
    const GeoProjectionResult ref = geoProjectToGround(
        geoBoxToCentered(0.55) + 0.05, geoBoxToCentered(0.50) + 0.05, 0.1, 0.1,
        cam, GeoMountParams{-90.0, 0.0, 0.0}, vp.fix.att, vp.fix.pose, 2.0, 2.0, -1.0);
    ASSERT_TRUE(ref.ok);

    ASSERT_TRUE(core.onObservations(frame("DOWN", 1), vp) == 1);
    ASSERT_TRUE(events.size() == 1);
    ASSERT_NEAR(events[0]["pos"][0].get<double>(), ref.lat, 1e-9);
    ASSERT_NEAR(events[0]["pos"][1].get<double>(), ref.lng, 1e-9);
    ASSERT_NEAR(events[0]["unc_m"].get<double>(), ref.unc_m, 1e-9);
    ASSERT_TRUE(events[0]["trk"] == 1 && events[0]["cam_id"] == "DOWN" && events[0]["class"] == "person");

    // the same box on the forward-pitched camera lands elsewhere
    ASSERT_TRUE(core.onObservations(frame("FWD", 2), vp) == 1);
    ASSERT_TRUE(geoDistanceM(events[0]["pos"][0].get<double>(), events[0]["pos"][1].get<double>(),
                             events[1]["pos"][0].get<double>(), events[1]["pos"][1].get<double>()) > 5.0);

    // rangefinder: with the ray near vertical the measured range replaces the altitude
    now += 6000000;
    vp.fix.att = {0.0, 0.0, 0.0};
    vp.fix.rangefinder_m = 40.0;
    const GeoProjectionResult ref_rf = geoProjectToGround(
        geoBoxToCentered(0.55) + 0.05, geoBoxToCentered(0.50) + 0.05, 0.1, 0.1,
        cam, GeoMountParams{-90.0, 0.0, 0.0}, vp.fix.att, vp.fix.pose, 2.0, 2.0, 40.0);
    ASSERT_TRUE(core.onObservations(frame("DOWN", 1), vp) == 1);
    ASSERT_NEAR(events.back()["range_m"].get<double>(), ref_rf.ground_range_m, 1e-9);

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
    if (!test_pinhole_reference())              failed++;
    if (!test_k1_k2_distortion())               failed++;
    if (!test_core_projects_obs_through_pose_source()) failed++;

    if (failed == 0) {
        std::cout << "All geo-projection tests PASSED!" << std::endl;
        return 0;
    }
    std::cerr << failed << " test(s) FAILED!" << std::endl;
    return 1;
}
