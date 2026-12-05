/**
 * @file test_tracking_camera.cpp
 * @brief tests for tracking/fcb_tracking_camera.hpp (MV-0033): the `cam`
 *  id on 1043/1044 resolves through the camera registry to intrinsics +
 *  mount angles; without it (or without a registry entry) the direction
 *  field b drives a legacy preset. Also covers the `box` parse and the
 *  inversion of the wire deltas for old trackers.
 *
 *  Acceptance scenarios: a registry cam uses that camera's mount and
 *  intrinsics; a message with no cam uses the direction preset; a cam
 *  change changes the resolved key (the manager resets the controllers
 *  on a key change); the box size reaches the tracker entry point.
 *
 *  Same style as the other tests in this dir: primitives only, no
 *  MAVLink SDK, no module state.
 */
#include <cmath>
#include <iostream>
#include <map>
#include <string>

#include "../tracking/fcb_tracking_camera.hpp"
#include "../tracking/fcb_tracking_geometry.hpp"

using namespace de::fcb::tracking;
using namespace de::geo;
using de::camera::CameraRegistryEntry;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_NEAR(val1, val2, tol) ASSERT_TRUE(std::fabs((val1) - (val2)) <= (tol))

static const GeoCameraParams DEFAULT_CAM;      // 62.2 x 48.8 deg

/// one registry camera: down-ish mount, real intrinsics, k1/k2
static CameraRegistryEntry makeEntry ()
{
    CameraRegistryEntry e;
    e.image_width  = 640;
    e.image_height = 480;
    e.camera_matrix = {500.0, 0.0, 320.0, 0.0, 520.0, 240.0, 0.0, 0.0, 1.0};
    e.distortion = {0.11, -0.02, 0.0, 0.0, 0.0};
    e.mount_yaw_deg   = 15.0;
    e.mount_pitch_deg = -45.0;
    e.mount_roll_deg  = 5.0;
    return e;
}

static std::map<std::string, CameraRegistryEntry> makeRegistry ()
{
    std::map<std::string, CameraRegistryEntry> cameras;
    cameras["down_cam"]  = makeEntry();
    cameras["front_cam"] = makeEntry();   // same shape, different id
    return cameras;
}

bool test_registry_cam_uses_registry_mount_and_intrinsics ()
{
    std::cout << "Testing: cam in the registry -> its mount + intrinsics" << std::endl;

    const auto cameras = makeRegistry();
    const TrackingCameraSource s =
        resolveTrackingCamera("down_cam", TRACKING_CAMERA_DIRECTION_FRONT,
                              &cameras, DEFAULT_CAM);

    ASSERT_TRUE(s.ok);
    ASSERT_TRUE(s.from_registry);
    ASSERT_TRUE(s.cam_id == "down_cam");
    ASSERT_TRUE(s.key == "cam:down_cam");
    ASSERT_NEAR(s.mount.pitch_deg, -45.0, 1e-9);
    ASSERT_NEAR(s.mount.yaw_deg,    15.0, 1e-9);
    ASSERT_NEAR(s.mount.roll_deg,    5.0, 1e-9);
    // hfov derived from fx: 2*atan(640/(2*500)); vfov from fy
    ASSERT_NEAR(s.camera.hfov_deg,
                2.0 * std::atan(640.0 / (2.0 * 500.0)) * 180.0 / M_PI, 1e-9);
    ASSERT_NEAR(s.camera.vfov_deg,
                2.0 * std::atan(480.0 / (2.0 * 520.0)) * 180.0 / M_PI, 1e-9);
    ASSERT_NEAR(s.camera.k1,  0.11, 1e-9);
    ASSERT_NEAR(s.camera.k2, -0.02, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_no_cam_uses_direction_preset ()
{
    std::cout << "Testing: no cam -> direction preset, default FOV" << std::endl;

    const auto cameras = makeRegistry();
    const TrackingCameraSource s =
        resolveTrackingCamera("", TRACKING_CAMERA_DIRECTION_DOWN,
                              &cameras, DEFAULT_CAM);

    ASSERT_TRUE(s.ok);
    ASSERT_FALSE(s.from_registry);
    ASSERT_NEAR(s.mount.pitch_deg, -90.0, 1e-9);
    ASSERT_NEAR(s.camera.hfov_deg, DEFAULT_CAM.hfov_deg, 1e-9);
    ASSERT_NEAR(s.camera.vfov_deg, DEFAULT_CAM.vfov_deg, 1e-9);
    ASSERT_NEAR(s.camera.k1, 0.0, 1e-9);
    ASSERT_NEAR(s.camera.k2, 0.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_unknown_cam_falls_back_to_preset ()
{
    std::cout << "Testing: cam not in registry -> direction preset" << std::endl;

    const auto cameras = makeRegistry();
    const TrackingCameraSource s =
        resolveTrackingCamera("ghost", TRACKING_CAMERA_DIRECTION_UP,
                              &cameras, DEFAULT_CAM);

    ASSERT_TRUE(s.ok);
    ASSERT_FALSE(s.from_registry);
    ASSERT_NEAR(s.mount.pitch_deg, 90.0, 1e-9);
    ASSERT_NEAR(s.camera.hfov_deg, DEFAULT_CAM.hfov_deg, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_no_registry_falls_back_to_preset ()
{
    std::cout << "Testing: no registry table -> direction preset" << std::endl;

    const TrackingCameraSource s =
        resolveTrackingCamera("down_cam", TRACKING_CAMERA_DIRECTION_BACK,
                              nullptr, DEFAULT_CAM);

    ASSERT_TRUE(s.ok);
    ASSERT_FALSE(s.from_registry);
    ASSERT_NEAR(s.mount.yaw_deg,   180.0, 1e-9);
    ASSERT_NEAR(s.mount.pitch_deg,   0.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_direction_presets ()
{
    std::cout << "Testing: presets front=0 back=yaw180 down=-90 up=+90" << std::endl;

    ASSERT_NEAR(trackingMountPreset(TRACKING_CAMERA_DIRECTION_FRONT).pitch_deg,   0.0, 1e-9);
    ASSERT_NEAR(trackingMountPreset(TRACKING_CAMERA_DIRECTION_BACK).yaw_deg,    180.0, 1e-9);
    ASSERT_NEAR(trackingMountPreset(TRACKING_CAMERA_DIRECTION_BACK).pitch_deg,    0.0, 1e-9);
    ASSERT_NEAR(trackingMountPreset(TRACKING_CAMERA_DIRECTION_DOWN).pitch_deg,  -90.0, 1e-9);
    ASSERT_NEAR(trackingMountPreset(TRACKING_CAMERA_DIRECTION_UP).pitch_deg,     90.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_cam_change_changes_key ()
{
    std::cout << "Testing: a cam change changes the resolved key" << std::endl;

    const auto cameras = makeRegistry();

    const TrackingCameraSource a =
        resolveTrackingCamera("down_cam", TRACKING_CAMERA_DIRECTION_DOWN,
                              &cameras, DEFAULT_CAM);
    const TrackingCameraSource a_again =
        resolveTrackingCamera("down_cam", TRACKING_CAMERA_DIRECTION_DOWN,
                              &cameras, DEFAULT_CAM);
    const TrackingCameraSource b =
        resolveTrackingCamera("front_cam", TRACKING_CAMERA_DIRECTION_DOWN,
                              &cameras, DEFAULT_CAM);

    ASSERT_TRUE(a.key == a_again.key);          // same cam -> same mount
    ASSERT_TRUE(a.key != b.key);                // cam change -> new mount
    ASSERT_TRUE(b.from_registry);

    // registry cam -> preset direction is a change too
    const TrackingCameraSource preset =
        resolveTrackingCamera("", TRACKING_CAMERA_DIRECTION_DOWN,
                              &cameras, DEFAULT_CAM);
    ASSERT_TRUE(a.key != preset.key);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_box_parse ()
{
    std::cout << "Testing: box [x,y,w,h] -> centre offset + size" << std::endl;

    double off_x = 0, off_y = 0, w = 0, h = 0;

    const nlohmann::json cmd = {{"box", {0.4, 0.3, 0.2, 0.1}}};
    ASSERT_TRUE(trackingBoxFromMessage(cmd, off_x, off_y, w, h));
    ASSERT_NEAR(off_x, 0.0,   1e-9);            // 0.4 + 0.1 - 0.5
    ASSERT_NEAR(off_y, -0.15, 1e-9);            // 0.3 + 0.05 - 0.5
    ASSERT_NEAR(w, 0.2, 1e-9);
    ASSERT_NEAR(h, 0.1, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_box_parse_rejects_malformed ()
{
    std::cout << "Testing: malformed box -> false" << std::endl;

    double off_x = 0, off_y = 0, w = 0, h = 0;

    ASSERT_FALSE(trackingBoxFromMessage(nlohmann::json::object(), off_x, off_y, w, h));
    ASSERT_FALSE(trackingBoxFromMessage({{"box", {0.1, 0.2}}}, off_x, off_y, w, h));
    ASSERT_FALSE(trackingBoxFromMessage({{"box", {0.1, 0.2, "x", 0.4}}}, off_x, off_y, w, h));
    ASSERT_FALSE(trackingBoxFromMessage({{"box", 5}}, off_x, off_y, w, h));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_wire_delta_inversion ()
{
    std::cout << "Testing: wire deltas -> image offset per direction" << std::endl;

    double off_x = 0, off_y = 0;

    // front/up share the same mapping: img_x = wx, img_y = -wy
    ASSERT_TRUE(trackingImageOffsetFromDeltas(0.1, -0.2,
        TRACKING_CAMERA_DIRECTION_FRONT, off_x, off_y));
    ASSERT_NEAR(off_x,  0.1, 1e-9);
    ASSERT_NEAR(off_y,  0.2, 1e-9);

    ASSERT_TRUE(trackingImageOffsetFromDeltas(0.1, -0.2,
        TRACKING_CAMERA_DIRECTION_UP, off_x, off_y));
    ASSERT_NEAR(off_x,  0.1, 1e-9);
    ASSERT_NEAR(off_y,  0.2, 1e-9);

    // back flips the deltas first: img_x = -wx, img_y = wy
    ASSERT_TRUE(trackingImageOffsetFromDeltas(0.1, -0.2,
        TRACKING_CAMERA_DIRECTION_BACK, off_x, off_y));
    ASSERT_NEAR(off_x, -0.1, 1e-9);
    ASSERT_NEAR(off_y, -0.2, 1e-9);

    // down passes the deltas through: img_x = wx, img_y = wy
    ASSERT_TRUE(trackingImageOffsetFromDeltas(0.1, -0.2,
        TRACKING_CAMERA_DIRECTION_DOWN, off_x, off_y));
    ASSERT_NEAR(off_x,  0.1, 1e-9);
    ASSERT_NEAR(off_y, -0.2, 1e-9);

    // NONE never reaches the bus
    ASSERT_FALSE(trackingImageOffsetFromDeltas(0.1, -0.2,
        TRACKING_CAMERA_DIRECTION_NONE, off_x, off_y));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_config_without_geo_projection ()
{
    std::cout << "Testing: config without geo_projection -> defaults, no throw" << std::endl;

    // the regression case: an old config with no geo_projection block
    // must not abort startup (value() on a null JSON throws)
    GeoCameraParams cam;
    cam.hfov_deg = 11.0;
    cam.vfov_deg = 22.0;
    std::string registry_path = "sentinel";

    try
    {
        trackingCameraConfigFromJson(nlohmann::json::object(), registry_path, cam);
        trackingCameraConfigFromJson({{"geo_projection", nullptr}}, registry_path, cam);
        trackingCameraConfigFromJson({{"geo_projection", "not-an-object"}}, registry_path, cam);
    }
    catch (const std::exception& e)
    {
        std::cerr << "ASSERTION FAILED: threw on missing/invalid geo_projection: "
                  << e.what() << std::endl;
        return false;
    }

    ASSERT_TRUE(registry_path.empty());
    ASSERT_NEAR(cam.hfov_deg, 11.0, 1e-9);    // untouched: defaults apply
    ASSERT_NEAR(cam.vfov_deg, 22.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_config_geo_projection_block ()
{
    std::cout << "Testing: geo_projection supplies registry path + FOV" << std::endl;

    const nlohmann::json cfg = {
        {"geo_projection", {
            {"camera_registry", "/tmp/geo_cams.json"},
            {"hfov_deg", 70.0},
            {"vfov_deg", 55.0}
        }}
    };

    GeoCameraParams cam;
    cam.hfov_deg = 11.0;
    cam.vfov_deg = 22.0;
    std::string registry_path;

    trackingCameraConfigFromJson(cfg, registry_path, cam);

    ASSERT_TRUE(registry_path == "/tmp/geo_cams.json");
    ASSERT_NEAR(cam.hfov_deg, 70.0, 1e-9);
    ASSERT_NEAR(cam.vfov_deg, 55.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_config_de_pilot_overrides ()
{
    std::cout << "Testing: de_pilot.tracking overrides geo_projection" << std::endl;

    const nlohmann::json cfg = {
        {"geo_projection", {
            {"camera_registry", "/tmp/geo_cams.json"},
            {"hfov_deg", 70.0},
            {"vfov_deg", 55.0}
        }},
        {"de_pilot", {{"tracking", {
            {"camera_registry", "/tmp/pilot_cams.json"},
            {"default_hfov_deg", 80.0},
            {"default_vfov_deg", 60.0}
        }}}}
    };

    GeoCameraParams cam;
    std::string registry_path;

    trackingCameraConfigFromJson(cfg, registry_path, cam);

    ASSERT_TRUE(registry_path == "/tmp/pilot_cams.json");
    ASSERT_NEAR(cam.hfov_deg, 80.0, 1e-9);
    ASSERT_NEAR(cam.vfov_deg, 60.0, 1e-9);

    // de_pilot.tracking without camera_registry keeps the geo path
    const nlohmann::json cfg2 = {
        {"geo_projection", {{"camera_registry", "/tmp/geo_cams.json"}}},
        {"de_pilot", {{"tracking", {{"default_hfov_deg", 90.0}}}}}
    };

    trackingCameraConfigFromJson(cfg2, registry_path, cam);

    ASSERT_TRUE(registry_path == "/tmp/geo_cams.json");
    ASSERT_NEAR(cam.hfov_deg, 90.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_resolved_cam_feeds_geometry ()
{
    std::cout << "Testing: registry mount drives offsetToBearing" << std::endl;

    const auto cameras = makeRegistry();
    const TrackingCameraSource s =
        resolveTrackingCamera("down_cam", TRACKING_CAMERA_DIRECTION_FRONT,
                              &cameras, DEFAULT_CAM);

    // a centred target through the -45 deg registry mount reads el -45
    const TrackingBearing b = offsetToBearing(0.0, 0.0, s.camera, s.mount,
                                              0.0, 0.0);
    ASSERT_TRUE(b.ok);
    ASSERT_NEAR(b.elevation_deg, -45.0, 1e-9);

    // the same offset through the preset mount would read -90 - proof
    // the registry mount, not the direction default, drove the result
    const TrackingCameraSource p =
        resolveTrackingCamera("", TRACKING_CAMERA_DIRECTION_DOWN,
                              &cameras, DEFAULT_CAM);
    const TrackingBearing bp = offsetToBearing(0.0, 0.0, p.camera, p.mount,
                                               0.0, 0.0);
    ASSERT_NEAR(bp.elevation_deg, -90.0, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failures = 0;

    if (!test_registry_cam_uses_registry_mount_and_intrinsics()) ++failures;
    if (!test_no_cam_uses_direction_preset()) ++failures;
    if (!test_unknown_cam_falls_back_to_preset()) ++failures;
    if (!test_no_registry_falls_back_to_preset()) ++failures;
    if (!test_direction_presets()) ++failures;
    if (!test_cam_change_changes_key()) ++failures;
    if (!test_box_parse()) ++failures;
    if (!test_box_parse_rejects_malformed()) ++failures;
    if (!test_wire_delta_inversion()) ++failures;
    if (!test_config_without_geo_projection()) ++failures;
    if (!test_config_geo_projection_block()) ++failures;
    if (!test_config_de_pilot_overrides()) ++failures;
    if (!test_resolved_cam_feeds_geometry()) ++failures;

    if (failures == 0)
    {
        std::cout << "All tracking camera tests passed!" << std::endl;
        return 0;
    }

    std::cerr << failures << " test(s) failed" << std::endl;
    return 1;
}
