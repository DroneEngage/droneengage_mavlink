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

// ---------------------------------------------------------------------
// MV-0050: the frame rule for `box`. The wire box is the RAW sensor
// rectangle while the deltas in `t` were already corrected by de_tracker
// for camera_orientation, camera_flipped and direction. These helpers
// mirror the tracker side of the wire (tracker_main.cpp onTrack) so a
// test can build the message a real tracker sends for a rotated camera.
// The EMA smoothing is skipped - positions, not smoothing, are compared.

/// mount-frame (corrected) position -> raw sensor position: the tracker
/// applies corrected = flip . orient(raw), so raw = orient^-1 . flip . p
static void mountToRawOffset (const double px, const double py,
                              const int orientation, const bool flipped,
                              double& raw_x, double& raw_y)
{
    const double fx = flipped ? -px : px;
    const double fy = py;
    switch (orientation)
    {
        case 1: raw_x = -fy; raw_y =  fx; break;   // 90 mount: inverse is 270
        case 2: raw_x = -fx; raw_y = -fy; break;   // 180: self-inverse
        case 3: raw_x =  fy; raw_y = -fx; break;   // 270 mount: inverse is 90
        default: raw_x =  fx; raw_y =  fy; break;
    }
}

/// raw centred offset -> the `t` deltas de_tracker sends:
/// orient -> flip -> BACK negation -> per-direction wire map
static void trackerWireDeltas (const double raw_x, const double raw_y,
                               const int orientation, const bool flipped,
                               const uint8_t direction,
                               double& wire_x, double& wire_y)
{
    double delta_x = raw_x, delta_y = raw_y;
    switch (orientation)
    {
        case 1: delta_x =  raw_y; delta_y = -raw_x; break;  // 90:  (x,y)->(y,-x)
        case 2: delta_x = -raw_x; delta_y = -raw_y; break;  // 180: (x,y)->(-x,-y)
        case 3: delta_x = -raw_y; delta_y =  raw_x; break;  // 270: (x,y)->(-y,x)
        default: break;                                     // 0/unknown: pass-through
    }
    if (flipped) delta_x = -delta_x;
    if (direction == TRACKING_CAMERA_DIRECTION_BACK)
    {
        delta_x = -delta_x;
        delta_y = -delta_y;
    }
    wire_x = delta_x;
    wire_y = (direction == TRACKING_CAMERA_DIRECTION_DOWN) ? delta_y : -delta_y;
}

/// the raw rect the tracker sends for a raw centred position
static nlohmann::json trackerBoxAround (const double raw_x, const double raw_y,
                                      const double w, const double h)
{
    return nlohmann::json::array({raw_x + 0.5 - w * 0.5,
                                  raw_y + 0.5 - h * 0.5, w, h});
}

bool test_orientation_180_box_bug_reproduced ()
{
    std::cout << "Testing: orientation 180 + box + preset mount - the bug" << std::endl;

    // camera_orientation=180 on a front preset mount: a target right and
    // below in the mount frame (+0.2,+0.1) sits at (-0.2,-0.1) in the raw
    // image. The pre-fix rule read the box centre - the bearing pointed
    // to the opposite side.
    const double px = 0.20, py = 0.10;
    double raw_x, raw_y;
    mountToRawOffset(px, py, /*orientation 180*/ 2, false, raw_x, raw_y);
    ASSERT_NEAR(raw_x, -px, 1e-9);
    ASSERT_NEAR(raw_y, -py, 1e-9);

    const nlohmann::json cmd =
        {{"box", trackerBoxAround(raw_x, raw_y, 0.10, 0.10)}};
    double wx, wy;
    trackerWireDeltas(raw_x, raw_y, 2, false,
                      TRACKING_CAMERA_DIRECTION_FRONT, wx, wy);

    double ox = 0, oy = 0, w = 0, h = 0;
    bool swapped = true;
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ false, ox, oy, w, h, swapped));
    ASSERT_NEAR(ox, px, 1e-9);          // corrected position, not the raw box
    ASSERT_NEAR(oy, py, 1e-9);
    ASSERT_FALSE(swapped);              // 180 keeps the sensor axes

    const GeoMountParams front =
        trackingMountPreset(TRACKING_CAMERA_DIRECTION_FRONT);
    const TrackingBearing fixed =
        offsetToBearing(ox, oy, DEFAULT_CAM, front, 0.0, 0.0);
    const TrackingBearing buggy =       // the pre-fix rule: raw box centre
        offsetToBearing(raw_x, raw_y, DEFAULT_CAM, front, 0.0, 0.0);
    ASSERT_TRUE(fixed.ok && buggy.ok);
    ASSERT_TRUE(fixed.azimuth_deg > 0.0);        // the target is on the right
    ASSERT_TRUE(buggy.azimuth_deg < 0.0);        // the old read pointed left
    ASSERT_NEAR(buggy.azimuth_deg,   -fixed.azimuth_deg,   1e-9);
    ASSERT_NEAR(buggy.elevation_deg, -fixed.elevation_deg, 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_preset_mount_box_matches_deltas ()
{
    std::cout << "Testing: preset mount - box message gives the deltas bearing" << std::endl;

    // a fixed physical target at the corrected mount-frame position p:
    // for every camera_orientation, camera_flipped and direction the
    // wire box holds the raw rect while the deltas hold the correction -
    // the resolved offset must be p either way
    const double px = 0.15, py = -0.10;
    const uint8_t directions[] = {
        TRACKING_CAMERA_DIRECTION_FRONT, TRACKING_CAMERA_DIRECTION_BACK,
        TRACKING_CAMERA_DIRECTION_DOWN,  TRACKING_CAMERA_DIRECTION_UP};

    for (int o = 0; o <= 3; ++o)
    for (int f = 0; f <= 1; ++f)
    for (const uint8_t dir : directions)
    {
        double raw_x, raw_y;
        mountToRawOffset(px, py, o, f == 1, raw_x, raw_y);

        const nlohmann::json cmd =
            {{"box", trackerBoxAround(raw_x, raw_y, 0.10, 0.10)}};
        double wx, wy;
        trackerWireDeltas(raw_x, raw_y, o, f == 1, dir, wx, wy);

        double ox = 0, oy = 0, w = 0, h = 0;
        bool swapped = true;
        ASSERT_TRUE(trackingImageOffsetFromMessage(
            cmd, wx, wy, dir, /*from_registry*/ false, ox, oy, w, h, swapped));
        ASSERT_NEAR(ox, px, 1e-9);
        ASSERT_NEAR(oy, py, 1e-9);
        ASSERT_NEAR(w, 0.10, 1e-9);     // square box: swap-invariant
        ASSERT_NEAR(h, 0.10, 1e-9);
        ASSERT_FALSE(swapped);          // no `o` on the wire -> no swap

        // the bearing from the box message equals the deltas' bearing
        const GeoMountParams mount = trackingMountPreset(dir);
        const TrackingBearing b_box =
            offsetToBearing(ox, oy, DEFAULT_CAM, mount, 0.0, 0.0);
        double dx = 0, dy = 0;
        ASSERT_TRUE(trackingImageOffsetFromDeltas(wx, wy, dir, dx, dy));
        const TrackingBearing b_delta =
            offsetToBearing(dx, dy, DEFAULT_CAM, mount, 0.0, 0.0);
        ASSERT_TRUE(b_box.ok && b_delta.ok);
        ASSERT_NEAR(b_box.azimuth_deg,   b_delta.azimuth_deg,   1e-9);
        ASSERT_NEAR(b_box.elevation_deg, b_delta.elevation_deg, 1e-9);
    }

    std::cout << "passed" << std::endl;
    return true;
}

bool test_registry_mount_box_no_double_rotation ()
{
    std::cout << "Testing: registry mount - raw box, rotation applied once" << std::endl;

    // registry mount roll 180 describes the same physical rotation the
    // tracker's camera_orientation=180 describes. The wire box is raw;
    // the deltas carry the tracker-side correction. The raw centre must
    // be used - the mount applies the rotation exactly once.
    const double px = 0.20, py = 0.10;   // mount-frame position
    double raw_x, raw_y;
    mountToRawOffset(px, py, 2, false, raw_x, raw_y);    // (-0.2,-0.1)

    const nlohmann::json cmd =
        {{"box", trackerBoxAround(raw_x, raw_y, 0.10, 0.10)}};
    double wx, wy;
    trackerWireDeltas(raw_x, raw_y, 2, false,
                      TRACKING_CAMERA_DIRECTION_FRONT, wx, wy);

    double ox = 0, oy = 0, w = 0, h = 0;
    bool swapped = true;
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ true, ox, oy, w, h, swapped));
    ASSERT_NEAR(ox, raw_x, 1e-9);        // the raw box, not the deltas
    ASSERT_NEAR(oy, raw_y, 1e-9);
    ASSERT_FALSE(swapped);               // the raw box stays in sensor axes

    // mount roll 180 on the raw centre lands on the mount-frame position;
    // the tracker-corrected value through the same mount would rotate twice
    GeoMountParams mount;
    mount.pitch_deg = -45.0;
    mount.roll_deg  = 180.0;
    GeoMountParams mount_unrolled = mount;
    mount_unrolled.roll_deg = 0.0;
    const TrackingBearing once =
        offsetToBearing(ox, oy, DEFAULT_CAM, mount, 0.0, 0.0);
    const TrackingBearing reference =   // the same target, unrolled camera
        offsetToBearing(px, py, DEFAULT_CAM, mount_unrolled, 0.0, 0.0);
    const TrackingBearing twice =
        offsetToBearing(px, py, DEFAULT_CAM, mount, 0.0, 0.0);
    ASSERT_TRUE(once.ok && reference.ok && twice.ok);
    ASSERT_NEAR(once.azimuth_deg,   reference.azimuth_deg,   1e-9);
    ASSERT_NEAR(once.elevation_deg, reference.elevation_deg, 1e-9);
    ASSERT_TRUE(once.azimuth_deg > 0.0);   // right, below - one rotation
    ASSERT_TRUE(twice.azimuth_deg < 0.0);  // the double-rotation outcome

    // a registry stream without a box still resolves through the deltas
    const nlohmann::json no_box = nlohmann::json::object();
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        no_box, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ true, ox, oy, w, h, swapped));
    ASSERT_NEAR(ox, px, 1e-9);

    // direction NONE: the deltas are unusable, the box centre is the
    // last-resort position; without a box there is no position at all
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd, wx, wy, TRACKING_CAMERA_DIRECTION_NONE,
        /*from_registry*/ false, ox, oy, w, h, swapped));
    ASSERT_NEAR(ox, raw_x, 1e-9);
    ASSERT_FALSE(swapped);               // raw box centre: sensor axes
    ASSERT_FALSE(trackingImageOffsetFromMessage(
        no_box, wx, wy, TRACKING_CAMERA_DIRECTION_NONE,
        /*from_registry*/ false, ox, oy, w, h, swapped));

    std::cout << "passed" << std::endl;
    return true;
}

// ---------------------------------------------------------------------
// MV-0057: the deltas live in the corrected frame. For camera_orientation
// 90/270 (wire `o`) the corrected x axis is the raw sensor vertical, so
// the sensor vfov spans it - and the box size follows the offset frame.

/// the camera FOV the geometry must use for a resolved offset: swapped
/// axes -> the corrected x axis spans the sensor vfov (the same swap
/// CTrackingManager::onTrackMessage applies)
static GeoCameraParams fovForOffset (const GeoCameraParams& cam,
                                     const bool swapped)
{
    GeoCameraParams c = cam;
    if (swapped) std::swap(c.hfov_deg, c.vfov_deg);
    return c;
}

bool test_orientation_wire_field ()
{
    std::cout << "Testing: `o` wire field parse" << std::endl;

    ASSERT_TRUE(trackingOrientationFromMessage(nlohmann::json::object()) == 0);
    ASSERT_TRUE(trackingOrientationFromMessage({{"o", 1}}) == 1);
    ASSERT_TRUE(trackingOrientationFromMessage({{"o", 3}}) == 3);
    ASSERT_TRUE(trackingOrientationFromMessage({{"o", 5}}) == 0);   // out of range
    ASSERT_TRUE(trackingOrientationFromMessage({{"o", "x"}}) == 0); // malformed
    ASSERT_TRUE(trackingOrientationFromMessage({{"o", 1.5}}) == 0); // non-integer

    ASSERT_TRUE(trackingOrientationSwapsAxes(1));    // 90 deg
    ASSERT_TRUE(trackingOrientationSwapsAxes(3));    // 270 deg
    ASSERT_FALSE(trackingOrientationSwapsAxes(0));
    ASSERT_FALSE(trackingOrientationSwapsAxes(2));   // 180 keeps the axes

    std::cout << "passed" << std::endl;
    return true;
}

bool test_orientation_90_angle_bug_reproduced ()
{
    std::cout << "Testing: orientation 90 + preset mount - the FOV axis bug" << std::endl;

    // default FOV 62.2 x 48.8, camera_orientation 90 on a front preset:
    // the tracker stamps `o`=1 and the deltas are in the corrected
    // frame. The corrected x axis is the raw sensor vertical - it spans
    // the 48.8 deg vfov, but the pre-fix read applied the 62.2 deg
    // hfov: a corrected x offset of 0.25 read as ~16.8 deg instead of
    // ~12.8 deg (the numbers the bug report measured)
    const double px = 0.25, py = 0.0;
    double raw_x, raw_y;
    mountToRawOffset(px, py, 1, false, raw_x, raw_y);

    const nlohmann::json cmd =
        {{"box", trackerBoxAround(raw_x, raw_y, 0.10, 0.10)}, {"o", 1}};
    double wx, wy;
    trackerWireDeltas(raw_x, raw_y, 1, false,
                      TRACKING_CAMERA_DIRECTION_FRONT, wx, wy);

    double ox = 0, oy = 0, w = 0, h = 0;
    bool swapped = false;
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ false, ox, oy, w, h, swapped));
    ASSERT_TRUE(swapped);
    ASSERT_NEAR(ox, px, 1e-9);
    ASSERT_NEAR(oy, py, 1e-9);

    const GeoMountParams front =
        trackingMountPreset(TRACKING_CAMERA_DIRECTION_FRONT);
    const TrackingBearing buggy =       // the pre-fix read: hfov on x
        offsetToBearing(ox, oy, DEFAULT_CAM, front, 0.0, 0.0);
    const TrackingBearing fixed =
        offsetToBearing(ox, oy, fovForOffset(DEFAULT_CAM, swapped),
                        front, 0.0, 0.0);
    ASSERT_TRUE(buggy.ok && fixed.ok);
    ASSERT_NEAR(buggy.azimuth_deg, 16.8, 0.1);   // hfov on the sensor height
    ASSERT_NEAR(fixed.azimuth_deg, 12.8, 0.1);   // vfov - the physical axis

    std::cout << "passed" << std::endl;
    return true;
}

bool test_rotated_preset_bearing_matches_physical_ray ()
{
    std::cout << "Testing: preset bearing = the physical camera ray" << std::endl;

    // the physical check: a camera_orientation index o IS a sensor roll
    // of -90*o on the mount. The reference rolls the raw sensor ray
    // through the mount; the deltas path with the FOV swap must give
    // the same bearing
    const double px = 0.25, py = 0.10;
    const int orientations[] = {0, 1, 2, 3};

    for (const int o : orientations)
    {
        double raw_x, raw_y;
        mountToRawOffset(px, py, o, false, raw_x, raw_y);

        const nlohmann::json cmd =
            {{"box", trackerBoxAround(raw_x, raw_y, 0.10, 0.20)}, {"o", o}};
        double wx, wy;
        trackerWireDeltas(raw_x, raw_y, o, false,
                          TRACKING_CAMERA_DIRECTION_FRONT, wx, wy);

        double ox = 0, oy = 0, w = 0, h = 0;
        bool swapped = true;
        ASSERT_TRUE(trackingImageOffsetFromMessage(
            cmd, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
            /*from_registry*/ false, ox, oy, w, h, swapped));
        ASSERT_TRUE(swapped == ((o == 1) || (o == 3)));
        ASSERT_NEAR(ox, px, 1e-9);
        ASSERT_NEAR(oy, py, 1e-9);

        const GeoMountParams mount =
            trackingMountPreset(TRACKING_CAMERA_DIRECTION_FRONT);
        const TrackingBearing fixed = offsetToBearing(
            ox, oy, fovForOffset(DEFAULT_CAM, swapped), mount, 0.0, 0.0);

        // reference: the raw sensor offset through the raw FOV on the
        // physically rolled mount
        GeoMountParams rolled = mount;
        rolled.roll_deg = -90.0 * o;
        const TrackingBearing physical = offsetToBearing(
            raw_x, raw_y, DEFAULT_CAM, rolled, 0.0, 0.0);

        ASSERT_TRUE(fixed.ok && physical.ok);
        ASSERT_NEAR(fixed.azimuth_deg,   physical.azimuth_deg,   1e-9);
        ASSERT_NEAR(fixed.elevation_deg, physical.elevation_deg, 1e-9);
    }

    std::cout << "passed" << std::endl;
    return true;
}

bool test_box_size_follows_offset_frame ()
{
    std::cout << "Testing: box size is in the same frame as the offset" << std::endl;

    // a preset mount reads the position from the deltas (corrected
    // frame): the box size must be in the same frame - a raw w=0.10,
    // h=0.20 rect is 0.20 wide in the corrected view of a 90 deg camera
    double raw_x, raw_y;
    mountToRawOffset(0.15, -0.10, 1, false, raw_x, raw_y);
    const nlohmann::json cmd =
        {{"box", trackerBoxAround(raw_x, raw_y, 0.10, 0.20)}, {"o", 1}};
    double wx, wy;
    trackerWireDeltas(raw_x, raw_y, 1, false,
                      TRACKING_CAMERA_DIRECTION_FRONT, wx, wy);

    double ox = 0, oy = 0, w = 0, h = 0;
    bool swapped = false;
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ false, ox, oy, w, h, swapped));
    ASSERT_TRUE(swapped);
    ASSERT_NEAR(w, 0.20, 1e-9);     // raw height -> corrected width
    ASSERT_NEAR(h, 0.10, 1e-9);

    // orientation 0: the box size passes through unchanged
    const nlohmann::json cmd0 =
        {{"box", trackerBoxAround(0.15, -0.10, 0.10, 0.20)}, {"o", 0}};
    trackerWireDeltas(0.15, -0.10, 0, false,
                      TRACKING_CAMERA_DIRECTION_FRONT, wx, wy);
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd0, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ false, ox, oy, w, h, swapped));
    ASSERT_FALSE(swapped);
    ASSERT_NEAR(w, 0.10, 1e-9);
    ASSERT_NEAR(h, 0.20, 1e-9);

    // a registry mount reads the raw box: the size stays in sensor
    // axes even when `o` stamps a rotated tracker
    ASSERT_TRUE(trackingImageOffsetFromMessage(
        cmd, wx, wy, TRACKING_CAMERA_DIRECTION_FRONT,
        /*from_registry*/ true, ox, oy, w, h, swapped));
    ASSERT_FALSE(swapped);
    ASSERT_NEAR(w, 0.10, 1e-9);
    ASSERT_NEAR(h, 0.20, 1e-9);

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
    if (!test_orientation_180_box_bug_reproduced()) ++failures;
    if (!test_preset_mount_box_matches_deltas()) ++failures;
    if (!test_registry_mount_box_no_double_rotation()) ++failures;
    if (!test_orientation_wire_field()) ++failures;
    if (!test_orientation_90_angle_bug_reproduced()) ++failures;
    if (!test_rotated_preset_bearing_matches_physical_ray()) ++failures;
    if (!test_box_size_follows_offset_frame()) ++failures;

    if (failures == 0)
    {
        std::cout << "All tracking camera tests passed!" << std::endl;
        return 0;
    }

    std::cerr << failures << " test(s) failed" << std::endl;
    return 1;
}
