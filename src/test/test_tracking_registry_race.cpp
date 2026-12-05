/**
 * @file test_tracking_registry_race.cpp
 * @brief tests for tracking/fcb_tracking_camera_store.hpp (MV-0052).
 *
 * CTrackingManager::reloadParametersIfConfigChanged runs on the
 * scheduler thread (loopScheduler's ~5 s config-file check) while
 * onTrackMessage / onStatusChanged resolve cameras on the bus receive
 * thread. Before the fix both touched the camera registry map, the
 * direction and the active key without a lock - a ThreadSanitizer run
 * on that exact pattern reports data races (std::map::find inside
 * resolveTrackingCamera vs std::map::clear/refill inside
 * CCameraRegistry::load, plus the active-key string).
 *
 * The store puts one mutex around the whole state; resolve + key
 * compare + key adopt run inside the same critical section.
 *
 * Tests here:
 *  - the resolution semantics survive the refactor (registry hit,
 *    preset fallback, key-changed reporting, reload invalidation,
 *    direction store)
 *  - a stress run hammers reloadFromConfig on one thread against
 *    resolveForPush/setDirection on others and requires every resolve
 *    to return a well-formed source. Build this file with
 *    -fsanitize=thread to race-check the store itself:
 *      g++ -std=c++17 -fsanitize=thread -I.. test_tracking_registry_race.cpp -lpthread
 *
 * Same style as the other tests in this dir: primitives only, no
 * MAVLink SDK, no module state.
 */
#include <atomic>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "../tracking/fcb_tracking_camera_store.hpp"

using namespace de::fcb::tracking;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

static void writeFile (const char* path, const std::string& body)
{
    std::ofstream out(path, std::ios::trunc);
    out << body;
    out.close();
}

static const char* REGISTRY_A = R"({
  "cameras": {
    "NOSE": {
      "image_width": 640, "image_height": 480,
      "camera_matrix": [700.0, 0.0, 320.0, 0.0, 701.0, 240.0, 0.0, 0.0, 1.0],
      "mount_pitch_deg": 0.0
    },
    "BELLY": {
      "image_width": 1280, "image_height": 720,
      "camera_matrix": [900.0, 0.0, 640.0, 0.0, 901.0, 360.0, 0.0, 0.0, 1.0],
      "mount_pitch_deg": -90.0
    }
  }
})";

/// same cameras, different mounts - a reload under the same cam_id must
/// still re-resolve (the active key is invalidated)
static const char* REGISTRY_B = R"({
  "cameras": {
    "NOSE": {
      "image_width": 640, "image_height": 480,
      "camera_matrix": [700.0, 0.0, 320.0, 0.0, 701.0, 240.0, 0.0, 0.0, 1.0],
      "mount_pitch_deg": 45.0
    },
    "BELLY": {
      "image_width": 1280, "image_height": 720,
      "camera_matrix": [900.0, 0.0, 640.0, 0.0, 901.0, 360.0, 0.0, 0.0, 1.0],
      "mount_pitch_deg": -30.0
    }
  }
})";

static const char* PATH_A = "/tmp/de_test_registry_race_a.json";
static const char* PATH_B = "/tmp/de_test_registry_race_b.json";

static nlohmann::json configWithRegistry (const char* path)
{
    nlohmann::json config;
    config["de_pilot"]["tracking"]["camera_registry"] = path;
    config["de_pilot"]["tracking"]["default_hfov_deg"] = 62.0;
    config["de_pilot"]["tracking"]["default_vfov_deg"] = 48.0;
    return config;
}


/// registry hit resolves to the entry and reports the key change once
bool test_resolve_registry_hit_and_key_change ()
{
    std::cout << "Testing: registry hit resolves and reports key change once..." << std::endl;

    writeFile(PATH_A, REGISTRY_A);
    CTrackingCameraStore store;
    std::string err;
    ASSERT_TRUE(store.reloadFromConfig(configWithRegistry(PATH_A), err));
    ASSERT_TRUE(err.empty());

    bool key_changed = false;
    TrackingCameraSource source = store.resolveForPush("NOSE", key_changed);
    ASSERT_TRUE(source.ok);
    ASSERT_TRUE(source.from_registry);
    ASSERT_TRUE(source.key == "cam:NOSE");
    ASSERT_TRUE(key_changed);            // first resolve adopts the key

    source = store.resolveForPush("NOSE", key_changed);
    ASSERT_TRUE(source.key == "cam:NOSE");
    ASSERT_FALSE(key_changed);           // same key: no re-push

    source = store.resolveForPush("BELLY", key_changed);
    ASSERT_TRUE(source.key == "cam:BELLY");
    ASSERT_TRUE(key_changed);            // a cam change re-pushes

    std::cout << "passed" << std::endl;
    return true;
}

/// unknown cam_id falls back to the direction preset
bool test_unknown_cam_resolves_preset ()
{
    std::cout << "Testing: unknown cam_id resolves the direction preset..." << std::endl;

    writeFile(PATH_A, REGISTRY_A);
    CTrackingCameraStore store;
    std::string err;
    ASSERT_TRUE(store.reloadFromConfig(configWithRegistry(PATH_A), err));

    bool key_changed = false;
    const TrackingCameraSource source = store.resolveForPush("GHOST", key_changed);
    ASSERT_TRUE(source.ok);
    ASSERT_FALSE(source.from_registry);
    ASSERT_TRUE(source.key == "preset:1:GHOST");   // FRONT preset + cam_id
    ASSERT_TRUE(key_changed);

    std::cout << "passed" << std::endl;
    return true;
}

/// no registry path configured: loaded=false, empty err, preset applies
bool test_no_registry_path_resolves_preset ()
{
    std::cout << "Testing: no registry path resolves the preset..." << std::endl;

    CTrackingCameraStore store;
    std::string err;
    ASSERT_FALSE(store.reloadFromConfig(nlohmann::json::object(), err));
    ASSERT_TRUE(err.empty());            // silent: no registry configured

    bool key_changed = false;
    const TrackingCameraSource source = store.resolveForPush("", key_changed);
    ASSERT_TRUE(source.ok);
    ASSERT_FALSE(source.from_registry);
    ASSERT_TRUE(source.key == "preset:1");   // FRONT preset, no cam_id
    ASSERT_TRUE(key_changed);

    std::cout << "passed" << std::endl;
    return true;
}

/// a config reload invalidates the active key: the same cam_id reports
/// a change again so the mount re-pushes (edited FOV/mount applies)
bool test_reload_invalidates_active_key ()
{
    std::cout << "Testing: reload invalidates the active key..." << std::endl;

    writeFile(PATH_A, REGISTRY_A);
    writeFile(PATH_B, REGISTRY_B);
    CTrackingCameraStore store;
    std::string err;
    ASSERT_TRUE(store.reloadFromConfig(configWithRegistry(PATH_A), err));

    bool key_changed = false;
    TrackingCameraSource source = store.resolveForPush("NOSE", key_changed);
    ASSERT_TRUE(key_changed);
    ASSERT_TRUE(source.mount.pitch_deg == 0.0);

    // reload a different table under the same cam_id
    ASSERT_TRUE(store.reloadFromConfig(configWithRegistry(PATH_B), err));
    source = store.resolveForPush("NOSE", key_changed);
    ASSERT_TRUE(key_changed);            // invalidated: re-pushes
    ASSERT_TRUE(source.mount.pitch_deg == 45.0);

    std::cout << "passed" << std::endl;
    return true;
}

/// direction store round-trip feeds the preset resolution
bool test_direction_store ()
{
    std::cout << "Testing: direction store feeds the preset resolution..." << std::endl;

    CTrackingCameraStore store;
    std::string err;
    ASSERT_FALSE(store.reloadFromConfig(nlohmann::json::object(), err));
    ASSERT_TRUE(store.direction() == TRACKING_CAMERA_DIRECTION_FRONT);

    store.setDirection(TRACKING_CAMERA_DIRECTION_DOWN);
    ASSERT_TRUE(store.direction() == TRACKING_CAMERA_DIRECTION_DOWN);

    bool key_changed = false;
    const TrackingCameraSource source = store.resolveForPush("", key_changed);
    ASSERT_TRUE(source.key == "preset:3");   // DOWN preset
    ASSERT_TRUE(source.mount.pitch_deg == -90.0);

    std::cout << "passed" << std::endl;
    return true;
}

/**
 * MV-0052 stress: one thread reloads the registry (clear + refill of
 * the camera map + active-key invalidation) while others resolve and
 * store the direction - the production interleave is scheduler reload
 * vs bus-thread resolve. Every resolve must return a well-formed
 * source; under -fsanitize=thread this also proves the lock covers the
 * whole state (the pre-fix pattern reports races on the same workload).
 */
bool test_concurrent_reload_and_resolve ()
{
    std::cout << "Testing: concurrent reload and resolve stay consistent..." << std::endl;

    writeFile(PATH_A, REGISTRY_A);
    writeFile(PATH_B, REGISTRY_B);
    const nlohmann::json config_a = configWithRegistry(PATH_A);
    const nlohmann::json config_b = configWithRegistry(PATH_B);
    const nlohmann::json config_none = nlohmann::json::object();

    CTrackingCameraStore store;
    std::string err;
    ASSERT_TRUE(store.reloadFromConfig(config_a, err));

    std::atomic<int> reloads{0};
    std::atomic<int> resolves{0};
    std::atomic<bool> ok{true};

    // scheduler-thread side: alternate the registry table and the
    // no-registry config so both load branches run under contention
    std::thread writer([&]() {
        for (int i = 0; i < 150; ++i)
        {
            std::string werr;
            const nlohmann::json& config =
                (i % 3 == 0) ? config_none : ((i % 3 == 1) ? config_a : config_b);
            store.reloadFromConfig(config, werr);
            reloads.fetch_add(1);
        }
    });

    // bus-thread sides: resolve + direction writes, as updateTrackingCamera /
    // onStatusChanged do
    std::vector<std::thread> readers;
    for (int t = 0; t < 3; ++t)
    {
        readers.emplace_back([&, t]() {
            static const char* cams[] = {"NOSE", "BELLY", "GHOST", ""};
            for (int i = 0; i < 20000; ++i)
            {
                if (i % 1000 == 0) store.setDirection(1 + (i / 1000) % 4);
                bool key_changed = false;
                const TrackingCameraSource source =
                    store.resolveForPush(cams[(i + t) % 4], key_changed);
                if (!source.ok || source.key.empty())
                {
                    ok.store(false);
                    return;
                }
                resolves.fetch_add(1);
            }
        });
    }

    writer.join();
    for (auto& r : readers) r.join();

    ASSERT_TRUE(ok.load());
    ASSERT_TRUE(reloads.load() == 150);
    ASSERT_TRUE(resolves.load() == 3 * 20000);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failures = 0;

    if (!test_resolve_registry_hit_and_key_change()) ++failures;
    if (!test_unknown_cam_resolves_preset()) ++failures;
    if (!test_no_registry_path_resolves_preset()) ++failures;
    if (!test_reload_invalidates_active_key()) ++failures;
    if (!test_direction_store()) ++failures;
    if (!test_concurrent_reload_and_resolve()) ++failures;

    if (failures == 0)
    {
        std::cout << "All tracking registry race tests passed!" << std::endl;
        return 0;
    }

    std::cerr << failures << " test(s) failed" << std::endl;
    return 1;
}
