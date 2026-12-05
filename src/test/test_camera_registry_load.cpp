/**
 * @file test_camera_registry_load.cpp
 * @brief tests for de_common de_libs/camera_registry.hpp load() (MV-0051):
 * a registry entry whose values carry the wrong JSON type must not stop
 * the load.
 *
 * CameraRegistryEntry::fromJson reads fields with get<int>() /
 * get<double>(), which throw nlohmann::json::type_error on a type
 * mismatch (e.g. image_width as a string). CCameraRegistry::load calls
 * fromJson per entry and must contain that throw: skip the bad entry,
 * keep the error text and keep the other cameras. de_mavlink calls
 * load() from CTrackingManager::readConfigParameters, so an uncaught
 * throw there can stop the module at start or on a config reload.
 *
 * Same style as the other tests in this dir: primitives only, no
 * MAVLink SDK, no module state.
 */
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

#include "../de_common/de_libs/camera_registry.hpp"

using namespace de::camera;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

static std::string writeFile (const char* path, const std::string& body)
{
    std::ofstream out(path, std::ios::trunc);
    out << body;
    out.close();
    return path;
}

/// one good camera plus a bad one whose image_width is a string
static const char* REGISTRY_WRONG_INT_TYPE = R"({
  "cameras": {
    "GOOD": {
      "image_width": 640, "image_height": 480,
      "camera_matrix": [700.0, 0.0, 320.0, 0.0, 701.0, 240.0, 0.0, 0.0, 1.0],
      "mount_pitch_deg": -90.0
    },
    "BAD_WIDTH": {
      "image_width": "640", "image_height": 480,
      "camera_matrix": [700.0, 0.0, 320.0, 0.0, 701.0, 240.0, 0.0, 0.0, 1.0]
    }
  }
})";

/// one good camera plus a bad one whose mount angle is a string
static const char* REGISTRY_WRONG_DOUBLE_TYPE = R"({
  "cameras": {
    "GOOD": {
      "image_width": 640, "image_height": 480,
      "camera_matrix": [700.0, 0.0, 320.0, 0.0, 701.0, 240.0, 0.0, 0.0, 1.0]
    },
    "BAD_MOUNT": {
      "image_width": 640, "image_height": 480,
      "camera_matrix": [700.0, 0.0, 320.0, 0.0, 701.0, 240.0, 0.0, 0.0, 1.0],
      "mount_pitch_deg": "down"
    }
  }
})";


/// root cause: fromJson itself throws type_error on a wrong value type
bool test_fromJson_throws_on_wrong_type ()
{
    std::cout << "Testing: fromJson throws type_error on a wrong value type..." << std::endl;

    CameraRegistryEntry e;
    std::string err;
    const nlohmann::json bad = nlohmann::json::parse(R"({"image_width": "640"})");

    bool threw_type_error = false;
    try
    {
        e.fromJson(bad, err);
    }
    catch (const nlohmann::json::type_error&)
    {
        threw_type_error = true;
    }
    ASSERT_TRUE(threw_type_error);

    std::cout << "passed" << std::endl;
    return true;
}

/// the fix: load() contains the throw - bad entry skipped, error kept
bool test_load_skips_wrong_int_type ()
{
    std::cout << "Testing: load skips an entry with a string image_width..." << std::endl;

    const std::string path = "/tmp/de_test_camera_registry_wrong_int.json";
    writeFile(path.c_str(), REGISTRY_WRONG_INT_TYPE);

    CCameraRegistry reg;
    std::string err;
    ASSERT_TRUE(reg.load(path, err));
    ASSERT_TRUE(reg.size() == 1);
    ASSERT_TRUE(reg.find("GOOD") != nullptr);
    ASSERT_TRUE(reg.find("BAD_WIDTH") == nullptr);
    ASSERT_TRUE(err.find("BAD_WIDTH") != std::string::npos);   // error kept

    std::cout << "passed" << std::endl;
    return true;
}

/// same for a wrong-typed double field (mount_pitch_deg)
bool test_load_skips_wrong_double_type ()
{
    std::cout << "Testing: load skips an entry with a string mount_pitch_deg..." << std::endl;

    const std::string path = "/tmp/de_test_camera_registry_wrong_double.json";
    writeFile(path.c_str(), REGISTRY_WRONG_DOUBLE_TYPE);

    CCameraRegistry reg;
    std::string err;
    ASSERT_TRUE(reg.load(path, err));
    ASSERT_TRUE(reg.size() == 1);
    ASSERT_TRUE(reg.find("GOOD") != nullptr);
    ASSERT_TRUE(reg.find("BAD_MOUNT") == nullptr);
    ASSERT_TRUE(err.find("BAD_MOUNT") != std::string::npos);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failures = 0;

    if (!test_fromJson_throws_on_wrong_type()) ++failures;
    if (!test_load_skips_wrong_int_type()) ++failures;
    if (!test_load_skips_wrong_double_type()) ++failures;

    if (failures == 0)
    {
        std::cout << "All camera registry load tests passed!" << std::endl;
        return 0;
    }

    std::cerr << failures << " test(s) failed" << std::endl;
    return 1;
}
