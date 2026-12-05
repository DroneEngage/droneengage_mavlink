/**
 * @file test_tracking_input_logic.cpp
 * @brief tests for the pure tracking input decisions
 *  (tracking/fcb_tracking_input_logic.hpp, MV-0031): a 1044 status
 *  with a missing or mistyped a/b/c is rejected, a 1043 location with
 *  an empty t[] or items without y yields nothing, a STOPPED status
 *  keeps the stored camera direction, and the tracker logic selection
 *  follows the vehicle family - every multirotor the quad logic, a
 *  rover/boat no logic at all.
 *
 *  Same style as the other tests in this dir: primitives only, no
 *  module state - fcb_modes.cpp is linked only for the real
 *  MAV_TYPE -> vehicle_type mapping used by the hexacopter/octocopter
 *  checks.
 */
#include <iostream>
#include <string>
#include "../tracking/fcb_tracking_input_logic.hpp"
#include "../de_common/de_databus/messages.hpp"   // TrackingTarget_STATUS_*, TRACKING_CAMERA_DIRECTION_*
#include "../fcb_modes.hpp"                     // CFCBModes::getAndruavVehicleType + ANDRUAV enums
#include <ardupilotmega/mavlink.h>              // MAV_TYPE_HEXAROTOR, MAV_TYPE_OCTOROTOR

using namespace de::fcb::tracking;

// the literals must equal the real wire constants
static_assert(TRACKING_INPUT_STATUS_STOPPED == TrackingTarget_STATUS_TRACKING_STOPPED);
static_assert(TRACKING_INPUT_DIRECTION_DOWN == TRACKING_CAMERA_DIRECTION_DOWN);

// Simple test framework macros (same style as the other tests in this dir)
#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))


bool test_status_message_validation ()
{
    std::cout << "Testing: 1044 field validation..." << std::endl;

    const Json_de good = Json_de::parse (R"({"a":2,"b":3,"c":false})");
    ASSERT_TRUE (trackingStatusMessageValid (good));

    // each missing or mistyped field rejects the whole message - the
    // parser must cause no exception and no state change
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({"b":1,"c":true})")));          // no a
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({"a":3,"c":true})")));           // no b
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({"a":3,"b":1})")));              // no c
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({"a":3,"b":"front","c":true})"))); // b wrong type
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({"a":3,"b":1,"c":1})")));        // c not bool
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({"a":"2","b":1,"c":true})")));   // a not int
    ASSERT_FALSE (trackingStatusMessageValid (Json_de::parse (R"({})")));                          // empty

    std::cout << "passed" << std::endl;
    return true;
}


bool test_location_message_extraction ()
{
    std::cout << "Testing: 1043 t[] extraction..." << std::endl;

    double x_ratio = -1.0, yz_ratio = -1.0;

    // an empty array or a missing/non-array t sends nothing
    ASSERT_FALSE (trackingLocationFromMessage (Json_de::parse (R"({"t":[]})"), x_ratio, yz_ratio));
    ASSERT_FALSE (trackingLocationFromMessage (Json_de::parse (R"({})"), x_ratio, yz_ratio));
    ASSERT_FALSE (trackingLocationFromMessage (Json_de::parse (R"({"t":1})"), x_ratio, yz_ratio));

    // an item with no y sends nothing
    ASSERT_FALSE (trackingLocationFromMessage (Json_de::parse (R"({"t":[{"x":0.1}]})"), x_ratio, yz_ratio));

    // a malformed item is skipped, not read - no json exception
    ASSERT_FALSE (trackingLocationFromMessage (Json_de::parse (R"({"t":[{"x":"bad","y":0.2}]})"), x_ratio, yz_ratio));
    ASSERT_FALSE (trackingLocationFromMessage (Json_de::parse (R"({"t":[0.5]})"), x_ratio, yz_ratio));

    // a valid item supplies both deltas
    ASSERT_TRUE (trackingLocationFromMessage (Json_de::parse (R"({"t":[{"x":0.1,"y":-0.2}]})"), x_ratio, yz_ratio));
    ASSERT_EQ (0.1, x_ratio);
    ASSERT_EQ (-0.2, yz_ratio);

    // the first complete item wins; items without y are skipped
    ASSERT_TRUE (trackingLocationFromMessage (Json_de::parse (R"({"t":[{"x":0.5},{"x":0.1,"y":0.2}]})"), x_ratio, yz_ratio));
    ASSERT_EQ (0.1, x_ratio);
    ASSERT_EQ (0.2, yz_ratio);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_stop_keeps_camera_direction ()
{
    std::cout << "Testing: STOPPED keeps the stored camera direction..." << std::endl;

    // mirrors the store in CTrackingManager::onStatusChanged and
    // CTrackerLogic::onStatusChanged: the direction is written only
    // when trackingStatusStoresCameraDirection allows it
    uint8_t stored_direction = TRACKING_CAMERA_DIRECTION_FRONT;

    // an enabled status with a down-looking camera stores it
    if (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_ENABLED))
    {
        stored_direction = TRACKING_CAMERA_DIRECTION_DOWN;
    }
    ASSERT_EQ (TRACKING_CAMERA_DIRECTION_DOWN, stored_direction);

    // a stop (what CDEPilotTracking::stopTracking sends, or a GCS stop)
    // must not overwrite it - the direction stays what it was
    if (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_STOPPED))
    {
        stored_direction = TRACKING_CAMERA_DIRECTION_FRONT;
    }
    ASSERT_EQ (TRACKING_CAMERA_DIRECTION_DOWN, stored_direction);

    // every other status still stores
    ASSERT_TRUE  (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_LOST));
    ASSERT_TRUE  (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_DETECTED));
    ASSERT_TRUE  (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_ENABLED));
    ASSERT_TRUE  (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_CONFIG));
    ASSERT_FALSE (trackingStatusStoresCameraDirection (TrackingTarget_STATUS_TRACKING_STOPPED));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_tracker_logic_selection ()
{
    std::cout << "Testing: tracker logic selection by vehicle type..." << std::endl;

    // real hexacopter and octocopter frames: the FC reports
    // MAV_TYPE_HEXAROTOR/OCTOROTOR and getAndruavVehicleType maps them
    // onto the copter family -> the quad logic
    const int hexacopter_type = de::fcb::CFCBModes::getAndruavVehicleType (MAV_TYPE_HEXAROTOR);
    const int octocopter_type = de::fcb::CFCBModes::getAndruavVehicleType (MAV_TYPE_OCTOROTOR);
    ASSERT_EQ (TRACKING_LOGIC_QUAD, trackerLogicForVehicle (hexacopter_type));
    ASSERT_EQ (TRACKING_LOGIC_QUAD, trackerLogicForVehicle (octocopter_type));

    // every ANDRUAV multirotor selects the quad logic
    ASSERT_EQ (TRACKING_LOGIC_QUAD, trackerLogicForVehicle (VEHICLE_TYPE_QUAD));
    ASSERT_EQ (TRACKING_LOGIC_QUAD, trackerLogicForVehicle (VEHICLE_TYPE_TRI));
    ASSERT_EQ (TRACKING_LOGIC_QUAD, trackerLogicForVehicle (VEHICLE_TYPE_HELI));

    // the plane family keeps the plane logic
    ASSERT_EQ (TRACKING_LOGIC_PLANE, trackerLogicForVehicle (VEHICLE_TYPE_PLANE));
    ASSERT_EQ (TRACKING_LOGIC_PLANE, trackerLogicForVehicle (VEHICLE_TYPE_VTOL));

    // a vehicle with no tracker behaviour selects no logic - not the
    // old plane fallback
    ASSERT_EQ (TRACKING_LOGIC_NONE, trackerLogicForVehicle (VEHICLE_TYPE_ROVER));
    ASSERT_EQ (TRACKING_LOGIC_NONE, trackerLogicForVehicle (VEHICLE_TYPE_BOAT));
    ASSERT_EQ (TRACKING_LOGIC_NONE, trackerLogicForVehicle (VEHICLE_TYPE_SUBMARINE));
    ASSERT_EQ (TRACKING_LOGIC_NONE, trackerLogicForVehicle (VEHICLE_TYPE_UNKNOWN));
    ASSERT_EQ (TRACKING_LOGIC_NONE, trackerLogicForVehicle (VEHICLE_TYPE_GCS));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lost_debounce_scope ()
{
    std::cout << "Testing: the LOST hold applies only to the down copter..." << std::endl;

    // down camera on a copter-family vehicle: the 1 s hold applies -
    // a one-frame FOV flicker must not end the session
    ASSERT_TRUE (trackingLostDebounceApplies (VEHICLE_TYPE_QUAD, TRACKING_CAMERA_DIRECTION_DOWN));
    ASSERT_TRUE (trackingLostDebounceApplies (VEHICLE_TYPE_HELI, TRACKING_CAMERA_DIRECTION_DOWN));

    // every other mount on the same copter publishes LOST at once
    ASSERT_FALSE (trackingLostDebounceApplies (VEHICLE_TYPE_QUAD, TRACKING_CAMERA_DIRECTION_FRONT));
    ASSERT_FALSE (trackingLostDebounceApplies (VEHICLE_TYPE_QUAD, TRACKING_CAMERA_DIRECTION_UP));

    // a down camera on a non-copter publishes LOST at once too - a
    // plane/rover session never earns the hold
    ASSERT_FALSE (trackingLostDebounceApplies (VEHICLE_TYPE_PLANE, TRACKING_CAMERA_DIRECTION_DOWN));
    ASSERT_FALSE (trackingLostDebounceApplies (VEHICLE_TYPE_ROVER, TRACKING_CAMERA_DIRECTION_DOWN));
    ASSERT_FALSE (trackingLostDebounceApplies (VEHICLE_TYPE_UNKNOWN, TRACKING_CAMERA_DIRECTION_DOWN));

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    int passed = 0;
    int total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    RUN_TEST(test_status_message_validation);
    RUN_TEST(test_location_message_extraction);
    RUN_TEST(test_stop_keeps_camera_direction);
    RUN_TEST(test_tracker_logic_selection);
    RUN_TEST(test_lost_debounce_scope);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
