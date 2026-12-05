#include <iostream>
#include "../fcb_modes.hpp"
#include "../de_pilot/fcb_de_pilot_vehicle_logic.hpp"
#include "../tracking/fcb_tracking_input_logic.hpp"
#include <ardupilotmega/mavlink.h>

using namespace de::fcb;
using namespace de::fcb::depilot;
using namespace de::fcb::tracking;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static bool check_multirotor_frame (const int mav_type)
{
    const int vehicle_type = CFCBModes::getAndruavVehicleType (mav_type);

    ASSERT_EQ (VEHICLE_TYPE_QUAD, vehicle_type);
    ASSERT_EQ (DEPILOT_FAMILY_COPTER, depilotVehicleFamily (vehicle_type));
    ASSERT_TRUE (depilotVehicleGate (vehicle_type).allowed);
    ASSERT_EQ (TRACKING_LOGIC_QUAD, trackerLogicForVehicle (vehicle_type));

    return true;
}

bool test_dodecarotor_and_decarotor_mapping ()
{
    std::cout << "Testing: dodecarotor and decarotor vehicle mapping..." << std::endl;

    const int dodecarotor_type = CFCBModes::getAndruavVehicleType (MAV_TYPE_DODECAROTOR);
    const int decarotor_type = CFCBModes::getAndruavVehicleType (MAV_TYPE_DECAROTOR);
    std::cout << "dodecarotor (MAV_TYPE " << MAV_TYPE_DODECAROTOR << ") -> ANDRUAV vehicle type "
              << dodecarotor_type << std::endl;
    std::cout << "decarotor (MAV_TYPE " << MAV_TYPE_DECAROTOR << ") -> ANDRUAV vehicle type "
              << decarotor_type << std::endl;

    ASSERT_TRUE (check_multirotor_frame (MAV_TYPE_DODECAROTOR));
    ASSERT_TRUE (check_multirotor_frame (MAV_TYPE_DECAROTOR));

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int passed = 0;
    int total = 0;

    ++total;
    if (test_dodecarotor_and_decarotor_mapping ()) ++passed;

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
