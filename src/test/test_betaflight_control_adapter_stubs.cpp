/**
 * @file test_betaflight_control_adapter_stubs.cpp
 * @brief link stubs for unit tests that compile the production Betaflight
 *  DE-Pilot adapter but never execute its demand methods.
 *
 *  The adapter readback path reads the MAVLink heartbeat through
 *  mavlinksdk::CVehicle. The real vehicle.cpp pulls the whole MAVLink SDK
 *  manager web into the link, which a unit test cannot carry. The demand
 *  paths that use the vehicle are never called in these tests, so a
 *  constructor that only satisfies the linker is enough. The destructor
 *  is already inline in the header.
 *  Never link this file into a binary that executes demand methods.
 */

#include <vehicle.h>

namespace mavlinksdk
{

CVehicle::CVehicle() {}

} // namespace mavlinksdk
