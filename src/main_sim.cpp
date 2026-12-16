/*******************************************************************************************
 *
 * DroneEngage MAVLink Module - simulation entry point
 *
 * This file compiles into the de_mavlink_sim target only. The entry
 * point exists in a sim build only; main.cpp provides moduleMain().
 *
 * */

#include "./de_common/de_platform/de_sim_gate.hpp"

extern int moduleMain (int argc, char *argv[]);

DE_EXPECT_SIM(true);
int main (int argc, char *argv[])
{
    return moduleMain(argc, argv);
}
