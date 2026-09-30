#ifndef FCB_GRIPPER_ADVERT_H_
#define FCB_GRIPPER_ADVERT_H_

/**
 * @file gripper_advert.hpp
 * @brief ns "payload" advert of the FC gripper provider (TASK-P3-05). Same
 * shape as droneengage_rpi_gpio's payload_release advert. Pure - tested in
 * src/test/test_payload_gripper.cpp.
 */

#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace fcb
{
namespace payload
{

    inline Json_de gripperBuildAdvert (const std::string& ver)
    {
        return
        {
            {"schema",  "de.cap/1"},
            {"ns",      "payload"},
            {"module",  "droneengage_mavlink"},
            {"ver",     ver},
            {"actions", {
                {"release", {
                    {"desc", "Release the FC gripper (MAV_CMD_DO_GRIPPER)"},
                    {"timeout_s", 5}
                }}
            }},
            {"events", {
                {"released", {
                    {"desc", "payload released"},
                    {"payload", {{"t", {{"type", "number"}, {"desc", "unix time, seconds"}}}}}
                }}
            }},
            {"state", {
                {"armed_pin", {{"type", "string"}, {"desc", "release pin name"}}}
            }}
        };
    }

}
}
}

#endif
