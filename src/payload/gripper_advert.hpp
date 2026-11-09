#ifndef FCB_GRIPPER_ADVERT_H_
#define FCB_GRIPPER_ADVERT_H_

/**
 * @file gripper_advert.hpp
 * @brief ns "payload" advert of the FC gripper provider (TASK-P3-05) and
 * its "payload_bays" config parsing (TASK-EV-PAY Part B). Same shape as
 * droneengage_rpi_gpio's payload_release advert. Pure - tested in
 * src/test/test_payload_gripper.cpp.
 */

#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace fcb
{
namespace payload
{

    // "payload" capability wire names (de.cap/1): one definition shared
    // by the advert, the invoke handler, publishState() and the
    // fireEvent() paths - a free-text typo would compile and break the
    // contract silently.
    constexpr const char* PAYLOAD_CAP_NS             = "payload";
    constexpr const char* PAYLOAD_CAP_ACTION_RELEASE = "release";
    constexpr const char* PAYLOAD_CAP_EVENT_RELEASED = "released";
    constexpr const char* PAYLOAD_CAP_BAY            = "bay";
    constexpr const char* PAYLOAD_CAP_T              = "t";
    constexpr const char* PAYLOAD_CAP_SRC            = "src";
    constexpr const char* PAYLOAD_CAP_ARMED_PIN      = "armed_pin";

    /**
     * @brief one configured payload bay: "key" is the capability name
     * (the payload.<key> action, the payload.<key>.released fact) and
     * "instance" the MAV_CMD_DO_GRIPPER gripper number sent in param1.
     */
    typedef struct PAYLOAD_BAY
    {
        std::string key;
        int instance;
    } PAYLOAD_BAY;


    /**
     * @brief the "payload_bays" config block: [{"key":"left","instance":1},
     * ...]. Absent or non-array -> one bay {"main", default_instance} (the
     * pre-EV-PAY single-gripper behaviour). A bay is skipped with a warning
     * when its key is missing/invalid, is the reserved action name
     * "release", collides with an earlier bay, or its "instance" is not an
     * integer >= 1 (a missing instance inherits default_instance). When
     * nothing usable remains the default bay keeps the provider working.
     */
    inline std::vector<PAYLOAD_BAY> gripperParseBays (
            const Json_de& config, const int default_instance,
            std::vector<std::string>& warnings)
    {
        const PAYLOAD_BAY fallback = {"main", default_instance};

        if (!config.is_object() || !config.contains("payload_bays")
            || !config["payload_bays"].is_array())
        {
            return {fallback};
        }

        std::vector<PAYLOAD_BAY> bays;
        const Json_de& list = config["payload_bays"];
        for (size_t i = 0; i < list.size(); ++i)
        {
            const Json_de& entry = list[i];
            const std::string label =
                "payload_bays[" + std::to_string(i) + "]";
            if (!entry.is_object() || !entry.contains("key")
                || !entry["key"].is_string())
            {
                warnings.push_back(label + " needs a string 'key'; skipped");
                continue;
            }
            const std::string key = entry["key"].get<std::string>();
            if (!de::comm::capIsValidName(key) || key == "release")
            {
                warnings.push_back(label + " key '" + key
                    + "' is not a usable bay name; skipped");
                continue;
            }
            bool dup = false;
            for (const PAYLOAD_BAY& bay : bays)
            {
                if (bay.key == key) { dup = true; break; }
            }
            if (dup)
            {
                warnings.push_back(label + " key '" + key
                    + "' collides with an earlier bay; skipped");
                continue;
            }

            int instance = default_instance;
            if (entry.contains("instance"))
            {
                if (!entry["instance"].is_number_integer()
                    || entry["instance"].get<int>() < 1)
                {
                    warnings.push_back(label + " 'instance' must be an "
                        "integer >= 1; skipped");
                    continue;
                }
                instance = entry["instance"].get<int>();
            }

            bays.push_back({key, instance});
        }

        if (bays.empty())
        {
            warnings.push_back("payload_bays produced no usable bay; "
                "using the single default bay 'main'");
            return {fallback};
        }
        return bays;
    }


    /**
     * @brief index of bay `key` in `bays`, or -1.
     */
    inline int gripperBayIndex (const std::vector<PAYLOAD_BAY>& bays,
                                const std::string& key)
    {
        for (size_t i = 0; i < bays.size(); ++i)
        {
            if (bays[i].key == key) return (int) i;
        }
        return -1;
    }


    /**
     * @brief ns "payload" advert. The frozen Phase-3 names stay
     * byte-identical: action "release", event "released {t}", state
     * "armed_pin". EV-PAY adds, per bay, the action payload.<key>, the
     * optional "bay" param on release (enum of keys, default = first bay)
     * and the optional "bay" field on released; the per-bay fact
     * payload.<key>.released is described in "desc". There are no payload
     * command events - every physical effect is a do action so the
     * approval gate applies.
     */
    inline Json_de gripperBuildAdvert (const std::string& ver,
                                       const std::vector<PAYLOAD_BAY>& bays)
    {
        de::comm::CCapAdvert advert;
        advert.reset(PAYLOAD_CAP_NS, "droneengage_mavlink", ver);
        advert.desc("facts: payload.released {t,bay?} and "
                    "payload.<bay>.released {t,src} once per release; "
                    "the payload namespace has no command events");

        de::comm::CCapAction release;
        release.desc("Release the FC gripper (MAV_CMD_DO_GRIPPER)").timeout_s(5);
        if (!bays.empty())
        {
            Json_de keys = Json_de::array();
            for (const PAYLOAD_BAY& bay : bays) keys.push_back(bay.key);
            const std::string bay_desc =
                "bay to release; default '" + bays.front().key + "'";
            release.param(PAYLOAD_CAP_BAY, de::comm::CCapParam(de::comm::CAP_TYPE_ENUM)
                .values(keys).optional().defaultValue(bays.front().key)
                .desc(bay_desc.c_str()));
            for (const PAYLOAD_BAY& bay : bays)
            {
                const std::string desc =
                    "release bay '" + bay.key
                    + "' (gripper instance " + std::to_string(bay.instance) + ")";
                advert.action(bay.key.c_str(), de::comm::CCapAction()
                    .desc(desc.c_str()).timeout_s(5));
            }
        }
        advert.action(PAYLOAD_CAP_ACTION_RELEASE, release);

        advert.event(PAYLOAD_CAP_EVENT_RELEASED, de::comm::CCapEvent()
            .desc("payload released")
            .param(PAYLOAD_CAP_T,   de::comm::CCapParam(de::comm::CAP_TYPE_NUMBER)
                .desc("unix time, seconds"))
            .param(PAYLOAD_CAP_BAY, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
                .optional().desc("released bay key")));

        advert.state(PAYLOAD_CAP_ARMED_PIN, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
            .desc("first bay's release pin name"));

        return advert.getJSON();
    }

}
}
}

#endif
