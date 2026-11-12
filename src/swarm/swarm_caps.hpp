#ifndef SWARM_CAPS_H_
#define SWARM_CAPS_H_

/**
 * @file swarm_caps.hpp
 * @brief MV-0028: the "swarm" namespace surface - the de.cap/1 advert and
 *        the invoke-params -> wire-cmd mapping. Same model as
 *        src/fc_io/fc_io_caps.hpp: pure (no MAVLink, no bus) and covered by
 *        src/test/test_swarm_caps.cpp.
 *
 * Actions keep the legacy wire letters of Make_Swarm (1056) and
 * FollowHim_Request (1054) - existing v2 ops and the importV1 mapping use
 * them, the names are a contract:
 *   swarm.make   {a: formation 0..4 required, b: leader party id optional
 *                 (default = self), h/v: optional min spacing}
 *   swarm.follow {a: follower slot (-1 = any) optional, b: leader party id
 *                 optional, c: follower party id optional (default = self),
 *                 f: 1=SWARM_FOLLOW/2=SWARM_UNFOLLOW/3=SWARM_CHANGE_FORMATION
 *                 required, d: formation optional, h/v: optional}
 *
 * swarmInvokeToMs() folds the invoke params into the "ms" cmd object the
 * message handlers consume, so one code path serves the CAPABILITY_INVOKE
 * and the legacy 1054/1056 messages. a/b are only enforced when f==FOLLOW
 * and b/c default to the unit's own party id - the advert schema cannot
 * express those conditionals, so the mapping reports them as errors (an
 * immediate error result, never a timeout).
 *
 * State (MODULE_STATE 6545) mirrors the unit ID fields n/o/q:
 *   leader_formation, follower_formation, leader, follower_index,
 *   follower_count
 */

#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace fcb
{
namespace swarm
{

// "swarm" capability wire names (de.cap/1): one definition shared by the
// advert, the invoke handler, publishSwarmState() and the tests - a
// free-text typo would compile and break the contract silently.
constexpr const char* SWARM_CAP_NS                    = "swarm";
constexpr const char* SWARM_CAP_ACTION_MAKE           = "make";
constexpr const char* SWARM_CAP_ACTION_FOLLOW         = "follow";

// invoke/state/result names
constexpr const char* SWARM_CAP_A                     = "a";
constexpr const char* SWARM_CAP_B                     = "b";
constexpr const char* SWARM_CAP_C                     = "c";
constexpr const char* SWARM_CAP_D                     = "d";
constexpr const char* SWARM_CAP_F                     = "f";
constexpr const char* SWARM_CAP_H                     = "h";
constexpr const char* SWARM_CAP_V                     = "v";

// module state keys (mirror of unit ID fields n/o/q + follower list)
constexpr const char* SWARM_CAP_STATE_LEADER_FORMATION   = "leader_formation";
constexpr const char* SWARM_CAP_STATE_FOLLOWER_FORMATION = "follower_formation";
constexpr const char* SWARM_CAP_STATE_LEADER             = "leader";
constexpr const char* SWARM_CAP_STATE_FOLLOWER_INDEX     = "follower_index";
constexpr const char* SWARM_CAP_STATE_FOLLOWER_COUNT     = "follower_count";

// invoke result names
constexpr const char* SWARM_CAP_RESULT_ROLE           = "role";
constexpr const char* SWARM_CAP_ROLE_NONE             = "none";
constexpr const char* SWARM_CAP_ROLE_LEADER           = "leader";
constexpr const char* SWARM_CAP_ROLE_FOLLOWER         = "follower";

// f values (SWARM_FOLLOW/SWARM_UNFOLLOW/SWARM_CHANGE_FORMATION in
// messages.hpp); kept as literals here - this header stays bus-free.
constexpr int SWARM_CAP_FOLLOW_MODE    = 1;
constexpr int SWARM_CAP_UNFOLLOW_MODE  = 2;
constexpr int SWARM_CAP_CHANGE_FORMATION_MODE = 3;

constexpr int SWARM_FORMATION_MIN = 0;
constexpr int SWARM_FORMATION_MAX = 4;   // FORMATION_NO_SWARM..FORMATION_ARROW_DYNAMIC


/**
 * @brief ns "swarm" advert. Both actions use the wire letters of the
 * legacy messages they replace.
 */
inline Json_de swarmBuildAdvert (const std::string& ver)
{
    de::comm::CCapAdvert advert;
    advert.reset(SWARM_CAP_NS, "droneengage_mavlink", ver);
    advert.desc("swarm formation: make promotes this unit to leader (a=formation 0..4), "
                "follow makes it follow/unfollow a leader (f=1 follow/2 unfollow/3 change formation)");

    advert.action(SWARM_CAP_ACTION_MAKE, de::comm::CCapAction()
        .desc("promote this unit to swarm leader with formation a (0 = demote)")
        .param(SWARM_CAP_A, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .min(SWARM_FORMATION_MIN).max(SWARM_FORMATION_MAX)
            .desc("formation id 0..4 (FORMATION_NO_SWARM..FORMATION_ARROW_DYNAMIC)"))
        .param(SWARM_CAP_B, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
            .optional()
            .desc("leader party id - defaults to this unit"))
        .param(SWARM_CAP_H, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional()
            .desc("min horizontal distance to followers (default KNODE_LENGTH)"))
        .param(SWARM_CAP_V, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional()
            .desc("min vertical distance to followers (default KNODE_LENGTH)")));

    advert.action(SWARM_CAP_ACTION_FOLLOW, de::comm::CCapAction()
        .desc("f=1 follow leader b at slot a (-1 = any); f=2 unfollow; f=3 change follower formation to d")
        .param(SWARM_CAP_A, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional().min(-1)
            .desc("follower slot index, -1 = any (required when f=1)"))
        .param(SWARM_CAP_B, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
            .optional()
            .desc("leader party id (required when f=1)"))
        .param(SWARM_CAP_C, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
            .optional()
            .desc("follower party id - defaults to this unit"))
        .param(SWARM_CAP_F, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .min(SWARM_CAP_FOLLOW_MODE).max(SWARM_CAP_CHANGE_FORMATION_MODE)
            .desc("1=SWARM_FOLLOW, 2=SWARM_UNFOLLOW, 3=SWARM_CHANGE_FORMATION"))
        .param(SWARM_CAP_D, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional().min(SWARM_FORMATION_MIN).max(SWARM_FORMATION_MAX)
            .desc("follower formation id 0..4 (used by f=1/f=3)"))
        .param(SWARM_CAP_H, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional()
            .desc("min horizontal distance to leader (default KNODE_LENGTH)"))
        .param(SWARM_CAP_V, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional()
            .desc("min vertical distance to leader (default KNODE_LENGTH)")));

    advert.state(SWARM_CAP_STATE_LEADER_FORMATION, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
        .desc("formation this unit leads (0 = none)"));
    advert.state(SWARM_CAP_STATE_FOLLOWER_FORMATION, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
        .desc("formation this unit flies as follower (0 = unconfirmed)"));
    advert.state(SWARM_CAP_STATE_LEADER, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
        .desc("party id of the leader this unit follows (empty = none)"));
    advert.state(SWARM_CAP_STATE_FOLLOWER_INDEX, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
        .desc("slot this unit occupies in its leader's swarm (-1 = none)"));
    advert.state(SWARM_CAP_STATE_FOLLOWER_COUNT, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
        .desc("followers registered on this unit as leader"));

    return advert.getJSON();
}


/**
 * @brief fold invoke params into the "ms" cmd object the message handlers
 * (handleMakeSwarm / handleFollowHimRequest) consume. Params arrive
 * advert-validated (types, ranges, defaults) - this adds only what the
 * schema cannot express: b/c default to own_party_id, and a+b are
 * required when f==SWARM_FOLLOW.
 * @return true and ms filled, or false with err set (an immediate invoke
 *         error, never a timeout).
 */
inline bool swarmInvokeToMs (const std::string& act, const Json_de& params,
                             const std::string& own_party_id,
                             Json_de& ms, std::string& err)
{
    ms = Json_de::object();

    if (act == SWARM_CAP_ACTION_MAKE)
    {
        // a is required by the advert; guard anyway for direct calls
        if (!params.contains(SWARM_CAP_A) || !params[SWARM_CAP_A].is_number_integer())
        {
            err = "swarm.make needs integer 'a' (formation)";
            return false;
        }
        ms[SWARM_CAP_A] = params[SWARM_CAP_A].get<int>();
        ms[SWARM_CAP_B] = params.contains(SWARM_CAP_B) && params[SWARM_CAP_B].is_string()
            ? params[SWARM_CAP_B].get<std::string>()
            : own_party_id;
        if (params.contains(SWARM_CAP_H)) ms[SWARM_CAP_H] = params[SWARM_CAP_H].get<int>();
        if (params.contains(SWARM_CAP_V)) ms[SWARM_CAP_V] = params[SWARM_CAP_V].get<int>();
        return true;
    }

    if (act == SWARM_CAP_ACTION_FOLLOW)
    {
        if (!params.contains(SWARM_CAP_F) || !params[SWARM_CAP_F].is_number_integer())
        {
            err = "swarm.follow needs integer 'f' (follow mode)";
            return false;
        }
        const int follow_mode = params[SWARM_CAP_F].get<int>();
        ms[SWARM_CAP_F] = follow_mode;
        ms[SWARM_CAP_C] = params.contains(SWARM_CAP_C) && params[SWARM_CAP_C].is_string()
            ? params[SWARM_CAP_C].get<std::string>()
            : own_party_id;

        if (follow_mode == SWARM_CAP_FOLLOW_MODE)
        {
            // conditional the advert cannot express: follow needs slot + leader
            if (!params.contains(SWARM_CAP_A) || !params[SWARM_CAP_A].is_number_integer())
            {
                err = "swarm.follow f=1 needs integer 'a' (follower slot, -1 = any)";
                return false;
            }
            if (!params.contains(SWARM_CAP_B) || !params[SWARM_CAP_B].is_string()
                || params[SWARM_CAP_B].get<std::string>().empty())
            {
                err = "swarm.follow f=1 needs string 'b' (leader party id)";
                return false;
            }
            ms[SWARM_CAP_A] = params[SWARM_CAP_A].get<int>();
            ms[SWARM_CAP_B] = params[SWARM_CAP_B].get<std::string>();
        }
        else if (params.contains(SWARM_CAP_B) && params[SWARM_CAP_B].is_string())
        {
            ms[SWARM_CAP_B] = params[SWARM_CAP_B].get<std::string>();
        }

        if (params.contains(SWARM_CAP_D)) ms[SWARM_CAP_D] = params[SWARM_CAP_D].get<int>();
        if (params.contains(SWARM_CAP_H)) ms[SWARM_CAP_H] = params[SWARM_CAP_H].get<int>();
        if (params.contains(SWARM_CAP_V)) ms[SWARM_CAP_V] = params[SWARM_CAP_V].get<int>();
        return true;
    }

    err = "unknown action swarm." + act;
    return false;
}


/**
 * @brief the MODULE_STATE payload for ns "swarm" - same fields the unit
 * ID message already reports (n/o/q) plus the leader's follower count.
 */
inline Json_de swarmStateJson (const int leader_formation,
                               const int follower_formation,
                               const std::string& leader,
                               const int follower_index,
                               const int follower_count)
{
    return {
        {SWARM_CAP_STATE_LEADER_FORMATION,   leader_formation},
        {SWARM_CAP_STATE_FOLLOWER_FORMATION, follower_formation},
        {SWARM_CAP_STATE_LEADER,             leader},
        {SWARM_CAP_STATE_FOLLOWER_INDEX,     follower_index},
        {SWARM_CAP_STATE_FOLLOWER_COUNT,     follower_count}
    };
}

}
}
}

#endif
