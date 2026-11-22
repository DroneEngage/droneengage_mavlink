/**
 * MAVLink waypoint-manager upload gate self-check (DE-0269).
 *
 * Covers the WRITING_ACK gate added for DE-0220:
 *   - a real FC error ACK (type != MAV_MISSION_ACCEPTED) ends the write
 *     at once, even when the FC requested fewer items than the count;
 *   - an early ACCEPTED ACK is still ignored (DE-0220 kept);
 *   - saveWayPoints rejects a mission map whose keys are not 0..n-1.
 *
 * The test links mavlink_waypoint_manager.cpp + mavlink_helper.cpp +
 * tlog/mavlink_tlog.cpp and stubs the SDK collaborators the manager
 * calls (CMavlinkCommand / CMavlinkFTPManager / CVehicle / ~CMavlinkSDK):
 * their real implementations pull in the whole UDP/serial port stack.
 *
 *   make waypoint-test
 */

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "mavlink_waypoint_manager.h"
#include "mavlink_command.h"
#include "mavlink_ftp_manager.h"
#include "mavlink_helper.h"

static int g_failures = 0;

#define CHECK(cond, msg) \
    do { if (!(cond)) { printf("FAIL: %s  (%s:%d)\n", msg, __FILE__, __LINE__); g_failures++; } \
         else { printf("PASS: %s\n", msg); } } while (0)


// ------------------------------------------------------------------
// stub collaborators: record what the manager sends to the FC link
// ------------------------------------------------------------------
static int g_mission_count_sent = -1;
static std::vector<int> g_items_written;
static int g_mission_list_requests = 0;
static int g_mission_ack_to_fc = -1;

namespace mavlinksdk
{

void CMavlinkCommand::requestMissionList () const { ++g_mission_list_requests; }
void CMavlinkCommand::getWayPointByNumber (const int&) const {}
void CMavlinkCommand::setMissionCount (const int& mission_count, MAV_MISSION_TYPE) const
{
    g_mission_count_sent = mission_count;
}
void CMavlinkCommand::writeMissionItem (mavlink_mission_item_int_t mission_item_int) const
{
    g_items_written.push_back ((int) mission_item_int.seq);
}
void CMavlinkCommand::sendMissionAck (const uint8_t, const uint8_t, const uint8_t result) const
{
    g_mission_ack_to_fc = (int) result;
}

// CVehicle's real ctor only zeroes telemetry fields - the manager never
// reads them; a plain body keeps the singleton constructible in the test.
CVehicle::CVehicle () {}

// the static CMavlinkSDK instance behind CMavlinkCommand registers this
// dtor at exit; the real one stops ports the test never starts. The two
// non-inline virtuals are needed for its vtable; the communicator dtor is
// referenced by the unique_ptr member (never runs - the pointer stays null)
CMavlinkSDK::~CMavlinkSDK () {}
void CMavlinkSDK::OnMessageReceived (const mavlink_message_t&) {}
void CMavlinkSDK::OnConnected (const bool&) {}
namespace comm {
    CMavlinkCommunicator::~CMavlinkCommunicator () {}
}

CMavlinkFTPManager::CMavlinkFTPManager () {}
CMavlinkFTPManager::~CMavlinkFTPManager () {}
bool CMavlinkFTPManager::readFile (const std::string&, FTPProgressCallback, FTPFileReadCallback)
{
    return false;
}
void CMavlinkFTPManager::abortRead () {}

} // namespace mavlinksdk


// ------------------------------------------------------------------
// recording waypoint callback
// ------------------------------------------------------------------
class CTestCallbackWayPoint : public mavlinksdk::CCallBack_WayPoint
{
    public:
        void reset ()
        {
            save_finished = false;
            save_result = -1;
            save_mission_type = -1;
            save_msg.clear();
            ack_count = 0;
            last_ack_result = -1;
            unsolicited_count = 0;
        }

        void OnMissionSaveFinished (const int& result, const int& mission_type, const std::string& result_msg) override
        {
            save_finished = true;
            save_result = result;
            save_mission_type = mission_type;
            save_msg = result_msg;
        }

        void OnMissionACK (const int& result, const int&, const std::string&) override
        {
            ++ack_count;
            last_ack_result = result;
        }

        void OnMissionAckUnsolicited (const int&, const int&) override
        {
            ++unsolicited_count;
        }

        bool save_finished = false;
        int save_result = -1;
        int save_mission_type = -1;
        std::string save_msg;
        int ack_count = 0;
        int last_ack_result = -1;
        int unsolicited_count = 0;
};

static CTestCallbackWayPoint g_callback;


// ------------------------------------------------------------------
// helpers
// ------------------------------------------------------------------
static mavlink_mission_item_int_t makeItem (const int seq)
{
    mavlink_mission_item_int_t item;
    memset (&item, 0, sizeof (item));
    item.seq = (uint16_t) seq;
    item.mission_type = MAV_MISSION_TYPE_MISSION;
    return item;
}

/// FC requesting item @seq from DE's upload
static mavlink_mission_request_int_t makeRequestInt (const int seq)
{
    mavlink_mission_request_int_t request;
    memset (&request, 0, sizeof (request));
    request.seq = (uint16_t) seq;
    request.target_system = DE_MISSION_SRC_SYSID;
    request.target_component = DE_MISSION_SRC_COMPID;
    request.mission_type = MAV_MISSION_TYPE_MISSION;
    return request;
}

/// FC MISSION_ACK addressed to DE
static mavlink_mission_ack_t makeAck (const uint8_t type)
{
    mavlink_mission_ack_t ack;
    memset (&ack, 0, sizeof (ack));
    ack.target_system = DE_MISSION_SRC_SYSID;
    ack.target_component = DE_MISSION_SRC_COMPID;
    ack.type = type;
    ack.mission_type = MAV_MISSION_TYPE_MISSION;
    return ack;
}

static std::map<int, mavlink_mission_item_int_t> makeMission (const int count)
{
    std::map<int, mavlink_mission_item_int_t> mission;
    for (int i = 0; i < count; ++i)
    {
        mission.insert (std::make_pair (i, makeItem (i)));
    }
    return mission;
}

static void resetCounters ()
{
    g_mission_count_sent = -1;
    g_items_written.clear();
    g_mission_list_requests = 0;
    g_mission_ack_to_fc = -1;
    g_callback.reset();
    mavlinksdk::CMavlinkWayPointManager::getInstance().cancel();
}


// ------------------------------------------------------------------
// DE-0269: an error ACK arrives while the FC has requested fewer items
// than the count - the write must end at once, not at the watchdog.
// ------------------------------------------------------------------
static void test_error_ack_ends_write_early ()
{
    printf ("-- error ACK ends the write before all items are served\n");
    resetCounters();

    mavlinksdk::CMavlinkWayPointManager& manager =
        mavlinksdk::CMavlinkWayPointManager::getInstance();

    manager.saveWayPoints (makeMission (3), MAV_MISSION_TYPE_MISSION);
    CHECK (manager.getState() == WAYPOINT_STATE_WRITING_ACK, "write of 3 items enters WRITING_ACK");
    CHECK (g_mission_count_sent == 3, "MISSION_COUNT 3 sent to the FC");

    // the FC requests item 0 only, then rejects the upload
    manager.handle_mission_item_request (makeRequestInt (0));
    CHECK (g_items_written.size() == 1, "item 0 served on request");

    manager.handle_mission_ack (makeAck (MAV_MISSION_NO_SPACE));
    CHECK (manager.getState() == WAYPOINT_STATE_IDLE,
           "error ACK ends the write at once (1 of 3 served)");
    CHECK (g_callback.save_finished, "OnMissionSaveFinished fired");
    CHECK (g_callback.save_result == MAV_MISSION_NO_SPACE,
           "OnMissionSaveFinished reports MAV_MISSION_NO_SPACE");
    CHECK (g_callback.last_ack_result == MAV_MISSION_NO_SPACE,
           "OnMissionACK reports the error too");

    // the upload map is cleared: a late request gets no answer
    g_items_written.clear();
    manager.handle_mission_item_request (makeRequestInt (1));
    CHECK (g_items_written.empty(), "late MISSION_REQUEST unanswered after the write ended");
}


// ------------------------------------------------------------------
// DE-0220 kept: an early ACCEPTED ACK is still ignored, and the write
// completes once every item was served and the real ACK arrives.
// ------------------------------------------------------------------
static void test_early_success_ack_still_ignored ()
{
    printf ("-- early ACCEPTED ACK ignored, final ACCEPTED completes\n");
    resetCounters();

    mavlinksdk::CMavlinkWayPointManager& manager =
        mavlinksdk::CMavlinkWayPointManager::getInstance();

    manager.saveWayPoints (makeMission (3), MAV_MISSION_TYPE_MISSION);
    manager.handle_mission_item_request (makeRequestInt (0));

    // foreign early ACK (e.g. a bare MISSION_ITEM_INT answered to DE)
    manager.handle_mission_ack (makeAck (MAV_MISSION_ACCEPTED));
    CHECK (manager.getState() == WAYPOINT_STATE_WRITING_ACK,
           "early ACCEPTED ignored while 1 of 3 served");
    CHECK (!g_callback.save_finished, "no fake success on the early ACK");

    // the FC requests the rest, then its own ACK lands
    manager.handle_mission_item_request (makeRequestInt (1));
    manager.handle_mission_item_request (makeRequestInt (2));
    manager.handle_mission_ack (makeAck (MAV_MISSION_ACCEPTED));
    CHECK (manager.getState() == WAYPOINT_STATE_IDLE,
           "ACCEPTED after all 3 items served ends the write");
    CHECK (g_callback.save_finished && g_callback.save_result == MAV_MISSION_ACCEPTED,
           "OnMissionSaveFinished reports success");
}


// ------------------------------------------------------------------
// DE-0269 sibling fix: saveWayPoints rejects keys that are not 0..n-1.
// A gap would starve the served count and even drop the success ACK.
// ------------------------------------------------------------------
static void test_save_waypoints_rejects_key_gap ()
{
    printf ("-- saveWayPoints rejects a mission map with a key gap\n");
    resetCounters();

    mavlinksdk::CMavlinkWayPointManager& manager =
        mavlinksdk::CMavlinkWayPointManager::getInstance();

    std::map<int, mavlink_mission_item_int_t> gapped;
    gapped.insert (std::make_pair (0, makeItem (0)));
    gapped.insert (std::make_pair (2, makeItem (2)));   // seq 1 missing
    manager.saveWayPoints (gapped, MAV_MISSION_TYPE_MISSION);

    CHECK (manager.getState() == WAYPOINT_STATE_IDLE,
           "gapped map rejected: no write started");
    CHECK (g_mission_count_sent == -1, "no MISSION_COUNT sent for a gapped map");
    CHECK (g_callback.save_finished, "rejection reported via OnMissionSaveFinished");
    CHECK (g_callback.save_result == MAV_MISSION_INVALID_SEQUENCE,
           "rejection reports MAV_MISSION_INVALID_SEQUENCE");

    // keys not starting at 0 are rejected too
    resetCounters();
    std::map<int, mavlink_mission_item_int_t> shifted;
    shifted.insert (std::make_pair (1, makeItem (1)));
    shifted.insert (std::make_pair (2, makeItem (2)));
    manager.saveWayPoints (shifted, MAV_MISSION_TYPE_MISSION);
    CHECK (manager.getState() == WAYPOINT_STATE_IDLE, "map starting at seq 1 rejected");
    CHECK (g_mission_count_sent == -1, "no MISSION_COUNT for a shifted map");

    // an empty map stays legal: it is the clear-mission upload (count 0)
    resetCounters();
    manager.saveWayPoints (std::map<int, mavlink_mission_item_int_t>(),
                           MAV_MISSION_TYPE_MISSION);
    CHECK (manager.getState() == WAYPOINT_STATE_WRITING_ACK, "empty map starts a count-0 write");
    CHECK (g_mission_count_sent == 0, "MISSION_COUNT 0 sent for an empty map");
}


int main ()
{
    mavlinksdk::CMavlinkWayPointManager::getInstance()
        .setCallbackWaypoint (&g_callback);

    test_error_ack_ends_write_early();
    test_early_success_ack_still_ignored();
    test_save_waypoints_rejects_key_gap();

    printf ("========================================\n");
    if (g_failures == 0)
    {
        printf ("ALL TESTS PASSED\n");
        return 0;
    }
    printf ("%d FAILURE(S)\n", g_failures);
    return 1;
}
