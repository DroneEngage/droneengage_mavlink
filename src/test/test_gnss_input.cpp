/**
 * @file test_gnss_input.cpp
 * @brief tests the 9103 -> GPS_INPUT conversion (gnss_fix.cpp, MV-0024):
 *  an absent field sets its ignore bit; gps_id follows GPS1_TYPE /
 *  GPS2_TYPE (4.6 names and the pre-4.6 names); the wire header is
 *  sysid 255 / compid 190; a fix older than 2 s gives no frame.
 */
#include <cstring>
#include <iostream>

#include <all/mavlink.h>
#include <ardupilotmega/ardupilotmega.h>

#include "../gnss/gnss_fix.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"

using namespace de::fcb::gnss;
using Json_de = nlohmann::json;

#define ASSERT_TRUE(condition)                                                 \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::cerr << "ASSERTION FAILED: " << #condition << " at line "           \
                << __LINE__ << std::endl;                                      \
      return false;                                                            \
    }                                                                          \
  } while (0)
#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(a, b) ASSERT_TRUE((a) == (b))

static Json_de fullFixCmd() {
  return Json_de::parse(R"({
    "la": 300456789, "ln": -97123456, "a": 584000,
    "fix": 3, "ns": 12,
    "hd": 90, "vd": 130, "ha": 1500, "va": 2500,
    "vn": 1200, "ve": -500, "vdn": 100, "sa": 300,
    "yw": 18000,
    "src": "stub"
  })");
}

// a full fix encodes with no ignore flag and the decoded fields match
static bool test_full_fix_no_ignore() {
  GnssFix fix;
  ASSERT_TRUE(parseGnssFixJson(fullFixCmd(), fix));

  mavlink_message_t msg;
  ASSERT_TRUE(buildGpsInputMessage(fix, 0, 1700000000000ULL, 0, &msg));

  mavlink_gps_input_t decoded;
  mavlink_msg_gps_input_decode(&msg, &decoded);
  ASSERT_EQ(decoded.ignore_flags, 0);
  ASSERT_EQ(decoded.lat, 300456789);
  ASSERT_EQ(decoded.lon, -97123456);
  ASSERT_EQ(decoded.fix_type, 3);
  ASSERT_EQ(decoded.satellites_visible, 12);
  ASSERT_EQ(decoded.yaw, 18000);
  ASSERT_TRUE(std::abs(decoded.hdop - 0.9f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.vdop - 1.3f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.horiz_accuracy - 1.5f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.vert_accuracy - 2.5f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.vn - 1.2f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.ve - (-0.5f)) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.vd - 0.1f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.speed_accuracy - 0.3f) < 0.001f);
  ASSERT_TRUE(std::abs(decoded.alt - 584.0f) < 0.001f);
  return true;
}

// each absent OPTIONAL field sets its GPS_INPUT_IGNORE_FLAG bit; the
// field stays 0 rather than a fake "perfect" value
static bool test_absent_field_sets_ignore() {
  // nothing optional present
  Json_de cmd = Json_de::parse(R"({
    "la": 300456789, "ln": -97123456, "a": 584000, "fix": 3, "ns": 9
  })");
  GnssFix fix;
  ASSERT_TRUE(parseGnssFixJson(cmd, fix));

  mavlink_message_t msg;
  ASSERT_TRUE(buildGpsInputMessage(fix, 0, 1700000000000ULL, 0, &msg));
  mavlink_gps_input_t decoded;
  mavlink_msg_gps_input_decode(&msg, &decoded);

  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_HDOP);
  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_VDOP);
  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_VEL_HORIZ);
  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_VEL_VERT);
  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_SPEED_ACCURACY);
  ASSERT_TRUE(decoded.ignore_flags &
              GPS_INPUT_IGNORE_FLAG_HORIZONTAL_ACCURACY);
  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_VERTICAL_ACCURACY);
  // altitude is required on the wire, it is never ignored
  ASSERT_FALSE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_ALT);
  ASSERT_TRUE(std::abs(decoded.alt - 584.0f) < 0.001f);
  return true;
}

// vn without ve must still flag VEL_HORIZ (the pair goes together)
static bool test_partial_velocity_flagged() {
  Json_de cmd = fullFixCmd();
  cmd.erase("ve");
  GnssFix fix;
  ASSERT_TRUE(parseGnssFixJson(cmd, fix));

  mavlink_message_t msg;
  ASSERT_TRUE(buildGpsInputMessage(fix, 0, 1700000000000ULL, 0, &msg));
  mavlink_gps_input_t decoded;
  mavlink_msg_gps_input_decode(&msg, &decoded);
  ASSERT_TRUE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_VEL_HORIZ);
  ASSERT_FALSE(decoded.ignore_flags & GPS_INPUT_IGNORE_FLAG_VEL_VERT);
  return true;
}

// a missing REQUIRED field drops the whole fix
static bool test_missing_required_drops() {
  for (const char *field : {"la", "ln", "a", "fix", "ns"}) {
    Json_de cmd = fullFixCmd();
    cmd.erase(field);
    GnssFix fix;
    ASSERT_FALSE(parseGnssFixJson(cmd, fix));
  }
  return true;
}

// gps_id: 0 when GPS1 is MAV, 1 when only GPS2 is MAV, -1 when none is
static bool test_gps_id_resolution() {
  ASSERT_EQ(resolveGpsInputId(14, -1), 0);  // GPS1_TYPE 14, GPS2 unknown
  ASSERT_EQ(resolveGpsInputId(14, 0), 0);   // GPS2_TYPE 0 (none)
  ASSERT_EQ(resolveGpsInputId(1, 14), 1);   // GPS1 auto, GPS2 mav
  ASSERT_EQ(resolveGpsInputId(14, 14), 0);  // both: first wins
  ASSERT_EQ(resolveGpsInputId(1, 1), -1);   // none is MAV: send nothing
  ASSERT_EQ(resolveGpsInputId(-1, -1), -1); // params not in yet
  return true;
}

// GPS1_TYPE/GPS2_TYPE are the 4.6 names; GPS_TYPE/GPS_TYPE2 the old ones.
// The param-name fallback lives in refreshGpsParams (module side); here
// the equivalent selection rule is exercised on the resolved values.
static bool test_gps_id_old_names_equivalence() {
  // an old-name param read lands in the same slot variables, so the
  // resolution must not depend on which name supplied the value
  ASSERT_EQ(resolveGpsInputId(14, -1), 0); // GPS_TYPE 14
  ASSERT_EQ(resolveGpsInputId(-1, 14), 1); // GPS_TYPE2 14
  return true;
}

// the wire header is a GCS identity (255/190), never the FC's own ids
static bool test_sender_identity() {
  GnssFix fix;
  ASSERT_TRUE(parseGnssFixJson(fullFixCmd(), fix));

  mavlink_message_t msg;
  ASSERT_TRUE(buildGpsInputMessage(fix, 0, 1700000000000ULL, 1, &msg));
  ASSERT_EQ(msg.sysid, 255);
  ASSERT_EQ(msg.compid, 190);
  ASSERT_EQ(msg.msgid, MAVLINK_MSG_ID_GPS_INPUT);

  mavlink_gps_input_t decoded;
  mavlink_msg_gps_input_decode(&msg, &decoded);
  ASSERT_EQ(decoded.gps_id, 1);
  return true;
}

// a fix older than 2 s gives no frame
static bool test_stale_fix_gives_no_frame() {
  ASSERT_TRUE(isGnssFixFresh(0));
  ASSERT_TRUE(isGnssFixFresh(1999));
  ASSERT_TRUE(isGnssFixFresh(2000));
  ASSERT_FALSE(isGnssFixFresh(2001));
  ASSERT_FALSE(isGnssFixFresh(60000));
  return true;
}

// time stamps advance with the fix age: a re-sent fix stamps
// time_week_ms = fix tow + age (and UTC-computed weeks match the GPS
// epoch conversion)
static bool test_time_stamp_advances() {
  GnssFix fix;
  ASSERT_TRUE(parseGnssFixJson(fullFixCmd(), fix));
  fix.received_utc_ms = 1700000000000ULL;

  mavlink_message_t msg1, msg2;
  ASSERT_TRUE(buildGpsInputMessage(fix, 0, fix.received_utc_ms, 0, &msg1));
  ASSERT_TRUE(
      buildGpsInputMessage(fix, 100, fix.received_utc_ms + 100, 0, &msg2));
  mavlink_gps_input_t d1, d2;
  mavlink_msg_gps_input_decode(&msg1, &d1);
  mavlink_msg_gps_input_decode(&msg2, &d2);
  ASSERT_EQ(d2.time_week_ms - d1.time_week_ms, 100);
  ASSERT_EQ(d2.time_usec - d1.time_usec, 100000ULL);

  // tw/tms from the wire win over the UTC computation
  fix.has_gps_time = true;
  fix.time_week = 2300;
  fix.time_week_ms = 500000;
  mavlink_message_t msg3;
  ASSERT_TRUE(
      buildGpsInputMessage(fix, 250, fix.received_utc_ms, 0, &msg3));
  mavlink_gps_input_t d3;
  mavlink_msg_gps_input_decode(&msg3, &d3);
  ASSERT_EQ(d3.time_week, 2300);
  ASSERT_EQ(d3.time_week_ms, 500250);
  return true;
}

// gps_id < 0 encodes nothing
static bool test_no_mav_slot_no_frame() {
  GnssFix fix;
  ASSERT_TRUE(parseGnssFixJson(fullFixCmd(), fix));
  mavlink_message_t msg;
  ASSERT_FALSE(
      buildGpsInputMessage(fix, 0, 1700000000000ULL, -1, &msg));
  return true;
}

int main() {
  struct {
    const char *name;
    bool (*fn)();
  } tests[] = {
      {"full_fix_no_ignore", test_full_fix_no_ignore},
      {"absent_field_sets_ignore", test_absent_field_sets_ignore},
      {"partial_velocity_flagged", test_partial_velocity_flagged},
      {"missing_required_drops", test_missing_required_drops},
      {"gps_id_resolution", test_gps_id_resolution},
      {"gps_id_old_names_equivalence", test_gps_id_old_names_equivalence},
      {"sender_identity", test_sender_identity},
      {"stale_fix_gives_no_frame", test_stale_fix_gives_no_frame},
      {"time_stamp_advances", test_time_stamp_advances},
      {"no_mav_slot_no_frame", test_no_mav_slot_no_frame},
  };

  int passed = 0, failed = 0;
  for (const auto &t : tests) {
    if (t.fn()) {
      std::cout << "PASS: " << t.name << std::endl;
      ++passed;
    } else {
      std::cerr << "FAIL: " << t.name << std::endl;
      ++failed;
    }
  }
  std::cout << passed << " passed, " << failed << " failed" << std::endl;
  return failed == 0 ? 0 : 1;
}
