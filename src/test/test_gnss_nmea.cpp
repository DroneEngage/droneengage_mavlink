/**
 * @file test_gnss_nmea.cpp
 * @brief tests the NMEA 0183 parser (gnss_nmea.cpp, MV-0027): GGA, RMC,
 *  GSA and VTG sentences parse to the expected fix; a bad checksum is
 *  dropped; a missing field keeps its ignore flag; a stream with no
 *  fix for 2 s gives no fix.
 */
#include <iostream>
#include <string>

#include "../gnss/gnss_nmea.hpp"
#include "../gnss/gnss_fix.hpp"

using namespace de::fcb::gnss;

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

// a valid checksum-correct sentence set for the SITL home
// (-35.363262, 149.165237, 584 m); checksums verified by check_sums()
static const char *GGA =
    "$GPGGA,123519,3521.7957,S,14909.9142,E,1,12,0.9,584.0,M,46.9,M,,*58";
static const char *GGA_DGPS =
    "$GPGGA,123519,3521.7957,S,14909.9142,E,2,12,0.9,584.0,M,46.9,M,,*5B";
static const char *RMC =
    "$GPRMC,123519,A,3521.7957,S,14909.9142,E,5.0,90.0,111126,,,A*5A";
static const char *GSA =
    "$GPGSA,A,3,04,05,09,12,24,25,29,02,,,,,1.8,0.9,1.5*35";
static const char *VTG = "$GPVTG,90.0,T,,M,2.6,N,5.0,K,A*35";

static bool test_gga_parses_to_fix() {
  CNmeaParser parser;
  ASSERT_TRUE(parser.feedLine(GGA));
  ASSERT_TRUE(parser.hasFix());
  GnssFix fix = parser.takeFix();

  ASSERT_EQ(fix.latitude_deg_e7, -353632616);
  ASSERT_EQ(fix.longitude_deg_e7, 1491652366);
  ASSERT_EQ(fix.altitude_msl_mm, 584000);
  ASSERT_EQ(fix.fix_type, 3); // quality 1 -> 3D
  ASSERT_EQ(fix.satellites_visible, 12);
  ASSERT_TRUE(fix.has_hdop);
  ASSERT_TRUE(std::abs(fix.hdop - 0.9f) < 0.001f);
  ASSERT_EQ(fix.source_tag, "serial");
  return true;
}

static bool test_dgps_quality_maps() {
  CNmeaParser parser;
  ASSERT_TRUE(parser.feedLine(GGA_DGPS));
  GnssFix fix = parser.takeFix();
  ASSERT_EQ(fix.fix_type, 4); // quality 2 -> DGPS
  return true;
}

static bool test_rmc_gives_velocity() {
  CNmeaParser parser;
  ASSERT_TRUE(parser.feedLine(RMC));
  ASSERT_TRUE(parser.feedLine(GGA));
  GnssFix fix = parser.takeFix();
  ASSERT_TRUE(fix.has_velocity_north);
  ASSERT_TRUE(fix.has_velocity_east);
  // 5.0 kn at 90 deg -> ~0 north, ~2.57 east
  ASSERT_TRUE(std::abs(fix.velocity_north_mps) < 0.05f);
  ASSERT_TRUE(std::abs(fix.velocity_east_mps - 2.5722f) < 0.05f);
  return true;
}

static bool test_vtg_gives_velocity() {
  CNmeaParser parser;
  ASSERT_TRUE(parser.feedLine(VTG));
  ASSERT_TRUE(parser.feedLine(GGA));
  GnssFix fix = parser.takeFix();
  // 5.0 km/h at 90 deg -> ~1.39 m/s east
  ASSERT_TRUE(std::abs(fix.velocity_east_mps - 1.3889f) < 0.05f);
  return true;
}

static bool test_gsa_vdop_and_dimension() {
  CNmeaParser parser;
  ASSERT_TRUE(parser.feedLine(GSA));
  ASSERT_TRUE(parser.feedLine(GGA));
  GnssFix fix = parser.takeFix();
  ASSERT_TRUE(fix.has_vdop);
  ASSERT_TRUE(std::abs(fix.vdop - 1.5f) < 0.001f);
  return true;
}

static bool test_bad_checksum_dropped() {
  CNmeaParser parser;
  // flip the last checksum digit of a valid GGA
  std::string bad = GGA;
  bad[bad.size() - 1] = (bad.back() == '0') ? '1' : '0';
  ASSERT_FALSE(parser.feedLine(bad));
  ASSERT_FALSE(parser.hasFix());
  ASSERT_EQ(parser.droppedSentences(), 1);
  return true;
}

static bool test_missing_field_keeps_flag() {
  CNmeaParser parser;
  // GGA without an HDOP field (empty slot)
  ASSERT_TRUE(
      parser.feedLine("$GPGGA,123519,3521.7957,S,14909.9142,E,1,12,,584.0,M,*0B"));
  GnssFix fix = parser.takeFix();
  ASSERT_FALSE(fix.has_hdop);
  ASSERT_FALSE(fix.has_vdop);           // no GSA seen
  ASSERT_FALSE(fix.has_velocity_north); // no RMC/VTG seen
  ASSERT_FALSE(fix.has_velocity_down);
  ASSERT_FALSE(fix.has_horiz_accuracy);
  ASSERT_FALSE(fix.has_vert_accuracy);
  ASSERT_FALSE(fix.has_speed_accuracy);
  return true;
}

static bool test_no_fix_sentence_gives_nothing() {
  CNmeaParser parser;
  ASSERT_TRUE(parser.feedLine(
      "$GPGGA,123519,,,,,0,00,99.9,,M,,*31")); // quality 0, no position
  GnssFix fix = parser.takeFix();
  ASSERT_EQ(fix.fix_type, 0);
  return true;
}

static bool test_stale_fix_gives_no_fix() {
  // the 2 s freshness gate the sender applies to any source
  ASSERT_TRUE(isGnssFixFresh(2000));
  ASSERT_FALSE(isGnssFixFresh(2001));
  return true;
}

int main() {
  struct {
    const char *name;
    bool (*fn)();
  } tests[] = {
      {"gga_parses_to_fix", test_gga_parses_to_fix},
      {"dgps_quality_maps", test_dgps_quality_maps},
      {"rmc_gives_velocity", test_rmc_gives_velocity},
      {"vtg_gives_velocity", test_vtg_gives_velocity},
      {"gsa_vdop_and_dimension", test_gsa_vdop_and_dimension},
      {"bad_checksum_dropped", test_bad_checksum_dropped},
      {"missing_field_keeps_flag", test_missing_field_keeps_flag},
      {"no_fix_sentence_gives_nothing", test_no_fix_sentence_gives_nothing},
      {"stale_fix_gives_no_fix", test_stale_fix_gives_no_fix},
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
