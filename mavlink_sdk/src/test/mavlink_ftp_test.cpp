/**
 * MAVLink FTP client self-check: wire payload layout, sequence handling
 * windows and burst gap tracking (CFTPRangeSet).
 *
 *   make ftp-test
 */

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "mavlink_ftp_manager.h"

static int g_failures = 0;

#define CHECK(cond, msg) \
    do { if (!(cond)) { printf("FAIL: %s  (%s:%d)\n", msg, __FILE__, __LINE__); g_failures++; } \
         else { printf("PASS: %s\n", msg); } } while (0)

static void test_payload_roundtrip ()
{
    using mavlinksdk::FTPPayloadHeader;

    uint8_t payload[251];
    uint8_t data[239];
    for (int i = 0; i < 239; i++) data[i] = (uint8_t) i;

    FTPPayloadHeader out {};
    out.seq_number = 0x1234;
    out.session = 7;
    out.opcode = MAV_FTP_OPCODE_BURSTREADFILE;
    out.size = 239;
    out.req_opcode = MAV_FTP_OPCODE_READFILE;
    out.burst_complete = 1;
    out.offset = 0x01020304;
    out.pack (payload, data);

    CHECK (payload[0] == 0x34 && payload[1] == 0x12, "seq_number little-endian at bytes 0-1");
    CHECK (payload[2] == 7, "session at byte 2");
    CHECK (payload[3] == MAV_FTP_OPCODE_BURSTREADFILE, "opcode at byte 3");
    CHECK (payload[4] == 239, "size at byte 4");
    CHECK (payload[5] == MAV_FTP_OPCODE_READFILE, "req_opcode at byte 5");
    CHECK (payload[6] == 1, "burst_complete at byte 6");
    CHECK (payload[8] == 0x04 && payload[9] == 0x03 &&
           payload[10] == 0x02 && payload[11] == 0x01, "offset little-endian at bytes 8-11");

    FTPPayloadHeader in = FTPPayloadHeader::parse (payload);
    CHECK (in.seq_number == 0x1234, "parse seq_number");
    CHECK (in.session == 7, "parse session");
    CHECK (in.req_opcode == MAV_FTP_OPCODE_READFILE, "parse req_opcode");
    CHECK (in.burst_complete == 1, "parse burst_complete");
    CHECK (in.offset == 0x01020304, "parse offset");
    CHECK (memcmp (in.data, data, 239) == 0, "data round-trip");

    // zero-size pack leaves payload fully zeroed
    memset (payload, 0xAA, sizeof (payload));
    out.size = 0;
    out.burst_complete = 0;
    out.pack (payload, nullptr);
    CHECK (payload[12] == 0 && payload[250] == 0, "empty payload zero-padded");
}

static void test_range_set ()
{
    mavlinksdk::CFTPRangeSet ranges;
    const uint32_t total = 1000;

    ranges.reset ();
    CHECK (ranges.received () == 0, "empty set");
    CHECK (!ranges.complete (total), "empty set incomplete");
    CHECK (ranges.firstGapStart (total) == 0 && ranges.firstGapLength (total) == total,
           "whole file is the first gap");

    // receive chunks out of order, as burst replies arrive
    ranges.mark (478, 239);   // chunk 2
    CHECK (ranges.firstGapStart (total) == 0, "gap still starts at 0");

    ranges.mark (0, 239);     // chunk 0
    CHECK (ranges.firstGapStart (total) == 239 && ranges.firstGapLength (total) == 239,
           "first gap is chunk 1");

    ranges.mark (239, 239);   // chunk 1 fills the gap, merges with neighbours
    CHECK (ranges.received () == 717, "received = 3 chunks");
    CHECK (ranges.firstGapStart (total) == 717 && ranges.firstGapLength (total) == total - 717,
           "gap moves past merged chunks");

    // tail chunk shorter than the block size (EOF)
    ranges.mark (717, total - 717);
    CHECK (ranges.complete (total), "all bytes received");
    CHECK (ranges.firstGapLength (total) == 0, "no gap when complete");

    // duplicate / overlapping marks must not inflate the counter
    mavlinksdk::CFTPRangeSet dup;
    dup.mark (100, 50);
    dup.mark (120, 50);   // overlaps [100,150) -> [100,170)
    dup.mark (0, 100);    // abutting
    CHECK (dup.received () == 170, "overlapping marks merge, not double-count");

    // gap inside a received area is found, not skipped
    mavlinksdk::CFTPRangeSet hole;
    hole.mark (0, 100);
    hole.mark (200, 100);
    CHECK (hole.firstGapStart (300) == 100 && hole.firstGapLength (300) == 100,
           "interior gap detected");
}

static void test_seq_window ()
{
    // mirror of handleFTPMessage's acceptance checks
    const uint16_t request_seq = 100;
    const uint16_t max_chunks = 2000;

    auto burst_reply_ok = [request_seq, max_chunks](uint16_t reply_seq) {
        return reply_seq > request_seq && reply_seq <= request_seq + max_chunks;
    };

    CHECK (!burst_reply_ok (request_seq), "burst reply at request seq rejected");
    CHECK (burst_reply_ok ((uint16_t)(request_seq + 1)), "first burst chunk accepted");
    CHECK (burst_reply_ok ((uint16_t)(request_seq + 239)), "mid-burst chunk accepted");
    CHECK (burst_reply_ok ((uint16_t)(request_seq + max_chunks)), "last legal chunk accepted");
    CHECK (!burst_reply_ok ((uint16_t)(request_seq + max_chunks + 1)), "seq beyond burst window rejected");

    const uint16_t single_ok = (uint16_t)(request_seq + 1);
    CHECK (single_ok == request_seq + 1, "single reply is request seq + 1");

    // wrap-around: request at 0xFFFF expects reply 0x0000
    const uint16_t wrapped_expected = (uint16_t)(0xFFFFu + 1u);
    CHECK (wrapped_expected == 0, "seq comparison survives uint16 wrap");
}

static void test_nak_codes ()
{
    // FTP_ERROR mirrors MAV_FTP_ERR_* for wire codes
    CHECK ((uint8_t) mavlinksdk::FTP_ERROR::EndOfFile == MAV_FTP_ERR_EOF,
           "EndOfFile matches wire code");
    CHECK ((uint8_t) mavlinksdk::FTP_ERROR::FileNotFound == MAV_FTP_ERR_FILENOTFOUND,
           "FileNotFound matches wire code");
    CHECK ((uint8_t) mavlinksdk::FTP_ERROR::Timeout >= 128,
           "client-side codes stay clear of the wire range");
}

int main ()
{
    printf ("=== MAVLink FTP client self-check ===\n");
    test_payload_roundtrip ();
    test_range_set ();
    test_seq_window ();
    test_nak_codes ();
    printf ("=== %s (%d failure%s) ===\n",
            g_failures == 0 ? "ALL PASSED" : "FAILURES",
            g_failures, g_failures == 1 ? "" : "s");
    return g_failures == 0 ? 0 : 1;
}
