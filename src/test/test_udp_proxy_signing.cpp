/**
 * @file test_udp_proxy_signing.cpp
 * @brief tests CUDPProxySigning (MV-0018): when udp_proxy_require_signing is
 *  set, only MAVLink2 frames with a valid signature and fresh timestamp may
 *  cross the UDP proxy in either direction.
 *
 *  - signToBuffer(): FC->GCS telemetry is re-signed with the shared key.
 *  - mavlink_parse_char() with the signer attached to the channel status is
 *    the inbound gate: signed+valid -> FRAMING_OK, unsigned MAVLink2,
 *    MAVLink1 and wrong-key frames -> FRAMING_BAD_SIGNATURE.
 */
#include <iostream>
#include <cstring>
#include <all/mavlink.h>

#include "../udp_proxy/udp_proxy_signing.hpp"

using de::comm::CUDPProxySigning;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)
#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(a, b) ASSERT_TRUE((a) == (b))

// 64 hex chars -> 32 bytes
static const char *KEY_A = "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff";
static const char *KEY_B = "ffeeddccbbaa99887766554433221100ffeeddccbbaa99887766554433221100";

static const mavlink_channel_t TEST_CHAN = MAVLINK_COMM_3;

// reset the global channel state between scenarios
static void reset_channel ()
{
    mavlink_status_t *status = mavlink_get_channel_status(TEST_CHAN);
    mavlink_status_t fresh {};
    fresh.signing = status->signing;
    fresh.signing_streams = status->signing_streams;
    *status = fresh;
}

static mavlink_message_t pack_heartbeat ()
{
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(1, 200, &msg,
        MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
        MAV_MODE_GUIDED_ARMED, 0, MAV_STATE_ACTIVE);
    return msg;
}

// build a valid MAVLink1 heartbeat frame by hand (17 bytes)
static int pack_mavlink1_heartbeat (uint8_t *buf)
{
    buf[0] = MAVLINK_STX_MAVLINK1;
    buf[1] = 9;                 // payload len
    buf[2] = 7;                 // seq
    buf[3] = 1;                 // sysid
    buf[4] = 200;               // compid
    buf[5] = MAVLINK_MSG_ID_HEARTBEAT;
    memset(&buf[6], 0, 9);
    buf[6 + 4] = MAV_TYPE_QUADROTOR;
    buf[6 + 5] = MAV_AUTOPILOT_ARDUPILOTMEGA;
    buf[6 + 6] = MAV_MODE_GUIDED_ARMED;
    buf[6 + 7] = MAV_STATE_ACTIVE;
    buf[6 + 8] = 3;             // mavlink_version
    uint16_t ck = crc_calculate(&buf[1], 5);
    crc_accumulate_buffer(&ck, (const char *)&buf[6], 9);
    crc_accumulate(MAVLINK_MSG_ID_HEARTBEAT_CRC, &ck);
    buf[15] = (uint8_t)(ck & 0xFF);
    buf[16] = (uint8_t)(ck >> 8);
    return 17;
}

// feed bytes through the real parser on TEST_CHAN; return last result
static uint8_t feed (const uint8_t *buf, int len, mavlink_message_t *out)
{
    mavlink_status_t st;
    uint8_t res = MAVLINK_FRAMING_INCOMPLETE;
    for (int i = 0; i < len; ++i) {
        res = mavlink_frame_char(TEST_CHAN, buf[i], out, &st);
    }
    return res;
}


static bool test_key_validation ()
{
    CUDPProxySigning s;
    ASSERT_FALSE(s.init(""));
    ASSERT_FALSE(s.init("0011"));                                   // too short
    ASSERT_FALSE(s.init(std::string(64, 'g')));                     // non-hex
    ASSERT_FALSE(s.init(std::string(66, 'a')));                     // too long
    ASSERT_FALSE(s.isReady());
    ASSERT_TRUE(s.init(KEY_A));
    ASSERT_TRUE(s.isReady());
    ASSERT_TRUE(s.signing() != nullptr);
    ASSERT_TRUE(s.streams() != nullptr);
    return true;
}


static bool test_outbound_signing ()
{
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A));

    mavlink_message_t msg = pack_heartbeat();
    uint8_t buf[300];
    const int len = tx.signToBuffer(msg, buf, sizeof(buf));

    // MAVLink2 frame: magic + signed flag + 13-byte signature block
    ASSERT_TRUE(len > 0);
    ASSERT_EQ(buf[0], MAVLINK_STX);
    ASSERT_TRUE(buf[2] & MAVLINK_IFLAG_SIGNED);
    ASSERT_EQ(len, 10 + buf[1] + 2 + MAVLINK_SIGNATURE_BLOCK_LEN);

    // verify with an independent verifier holding the same key
    mavlink_signing_t verify_signing {};
    mavlink_signing_streams_t verify_streams {};
    memcpy(verify_signing.secret_key, tx.signing()->secret_key, 32);
    verify_signing.timestamp = tx.signing()->timestamp;

    // re-parse the produced frame into a message to check its signature
    reset_channel();
    mavlink_message_t parsed;
    mavlink_status_t st;
    uint8_t res = MAVLINK_FRAMING_INCOMPLETE;
    for (int i = 0; i < len; ++i) {
        res = mavlink_parse_char(TEST_CHAN, buf[i], &parsed, &st);
    }
    ASSERT_EQ(res, MAVLINK_FRAMING_OK);
    ASSERT_TRUE(parsed.incompat_flags & MAVLINK_IFLAG_SIGNED);
    ASSERT_TRUE(mavlink_signature_check(&verify_signing, &verify_streams, &parsed));
    ASSERT_EQ(verify_signing.last_status, MAVLINK_SIGNING_STATUS_OK);
    return true;
}


static bool test_outbound_wrong_key_fails ()
{
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A));

    mavlink_message_t msg = pack_heartbeat();
    uint8_t buf[300];
    const int len = tx.signToBuffer(msg, buf, sizeof(buf));
    ASSERT_TRUE(len > 0);

    // verifier with a different key must reject
    CUDPProxySigning other;
    ASSERT_TRUE(other.init(KEY_B));
    reset_channel();
    mavlink_message_t parsed;
    mavlink_status_t st;
    uint8_t res = MAVLINK_FRAMING_INCOMPLETE;
    for (int i = 0; i < len; ++i) {
        res = mavlink_parse_char(TEST_CHAN, buf[i], &parsed, &st);
    }
    ASSERT_EQ(res, MAVLINK_FRAMING_OK);
    mavlink_signing_streams_t wrong_streams {};
    ASSERT_FALSE(mavlink_signature_check(other.signing(), &wrong_streams, &parsed));
    ASSERT_EQ(other.signing()->last_status, MAVLINK_SIGNING_STATUS_BAD_SIGNATURE);
    return true;
}


static bool test_inbound_gate ()
{
    CUDPProxySigning rx;
    ASSERT_TRUE(rx.init(KEY_A));

    mavlink_status_t *ch = mavlink_get_channel_status(TEST_CHAN);
    ch->signing = rx.signing();
    ch->signing_streams = rx.streams();

    // 1) a properly signed frame parses OK
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A));
    mavlink_message_t msg = pack_heartbeat();
    uint8_t buf[300];
    int len = tx.signToBuffer(msg, buf, sizeof(buf));
    ASSERT_TRUE(len > 0);
    reset_channel();
    mavlink_message_t out;
    ASSERT_EQ(feed(buf, len, &out), MAVLINK_FRAMING_OK);
    ASSERT_EQ(out.msgid, MAVLINK_MSG_ID_HEARTBEAT);

    // 2) the same frame replayed is rejected (timestamp does not advance)
    reset_channel();
    ASSERT_EQ(feed(buf, len, &out), MAVLINK_FRAMING_BAD_SIGNATURE);

    // 3) unsigned MAVLink2 frame is rejected
    mavlink_message_t raw = pack_heartbeat();
    uint8_t rawbuf[300];
    const int rawlen = mavlink_msg_to_send_buffer(rawbuf, &raw);
    reset_channel();
    ASSERT_EQ(feed(rawbuf, rawlen, &out), MAVLINK_FRAMING_BAD_SIGNATURE);

    // 4) wrong-key signed frame is rejected
    CUDPProxySigning stranger;
    ASSERT_TRUE(stranger.init(KEY_B));
    mavlink_message_t msg2 = pack_heartbeat();
    uint8_t buf2[300];
    const int len2 = stranger.signToBuffer(msg2, buf2, sizeof(buf2));
    ASSERT_TRUE(len2 > 0);
    reset_channel();
    ASSERT_EQ(feed(buf2, len2, &out), MAVLINK_FRAMING_BAD_SIGNATURE);

    // 5) MAVLink1 frame is rejected (cannot be signed)
    uint8_t m1buf[32];
    const int m1len = pack_mavlink1_heartbeat(m1buf);
    reset_channel();
    ASSERT_EQ(feed(m1buf, m1len, &out), MAVLINK_FRAMING_BAD_SIGNATURE);

    // detach so later tests are unaffected
    ch->signing = nullptr;
    ch->signing_streams = nullptr;
    return true;
}


static bool test_unsigned_behaviour_unchanged ()
{
    // no signer attached: unsigned frames still parse OK (old behaviour)
    mavlink_status_t *ch = mavlink_get_channel_status(TEST_CHAN);
    ch->signing = nullptr;
    ch->signing_streams = nullptr;

    mavlink_message_t raw = pack_heartbeat();
    uint8_t rawbuf[300];
    const int rawlen = mavlink_msg_to_send_buffer(rawbuf, &raw);
    reset_channel();
    mavlink_message_t out;
    ASSERT_EQ(feed(rawbuf, rawlen, &out), MAVLINK_FRAMING_OK);
    return true;
}


static bool test_reject_counter ()
{
    CUDPProxySigning s;
    ASSERT_TRUE(s.init(KEY_A));
    const uint64_t before = s.getRejectedCount();
    s.countRejected();
    s.countRejected();
    ASSERT_EQ(s.getRejectedCount(), before + 2);
    return true;
}


int main ()
{
    struct { const char *name; bool (*fn)(); } tests[] = {
        {"key_validation",            test_key_validation},
        {"outbound_signing",          test_outbound_signing},
        {"outbound_wrong_key_fails",  test_outbound_wrong_key_fails},
        {"inbound_gate",              test_inbound_gate},
        {"unsigned_behaviour_unchanged", test_unsigned_behaviour_unchanged},
        {"reject_counter",            test_reject_counter},
    };

    int failed = 0;
    for (auto &t : tests) {
        if (t.fn()) {
            std::cout << "PASS " << t.name << std::endl;
        } else {
            std::cout << "FAIL " << t.name << std::endl;
            ++failed;
        }
    }
    std::cout << (failed == 0 ? "ALL TESTS PASSED" : "TESTS FAILED")
              << " (" << (sizeof(tests)/sizeof(tests[0]) - failed)
              << "/" << sizeof(tests)/sizeof(tests[0]) << ")" << std::endl;
    return failed;
}
