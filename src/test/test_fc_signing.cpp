/**
 * @file test_fc_signing.cpp
 * @brief tests the FC-leg MAVLink2 signing wiring (MP-0460). With
 *  fc_signing_key set, de_mavlink installs the signer on
 *  CMavlinkCommunicator: send_message() signs every outbound frame and
 *  read_messages() only dispatches frames with a valid signature. An
 *  invalid key fails closed. The channel-status table is per translation
 *  unit, so the gate is exercised here at message level exactly as the
 *  communicator applies it.
 *
 *  - init(hex, link_id): stamps the given link_id into signatures.
 *  - signMessage(): signs a finalized/parsed message in place - both the
 *    outbound send path and the GCS->FC proxy re-sign rely on it.
 *  - inbound gate: MAVLINK_IFLAG_SIGNED + mavlink_signature_check accept;
 *    unsigned / bad-signature frames are rejected.
 *  - SETUP_SIGNING carries the 32-byte key and a signing timestamp.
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

static const mavlink_channel_t PARSE_CHAN = MAVLINK_COMM_1;

// reset the global channel state between scenarios
static void reset_channel (mavlink_channel_t chan)
{
    mavlink_status_t *status = mavlink_get_channel_status(chan);
    mavlink_status_t fresh {};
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

// feed bytes through the real parser on chan; return last result
static uint8_t feed (mavlink_channel_t chan, const uint8_t *buf, int len, mavlink_message_t *out)
{
    mavlink_status_t st;
    uint8_t res = MAVLINK_FRAMING_INCOMPLETE;
    for (int i = 0; i < len; ++i) {
        res = mavlink_frame_char(chan, buf[i], out, &st);
    }
    return res;
}

// mirror of CMavlinkCommunicator::read_messages() gate: a parsed message
// is dispatched only when it carries a valid signature, unless the
// context's accept_unsigned callback whitelists the msgid.
static bool gate_accepts_inbound (mavlink_signing_t *signing,
        mavlink_signing_streams_t *streams, mavlink_message_t *msg)
{
    if (signing == nullptr) {
        return true;
    }
    const bool signature_ok =
        ((msg->incompat_flags & MAVLINK_IFLAG_SIGNED) != 0)
        && mavlink_signature_check(signing, streams, msg);
    const bool unsigned_ok =
        (signing->accept_unsigned_callback != nullptr)
        && signing->accept_unsigned_callback(nullptr, msg->msgid);
    return signature_ok || unsigned_ok;
}

// mirror of CMavlinkCommunicator::send_message() gate: the frame is sent
// unsigned when no context is installed; otherwise it must be signable
// and is signed in place before write.
static bool gate_sends (mavlink_signing_t *signing, mavlink_message_t *msg)
{
    if (signing == nullptr) {
        return true;
    }
    if ((signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING) == 0
        || msg->magic == MAVLINK_STX_MAVLINK1
        || mavlink_get_msg_entry(msg->msgid) == nullptr) {
        return false;
    }
    return true;
}


static bool test_init_link_id ()
{
    CUDPProxySigning s;
    ASSERT_TRUE(s.init(KEY_A, MAVLINK_COMM_0));
    ASSERT_TRUE(s.isReady());
    ASSERT_EQ(s.signing()->link_id, (uint8_t)MAVLINK_COMM_0);
    ASSERT_TRUE(s.secretKey() != nullptr);
    // key survives in raw bytes for SETUP_SIGNING
    ASSERT_EQ(s.secretKey()[0], 0x00);
    ASSERT_EQ(s.secretKey()[1], 0x11);
    ASSERT_EQ(s.secretKey()[31], 0xff);
    ASSERT_TRUE(s.signingTimestamp() > 0);
    // default link_id stays the telemetry channel for the proxy
    CUDPProxySigning proxy;
    ASSERT_TRUE(proxy.init(KEY_A));
    ASSERT_EQ(proxy.signing()->link_id, 3);
    return true;
}


// the send path signs each finalized message in place: signMessage()
// must produce a frame a peer holding the same key verifies.
static bool test_sign_outgoing_at_send ()
{
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A, (uint8_t)MAVLINK_COMM_0));

    mavlink_message_t msg = pack_heartbeat();
    ASSERT_FALSE(msg.incompat_flags & MAVLINK_IFLAG_SIGNED);
    ASSERT_TRUE(gate_sends(tx.signing(), &msg));
    ASSERT_TRUE(tx.signMessage(msg));
    ASSERT_TRUE(msg.incompat_flags & MAVLINK_IFLAG_SIGNED);

    uint8_t buf[300];
    const int len = mavlink_msg_to_send_buffer(buf, &msg);
    ASSERT_TRUE(len > 0);
    ASSERT_EQ(len, 10 + buf[1] + 2 + MAVLINK_SIGNATURE_BLOCK_LEN);

    // parse on a plain channel, then verify at message level - the same
    // two steps the communicator's read path applies.
    reset_channel(PARSE_CHAN);
    mavlink_message_t out;
    ASSERT_EQ(feed(PARSE_CHAN, buf, len, &out), MAVLINK_FRAMING_OK);
    ASSERT_EQ(out.msgid, MAVLINK_MSG_ID_HEARTBEAT);
    ASSERT_TRUE(out.incompat_flags & MAVLINK_IFLAG_SIGNED);

    CUDPProxySigning rx;
    ASSERT_TRUE(rx.init(KEY_A));
    ASSERT_TRUE(gate_accepts_inbound(rx.signing(), rx.streams(), &out));
    ASSERT_EQ(rx.signing()->last_status, MAVLINK_SIGNING_STATUS_OK);
    return true;
}


// a frame parsed off the wire is not repacked on send; signMessage()
// must restamp it so the FC accepts the forwarded frame.
static bool test_sign_message_for_forward ()
{
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A, (uint8_t)MAVLINK_COMM_0));

    mavlink_message_t msg = pack_heartbeat();
    ASSERT_TRUE(tx.signMessage(msg));
    ASSERT_TRUE(msg.incompat_flags & MAVLINK_IFLAG_SIGNED);

    uint8_t buf[300];
    const int len = mavlink_msg_to_send_buffer(buf, &msg);
    ASSERT_TRUE(len > 0);

    reset_channel(PARSE_CHAN);
    mavlink_message_t out;
    ASSERT_EQ(feed(PARSE_CHAN, buf, len, &out), MAVLINK_FRAMING_OK);
    CUDPProxySigning rx;
    ASSERT_TRUE(rx.init(KEY_A));
    ASSERT_TRUE(gate_accepts_inbound(rx.signing(), rx.streams(), &out));
    ASSERT_EQ(rx.signing()->last_status, MAVLINK_SIGNING_STATUS_OK);

    // a wrong-key verifier rejects the same frame
    CUDPProxySigning stranger;
    ASSERT_TRUE(stranger.init(KEY_B));
    reset_channel(PARSE_CHAN);
    ASSERT_EQ(feed(PARSE_CHAN, buf, len, &out), MAVLINK_FRAMING_OK);
    ASSERT_FALSE(gate_accepts_inbound(stranger.signing(),
                                      stranger.streams(), &out));
    ASSERT_EQ(stranger.signing()->last_status,
              MAVLINK_SIGNING_STATUS_BAD_SIGNATURE);

    // MAVLink1 input is left untouched and reports failure
    mavlink_message_t m1 {};
    m1.magic = MAVLINK_STX_MAVLINK1;
    ASSERT_FALSE(tx.signMessage(m1));
    return true;
}


// the inbound gate on parsed messages: signed+right-key passes, unsigned
// MAVLink2 / MAVLink1 / bad-key frames are rejected, and a nullptr
// context (no key configured) passes everything through.
static bool test_inbound_gate_message_level ()
{
    CUDPProxySigning rx;
    ASSERT_TRUE(rx.init(KEY_A));

    // signed + right key -> accepted
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A));
    mavlink_message_t msg = pack_heartbeat();
    ASSERT_TRUE(tx.signMessage(msg));
    uint8_t buf[300];
    const int len = mavlink_msg_to_send_buffer(buf, &msg);
    reset_channel(PARSE_CHAN);
    mavlink_message_t out;
    ASSERT_EQ(feed(PARSE_CHAN, buf, len, &out), MAVLINK_FRAMING_OK);
    ASSERT_TRUE(gate_accepts_inbound(rx.signing(), rx.streams(), &out));

    // unsigned MAVLink2 -> rejected
    mavlink_message_t raw = pack_heartbeat();
    uint8_t rawbuf[300];
    const int rawlen = mavlink_msg_to_send_buffer(rawbuf, &raw);
    reset_channel(PARSE_CHAN);
    ASSERT_EQ(feed(PARSE_CHAN, rawbuf, rawlen, &out), MAVLINK_FRAMING_OK);
    ASSERT_FALSE(gate_accepts_inbound(rx.signing(), rx.streams(), &out));

    // MAVLink1 -> rejected (cannot carry a signature)
    uint8_t m1buf[32];
    const int m1len = pack_mavlink1_heartbeat(m1buf);
    reset_channel(PARSE_CHAN);
    ASSERT_EQ(feed(PARSE_CHAN, m1buf, m1len, &out), MAVLINK_FRAMING_OK);
    ASSERT_FALSE(gate_accepts_inbound(rx.signing(), rx.streams(), &out));

    // gate disabled -> everything passes through
    ASSERT_TRUE(gate_accepts_inbound(nullptr, nullptr, &out));
    return true;
}


// a zeroed signing context fails closed both ways: no accept_unsigned
// callback, signatures never match the zero key, and SIGN_OUTGOING is
// clear so the send gate drops every frame.
static bool test_fail_closed_drop_context ()
{
    static mavlink_signing_t drop_signing {};
    static mavlink_signing_streams_t drop_streams {};

    // unsigned MAVLink2 -> rejected
    mavlink_message_t raw = pack_heartbeat();
    uint8_t rawbuf[300];
    const int rawlen = mavlink_msg_to_send_buffer(rawbuf, &raw);
    reset_channel(PARSE_CHAN);
    mavlink_message_t out;
    ASSERT_EQ(feed(PARSE_CHAN, rawbuf, rawlen, &out), MAVLINK_FRAMING_OK);
    ASSERT_FALSE(gate_accepts_inbound(&drop_signing, &drop_streams, &out));

    // correctly signed frame (KEY_A) -> still rejected vs the zero key
    CUDPProxySigning tx;
    ASSERT_TRUE(tx.init(KEY_A));
    mavlink_message_t msg = pack_heartbeat();
    ASSERT_TRUE(tx.signMessage(msg));
    uint8_t buf[300];
    const int len = mavlink_msg_to_send_buffer(buf, &msg);
    reset_channel(PARSE_CHAN);
    ASSERT_EQ(feed(PARSE_CHAN, buf, len, &out), MAVLINK_FRAMING_OK);
    ASSERT_FALSE(gate_accepts_inbound(&drop_signing, &drop_streams, &out));

    // outbound: SIGN_OUTGOING is clear -> the send gate drops the frame
    mavlink_message_t outbound = pack_heartbeat();
    ASSERT_FALSE(gate_sends(&drop_signing, &outbound));

    // a MAVLink1 frame is unsignable -> dropped even with a real key
    mavlink_message_t m1 {};
    m1.magic = MAVLINK_STX_MAVLINK1;
    ASSERT_FALSE(gate_sends(tx.signing(), &m1));
    return true;
}


static bool test_setup_signing_carries_key ()
{
    CUDPProxySigning s;
    ASSERT_TRUE(s.init(KEY_A, (uint8_t)MAVLINK_COMM_0));

    // pack via a private status so the message itself is unsigned, as
    // sendFCSetupSigning would emit before the FC knows the key
    mavlink_status_t local_status {};
    mavlink_message_t msg;
    mavlink_msg_setup_signing_pack_status(255, MAV_COMP_ID_MISSIONPLANNER,
        &local_status, &msg, 0, 0,
        s.secretKey(), s.signingTimestamp());

    mavlink_setup_signing_t decoded;
    mavlink_msg_setup_signing_decode(&msg, &decoded);
    ASSERT_EQ(decoded.target_system, 0);
    ASSERT_EQ(decoded.target_component, 0);
    ASSERT_TRUE(memcmp(decoded.secret_key, s.secretKey(), 32) == 0);
    ASSERT_EQ(decoded.initial_timestamp, s.signingTimestamp());

    // the communicator signs it at send, so it must be signable
    ASSERT_TRUE(gate_sends(s.signing(), &msg));
    ASSERT_TRUE(s.signMessage(msg));
    ASSERT_TRUE(msg.incompat_flags & MAVLINK_IFLAG_SIGNED);
    return true;
}


static bool test_no_key_parses_unsigned ()
{
    // no context installed: the gate passes frames through unchanged,
    // exactly today's behaviour without fc_signing_key.
    mavlink_message_t raw = pack_heartbeat();
    ASSERT_FALSE(raw.incompat_flags & MAVLINK_IFLAG_SIGNED);
    ASSERT_TRUE(gate_sends(nullptr, &raw));
    uint8_t rawbuf[300];
    const int rawlen = mavlink_msg_to_send_buffer(rawbuf, &raw);
    reset_channel(PARSE_CHAN);
    mavlink_message_t out;
    ASSERT_EQ(feed(PARSE_CHAN, rawbuf, rawlen, &out), MAVLINK_FRAMING_OK);
    ASSERT_TRUE(gate_accepts_inbound(nullptr, nullptr, &out));
    return true;
}


int main ()
{
    struct { const char *name; bool (*fn)(); } tests[] = {
        {"init_link_id",               test_init_link_id},
        {"sign_outgoing_at_send",      test_sign_outgoing_at_send},
        {"sign_message_for_forward",   test_sign_message_for_forward},
        {"inbound_gate_message_level", test_inbound_gate_message_level},
        {"fail_closed_drop_context",   test_fail_closed_drop_context},
        {"setup_signing_carries_key",  test_setup_signing_carries_key},
        {"no_key_parses_unsigned",     test_no_key_parses_unsigned},
    };

    int passed = 0, failed = 0;
    for (auto &t : tests) {
        std::cout << "=== " << t.name << " ===" << std::endl;
        if (t.fn()) {
            std::cout << "PASS" << std::endl;
            ++passed;
        } else {
            std::cout << "FAIL" << std::endl;
            ++failed;
        }
    }
    std::cout << "\n" << passed << " passed, " << failed << " failed" << std::endl;
    return failed;
}
