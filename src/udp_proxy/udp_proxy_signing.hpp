#ifndef CUDP_PROXY_SIGNING_H

#define CUDP_PROXY_SIGNING_H

#include <cstdint>
#include <chrono>
#include <cstring>
#include <string>

#include <all/mavlink.h>

namespace de
{
namespace comm
{

/**
 * @brief MAVLink 2 packet signing helper.
 *
 * Wraps the c_library_v2 signing helpers:
 *  - outbound: signToBuffer() re-signs FC telemetry frames so a signing
 *    GCS (Mission Planner / QGC / pymavlink) accepts them; signMessage()
 *    does the same in place on an already-finalized/parsed message.
 *  - inbound: signing()/streams() are attached to the channel status
 *    (mavlink_get_channel_status()) so mavlink_parse_char() only returns
 *    MAVLINK_FRAMING_OK for frames with a valid signature and a fresh
 *    timestamp. On the pack side the same status entry also makes
 *    mavlink_finalize_message_buffer() sign every packed message - this
 *    is how the FC leg (fc_signing_key) signs all outbound frames.
 *
 * The shared secret is a 32-byte key configured as 64 hex chars
 * ("udp_proxy_signing_key" for the proxy leg, "fc_signing_key" for the
 * FC leg). The key material is never logged.
 */
class CUDPProxySigning
{
    public:

        /**
         * @brief Load the shared key and initialize signing state.
         * @param hex_key 64 hex chars -> 32 bytes. Empty/invalid -> not ready.
         * @param link_id link_id stamped into every signature block.
         *   Convention is the channel constant of the leg
         *   (MAVLINK_COMM_3 = MAVLINK_CHANNEL_TELEMETRY for the proxy).
         * @return true when signing is ready.
         */
        bool init(const std::string& hex_key, const uint8_t link_id = 3 /* MAVLINK_COMM_3 */);

        bool isReady() const { return m_ready; }

        mavlink_signing_t* signing()
        {
            return m_ready ? &m_signing : nullptr;
        }

        mavlink_signing_streams_t* streams()
        {
            return m_ready ? &m_signing_streams : nullptr;
        }

        /**
         * @brief Serialize a message into buf, signed when possible.
         * MAVLink2 frames get MAVLINK_IFLAG_SIGNED + a fresh signature block.
         * MAVLink1 frames cannot carry signatures and are serialized as-is.
         * @return frame length in bytes, or -1 on error.
         */
        int signToBuffer(const mavlink_message_t& msg, uint8_t* buf, const int buf_size);

        /**
         * @brief Sign an already-finalized or parsed message in place so a
         *  later mavlink_msg_to_send_buffer() emits a signed frame.
         *  Recomputes the checksum (the incompat flag is checksummed) and
         *  refreshes the signature block. Re-signs a message that was
         *  already signed with another key (e.g. a proxy-forwarded GCS
         *  frame). MAVLink1 messages are left untouched.
         * @return true when the message carries a valid signature on return.
         */
        bool signMessage(mavlink_message_t& msg);

        /**
         * @brief Raw 32-byte secret - needed once to fill a SETUP_SIGNING
         *  message for the FC leg. Never log the returned bytes.
         */
        const uint8_t* secretKey() const
        {
            return m_ready ? m_signing.secret_key : nullptr;
        }

        /**
         * @brief Current signing timestamp (10us units since 1-Jan-2015 UTC)
         *  - sent to the FC as SETUP_SIGNING.initial_timestamp.
         */
        uint64_t signingTimestamp() const { return m_signing.timestamp; }

        /**
         * @brief Forget learned inbound streams. Call when the peer may have
         *  restarted (its signing timestamp starts over) so the next inbound
         *  frame is not rejected as a replay.
         */
        void resetStreams()
        {
            memset(&m_signing_streams, 0, sizeof(m_signing_streams));
        }

        /**
         * @brief Count a rejected (unsigned / bad-signature) inbound frame.
         * Logs the accumulated count at most once every 10 seconds.
         */
        void countRejected();

        uint64_t getRejectedCount() const { return m_rejected_count; }

    private:

        mavlink_signing_t m_signing {};
        mavlink_signing_streams_t m_signing_streams {};
        bool m_ready = false;
        uint64_t m_rejected_count = 0;
        std::chrono::steady_clock::time_point m_last_reject_log {};

        static constexpr int REJECT_LOG_INTERVAL_MS = 10000;
};

}
}

#endif
