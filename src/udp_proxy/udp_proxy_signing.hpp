#ifndef CUDP_PROXY_SIGNING_H

#define CUDP_PROXY_SIGNING_H

#include <cstdint>
#include <chrono>
#include <string>

#include <all/mavlink.h>

namespace de
{
namespace comm
{

/**
 * @brief MAVLink 2 packet signing for the UDP proxy channel.
 *
 * Wraps the c_library_v2 signing helpers:
 *  - outbound: signToBuffer() re-signs FC telemetry frames so a signing
 *    GCS (Mission Planner / QGC / pymavlink) accepts them.
 *  - inbound: signing()/streams() are attached to
 *    mavlink_get_channel_status(MAVLINK_CHANNEL_TELEMETRY) so
 *    mavlink_parse_char() only returns MAVLINK_FRAMING_OK for frames
 *    with a valid signature and a fresh timestamp.
 *
 * The shared secret is a 32-byte key configured as 64 hex chars in
 * "udp_proxy_signing_key". The key material is never logged.
 */
class CUDPProxySigning
{
    public:

        /**
         * @brief Load the shared key and initialize signing state.
         * @param hex_key 64 hex chars -> 32 bytes. Empty/invalid -> not ready.
         * @return true when signing is ready.
         */
        bool init(const std::string& hex_key);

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
