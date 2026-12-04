#include <iostream>
#include <cstring>

#include <generic_port.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"

#include "udp_proxy_signing.hpp"

// MAVLink signing timestamps are in 10-usec units since 1-Jan-2015 UTC.
#define MAVLINK_SIGNING_EPOCH_UNIX 1420070400ULL


static int hexNibble (const char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}


bool de::comm::CUDPProxySigning::init (const std::string& hex_key, const uint8_t link_id)
{
    m_ready = false;

    if (hex_key.length() != sizeof(m_signing.secret_key) * 2)
    {
        return false;
    }

    uint8_t key[sizeof(m_signing.secret_key)];
    for (size_t i = 0; i < sizeof(key); ++i)
    {
        const int hi = hexNibble(hex_key[i * 2]);
        const int lo = hexNibble(hex_key[i * 2 + 1]);
        if ((hi < 0) || (lo < 0))
        {
            return false;
        }
        key[i] = (uint8_t)((hi << 4) | lo);
    }

    memset(&m_signing, 0, sizeof(m_signing));
    memset(&m_signing_streams, 0, sizeof(m_signing_streams));
    memcpy(m_signing.secret_key, key, sizeof(m_signing.secret_key));
    memset(key, 0, sizeof(key));

    m_signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    m_signing.link_id = link_id;
    const uint64_t now_us = get_time_usec();
    m_signing.timestamp = (now_us > MAVLINK_SIGNING_EPOCH_UNIX * 1000000ULL)
        ? (now_us - MAVLINK_SIGNING_EPOCH_UNIX * 1000000ULL) / 10ULL : 0;
    m_signing.accept_unsigned_callback = nullptr; // reject unsigned

    m_ready = true;
    return true;
}


int de::comm::CUDPProxySigning::signToBuffer (const mavlink_message_t& msg,
        uint8_t* buf, const int buf_size)
{
    if (msg.magic == MAVLINK_STX_MAVLINK1)
    {
        // MAVLink1 has no signature field; forwarded as-is.
        return (int)mavlink_msg_to_send_buffer(buf, &msg);
    }

    mavlink_message_t signed_msg = msg;
    signed_msg.incompat_flags |= MAVLINK_IFLAG_SIGNED;

    const int frame_len = (int)mavlink_msg_to_send_buffer(buf, &signed_msg);
    if (frame_len > buf_size)
    {
        return -1;
    }

    const int header_len = MAVLINK_CORE_HEADER_LEN + 1;
    const int payload_len = frame_len - header_len
                            - MAVLINK_NUM_CHECKSUM_BYTES - MAVLINK_SIGNATURE_BLOCK_LEN;
    if (payload_len < 0)
    {
        return -1;
    }

    // MAVLINK_IFLAG_SIGNED is part of the checksummed header, so the CRC
    // must be recomputed for the signed frame.
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(signed_msg.msgid);
    if (entry == nullptr)
    {
        return -1;
    }
    uint16_t checksum = crc_calculate(&buf[1], MAVLINK_CORE_HEADER_LEN);
    crc_accumulate_buffer(&checksum, (const char *)&buf[header_len], payload_len);
    crc_accumulate(entry->crc_extra, &checksum);
    uint8_t *ck = &buf[header_len + payload_len];
    ck[0] = (uint8_t)(checksum & 0xFF);
    ck[1] = (uint8_t)(checksum >> 8);

    // signature block is written over the (garbage) signature bytes that
    // mavlink_msg_to_send_buffer copied from the unsigned source message.
    mavlink_sign_packet(&m_signing, ck + MAVLINK_NUM_CHECKSUM_BYTES,
                        buf, header_len,
                        &buf[header_len], (uint8_t)payload_len, ck);

    return frame_len;
}


bool de::comm::CUDPProxySigning::signMessage (mavlink_message_t& msg)
{
    if (!m_ready)
    {
        return false;
    }
    if (msg.magic == MAVLINK_STX_MAVLINK1)
    {
        // MAVLink1 has no signature field.
        return false;
    }

    msg.incompat_flags |= MAVLINK_IFLAG_SIGNED;
    // mirror the trim mavlink_msg_to_send_buffer() applies at emit so the
    // checksum covers the exact bytes that go on the wire.
    msg.len = _mav_trim_payload(_MAV_PAYLOAD(&msg), msg.len);

    uint8_t header[MAVLINK_CORE_HEADER_LEN + 1];
    header[0] = msg.magic;
    header[1] = msg.len;
    header[2] = msg.incompat_flags;
    header[3] = msg.compat_flags;
    header[4] = msg.seq;
    header[5] = msg.sysid;
    header[6] = msg.compid;
    header[7] = (uint8_t)(msg.msgid & 0xFF);
    header[8] = (uint8_t)((msg.msgid >> 8) & 0xFF);
    header[9] = (uint8_t)((msg.msgid >> 16) & 0xFF);

    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msg.msgid);
    if (entry == nullptr)
    {
        return false;
    }

    uint16_t checksum = crc_calculate(&header[1], MAVLINK_CORE_HEADER_LEN);
    crc_accumulate_buffer(&checksum, _MAV_PAYLOAD(&msg), msg.len);
    crc_accumulate(entry->crc_extra, &checksum);
    msg.checksum = checksum;
    uint8_t ck[MAVLINK_NUM_CHECKSUM_BYTES] =
    {
        (uint8_t)(checksum & 0xFF),
        (uint8_t)(checksum >> 8)
    };

    mavlink_sign_packet(&m_signing, msg.signature,
                        header, (uint8_t)sizeof(header),
                        (const uint8_t *)_MAV_PAYLOAD(&msg), msg.len, ck);

    return true;
}


void de::comm::CUDPProxySigning::countRejected ()
{
    ++m_rejected_count;

    const auto now = std::chrono::steady_clock::now(); // wall-clock: reject-log rate limit
    if (std::chrono::duration_cast<std::chrono::milliseconds>(
            now - m_last_reject_log).count() >= REJECT_LOG_INTERVAL_MS)
    {
        m_last_reject_log = now;
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "UdpProxy signing: rejected " << m_rejected_count
                  << " unsigned/bad-signature frame(s)"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}
