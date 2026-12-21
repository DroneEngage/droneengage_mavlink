#include "fcb_betaflight_msp.hpp"

namespace de
{
namespace fcb
{
namespace betaflight
{

namespace
{

uint16_t readLe16(const uint8_t *data)
{
    return static_cast<uint16_t>(data[0]) |
           static_cast<uint16_t>(data[1] << 8);
}

uint32_t readLe32(const uint8_t *data)
{
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

bool isDirectionByte(const uint8_t byte)
{
    return byte == static_cast<uint8_t>('>') ||
           byte == static_cast<uint8_t>('<') ||
           byte == static_cast<uint8_t>('!');
}

} // namespace

std::vector<uint8_t> encodeMspV1Frame(
    const uint8_t command,
    const std::vector<uint8_t> &payload,
    const char direction)
{
    std::vector<uint8_t> frame;
    if (payload.size() > MSP_V1_MAX_PAYLOAD_BYTES) return frame;

    const uint8_t payload_size = static_cast<uint8_t>(payload.size());
    uint8_t checksum = payload_size ^ command;
    for (const uint8_t byte : payload) checksum ^= byte;

    frame.reserve(payload.size() + MSP_V1_FRAME_OVERHEAD_BYTES);
    frame.push_back('$');
    frame.push_back('M');
    frame.push_back(static_cast<uint8_t>(direction));
    frame.push_back(payload_size);
    frame.push_back(command);
    frame.insert(frame.end(), payload.begin(), payload.end());
    frame.push_back(checksum);
    return frame;
}

void CMspV1Parser::reset()
{
    m_buffer.clear();
    m_dropped_bytes = 0;
    m_corrupt_frames = 0;
}

std::vector<MspFrame> CMspV1Parser::feed(const uint8_t *data, const size_t length)
{
    std::vector<MspFrame> frames;
    if ((data == nullptr) || (length == 0)) return frames;

    m_buffer.insert(m_buffer.end(), data, data + length);
    if (m_buffer.size() > MSP_V1_PARSER_BUFFER_BYTES)
    {
        const size_t drop_count = m_buffer.size() - MSP_V1_PARSER_BUFFER_BYTES;
        m_buffer.erase(m_buffer.begin(), m_buffer.begin() + drop_count);
        m_dropped_bytes += drop_count;
    }

    for (;;)
    {
        if (m_buffer.size() < 3) break;

        if (m_buffer[0] != static_cast<uint8_t>('$'))
        {
            m_buffer.erase(m_buffer.begin());
            ++m_dropped_bytes;
            continue;
        }

        if (m_buffer[1] != static_cast<uint8_t>('M'))
        {
            m_buffer.erase(m_buffer.begin());
            ++m_dropped_bytes;
            continue;
        }

        if (!isDirectionByte(m_buffer[2]))
        {
            m_buffer.erase(m_buffer.begin());
            ++m_dropped_bytes;
            continue;
        }

        if (m_buffer.size() < MSP_V1_FRAME_OVERHEAD_BYTES) break;

        const uint8_t payload_size = m_buffer[3];
        const uint8_t command = m_buffer[4];
        const size_t frame_size = payload_size + MSP_V1_FRAME_OVERHEAD_BYTES;
        if (m_buffer.size() < frame_size) break;

        uint8_t checksum = payload_size ^ command;
        for (size_t index = 0; index < payload_size; ++index)
        {
            checksum ^= m_buffer[5 + index];
        }

        if (checksum != m_buffer[5 + payload_size])
        {
            ++m_corrupt_frames;
            m_buffer.erase(m_buffer.begin());
            ++m_dropped_bytes;
            continue;
        }

        MspFrame frame;
        frame.command = command;
        frame.direction = static_cast<char>(m_buffer[2]);
        frame.error = frame.direction == '!';
        frame.payload.assign(m_buffer.begin() + 5,
                             m_buffer.begin() + 5 + payload_size);
        frames.push_back(frame);
        m_buffer.erase(m_buffer.begin(), m_buffer.begin() + frame_size);
    }

    return frames;
}

bool decodeMspApiVersion(const std::vector<uint8_t> &payload,
                         uint8_t &protocol_version,
                         uint8_t &api_major,
                         uint8_t &api_minor)
{
    if (payload.size() < 3) return false;
    protocol_version = payload[0];
    api_major = payload[1];
    api_minor = payload[2];
    return true;
}

bool decodeMspFcVariant(const std::vector<uint8_t> &payload,
                        std::string &variant)
{
    if (payload.size() < 4) return false;
    variant.assign(reinterpret_cast<const char *>(payload.data()), 4);
    return true;
}

bool decodeMspFcVersion(const std::vector<uint8_t> &payload,
                        uint8_t &fc_major,
                        uint8_t &fc_minor,
                        uint8_t &fc_patch)
{
    if (payload.size() < 3) return false;
    fc_major = payload[0];
    fc_minor = payload[1];
    fc_patch = payload[2];
    return true;
}

bool decodeMspStatus(const std::vector<uint8_t> &payload,
                     MspStatus &status)
{
    if (payload.size() < MSP_STATUS_MIN_PAYLOAD_BYTES) return false;

    status = MspStatus();
    status.cycle_time_us = readLe16(payload.data());
    status.i2c_errors = readLe16(payload.data() + 2);
    status.sensor_mask = readLe16(payload.data() + 4);
    status.flight_mode_flags = readLe32(payload.data() + 6);
    status.pid_profile = payload[10];

    size_t offset = MSP_STATUS_MIN_PAYLOAD_BYTES;
    if (payload.size() >= offset + 2)
    {
        status.system_load_percent = readLe16(payload.data() + offset);
        status.system_load_valid = true;
        offset += 2;
    }

    if (payload.size() >= offset + 2)
    {
        // Betaflight writes a legacy gyro-cycle field here in MSP_STATUS.
        // The adapter does not use it, but the offset must be consumed
        // before the extended flight-mode byte count.
        offset += 2;
    }

    if (payload.size() >= offset + 1)
    {
        const uint8_t extra_flag_bytes = payload[offset] & 0x0F;
        ++offset;
        if (payload.size() < offset + extra_flag_bytes) return true;
        offset += extra_flag_bytes;

        if (payload.size() >= offset + 1)
        {
            ++offset; // arming-disable flag count
            if (payload.size() >= offset + 4)
            {
                status.arming_disable_flags = readLe32(payload.data() + offset);
                status.arming_disable_valid = true;
            }
        }
    }

    return true;
}

bool isAllowedMspLinkCommand(const uint8_t command)
{
    switch (command)
    {
    case MSP_CMD_API_VERSION:
    case MSP_CMD_FC_VARIANT:
    case MSP_CMD_FC_VERSION:
    case MSP_CMD_STATUS:
    case MSP_CMD_SET_RAW_RC:
        return true;
    default:
        return false;
    }
}

} // namespace betaflight
} // namespace fcb
} // namespace de
