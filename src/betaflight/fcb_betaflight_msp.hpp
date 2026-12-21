#ifndef FCB_BETAFLIGHT_MSP_H_
#define FCB_BETAFLIGHT_MSP_H_

/**
 * @file fcb_betaflight_msp.hpp
 * @brief standard MSP v1 frames and the identity/status payloads the
 *  Betaflight adapter reads (MV-0072). The parser is transport-free:
 *  serial, TCP and tests feed bytes through the same state machine.
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace de
{
namespace fcb
{
namespace betaflight
{

constexpr uint8_t MSP_CMD_API_VERSION = 1;
constexpr uint8_t MSP_CMD_FC_VARIANT = 2;
constexpr uint8_t MSP_CMD_FC_VERSION = 3;
constexpr uint8_t MSP_CMD_STATUS = 101;
constexpr uint8_t MSP_CMD_SET_RAW_RC = 200;

constexpr size_t MSP_V1_MAX_PAYLOAD_BYTES = 255;
constexpr size_t MSP_V1_FRAME_OVERHEAD_BYTES = 6;
constexpr size_t MSP_V1_MAX_FRAME_BYTES =
    MSP_V1_MAX_PAYLOAD_BYTES + MSP_V1_FRAME_OVERHEAD_BYTES;
constexpr size_t MSP_V1_PARSER_BUFFER_BYTES = MSP_V1_MAX_FRAME_BYTES * 2;
constexpr size_t MSP_STATUS_MIN_PAYLOAD_BYTES = 11;
constexpr size_t MSP_RC_CHANNEL_COUNT_MAX = 18;

struct MspFrame
{
    uint8_t command = 0;
    char direction = '\0';
    bool error = false;
    std::vector<uint8_t> payload;
};

struct MspIdentity
{
    bool api_version_valid = false;
    uint8_t protocol_version = 0;
    uint8_t api_major = 0;
    uint8_t api_minor = 0;

    bool variant_valid = false;
    std::string variant;

    bool fc_version_valid = false;
    uint8_t fc_major = 0;
    uint8_t fc_minor = 0;
    uint8_t fc_patch = 0;
};

struct MspStatus
{
    uint16_t cycle_time_us = 0;
    uint16_t i2c_errors = 0;
    uint16_t sensor_mask = 0;
    uint32_t flight_mode_flags = 0;
    uint8_t pid_profile = 0;

    bool system_load_valid = false;
    uint16_t system_load_percent = 0;
    bool arming_disable_valid = false;
    uint32_t arming_disable_flags = 0;
};

std::vector<uint8_t> encodeMspV1Frame(
    const uint8_t command,
    const std::vector<uint8_t> &payload = {},
    const char direction = '<');

class CMspV1Parser
{
public:
    void reset();
    std::vector<MspFrame> feed(const uint8_t *data, const size_t length);

    size_t bufferedBytes() const { return m_buffer.size(); }
    uint64_t droppedBytes() const { return m_dropped_bytes; }
    uint64_t corruptFrames() const { return m_corrupt_frames; }

private:
    std::vector<uint8_t> m_buffer;
    uint64_t m_dropped_bytes = 0;
    uint64_t m_corrupt_frames = 0;
};

bool decodeMspApiVersion(const std::vector<uint8_t> &payload,
                         uint8_t &protocol_version,
                         uint8_t &api_major,
                         uint8_t &api_minor);
bool decodeMspFcVariant(const std::vector<uint8_t> &payload,
                        std::string &variant);
bool decodeMspFcVersion(const std::vector<uint8_t> &payload,
                        uint8_t &fc_major,
                        uint8_t &fc_minor,
                        uint8_t &fc_patch);
bool decodeMspStatus(const std::vector<uint8_t> &payload,
                     MspStatus &status);

bool isAllowedMspLinkCommand(const uint8_t command);

} // namespace betaflight
} // namespace fcb
} // namespace de

#endif // FCB_BETAFLIGHT_MSP_H_
