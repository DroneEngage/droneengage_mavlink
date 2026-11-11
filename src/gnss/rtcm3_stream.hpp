#ifndef GNSS_RTCM3_STREAM_HPP_
#define GNSS_RTCM3_STREAM_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace de {
namespace fcb {
namespace gnss {

constexpr uint8_t RTCM3_PREAMBLE = 0xD3;
constexpr size_t RTCM3_HEADER_LENGTH = 3;
constexpr size_t RTCM3_CRC_LENGTH = 3;
constexpr size_t RTCM3_MAX_PAYLOAD_LENGTH = 1023;
constexpr size_t RTCM3_MAX_FRAME_LENGTH =
    RTCM3_HEADER_LENGTH + RTCM3_MAX_PAYLOAD_LENGTH + RTCM3_CRC_LENGTH;
constexpr uint32_t RTCM3_CRC24Q_POLY = 0x1864CFB;

inline uint32_t rtcm3Crc24Q(const uint8_t *data, const size_t length) {
  uint32_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint32_t>(data[i]) << 16;
    for (int bit = 0; bit < 8; ++bit) {
      crc <<= 1;
      if ((crc & 0x1000000) != 0) crc ^= RTCM3_CRC24Q_POLY;
    }
  }
  return crc & 0xFFFFFF;
}

class CRtcm3StreamParser {
public:
  void append(const uint8_t *data, const size_t length,
              std::vector<std::vector<uint8_t>> &frames) {
    for (size_t i = 0; i < length; ++i) {
      const uint8_t byte = data[i];
      switch (m_state) {
      case State::SEARCH:
        if (byte == RTCM3_PREAMBLE) {
          m_candidate.clear();
          m_candidate.push_back(byte);
          m_state = State::HEADER;
        } else {
          ++m_dropped_bytes;
        }
        break;

      case State::HEADER:
        m_candidate.push_back(byte);
        if (m_candidate.size() == RTCM3_HEADER_LENGTH) {
          const size_t payload_length =
              ((m_candidate[1] & 0x03) << 8) | m_candidate[2];
          m_frame_length =
              RTCM3_HEADER_LENGTH + payload_length + RTCM3_CRC_LENGTH;
          m_state = State::BODY;
        }
        break;

      case State::BODY:
        m_candidate.push_back(byte);
        if (m_candidate.size() == m_frame_length) {
          const size_t crc_offset = m_frame_length - RTCM3_CRC_LENGTH;
          const uint32_t expected_crc =
              (static_cast<uint32_t>(m_candidate[crc_offset]) << 16) |
              (static_cast<uint32_t>(m_candidate[crc_offset + 1]) << 8) |
              static_cast<uint32_t>(m_candidate[crc_offset + 2]);
          if (rtcm3Crc24Q(m_candidate.data(), crc_offset) == expected_crc) {
            frames.push_back(m_candidate);
            ++m_frames_out;
          } else {
            m_dropped_bytes += m_frame_length;
          }
          m_candidate.clear();
          m_state = State::SEARCH;
        }
        break;
      }
    }
  }

  uint64_t droppedBytes() const { return m_dropped_bytes; }
  uint64_t framesOut() const { return m_frames_out; }

  void reset() {
    m_state = State::SEARCH;
    m_candidate.clear();
    m_frame_length = 0;
    m_dropped_bytes = 0;
    m_frames_out = 0;
  }

private:
  enum class State { SEARCH, HEADER, BODY };

  State m_state = State::SEARCH;
  std::vector<uint8_t> m_candidate;
  size_t m_frame_length = 0;
  uint64_t m_dropped_bytes = 0;
  uint64_t m_frames_out = 0;
};

} // namespace gnss
} // namespace fcb
} // namespace de

#endif
