#ifndef GNSS_RTCM_FRAGMENTER_HPP_
#define GNSS_RTCM_FRAGMENTER_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace de {
namespace fcb {
namespace gnss {

constexpr size_t GPS_RTCM_DATA_MAX_PAYLOAD = 180;
constexpr size_t RTCM_FRAGMENTED_MAX_FRAME = 720;
constexpr uint8_t RTCM_FRAGMENT_FLAG = 0x01;
constexpr uint8_t RTCM_SEQUENCE_MASK = 0x1F;

struct SRtcmFragment {
  uint8_t flags = 0;
  uint8_t length = 0;
  std::array<uint8_t, GPS_RTCM_DATA_MAX_PAYLOAD> data{};
};

class CRtcmFragmenter {
public:
  std::vector<SRtcmFragment> fragmentsForFrame(
      const std::vector<uint8_t> &frame) {
    if (frame.size() <= RTCM_FRAGMENTED_MAX_FRAME) {
      return fragmentedFrame(frame);
    }
    return unfragmentedFrame(frame);
  }

  uint8_t sequence() const { return m_sequence; }

private:
  std::vector<SRtcmFragment> fragmentedFrame(
      const std::vector<uint8_t> &frame) {
    std::vector<SRtcmFragment> fragments;
    size_t offset = 0;
    uint8_t fragment_index = 0;
    while (offset < frame.size()) {
      const size_t chunk =
          std::min(GPS_RTCM_DATA_MAX_PAYLOAD, frame.size() - offset);
      SRtcmFragment fragment;
      fragment.flags = RTCM_FRAGMENT_FLAG | (fragment_index << 1) |
                       (m_sequence << 3);
      fragment.length = static_cast<uint8_t>(chunk);
      std::copy_n(frame.begin() + offset, chunk, fragment.data.begin());
      fragments.push_back(fragment);
      offset += chunk;
      ++fragment_index;
    }
    if (!frame.empty() && (frame.size() % GPS_RTCM_DATA_MAX_PAYLOAD) == 0) {
      SRtcmFragment end_fragment;
      end_fragment.flags = RTCM_FRAGMENT_FLAG |
                           ((fragment_index & 0x03) << 1) |
                           (m_sequence << 3);
      end_fragment.length = 0;
      fragments.push_back(end_fragment);
    }
    m_sequence = (m_sequence + 1) & RTCM_SEQUENCE_MASK;
    return fragments;
  }

  std::vector<SRtcmFragment> unfragmentedFrame(
      const std::vector<uint8_t> &frame) {
    std::vector<SRtcmFragment> fragments;
    size_t offset = 0;
    while (offset < frame.size()) {
      const size_t chunk =
          std::min(GPS_RTCM_DATA_MAX_PAYLOAD, frame.size() - offset);
      SRtcmFragment fragment;
      fragment.flags = 0;
      fragment.length = static_cast<uint8_t>(chunk);
      std::copy_n(frame.begin() + offset, chunk, fragment.data.begin());
      fragments.push_back(fragment);
      offset += chunk;
    }
    return fragments;
  }

private:
  uint8_t m_sequence = 0;
};

} // namespace gnss
} // namespace fcb
} // namespace de

#endif
