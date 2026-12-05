#ifndef GNSS_RTCM_INJECTOR_HPP_
#define GNSS_RTCM_INJECTOR_HPP_

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include <mavlink_command.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;
#include "../de_common/de_databus/de_module.hpp"
#include "../de_common/de_databus/messages.hpp"

#include "ntrip_client.hpp"
#include "rtcm3_stream.hpp"
#include "rtcm_fragmenter.hpp"

namespace de {
namespace fcb {
namespace gnss {

constexpr uint8_t GPS_RTCM_DATA_SYSID = 255;
constexpr uint8_t GPS_RTCM_DATA_COMPID = 190;
constexpr std::chrono::milliseconds RTCM_STATUS_PERIOD{1000};
constexpr std::chrono::milliseconds RTCM_ACTIVITY_TIMEOUT{2000};

class CRtcmInjector {
public:
  static CRtcmInjector &getInstance() {
    static CRtcmInjector instance;
    return instance;
  }

  CRtcmInjector(const CRtcmInjector &) = delete;
  void operator=(const CRtcmInjector &) = delete;

private:
  CRtcmInjector() = default;

public:
  void onBusData(const uint8_t *data, const int length) {
    if ((data == nullptr) || (length <= 0)) return;

    m_bytes_in += static_cast<uint64_t>(length);
    m_last_activity = std::chrono::steady_clock::now();
    m_ever_active = true;

    std::vector<std::vector<uint8_t>> frames;
    m_parser.append(data, static_cast<size_t>(length), frames);

    const bool fc_connected =
        mavlinksdk::CVehicle::getInstance().isFCBConnected();
    for (const std::vector<uint8_t> &frame : frames) {
      if (!fc_connected) {
        m_fc_dropped_bytes += frame.size();
        continue;
      }

      const std::vector<SRtcmFragment> fragments =
          m_fragmenter.fragmentsForFrame(frame);
      for (const SRtcmFragment &fragment : fragments) {
        mavlink_message_t mavlink_message;
        mavlink_msg_gps_rtcm_data_pack(
            GPS_RTCM_DATA_SYSID, GPS_RTCM_DATA_COMPID, &mavlink_message,
            fragment.flags, fragment.length, fragment.data.data());
        mavlinksdk::CMavlinkCommand::getInstance().sendNative(
            mavlink_message);
        ++m_blocks_out;
      }

      ++m_frames_out;
      m_bytes_out += frame.size();
    }

    sendStatus(false);
  }

  uint64_t bytesIn() const { return m_bytes_in; }
  uint64_t framesOut() const { return m_frames_out; }
  uint64_t blocksOut() const { return m_blocks_out; }
  uint64_t drops() const {
    return m_parser.droppedBytes() + m_fc_dropped_bytes;
  }

private:
  std::string injectState() const {
    if (!m_ever_active) return "idle";
    if (std::chrono::steady_clock::now() - m_last_activity >
        RTCM_ACTIVITY_TIMEOUT)
      return "timeout";
    if (!mavlinksdk::CVehicle::getInstance().isFCBConnected()) return "error";
    return "active";
  }

  void sendStatus(const bool force) {
    const auto now = std::chrono::steady_clock::now();
    const std::string state = injectState();
    const bool state_changed = (state != m_last_state);
    m_last_state = state;

    if (!force && m_status_sent && !state_changed &&
        (now - m_last_status_send < RTCM_STATUS_PERIOD))
      return;

    Json_de message = Json_de::object();
    message["src"] = m_ever_active ? "bus" : "none";
    message["inj"] = state;
    message["rtcm_in"] = m_bytes_in;
    message["rtcm_frames"] = m_frames_out;
    message["rtcm_blocks"] = m_blocks_out;
    message["rtcm_drops"] = drops();
    if (m_status_sent) {
      const auto elapsed_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              now - m_last_status_send)
              .count();
      if (elapsed_ms > 0) {
        message["rtcm_bps"] = static_cast<int>(
            (m_bytes_out - m_last_status_bytes_out) * 1000 / elapsed_ms);
      }
    }
    if (state == "error") message["err"] = "fc_link_down";

    // MV-0026: the NTRIP chain rides the same 6549 status
    CNtripClient &ntrip_client = CNtripClient::getInstance();
    const CNtripClient::State ntrip_state = ntrip_client.state();
    message["ntrip"] = CNtripClient::stateName(ntrip_state);
    const std::string ntrip_error = ntrip_client.lastError();
    if (!ntrip_error.empty()) message["ntrip_err"] = ntrip_error;
    if (ntrip_state != CNtripClient::State::OFF)
      message["ntrip_bps"] = ntrip_client.bytesPerSecond();

    de::comm::CModule::getInstance().sendJMSG(
        "", message, TYPE_AndruavMessage_GNSS_INJECT_STATUS, false);

    m_last_status_bytes_out = m_bytes_out;
    m_last_status_send = now;
    m_status_sent = true;

    std::cout << _INFO_CONSOLE_BOLD_TEXT << "GNSS RTCM: "
              << _INFO_CONSOLE_TEXT << "in=" << m_bytes_in
              << " frames=" << m_frames_out << " blocks=" << m_blocks_out
              << " drops=" << drops() << " state=" << state
              << " ntrip=" << CNtripClient::stateName(ntrip_state)
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

private:
  CRtcm3StreamParser m_parser;
  CRtcmFragmenter m_fragmenter;
  uint64_t m_bytes_in = 0;
  uint64_t m_frames_out = 0;
  uint64_t m_blocks_out = 0;
  uint64_t m_fc_dropped_bytes = 0;
  uint64_t m_bytes_out = 0;
  uint64_t m_last_status_bytes_out = 0;
  std::chrono::steady_clock::time_point m_last_activity{};
  std::chrono::steady_clock::time_point m_last_status_send{};
  std::string m_last_state = "idle";
  bool m_ever_active = false;
  bool m_status_sent = false;
};

} // namespace gnss
} // namespace fcb
} // namespace de

#endif
