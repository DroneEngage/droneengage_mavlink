#ifndef UDP_PROXY_TOKEN_H

#define UDP_PROXY_TOKEN_H

#include <cstdint>
#include <string>
#include <vector>

namespace de {
namespace comm {
namespace udp_proxy_token {

/**
 * The relay's per-pair unit token (GL-0066 / TASK-16). The 9008 open reply
 * carries `tk` base64url-encoded; the unit then pins socket1 by sending
 * "DEU1" + the 16 raw token bytes as hello datagrams.
 */
constexpr int TOKEN_BYTES = 16;

/**
 * @brief Decodes a base64url token. Returns an empty vector on bad input.
 */
std::vector<uint8_t> decode_base64_url(const std::string &b64url);

/** @brief Builds the hello datagram: 'D','E','U','1' + the raw token. */
std::vector<char> build_hello(const std::vector<uint8_t> &token);

} // namespace udp_proxy_token
} // namespace comm
} // namespace de

#endif
