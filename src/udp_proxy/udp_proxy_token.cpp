#include <cstring>

#include "udp_proxy_token.hpp"


std::vector<uint8_t> de::comm::udp_proxy_token::decode_base64_url(
    const std::string &b64url)
{
    int v = 0, bits = -8;
    std::vector<uint8_t> out;
    out.reserve((b64url.size() * 6) / 8 + 1);
    for (const unsigned char c : b64url)
    {
        int d;
        if (c >= 'A' && c <= 'Z') d = c - 'A';
        else if (c >= 'a' && c <= 'z') d = c - 'a' + 26;
        else if (c >= '0' && c <= '9') d = c - '0' + 52;
        else if (c == '-') d = 62;
        else if (c == '_') d = 63;
        else if (c == '=') break;
        else return {};
        v = (v << 6) | d;
        bits += 6;
        if (bits >= 0)
        {
            out.push_back((uint8_t)((v >> bits) & 0xFF));
            bits -= 8;
        }
    }
    return out;
}

std::vector<char> de::comm::udp_proxy_token::build_hello(
    const std::vector<uint8_t> &token)
{
    std::vector<char> hello(4 + token.size());
    hello[0] = 'D'; hello[1] = 'E'; hello[2] = 'U'; hello[3] = '1';
    std::memcpy(hello.data() + 4, token.data(), token.size());
    return hello;
}
