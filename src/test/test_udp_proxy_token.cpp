/**
 * TASK-16 / MV-0017: relay unit token (DEU1 hello) on the UDP proxy channel.
 *
 * Covers:
 *  - base64url decode of the 9008 reply's `tk` field -> 16 raw bytes
 *  - hello datagram layout: exactly 'D','E','U','1' + 16 token bytes
 *  - rejection of malformed input (bad chars, empty)
 */
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "../udp_proxy/udp_proxy_token.hpp"

#define CHECK(cond, msg) do { \
    if (!(cond)) { std::cerr << "FAIL: " << msg << " (" << #cond << ")" \
                             << " line:" << __LINE__ << std::endl; \
        return false; } } while (0)

static std::string b64url(const std::vector<uint8_t>& bytes)
{
    static const char* T =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    std::string out;
    for (size_t i = 0; i < bytes.size(); i += 3) {
        const unsigned a = bytes[i];
        const unsigned b = (i + 1 < bytes.size()) ? bytes[i + 1] : 0;
        const unsigned c = (i + 2 < bytes.size()) ? bytes[i + 2] : 0;
        out += T[a >> 2];
        out += T[((a & 3) << 4) | (b >> 4)];
        if (i + 1 < bytes.size()) out += T[((b & 15) << 2) | (c >> 6)];
        if (i + 2 < bytes.size()) out += T[c & 63];
    }
    return out;
}

static bool test_decode()
{
    namespace tk = de::comm::udp_proxy_token;
    // bytes chosen so the encoding exercises '-' and '_'
    const std::vector<uint8_t> tok = {
        0xfb, 0xff, 0x3e, 0x00, 0x10, 0xde, 0xad, 0xbe,
        0xef, 0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd };
    const std::string enc = b64url(tok);
    CHECK(enc.find_first_of("-_") != std::string::npos,
          "test token should exercise the base64url alphabet");
    CHECK(tk::decode_base64_url(enc) == tok, "base64url round-trip");
    CHECK(tk::decode_base64_url(enc + "=").size() == tk::TOKEN_BYTES,
          "padded form should also decode");
    CHECK(tk::decode_base64_url("!!!").empty(), "invalid chars must fail");
    CHECK(tk::decode_base64_url("").empty(), "empty must fail");
    return true;
}

static bool test_hello_layout()
{
    namespace tk = de::comm::udp_proxy_token;
    const std::vector<uint8_t> tok(16, 0x5a);
    const std::vector<char> hello = tk::build_hello(tok);
    CHECK(hello.size() == 4 + tk::TOKEN_BYTES,
          "hello must be exactly DEU1+16 bytes");
    CHECK(std::memcmp(hello.data(), "DEU1", 4) == 0, "hello magic");
    for (size_t i = 4; i < hello.size(); i++)
        CHECK((uint8_t)hello[i] == 0x5a, "hello token bytes");
    return true;
}

int main()
{
    int failed = 0;
    auto run = [&](const char* name, bool (*fn)()) {
        if (fn()) std::cout << "PASS " << name << std::endl;
        else { std::cout << "FAIL " << name << std::endl; failed++; }
    };

    run("decode_base64url", test_decode);
    run("hello_layout", test_hello_layout);

    std::cout << (failed ? "FAILED" : "ALL PASSED") << std::endl;
    return failed ? 1 : 0;
}
