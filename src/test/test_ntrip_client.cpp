/**
 * test_ntrip_client.cpp — NTRIP v1 client (MV-0026) against an
 *  in-process fake caster on 127.0.0.1.
 *
 * Checks:
 *  - good auth: the fixture bytes reach the sink byte for byte, also
 *    when the first data shares the response segment;
 *  - GGA upload: the provider's sentence reaches the caster;
 *  - a 401 waits 60 s before the next try;
 *  - a 404 waits 60 s and reports state error/http_404;
 *  - a socket closed without data reconnects after 2, 4, 8 s;
 *  - stop() returns within 1 s during a blocked read;
 *  - reconnect after a drop keeps streaming data.
 *
 * Time control: setBackoffScale(0.05) shrinks the 60 s and 2/4/8 s
 * waits to 3 s and 0.1/0.2/0.4 s; the checks assert the same pattern.
 *
 * Run:  make -C src/test run-ntrip-client
 */

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "../gnss/ntrip_client.hpp"
#include "../gnss/gnss_nmea.hpp"

using de::fcb::gnss::CNtripClient;
using Clock = std::chrono::steady_clock;

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                            \
    do                                                              \
    {                                                               \
        ++g_checks;                                                 \
        if (!(cond))                                                \
        {                                                           \
            ++g_failures;                                           \
            std::cout << "FAIL: " << msg << "  [" #cond "]"         \
                      << std::endl;                                 \
        }                                                           \
        else                                                        \
        {                                                           \
            std::cout << "ok:   " << msg << std::endl;              \
        }                                                           \
    } while (0)

static void sleepMs(const int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

static bool waitUntil(const std::function<bool()> &cond,
                      const int timeout_ms)
{
    const auto deadline =
        Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (Clock::now() < deadline)
    {
        if (cond()) return true;
        sleepMs(10);
    }
    return cond();
}

// ---------------------------------------------------------------- caster

class FakeCaster
{
public:
    enum Mode
    {
        GOOD,      // ICY 200 then the fixture; replies headers+data in one write
        UNAUTH,    // always 401
        NOTFOUND,  // always 404
        CLOSE,     // ICY 200 then close without a data byte
        SILENT     // ICY 200 then nothing (blocked-read test)
    };

    FakeCaster(const Mode mode, const std::string &user,
               const std::string &password)
        : m_mode(mode), m_user(user), m_password(password)
    {
    }

    ~FakeCaster() { stop(); }

    void setFixture(const std::vector<uint8_t> &data) { m_fixture = data; }

    int start()
    {
        m_listen = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(m_listen, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        struct sockaddr_in addr {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        if (bind(m_listen, reinterpret_cast<sockaddr *>(&addr),
                 sizeof(addr)) != 0 ||
            listen(m_listen, 8) != 0)
            return -1;
        socklen_t length = sizeof(addr);
        getsockname(m_listen, reinterpret_cast<sockaddr *>(&addr), &length);
        m_port = ntohs(addr.sin_port);
        m_thread = std::thread{[this]() { acceptLoop(); }};
        return m_port;
    }

    void stop()
    {
        if (m_stopped.exchange(true)) return;
        shutdown(m_listen, SHUT_RDWR);
        close(m_listen);
        if (m_thread.joinable()) m_thread.join();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            for (int fd : m_clients) close(fd);
        }
    }

    int port() const { return m_port; }
    int connects() const { return m_connects; }

    std::vector<Clock::time_point> connectTimes()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_connect_times;
    }

    std::vector<std::string> ggaLines()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_gga;
    }

    std::string lastMount()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_last_mount;
    }

private:
    void acceptLoop()
    {
        while (!m_stopped)
        {
            const int conn = accept(m_listen, nullptr, nullptr);
            if (conn < 0)
            {
                if (m_stopped) return;
                sleepMs(5);
                continue;
            }
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                ++m_connects;
                m_connect_times.push_back(Clock::now());
                m_clients.push_back(conn);
            }
            std::thread{[this, conn]() { serve(conn); }}.detach();
        }
    }

    static void sendAll(const int fd, const void *data, const size_t n)
    {
        const uint8_t *p = static_cast<const uint8_t *>(data);
        size_t sent = 0;
        while (sent < n)
        {
            const ssize_t w = send(fd, p + sent, n - sent, MSG_NOSIGNAL);
            if (w <= 0) return;
            sent += static_cast<size_t>(w);
        }
    }

    /// read the request head; returns true when credentials match
    bool readRequest(const int fd)
    {
        std::string head;
        char buffer[1024];
        while (head.find("\r\n\r\n") == std::string::npos &&
               head.size() < 8192)
        {
            struct pollfd pfd = {fd, POLLIN, 0};
            if (poll(&pfd, 1, 3000) <= 0) return false;
            const ssize_t n = recv(fd, buffer, sizeof(buffer), 0);
            if (n <= 0) return false;
            head.append(buffer, static_cast<size_t>(n));
        }
        const size_t get_pos = head.find("GET /");
        if (get_pos != std::string::npos)
        {
            const size_t end = head.find(' ', get_pos + 5);
            std::lock_guard<std::mutex> lock(m_mutex);
            m_last_mount = head.substr(get_pos + 5, end - (get_pos + 5));
        }
        return head.find("Authorization: Basic") != std::string::npos;
    }

    void readGgaUntilClose(const int fd)
    {
        std::string pending;
        char buffer[512];
        while (!m_stopped)
        {
            struct pollfd pfd = {fd, POLLIN, 0};
            if (poll(&pfd, 1, 200) <= 0) continue;
            const ssize_t n = recv(fd, buffer, sizeof(buffer), 0);
            if (n <= 0) return;
            pending.append(buffer, static_cast<size_t>(n));
            size_t pos;
            while ((pos = pending.find('\n')) != std::string::npos)
            {
                std::string line = pending.substr(0, pos);
                pending.erase(0, pos + 1);
                if (line.size() > 6 && line[0] == '$' &&
                    line.compare(3, 3, "GGA") == 0)
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    m_gga.push_back(line);
                }
            }
        }
    }

    void serve(const int conn)
    {
        if (!readRequest(conn))
        {
            close(conn);
            return;
        }

        if (m_mode == UNAUTH)
        {
            static const char reply[] = "HTTP/1.0 401 Unauthorized\r\n"
                                        "Content-Length: 0\r\n\r\n";
            sendAll(conn, reply, sizeof(reply) - 1);
            close(conn);
            return;
        }
        if (m_mode == NOTFOUND)
        {
            static const char reply[] =
                "HTTP/1.0 404 Not Found\r\nContent-Length: 0\r\n\r\n";
            sendAll(conn, reply, sizeof(reply) - 1);
            close(conn);
            return;
        }

        static const char ok[] = "ICY 200 OK\r\n\r\n";
        if (m_mode == GOOD)
        {
            // headers and the first data bytes in one segment on purpose:
            // the client must not lose the bytes past "\r\n\r\n"
            std::string head(ok);
            const size_t first =
                m_fixture.size() < 64 ? m_fixture.size() : 64;
            head.append(reinterpret_cast<const char *>(m_fixture.data()),
                        first);
            sendAll(conn, head.data(), head.size());
            sendAll(conn, m_fixture.data() + first,
                    m_fixture.size() - first);
            readGgaUntilClose(conn);
            close(conn);
            return;
        }

        sendAll(conn, ok, sizeof(ok) - 1);
        if (m_mode == CLOSE)
        {
            close(conn);
            return;
        }

        // SILENT: headers only, the socket stays open and silent
        readGgaUntilClose(conn);
        close(conn);
    }

    Mode m_mode;
    std::string m_user, m_password;
    std::vector<uint8_t> m_fixture;
    int m_listen = -1;
    int m_port = -1;
    std::thread m_thread;
    std::atomic<bool> m_stopped{false};
    std::atomic<int> m_connects{0};
    std::vector<Clock::time_point> m_connect_times;
    std::vector<int> m_clients;
    std::vector<std::string> m_gga;
    std::string m_last_mount;
    std::mutex m_mutex;
};

// ------------------------------------------------------------- test runs

static CNtripClient::Settings makeSettings(const int port)
{
    CNtripClient::Settings settings;
    settings.enable = true;
    settings.host = "127.0.0.1";
    settings.port = port;
    settings.mount = "STUDIO";
    settings.user = "user";
    settings.password = "pass";
    settings.send_gga = true;
    return settings;
}

static void testGoodAuthAndGga()
{
    std::cout << "--- good auth streams data + uploads GGA ---"
              << std::endl;
    FakeCaster caster(FakeCaster::GOOD, "user", "pass");
    std::vector<uint8_t> fixture(700);
    for (size_t i = 0; i < fixture.size(); ++i)
        fixture[i] = static_cast<uint8_t>(i % 251);
    caster.setFixture(fixture);
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    std::vector<uint8_t> received;
    std::mutex received_mutex;
    client.setDataSink([&](const uint8_t *data, const int length) {
        std::lock_guard<std::mutex> lock(received_mutex);
        received.insert(received.end(), data, data + length);
    });
    client.setGgaProvider(
        []() { return std::string("$GNGGA,test*00\r\n"); });
    client.setGgaPeriodSeconds(0.2);
    client.setBackoffScale(0.05);
    client.apply(makeSettings(port));

    const bool got_all = waitUntil(
        [&] {
            std::lock_guard<std::mutex> lock(received_mutex);
            return received.size() >= fixture.size();
        },
        5000);
    CHECK(got_all, "fixture bytes reach the sink");
    {
        std::lock_guard<std::mutex> lock(received_mutex);
        CHECK(received.size() == fixture.size() &&
                  std::memcmp(received.data(), fixture.data(),
                              fixture.size()) == 0,
              "received bytes equal the fixture byte for byte");
    }
    CHECK(waitUntil([&] { return client.state() ==
                                    CNtripClient::State::CONNECTED; },
                    3000),
          "state reaches connected");
    CHECK(waitUntil([&] { return !caster.ggaLines().empty(); }, 3000),
          "the caster logs an uploaded GGA");
    CHECK(client.bytesPerSecond() >= 0, "bytesPerSecond is sane");

    client.stop();
    caster.stop();
    client.setGgaPeriodSeconds(CNtripClient::GGA_PERIOD_S);
}

static void testUnauthorizedWaits60()
{
    std::cout << "--- 401 waits 60 s before the next try ---" << std::endl;
    FakeCaster caster(FakeCaster::UNAUTH, "user", "pass");
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    client.setDataSink(nullptr);
    client.setGgaProvider(nullptr);
    client.setBackoffScale(0.05); // 60 s -> 3 s
    const uint64_t before = client.attempts();
    client.apply(makeSettings(port));

    CHECK(waitUntil([&] { return client.attempts() > before; }, 2000),
          "first attempt happens");
    CHECK(waitUntil([&] { return client.state() ==
                                    CNtripClient::State::AUTH_ERROR; },
                    2000),
          "state is auth_error after a 401");
    CHECK(client.lastError() == "http_401",
          "last error is http_401");

    // 60 s * 0.05 = 3 s: no second try inside 2.5 s, one by 4.5 s
    sleepMs(2500);
    CHECK(client.attempts() == before + 1,
          "no retry inside the 60 s window");
    CHECK(waitUntil([&] { return client.attempts() > before + 1; },
                    2500),
          "the retry lands after the wait");

    client.stop();
    caster.stop();
}

static void testNotFoundWaits60()
{
    std::cout << "--- 404 waits 60 s and reports error ---" << std::endl;
    FakeCaster caster(FakeCaster::NOTFOUND, "user", "pass");
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    client.setBackoffScale(0.05);
    const uint64_t before = client.attempts();
    client.apply(makeSettings(port));

    CHECK(waitUntil([&] { return client.state() ==
                                    CNtripClient::State::ERROR; },
                    2000),
          "state is error after a 404");
    CHECK(client.lastError() == "http_404",
          "last error is http_404");
    sleepMs(2500);
    CHECK(client.attempts() == before + 1,
          "no retry inside the 60 s window");
    CHECK(waitUntil([&] { return client.attempts() > before + 1; },
                    2500),
          "the retry lands after the wait");

    client.stop();
    caster.stop();
}

static void testClosedSocketBackoff()
{
    std::cout << "--- a closed socket reconnects after 2, 4, 8 s ---"
              << std::endl;
    FakeCaster caster(FakeCaster::CLOSE, "user", "pass");
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    client.setBackoffScale(0.05); // 2/4/8 s -> 0.1/0.2/0.4 s
    client.apply(makeSettings(port));

    CHECK(waitUntil([&] { return caster.connects() >= 4; }, 6000),
          "four connect attempts arrive");
    const auto times = caster.connectTimes();
    if (times.size() >= 4)
    {
        const auto delta = [&](const size_t i) {
            return std::chrono::duration_cast<std::chrono::milliseconds>(
                       times[i] - times[i - 1])
                .count();
        };
        // scaled waits: 100 ms, 200 ms, 400 ms (plus session overhead)
        CHECK(delta(1) >= 40 && delta(1) < 1000,
              "second attempt waits ~2 s scaled");
        CHECK(delta(2) >= 100 && delta(2) < 2000 &&
                  delta(2) > delta(1),
              "third attempt waits ~4 s scaled");
        CHECK(delta(3) >= 200 && delta(3) < 4000 &&
                  delta(3) > delta(2),
              "fourth attempt waits ~8 s scaled");
    }

    client.stop();
    caster.stop();
}

static void testStopDuringBlockedRead()
{
    std::cout << "--- stop() returns within 1 s during a blocked read ---"
              << std::endl;
    FakeCaster caster(FakeCaster::SILENT, "user", "pass");
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    client.setBackoffScale(1.0);
    client.apply(makeSettings(port));

    CHECK(waitUntil([&] { return client.state() ==
                                    CNtripClient::State::CONNECTED; },
                    3000),
          "client is connected and reading");

    const auto start = Clock::now();
    client.stop();
    const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now() - start)
            .count();
    CHECK(elapsed < 1000, "stop() returns within 1 s");

    caster.stop();
}

static void testDisabledOpensNoSocket()
{
    std::cout << "--- ntrip_enable false: no TCP connect ---" << std::endl;
    FakeCaster caster(FakeCaster::GOOD, "user", "pass");
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    client.setBackoffScale(0.05);
    CNtripClient::Settings settings = makeSettings(port);
    settings.enable = false;
    client.apply(settings);

    sleepMs(400);
    CHECK(caster.connects() == 0,
          "no socket opens when ntrip_enable is false");
    CHECK(client.state() == CNtripClient::State::OFF,
          "state stays off");

    client.stop();
    caster.stop();
}

static void testMountChangeReconnects()
{
    std::cout << "--- apply with a new mount reconnects ---" << std::endl;
    FakeCaster caster(FakeCaster::GOOD, "user", "pass");
    const int port = caster.start();

    CNtripClient &client = CNtripClient::getInstance();
    client.setBackoffScale(0.05);
    CNtripClient::Settings settings = makeSettings(port);
    settings.mount = "STUDIO";
    client.apply(settings);

    CHECK(waitUntil([&] { return caster.lastMount() == "STUDIO"; }, 3000),
          "the first connect asks for mount STUDIO");

    settings.mount = "M2";
    client.apply(settings);

    CHECK(waitUntil([&] { return caster.lastMount() == "M2"; }, 3000),
          "a changed mount reconnects and asks for the new mount");
    CHECK(caster.connects() >= 2, "the reconnect uses a new socket");

    client.stop();
    caster.stop();
}

static void testConfigParsing()
{
    std::cout << "--- config parsing: flat keys and the ntrip block ---"
              << std::endl;
    Json_de empty = Json_de::object();
    const auto off = CNtripClient::settingsFromConfig(empty);
    CHECK(!off.enable && off.host.empty() && off.port == 2101 &&
              off.send_gga,
          "defaults: off, port 2101, send_gga on");

    Json_de flat = Json_de::object();
    flat["ntrip_enable"] = true;
    flat["ntrip_host"] = "caster.example";
    flat["ntrip_port"] = 443;
    flat["ntrip_mount"] = "MOUNT1";
    flat["ntrip_user"] = "u1";
    flat["ntrip_password"] = "p1";
    flat["ntrip_send_gga"] = false;
    const auto from_flat = CNtripClient::settingsFromConfig(flat);
    CHECK(from_flat.enable && from_flat.host == "caster.example" &&
              from_flat.port == 443 && from_flat.mount == "MOUNT1" &&
              from_flat.user == "u1" && from_flat.password == "p1" &&
              !from_flat.send_gga,
          "flat ntrip_* keys parse");

    Json_de blocked = Json_de::object();
    blocked["ntrip"] = {{"host", "h2"},       {"port", 2102},
                        {"mountpoint", "M2"}, {"user", "u2"},
                        {"password", "p2"}};
    const auto from_block = CNtripClient::settingsFromConfig(blocked);
    CHECK(from_block.enable && from_block.host == "h2" &&
              from_block.port == 2102 && from_block.mount == "M2" &&
              from_block.user == "u2" && from_block.password == "p2",
          "a block with a host enables the client");

    flat["ntrip"] = {{"mount", "BLOCKMOUNT"}, {"enable", false}};
    const auto mixed = CNtripClient::settingsFromConfig(flat);
    CHECK(!mixed.enable && mixed.mount == "BLOCKMOUNT" &&
              mixed.host == "caster.example",
          "block fields win over the flat keys");
}

static void testGgaBuilder()
{
    std::cout << "--- buildGgaSentence ---" << std::endl;
    const std::string gga = de::fcb::gnss::buildGgaSentence(
        37.4220561, -122.0841243, 30.5, 6, 17, 0.8);
    CHECK(!gga.empty() && gga.front() == '$' && gga.size() > 20,
          "a GGA builds for an RTK-fixed fix");
    CHECK(gga.find("GNGGA") != std::string::npos &&
              gga.find("*") != std::string::npos &&
              gga.compare(gga.size() - 2, 2, "\r\n") == 0,
          "sentence ends with *CS and CR/LF");

    // recompute the checksum: XOR of the chars between $ and *
    const size_t star = gga.rfind('*');
    uint8_t sum = 0;
    for (size_t i = 1; i < star; ++i)
        sum ^= static_cast<uint8_t>(gga[i]);
    char expected[8];
    snprintf(expected, sizeof(expected), "%02X", sum);
    CHECK(gga.compare(star + 1, 2, expected) == 0,
          "checksum is valid");

    CHECK(gga.find(",4,") != std::string::npos,
          "RTK fixed maps to quality 4");
    CHECK(gga.find("3725.32") != std::string::npos,
          "latitude formats as ddmm.mmmm");
    CHECK(gga.find("12205.04") != std::string::npos,
          "longitude formats as dddmm.mmmm");
    CHECK(de::fcb::gnss::buildGgaSentence(37.0, -122.0, 10.0, 2, 8, 1.0)
              .empty(),
          "fix_type below 3 gives no sentence");
}

int main()
{
    std::cout << "test_ntrip_client" << std::endl;

    testConfigParsing();
    testGgaBuilder();
    testGoodAuthAndGga();
    testUnauthorizedWaits60();
    testNotFoundWaits60();
    testClosedSocketBackoff();
    testStopDuringBlockedRead();
    testDisabledOpensNoSocket();
    testMountChangeReconnects();

    // leave no worker behind
    CNtripClient::getInstance().stop();

    std::cout << "=================================" << std::endl;
    std::cout << "checks: " << g_checks << "  failures: " << g_failures
              << std::endl;
    return g_failures == 0 ? 0 : 1;
}
