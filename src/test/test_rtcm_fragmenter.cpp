/**
 * @file test_rtcm_fragmenter.cpp
 * @brief tests for the RTCM3 stream parser and the GPS_RTCM_DATA fragmenter
 * (gnss/rtcm3_stream.hpp, gnss/rtcm_fragmenter.hpp, MV-0025).
 *
 * The reassembly check is a copy of AP_GPS::handle_gps_rtcm_fragment
 * (ardupilot libraries/AP_GPS/AP_GPS.cpp): a fragmented block is complete
 * when all fragments before the first short one are present, or when all
 * four 180-byte fragments are present.
 */
#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <vector>

#include "../gnss/rtcm3_stream.hpp"
#include "../gnss/rtcm_fragmenter.hpp"

using namespace de::fcb::gnss;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static const uint8_t RTCM3_PREAMBLE_BYTE = 0xD3;
static const size_t RTCM3_OVERHEAD = 6; // 3 header + 3 crc
static const size_t FRAGMENT_PAYLOAD = 180;
static const uint8_t FRAGMENT_FLAG = 0x01;


static std::vector<uint8_t> makeRtcmFrame(const size_t total_size,
                                          const uint32_t seed)
{
    const size_t payload_length = total_size - RTCM3_OVERHEAD;
    std::vector<uint8_t> frame;
    frame.reserve(total_size);
    frame.push_back(RTCM3_PREAMBLE_BYTE);
    frame.push_back(static_cast<uint8_t>((payload_length >> 8) & 0x03));
    frame.push_back(static_cast<uint8_t>(payload_length & 0xFF));
    for (size_t i = 0; i < payload_length; ++i)
    {
        frame.push_back(static_cast<uint8_t>((seed * 31u + i * 7u + (i / 13u) * 11u) & 0xFF));
    }
    const uint32_t crc = rtcm3Crc24Q(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>((crc >> 16) & 0xFF));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
    frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    return frame;
}


// Copy of AP_GPS::handle_gps_rtcm_fragment reassembly state.
struct SArduPilotReassembler
{
    std::vector<uint8_t> output;
    std::array<uint8_t, 720> buffer{};
    uint8_t fragments_received = 0;
    uint8_t fragment_count = 0;
    uint16_t total_length = 0;
    uint8_t sequence = 0;
    bool have_sequence = false;

    void inject(const uint8_t *data, const uint16_t length)
    {
        output.insert(output.end(), data, data + length);
    }

    void handleFragment(const uint8_t flags, const uint8_t *data,
                        const uint8_t length)
    {
        if ((flags & FRAGMENT_FLAG) == 0)
        {
            inject(data, length);
            return;
        }

        const uint8_t fragment_index = (flags >> 1) & 0x03;
        const uint8_t fragment_sequence = (flags >> 3) & 0x1F;

        if (fragments_received != 0)
        {
            const bool sequence_changed =
                have_sequence && (fragment_sequence != sequence);
            const bool seen_this_fragment =
                (fragments_received & (1U << fragment_index)) != 0;
            const bool duplicate =
                !sequence_changed && seen_this_fragment &&
                std::equal(data, data + length,
                           buffer.data() + FRAGMENT_PAYLOAD * fragment_index);
            if (duplicate) return;

            if (sequence_changed || seen_this_fragment)
            {
                fragment_count = 0;
                fragments_received = 0;
            }
        }

        have_sequence = true;
        sequence = fragment_sequence;
        fragments_received |= (1U << fragment_index);
        std::copy(data, data + length,
                  buffer.data() + FRAGMENT_PAYLOAD * fragment_index);

        if (length < FRAGMENT_PAYLOAD)
        {
            fragment_count = fragment_index + 1;
            total_length = FRAGMENT_PAYLOAD * fragment_index + length;
        }
        else if (fragments_received == 0x0F)
        {
            fragment_count = 4;
            total_length = 720;
        }

        if ((fragment_count != 0) &&
            (fragments_received == ((1U << fragment_count) - 1)))
        {
            inject(buffer.data(), total_length);
            fragment_count = 0;
            fragments_received = 0;
        }
    }
};


static bool feedFrame(const std::vector<uint8_t> &frame,
                      std::vector<SRtcmFragment> &fragments)
{
    CRtcm3StreamParser parser;
    std::vector<std::vector<uint8_t>> frames;
    parser.append(frame.data(), frame.size(), frames);
    ASSERT_EQ(frames.size(), static_cast<size_t>(1));
    ASSERT_TRUE(frames[0] == frame);

    CRtcmFragmenter fragmenter;
    fragments = fragmenter.fragmentsForFrame(frames[0]);
    return true;
}


static bool test_crc24qVector()
{
    std::cout << "Testing: CRC24Q check value..." << std::endl;

    const char check[] = "123456789";
    ASSERT_EQ(rtcm3Crc24Q(reinterpret_cast<const uint8_t *>(check), 9),
              0xCDE703u);

    std::cout << "passed" << std::endl;
    return true;
}


static bool test_frameSizes()
{
    std::cout << "Testing: frame sizes 20, 179, 180, 181, 360, 720, 1000..."
              << std::endl;

    const size_t sizes[] = {20, 179, 180, 181, 360, 720, 1000};
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i)
    {
        const std::vector<uint8_t> frame = makeRtcmFrame(sizes[i], 7 + i);
        std::vector<SRtcmFragment> fragments;
        ASSERT_TRUE(feedFrame(frame, fragments));

        SArduPilotReassembler reassembler;
        for (const SRtcmFragment &fragment : fragments)
        {
            reassembler.handleFragment(fragment.flags, fragment.data.data(),
                                       fragment.length);
        }
        ASSERT_TRUE(reassembler.output == frame);
    }

    std::cout << "passed" << std::endl;
    return true;
}


static bool testZeroLengthEndFragment()
{
    std::cout << "Testing: zero-length end fragment for 180, 360, 720..."
              << std::endl;

    const size_t sizes[] = {180, 360, 720};
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i)
    {
        const std::vector<uint8_t> frame = makeRtcmFrame(sizes[i], 21 + i);
        std::vector<SRtcmFragment> fragments;
        ASSERT_TRUE(feedFrame(frame, fragments));

        const SRtcmFragment &last = fragments.back();
        ASSERT_TRUE((last.flags & FRAGMENT_FLAG) != 0);
        ASSERT_EQ(last.length, 0);
    }

    const std::vector<uint8_t> odd_frame = makeRtcmFrame(181, 33);
    std::vector<SRtcmFragment> odd_fragments;
    ASSERT_TRUE(feedFrame(odd_frame, odd_fragments));
    for (const SRtcmFragment &fragment : odd_fragments)
    {
        ASSERT_TRUE(fragment.length != 0);
    }

    std::cout << "passed" << std::endl;
    return true;
}


static bool testSequenceWrap()
{
    std::cout << "Testing: 5-bit sequence wraps from 31 to 0..." << std::endl;

    CRtcmFragmenter fragmenter;
    uint8_t previous_sequence = 0;
    for (uint32_t i = 0; i < 33; ++i)
    {
        const std::vector<uint8_t> frame = makeRtcmFrame(20, i);
        const std::vector<SRtcmFragment> fragments =
            fragmenter.fragmentsForFrame(frame);
        ASSERT_EQ(fragments.size(), static_cast<size_t>(1));
        const uint8_t sequence = (fragments[0].flags >> 3) & 0x1F;
        ASSERT_EQ(sequence, static_cast<uint8_t>(i & 0x1F));
        previous_sequence = sequence;
    }
    ASSERT_EQ(previous_sequence, 0);

    std::cout << "passed" << std::endl;
    return true;
}


static bool testUnfragmentedChunks()
{
    std::cout << "Testing: frames over 720 bytes go as flags=0 chunks..."
              << std::endl;

    const std::vector<uint8_t> frame = makeRtcmFrame(1000, 55);
    std::vector<SRtcmFragment> fragments;
    ASSERT_TRUE(feedFrame(frame, fragments));
    ASSERT_EQ(fragments.size(), static_cast<size_t>(6));
    for (const SRtcmFragment &fragment : fragments)
    {
        ASSERT_EQ(fragment.flags, 0);
    }
    ASSERT_EQ(fragments[0].length, 180);
    ASSERT_EQ(fragments[5].length, 100);

    std::cout << "passed" << std::endl;
    return true;
}


static bool testBadCrcDropped()
{
    std::cout << "Testing: a bad CRC24Q frame is dropped and counted..."
              << std::endl;

    std::vector<uint8_t> frame = makeRtcmFrame(180, 77);
    frame.back() ^= 0xFF;

    CRtcm3StreamParser parser;
    std::vector<std::vector<uint8_t>> frames;
    parser.append(frame.data(), frame.size(), frames);
    ASSERT_EQ(frames.size(), static_cast<size_t>(0));
    ASSERT_EQ(parser.droppedBytes(), frame.size());

    frame = makeRtcmFrame(180, 78);
    frame[10] ^= 0x01;
    parser.reset();
    frames.clear();
    parser.append(frame.data(), frame.size(), frames);
    ASSERT_EQ(frames.size(), static_cast<size_t>(0));
    ASSERT_EQ(parser.droppedBytes(), frame.size());

    std::cout << "passed" << std::endl;
    return true;
}


static bool testStreamResyncAndSplit()
{
    std::cout << "Testing: garbage bytes drop, split frames reassemble..."
              << std::endl;

    const std::vector<uint8_t> first = makeRtcmFrame(180, 91);
    const std::vector<uint8_t> second = makeRtcmFrame(360, 92);

    CRtcm3StreamParser parser;
    std::vector<std::vector<uint8_t>> frames;

    std::vector<uint8_t> stream;
    stream.insert(stream.end(), {0x00, 0x11, 0x22});
    stream.insert(stream.end(), first.begin(), first.end());
    stream.insert(stream.end(), second.begin(), second.end());

    const size_t mid = 3 + first.size() + 40;
    parser.append(stream.data(), mid, frames);
    ASSERT_EQ(frames.size(), static_cast<size_t>(1));
    ASSERT_TRUE(frames[0] == first);
    parser.append(stream.data() + mid, stream.size() - mid, frames);
    ASSERT_EQ(frames.size(), static_cast<size_t>(2));
    ASSERT_TRUE(frames[1] == second);
    ASSERT_EQ(parser.droppedBytes(), 3);

    std::cout << "passed" << std::endl;
    return true;
}


int main()
{
    int passed = 0;
    int total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    RUN_TEST(test_crc24qVector);
    RUN_TEST(test_frameSizes);
    RUN_TEST(testZeroLengthEndFragment);
    RUN_TEST(testSequenceWrap);
    RUN_TEST(testUnfragmentedChunks);
    RUN_TEST(testBadCrcDropped);
    RUN_TEST(testStreamResyncAndSplit);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
