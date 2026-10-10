#include <cstring>
#include <algorithm>

#include "mavlink_ftp_manager.h"

namespace mavlinksdk
{

FTPPayloadHeader FTPPayloadHeader::parse (const uint8_t *payload)
{
    FTPPayloadHeader header;
    header.seq_number     = (uint16_t) payload[0] | ((uint16_t) payload[1] << 8);
    header.session        = payload[2];
    header.opcode         = payload[3];
    header.size           = payload[4];
    header.req_opcode     = payload[5];
    header.burst_complete = payload[6];
    header.offset         = (uint32_t) payload[8]        | ((uint32_t) payload[9] << 8) |
                            ((uint32_t) payload[10] << 16) | ((uint32_t) payload[11] << 24);
    header.data           = &payload[HEADER_LEN];
    return header;
}

void FTPPayloadHeader::pack (uint8_t *payload, const uint8_t *data) const
{
    memset (payload, 0, PAYLOAD_LEN);
    payload[0] = seq_number & 0xFF;
    payload[1] = (seq_number >> 8) & 0xFF;
    payload[2] = session;
    payload[3] = opcode;
    payload[4] = size;
    payload[5] = req_opcode;
    payload[6] = burst_complete;
    payload[8] = offset & 0xFF;
    payload[9] = (offset >> 8) & 0xFF;
    payload[10] = (offset >> 16) & 0xFF;
    payload[11] = (offset >> 24) & 0xFF;
    if (data != nullptr && size > 0)
    {
        memcpy (&payload[HEADER_LEN], data, size > DATA_LEN ? DATA_LEN : size);
    }
}

void CFTPRangeSet::reset ()
{
    m_ranges.clear ();
}

void CFTPRangeSet::mark (uint32_t offset, uint32_t length)
{
    if (length == 0) return;
    uint32_t start = offset;
    uint32_t end = offset + length;

    auto it = m_ranges.begin ();
    while (it != m_ranges.end () && it->second < start) ++it;

    while (it != m_ranges.end () && it->first <= end)
    {
        start = std::min (start, it->first);
        end   = std::max (end,   it->second);
        it = m_ranges.erase (it);
    }
    m_ranges.insert (it, {start, end});
}

uint64_t CFTPRangeSet::received () const
{
    uint64_t total = 0;
    for (const auto &range : m_ranges) total += range.second - range.first;
    return total;
}

uint32_t CFTPRangeSet::firstGapStart (uint32_t total) const
{
    uint32_t cursor = 0;
    for (const auto &range : m_ranges)
    {
        if (range.first > cursor) break;
        cursor = std::max (cursor, range.second);
        if (cursor >= total) return total;
    }
    return cursor;
}

uint32_t CFTPRangeSet::firstGapLength (uint32_t total) const
{
    const uint32_t start = firstGapStart (total);
    if (start >= total) return 0;
    for (const auto &range : m_ranges)
    {
        if (range.first > start) return std::min (range.first, total) - start;
    }
    return total - start;
}

} // namespace mavlinksdk
