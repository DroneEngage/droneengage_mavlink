#include <iostream>
#include <cstring>
#include <algorithm>

#include "./helpers/colors.h"
#include "./helpers/utils.h"
#include "mavlink_sdk.h"
#include "vehicle.h"
#include "mavlink_ftp_manager.h"

namespace mavlinksdk
{

CMavlinkFTPManager::CMavlinkFTPManager ()
    : m_state (FTPState::IDLE), m_seq_number (FTP_SEQ_NUMBER_START)
{
}

CMavlinkFTPManager::~CMavlinkFTPManager ()
{
}

void CMavlinkFTPManager::sendRequest (MAV_FTP_OPCODE opcode, uint16_t seq, uint8_t session,
                                      uint32_t offset, uint8_t size, const uint8_t *data)
{
    mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance ();

    mavlink_file_transfer_protocol_t mav_ftp;
    memset (&mav_ftp, 0, sizeof (mav_ftp));
    mav_ftp.target_network = 0;
    mav_ftp.target_system = vehicle.getSysId ();
    mav_ftp.target_component = vehicle.getCompId ();

    FTPPayloadHeader header {};
    header.seq_number = seq;
    header.session = session;
    header.opcode = static_cast<uint8_t> (opcode);
    header.size = size;
    header.req_opcode = 0;
    header.burst_complete = 0;
    header.offset = offset;
    header.pack (mav_ftp.payload, data);

    mavlink_message_t msg;
    mavlink_msg_file_transfer_protocol_encode (OUR_SYSID, OUR_COMPID, &msg, &mav_ftp);
    mavlinksdk::CMavlinkSDK::getInstance().sendMavlinkMessage (msg);
}

void CMavlinkFTPManager::armRequest (MAV_FTP_OPCODE opcode, uint32_t offset, uint8_t size,
                                     const uint8_t *data, uint8_t session)
{
    m_transfer.request_seq = m_seq_number++;
    m_transfer.retries_left = FTP_MAX_RETRIES;
    m_transfer.deadline_us = get_time_usec_monotonic () + FTP_REQUEST_TIMEOUT_US;
    sendRequest (opcode, m_transfer.request_seq, session, offset, size, data);
}

void CMavlinkFTPManager::startBurst (uint32_t offset)
{
    m_state = FTPState::BURST;
    armRequest (MAV_FTP_OPCODE_BURSTREADFILE, offset, 0, nullptr, m_transfer.session);
}

void CMavlinkFTPManager::advanceLocked ()
{
    if (m_transfer.ranges.complete (m_transfer.file_size))
    {
        // housekeeping - the FC also reaps idle sessions, so this is
        // fire-and-forget rather than a tracked state
        sendRequest (MAV_FTP_OPCODE_TERMINATESESSION, m_seq_number++,
                     m_transfer.session, 0, 0, nullptr);
        finishLocked (FTP_ERROR::None);
        return;
    }

    const uint32_t gap_start = m_transfer.ranges.firstGapStart (m_transfer.file_size);
    const uint32_t gap_length = m_transfer.ranges.firstGapLength (m_transfer.file_size);

    if (gap_length > FTP_GAP_BURST_THRESHOLD)
    {
        // a big missing range is cheaper to re-burst than to read piecewise
        startBurst (gap_start);
        return;
    }

    m_state = FTPState::GAP_READ;
    m_transfer.gap_offset = gap_start;
    m_transfer.gap_size = (uint8_t) std::min (gap_length, (uint32_t) FTPPayloadHeader::DATA_LEN);
    armRequest (MAV_FTP_OPCODE_READFILE, m_transfer.gap_offset, m_transfer.gap_size,
                nullptr, m_transfer.session);
}

void CMavlinkFTPManager::finishLocked (FTP_ERROR error)
{
    (void) error;
    m_state = FTPState::IDLE;
}

void CMavlinkFTPManager::failTransfer (FTP_ERROR error)
{
    if (m_state != FTPState::IDLE && m_state != FTPState::OPEN)
    {
        // a session was opened - close it best-effort before reporting
        sendRequest (MAV_FTP_OPCODE_TERMINATESESSION, m_seq_number++,
                     m_transfer.session, 0, 0, nullptr);
    }
    finishLocked (error);
}

void CMavlinkFTPManager::fireProgress ()
{
    if (m_transfer.progress_callback)
    {
        m_transfer.progress_callback ((uint32_t) m_transfer.ranges.received (),
                                      m_transfer.file_size);
    }
}

bool CMavlinkFTPManager::readFile (const std::string& path,
                                   FTPProgressCallback progress_callback,
                                   FTPFileReadCallback done_callback)
{
    const size_t path_len = path.length () + 1;   // NUL-terminated per spec
    if (path_len > FTPPayloadHeader::DATA_LEN)
    {
        if (done_callback) done_callback ({}, FTP_ERROR::InvalidDataSize);
        return false;
    }

    {
        std::lock_guard<std::mutex> lock (m_mutex);
        if (m_state != FTPState::IDLE)
        {
            if (done_callback) done_callback ({}, FTP_ERROR::Busy);
            return false;
        }

        m_transfer = FTPReadTransfer {};
        m_transfer.file_path = path;
        m_transfer.session = 0;   // FC assigns / echoes - see open ACK
        m_transfer.file_size = 0;
        m_transfer.progress_callback = progress_callback;
        m_transfer.done_callback = done_callback;
        m_state = FTPState::OPEN;

        uint8_t path_bytes[FTPPayloadHeader::DATA_LEN];
        memset (path_bytes, 0, sizeof (path_bytes));
        memcpy (path_bytes, path.c_str (), path_len);
        armRequest (MAV_FTP_OPCODE_OPENFILERO, 0, (uint8_t) path_len, path_bytes, 0);
    }
    return true;
}

void CMavlinkFTPManager::abortRead ()
{
    FTPFileReadCallback done_callback;
    {
        std::lock_guard<std::mutex> lock (m_mutex);
        if (m_state == FTPState::IDLE) return;
        done_callback = m_transfer.done_callback;
        failTransfer (FTP_ERROR::Aborted);
    }
    if (done_callback) done_callback ({}, FTP_ERROR::Aborted);
}

bool CMavlinkFTPManager::isBusy ()
{
    std::lock_guard<std::mutex> lock (m_mutex);
    return m_state != FTPState::IDLE;
}

void CMavlinkFTPManager::handleFTPMessage (const mavlink_message_t& msg)
{
    mavlink_file_transfer_protocol_t ftp_msg;
    mavlink_msg_file_transfer_protocol_decode (&msg, &ftp_msg);

    // only replies addressed to us are ours - Mission Planner FTP traffic
    // transiting the UDP proxy carries its own sysid/compid
    if (ftp_msg.target_system != OUR_SYSID || ftp_msg.target_component != OUR_COMPID)
    {
        return;
    }
    if (msg.sysid != mavlinksdk::CVehicle::getInstance().getSysId ())
    {
        return;
    }

    const FTPPayloadHeader reply = FTPPayloadHeader::parse (ftp_msg.payload);

    FTPFileReadCallback done_callback;
    FTPProgressCallback progress_callback;
    uint32_t progress_received = 0, progress_total = 0;
    std::vector<uint8_t> done_data;
    FTP_ERROR done_error = FTP_ERROR::None;
    bool report_progress = false;

    {
        std::lock_guard<std::mutex> lock (m_mutex);
        if (m_state == FTPState::IDLE) return;

        switch (m_state)
        {
            case FTPState::OPEN:
            {
                if (reply.seq_number != (uint16_t)(m_transfer.request_seq + 1) ||
                    reply.req_opcode != MAV_FTP_OPCODE_OPENFILERO) return;

                if (reply.opcode == MAV_FTP_OPCODE_NAK)
                {
                    const FTP_ERROR error = (reply.size >= 1 && isValidNAKCode (reply.data[0]))
                        ? static_cast<FTP_ERROR> (reply.data[0]) : FTP_ERROR::Fail;
                    done_callback = m_transfer.done_callback;
                    failTransfer (error);
                    done_error = error;
                    break;
                }
                if (reply.opcode != MAV_FTP_OPCODE_ACK || reply.size < 4)
                {
                    done_callback = m_transfer.done_callback;
                    failTransfer (FTP_ERROR::Fail);
                    done_error = FTP_ERROR::Fail;
                    break;
                }

                m_transfer.session = reply.session;
                m_transfer.file_size = (uint32_t) reply.data[0]        |
                                       ((uint32_t) reply.data[1] << 8)  |
                                       ((uint32_t) reply.data[2] << 16) |
                                       ((uint32_t) reply.data[3] << 24);
                m_transfer.buffer.assign (m_transfer.file_size, 0);
                m_transfer.ranges.reset ();
                advanceLocked ();   // empty file completes here, else starts the burst
                if (m_state == FTPState::IDLE)
                {
                    done_callback = m_transfer.done_callback;
                    done_data.swap (m_transfer.buffer);
                    done_error = FTP_ERROR::None;
                }
                else if (m_state == FTPState::GAP_READ || m_state == FTPState::BURST)
                {
                    progress_callback = m_transfer.progress_callback;
                    progress_received = (uint32_t) m_transfer.ranges.received ();
                    progress_total = m_transfer.file_size;
                    report_progress = true;
                }
            }
            break;

            case FTPState::BURST:
            {
                if (reply.req_opcode != MAV_FTP_OPCODE_BURSTREADFILE) return;
                // replies are request_seq+1 .. request_seq+FTP_MAX_BURST_CHUNKS
                if (reply.seq_number <= m_transfer.request_seq ||
                    reply.seq_number > m_transfer.request_seq + FTP_MAX_BURST_CHUNKS) return;

                if (reply.opcode == MAV_FTP_OPCODE_ACK)
                {
                    const uint32_t length = std::min ((uint32_t) reply.size,
                        m_transfer.file_size - std::min (reply.offset, m_transfer.file_size));
                    if (length > 0)
                    {
                        memcpy (&m_transfer.buffer[reply.offset], reply.data, length);
                        m_transfer.ranges.mark (reply.offset, length);
                        progress_callback = m_transfer.progress_callback;
                        progress_received = (uint32_t) m_transfer.ranges.received ();
                        progress_total = m_transfer.file_size;
                        report_progress = true;
                    }
                    m_transfer.deadline_us = get_time_usec_monotonic () + FTP_REQUEST_TIMEOUT_US;

                    if (reply.burst_complete) advanceLocked ();
                }
                else if (reply.opcode == MAV_FTP_OPCODE_NAK)
                {
                    // EndOfFile is the normal burst terminator - FC read to EOF
                    const uint8_t code = reply.size >= 1 ? reply.data[0] : (uint8_t) MAV_FTP_ERR_FAIL;
                    if (code == MAV_FTP_ERR_EOF)
                    {
                        advanceLocked ();
                    }
                    else
                    {
                        const FTP_ERROR error = isValidNAKCode (code)
                            ? static_cast<FTP_ERROR> (code) : FTP_ERROR::Fail;
                        done_callback = m_transfer.done_callback;
                        failTransfer (error);
                        done_error = error;
                    }
                }

                if (m_state == FTPState::IDLE && done_callback == nullptr)
                {
                    done_callback = m_transfer.done_callback;
                    done_data.swap (m_transfer.buffer);
                    done_error = FTP_ERROR::None;
                }
            }
            break;

            case FTPState::GAP_READ:
            {
                if (reply.req_opcode != MAV_FTP_OPCODE_READFILE ||
                    reply.seq_number != (uint16_t)(m_transfer.request_seq + 1)) return;

                if (reply.opcode == MAV_FTP_OPCODE_ACK)
                {
                    const uint32_t length = std::min ((uint32_t) reply.size,
                        m_transfer.file_size - std::min (reply.offset, m_transfer.file_size));
                    if (length > 0)
                    {
                        memcpy (&m_transfer.buffer[reply.offset], reply.data, length);
                        m_transfer.ranges.mark (reply.offset, length);
                    }
                    advanceLocked ();
                    if (m_state == FTPState::IDLE)
                    {
                        done_callback = m_transfer.done_callback;
                        done_data.swap (m_transfer.buffer);
                        done_error = FTP_ERROR::None;
                    }
                    else
                    {
                        progress_callback = m_transfer.progress_callback;
                        progress_received = (uint32_t) m_transfer.ranges.received ();
                        progress_total = m_transfer.file_size;
                        report_progress = true;
                    }
                }
                else if (reply.opcode == MAV_FTP_OPCODE_NAK)
                {
                    const uint8_t code = reply.size >= 1 ? reply.data[0] : (uint8_t) MAV_FTP_ERR_FAIL;
                    const FTP_ERROR error = isValidNAKCode (code)
                        ? static_cast<FTP_ERROR> (code) : FTP_ERROR::Fail;
                    done_callback = m_transfer.done_callback;
                    failTransfer (error);
                    done_error = error;
                }
            }
            break;

            default:
            break;
        }
    }

    if (report_progress && progress_callback) progress_callback (progress_received, progress_total);
    if (done_callback) done_callback (done_data, done_error);
}

void CMavlinkFTPManager::onTick ()
{
    FTPFileReadCallback done_callback;
    {
        std::lock_guard<std::mutex> lock (m_mutex);
        if (m_state == FTPState::IDLE) return;
        if (get_time_usec_monotonic () < m_transfer.deadline_us) return;

        if (m_transfer.retries_left > 0)
        {
            m_transfer.retries_left--;
            m_transfer.deadline_us = get_time_usec_monotonic () + FTP_REQUEST_TIMEOUT_US;

            switch (m_state)
            {
                case FTPState::OPEN:
                {
                    uint8_t path_bytes[FTPPayloadHeader::DATA_LEN];
                    memset (path_bytes, 0, sizeof (path_bytes));
                    const size_t path_len = m_transfer.file_path.length () + 1;
                    memcpy (path_bytes, m_transfer.file_path.c_str (), path_len);
                    sendRequest (MAV_FTP_OPCODE_OPENFILERO, m_transfer.request_seq,
                                 m_transfer.session, 0, (uint8_t) path_len, path_bytes);
                }
                break;

                case FTPState::BURST:
                    // re-burst from the first missing offset; same seq keeps
                    // the reply window identical
                    sendRequest (MAV_FTP_OPCODE_BURSTREADFILE, m_transfer.request_seq,
                                 m_transfer.session,
                                 m_transfer.ranges.firstGapStart (m_transfer.file_size),
                                 0, nullptr);
                break;

                case FTPState::GAP_READ:
                    sendRequest (MAV_FTP_OPCODE_READFILE, m_transfer.request_seq,
                                 m_transfer.session, m_transfer.gap_offset,
                                 m_transfer.gap_size, nullptr);
                break;

                default:
                break;
            }
            return;
        }

        done_callback = m_transfer.done_callback;
        failTransfer (FTP_ERROR::Timeout);
    }
    if (done_callback) done_callback ({}, FTP_ERROR::Timeout);
}

void CMavlinkFTPManager::resetSessions ()
{
    std::lock_guard<std::mutex> lock (m_mutex);
    if (m_state != FTPState::IDLE) return;
    sendRequest (MAV_FTP_OPCODE_RESETSESSION, m_seq_number++, 0, 0, 0, nullptr);
}

} // namespace mavlinksdk
