#ifndef MAVLINK_FTP_MANAGER_H_
#define MAVLINK_FTP_MANAGER_H_

#include <all/mavlink.h>
#include <ardupilotmega/ardupilotmega.h>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace mavlinksdk
{

    /**
     * @brief Client-side error codes reported through the read callback.
     * Values below 128 mirror MAV_FTP_ERR_* exactly so a NAK code can be
     * passed through unmodified; values >= 128 are client-side failures
     * that never appear on the wire.
     */
    enum class FTP_ERROR : uint8_t {
        None = MAV_FTP_ERR_NONE,
        Fail = MAV_FTP_ERR_FAIL,
        FailErrno = MAV_FTP_ERR_FAILERRNO,
        InvalidDataSize = MAV_FTP_ERR_INVALIDDATASIZE,
        InvalidSession = MAV_FTP_ERR_INVALIDSESSION,
        NoSessionsAvailable = MAV_FTP_ERR_NOSESSIONSAVAILABLE,
        EndOfFile = MAV_FTP_ERR_EOF,
        UnknownCommand = MAV_FTP_ERR_UNKNOWNCOMMAND,
        FileExists = MAV_FTP_ERR_FILEEXISTS,
        FileProtected = MAV_FTP_ERR_FILEPROTECTED,
        FileNotFound = MAV_FTP_ERR_FILENOTFOUND,
        Timeout = 128,          ///< retry limit reached waiting for a reply
        Aborted = 129,          ///< aborted via abortRead()
        Busy = 130              ///< another transfer is already running
    };

    /**
     * @brief Decoded header of one FILE_TRANSFER_PROTOCOL payload.
     * Pure data + parse/format helpers so the wire handling can be tested
     * standalone (see test/mavlink_ftp_test.cpp).
     */
    struct FTPPayloadHeader
    {
        uint16_t seq_number;
        uint8_t session;
        uint8_t opcode;
        uint8_t size;
        uint8_t req_opcode;
        uint8_t burst_complete;
        uint32_t offset;
        const uint8_t *data;    ///< points into the payload, up to @size bytes valid

        static constexpr uint16_t PAYLOAD_LEN = 251; ///< whole payload array
        static constexpr uint8_t HEADER_LEN = 12;   ///< bytes before data
        static constexpr uint8_t DATA_LEN = 239;    ///< max data bytes per packet

        /**
         * @brief Decode a raw 251-byte FTP payload into this struct.
         * @param payload raw payload array (at least HEADER_LEN bytes)
         */
        static FTPPayloadHeader parse (const uint8_t *payload);

        /**
         * @brief Encode this header + @data into a 251-byte payload.
         * @param payload destination buffer (at least 251 bytes)
         * @param data optional data bytes, copied for @size bytes
         */
        void pack (uint8_t *payload, const uint8_t *data) const;
    };

    /**
     * @brief Set of received byte ranges used for burst gap tracking.
     * Ranges are kept sorted and merged on insert; the first missing
     * range against an expected total gives the next gap to re-request.
     */
    class CFTPRangeSet
    {
        public:
            void reset ();
            void mark (uint32_t offset, uint32_t length);
            uint64_t received () const;
            /// start of the first gap below @total; equals @total when complete
            uint32_t firstGapStart (uint32_t total) const;
            /// length of the first gap below @total; 0 when complete
            uint32_t firstGapLength (uint32_t total) const;
            bool complete (uint32_t total) const { return received() >= total; }

        private:
            std::vector<std::pair<uint32_t, uint32_t>> m_ranges; ///< [start, end) sorted, non-overlapping
    };

    /// progress(bytes_received, total_bytes)
    using FTPProgressCallback = std::function<void(uint32_t bytes_received, uint32_t total_bytes)>;
    /// completion(data | error) - data is empty on error
    using FTPFileReadCallback = std::function<void(const std::vector<uint8_t>& data, FTP_ERROR error)>;

    /**
     * @brief Minimal MAVLink FTP client: reads a whole file from the FC.
     *
     * One transfer at a time. Flow: OpenFileRO -> BurstReadFile ->
     * ReadFile gap fills -> TerminateSession. Replies not addressed to
     * our own sysid/compid (e.g. Mission Planner traffic transiting the
     * UDP proxy) are ignored by handleFTPMessage().
     *
     * Timing: onTick() must be driven periodically (loopScheduler, 100 ms)
     * for request timeouts and retries.
     */
    class CMavlinkFTPManager
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CMavlinkFTPManager& getInstance()
            {
                static CMavlinkFTPManager instance;
                return instance;
            }

            CMavlinkFTPManager(CMavlinkFTPManager const&)               = delete;
            void operator=(CMavlinkFTPManager const&)                   = delete;

        private:

            CMavlinkFTPManager ();

            /// system/component ids de_mavlink presents on the FC link -
            /// FTP replies addressed anywhere else are not ours
            static constexpr uint8_t OUR_SYSID = 255;
            static constexpr uint8_t OUR_COMPID = MAV_COMP_ID_ONBOARD_COMPUTER;

            static constexpr uint16_t FTP_SEQ_NUMBER_START = 100;
            /// burst replies carry request seq + 1 + chunk index, FC streams
            /// at most 2000 chunks per burst request
            static constexpr uint16_t FTP_MAX_BURST_CHUNKS = 2000;
            static constexpr uint64_t FTP_REQUEST_TIMEOUT_US = 1500000ULL;
            static constexpr uint8_t FTP_MAX_RETRIES = 4;
            /// gaps larger than this are re-burst instead of sequential reads
            static constexpr uint32_t FTP_GAP_BURST_THRESHOLD = 4 * FTPPayloadHeader::DATA_LEN;

            enum class FTPState : uint8_t {
                IDLE = 0,
                OPEN,           ///< OpenFileRO in flight
                BURST,          ///< BurstReadFile streaming
                GAP_READ        ///< sequential ReadFile on a gap
            };

            /// one in-flight file read
            struct FTPReadTransfer
            {
                std::string file_path;
                uint8_t session;
                uint16_t request_seq;           ///< seq of the currently expected request
                uint32_t file_size;
                uint64_t deadline_us;
                uint8_t retries_left;
                uint32_t gap_offset;            ///< current ReadFile target in GAP_READ
                uint8_t gap_size;
                std::vector<uint8_t> buffer;    ///< file_size bytes
                CFTPRangeSet ranges;
                FTPProgressCallback progress_callback;
                FTPFileReadCallback done_callback;
            };

            FTPState m_state;
            FTPReadTransfer m_transfer;
            uint16_t m_seq_number;
            std::mutex m_mutex;

            void sendRequest (MAV_FTP_OPCODE opcode, uint16_t seq, uint8_t session,
                              uint32_t offset, uint8_t size, const uint8_t *data);
            void armRequest (MAV_FTP_OPCODE opcode, uint32_t offset, uint8_t size,
                             const uint8_t *data, uint8_t session);
            void startBurst (uint32_t offset);
            void advanceLocked ();
            void finishLocked (FTP_ERROR error);
            void failTransfer (FTP_ERROR error);
            void fireProgress ();

            static bool isValidNAKCode (uint8_t code) { return code <= MAV_FTP_ERR_FILENOTFOUND; }

        public:

            ~CMavlinkFTPManager ();

            /**
             * @brief Read a whole FC file (e.g. "@MISSION/mission.dat").
             * @return false if another transfer is already running
             */
            bool readFile (const std::string& path,
                           FTPProgressCallback progress_callback,
                           FTPFileReadCallback done_callback);

            /// abort the active transfer (done_callback fires with Aborted)
            void abortRead ();
            bool isBusy ();

            /// entry point from CVehicle::parseMessage
            void handleFTPMessage (const mavlink_message_t& msg);

            /// timeouts / retries - drive at ~100 ms from loopScheduler
            void onTick ();

            /// drop every open session on the FC for our ids (fire & forget)
            void resetSessions ();
    };

};

#endif
