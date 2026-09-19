#ifndef FCB_TRAFFIC_OPTIIZER_H_
#define FCB_TRAFFIC_OPTIIZER_H_


#include "./de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include <all/mavlink.h>
#include <mavlink_sdk.h>
#include <unordered_map>
#include <mutex>
#include <atomic>
#include <cstdint>




namespace de
{
namespace fcb
{

    #define TIME_STAMP_MSG_LEN 1024
    #define OPTIMIZE_LEVELS     4

    #define OPTIMIZE_LEVEL_0    0
    #define OPTIMIZE_LEVEL_1    1
    #define OPTIMIZE_LEVEL_2    2
    #define OPTIMIZE_LEVEL_3    3
    // AUTO is a mode, not a timeout index: the effective level is moved
    // between OPTIMIZE_LEVEL_0..3 automatically by UDP send() feedback.
    #define OPTIMIZE_LEVEL_AUTO 4
    #define OPTIMIZATION_LEVEL_DEFAULT OPTIMIZE_LEVEL_2


    typedef struct T_MessageOptimizeCard
    {
        std::uint64_t timeout[OPTIMIZE_LEVELS];
        std::uint64_t time_of_last_sent_message;
    } T_MessageOptimizeCard;


    class CMavlinkTrafficOptimizer
    {

        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CMavlinkTrafficOptimizer& getInstance()
            {
                static CMavlinkTrafficOptimizer instance;

                return instance;
            }

            CMavlinkTrafficOptimizer(CMavlinkTrafficOptimizer const&)               = delete;
            void operator=(CMavlinkTrafficOptimizer const&)                         = delete;

        private:

            CMavlinkTrafficOptimizer()
            {

            }
        
        public:

            ~CMavlinkTrafficOptimizer()
            {

            }

            
        public:

            void init(const Json_de &mavlink_messages_config);

            /**
             * @details Loads the optional "auto_optimization" config block that
             * tunes the AUTO level controller. Missing fields keep defaults.
             * @param auto_config
             */
            void initAuto(const Json_de &auto_config);

            /*
            * @details Determines stream optimization. A critical parameter for network bandwidth.
            * @param level from 0 to 3. Zero means no optimization and 3 max optimization.
            * OPTIMIZE_LEVEL_AUTO enables automatic adjustment from UDP send() feedback.
            */
            void setOptimizationLevel (int level)
            {
                if (level <= OPTIMIZE_LEVEL_0) level = OPTIMIZE_LEVEL_0;
                if (level >= OPTIMIZE_LEVEL_AUTO) level = OPTIMIZE_LEVEL_AUTO;

                std::lock_guard<std::mutex> lock(m_lock);
                if (level == OPTIMIZE_LEVEL_AUTO)
                {
                    // AUTO starts at start_level (default 2); recordSendFeedback
                    // raises it to 3 on stalls or dwells it down toward min_level.
                    m_optimization_level = m_auto_start_level;
                    m_auto_mode = true;
                    m_auto_stall_count = 0;
                    m_auto_last_stall_us = 0;
                    m_auto_last_change_us = 0;
                }
                else
                {
                    m_auto_mode = false;
                    m_optimization_level = level;  // values here from 0 to 3 only 
                }
            }

            /**
             * @details Returns the requested level/mode. Returns OPTIMIZE_LEVEL_AUTO
             * when AUTO mode is active; use getEffectiveLevel for the timeout index.
             */
            int getOptimizationLevel ()
            {
                std::lock_guard<std::mutex> lock(m_lock);
                return m_auto_mode ? OPTIMIZE_LEVEL_AUTO : m_optimization_level;
            }

            /**
             * @details Returns the effective level (0..3) actually used to index
             * timeout values. Equals the AUTO controller output in AUTO mode.
             */
            int getEffectiveLevel ()
            {
                std::lock_guard<std::mutex> lock(m_lock);
                return m_optimization_level;
            }

            /**
             * @details Feeds a UDP send() result into the AUTO level controller.
             * No-op unless AUTO mode is active.
             * @param send_result_us send() duration in usec, or negative errno on failure.
             * @return true when the effective level changed (caller may push a status update).
             */
            bool recordSendFeedback (const std::int64_t& send_result_us);

            /**
             * @details Returns true if the message should be forward via telemetry to GCS.
             * Settings of this message are stored in config.json file.
             * @link m_optimization_level @endlink is used to select timeout value.
             * @param mavlink_message 
             * @return true 
             * @return false 
             */
            bool shouldForwardThisMessage (const mavlink_message_t& mavlink_message);

            /**
             * @brief Reset time_of_last_sent_message of all messages. 
             * 
             */
            void reset_timestamps()
            {
                std::lock_guard<std::mutex> lock(m_lock);
                for(auto& pair : m_message)
                {
                    pair.second.time_of_last_sent_message = 0;
                }
                
                return;
            }

        private:

            //T_MessageOptimizeCard m_message[TIME_STAMP_MSG_LEN];
            // Fast msgid -> card lookup in the hot path (shouldForwardThisMessage): average O(1) find().
            std::unordered_map<int, T_MessageOptimizeCard> m_message;
            int m_optimization_level = OPTIMIZATION_LEVEL_DEFAULT;

            // AUTO level controller state. Active only while m_auto_mode is set;
            // tuned by the optional "auto_optimization" config block.
            // m_auto_mode is atomic so recordSendFeedback can early-out without
            // taking m_lock on the hot path; the flag is re-checked under the lock.
            std::atomic<bool> m_auto_mode {false};
            std::int64_t m_auto_stall_us = 20000; // send() slower than this counts as a stall
            int m_auto_up_after_stalls = 4;       // consecutive stalls before stepping up
            // Dwell time per current level with clean sends before stepping down
            // (index = level, same style as message_timeouts).
            std::int64_t m_auto_down_after_ms[OPTIMIZE_LEVELS] = {0, 5000, 10000, 20000};
            int m_auto_min_level = OPTIMIZE_LEVEL_0;
            int m_auto_start_level = OPTIMIZE_LEVEL_2; // effective level when AUTO is entered
            int m_auto_stall_count = 0;
            std::uint64_t m_auto_last_stall_us = 0;
            std::uint64_t m_auto_last_change_us = 0;

            // Guards m_message and m_optimization_level: shouldForwardThisMessage runs on the MAVLink
            // read thread while setOptimizationLevel/reset_timestamps run on the Andruav command thread.
            std::mutex m_lock;
           
    };

    #undef TIME_STAMP_MSG_LEN

}
}
#endif