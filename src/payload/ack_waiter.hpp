#ifndef FCB_ACK_WAITER_H_
#define FCB_ACK_WAITER_H_

/**
 * @file ack_waiter.hpp
 * @brief Wait for the COMMAND_ACK of one MAVLink command (pure, no MAVLink
 * headers - result codes are plain ints). Arm before sending, feed every
 * COMMAND_ACK with onAck(), then wait(). IN_PROGRESS (5) is not final and
 * keeps waiting.
 */

#include <chrono>
#include <condition_variable>
#include <mutex>

#include "../de_common/de_platform/de_clock.hpp"

namespace de
{
namespace fcb
{
namespace payload
{

    class CAckWaiter
    {
        public:

            static constexpr int ACK_TIMEOUT      = -1;
            static constexpr int ACK_IN_PROGRESS  = 5;   // MAV_RESULT_IN_PROGRESS

            /// start waiting for `command`; clears any earlier result
            void arm (const int command)
            {
                std::lock_guard<std::mutex> lock(m_lock);
                m_command = command;
                m_armed = true;
                m_has_result = false;
            }

            /// feed a COMMAND_ACK; true when it completed the armed wait
            bool onAck (const int command, const int result)
            {
                std::lock_guard<std::mutex> lock(m_lock);
                if (!m_armed || command != m_command || result == ACK_IN_PROGRESS) return false;
                m_result = result;
                m_has_result = true;
                m_armed = false;
                m_cv.notify_all();
                return true;
            }

            /// final MAV_RESULT, or ACK_TIMEOUT
            int wait (const std::chrono::milliseconds timeout)
            {
                std::unique_lock<std::mutex> lock(m_lock);
                // GL-0202: an FC ack wait rides the sim clock - a paused or
                // scaled sim keeps the timeout on the fleet clock.
                if (!de::clock::waitSimFor(m_cv, lock,
                        static_cast<uint64_t>(timeout.count()) * 1000,
                        [this]() { return m_has_result; }))
                {
                    m_armed = false;
                    return ACK_TIMEOUT;
                }
                return m_result;
            }

        private:

            std::mutex m_lock;
            std::condition_variable m_cv;
            int  m_command = -1;
            bool m_armed = false;
            bool m_has_result = false;
            int  m_result = ACK_TIMEOUT;
    };

}
}
}

#endif
