#ifndef MAVLINK_COMMUNICATOR_H_
#define MAVLINK_COMMUNICATOR_H_

#include <memory>
#include <thread>         // std::thread
#include <mutex>          // std::mutex, std::unique_lock
#include "generic_port.h"

namespace mavlinksdk
{
namespace comm
{
 


    class CCallBack_Communicator
    {
        public:

        virtual void OnMessageReceived (const mavlink_message_t& mavlink_message) {};
        virtual void OnConnected (const bool& connected) {};
    };


    
    /**
     * @brief 
     * @details Important: This class is singleton so that module can handle only one vehicle. It is designed to be simple.
     * 
     * 
     */
    class CMavlinkCommunicator
    {

        public:
        
            CMavlinkCommunicator (std::shared_ptr<mavlinksdk::comm::GenericPort> port,
                        CCallBack_Communicator* callback_communicator): m_port(port), m_callback_communicator(callback_communicator)
            {
                  
            }

            ~CMavlinkCommunicator();

        protected:
            std::shared_ptr<mavlinksdk::comm::GenericPort> m_port;
            pthread_t m_read_tid;
	        pthread_t m_write_tid;
            bool m_time_to_exit = false;
            bool m_writing_status = false;
            bool m_connected = false;
            CCallBack_Communicator* m_callback_communicator;

        public:
            void start ();
            void stop ();
            const int send_message (const mavlink_message_t& mavlink_message);
            void readThread ();
            //void writeThread ();

        public:
            /**
             * @brief MP-0460: installs the FC-link MAVLink2 signing context.
             * @details mavlink channel-status storage is per translation unit
             *  (mavlink_get_channel_status holds a function-local static
             *  array), so signing cannot be armed from the module TU. This
             *  static context is consulted at this communicator's send /
             *  receive choke points instead: every outbound message is signed
             *  and every inbound message is signature-checked here. nullptr
             *  disables gating; a zeroed context fails closed (drops all
             *  frames in both directions). Survives reconnects because a new
             *  communicator instance shares the same statics.
             */
            static void installLinkSigning (mavlink_signing_t *signing,
                        mavlink_signing_streams_t *signing_streams);
            /// frames dropped by the FC-link signing gate (in + out).
            static uint32_t linkSigningDroppedCount ();

        protected:
            void read_messages ();
            /// in-place signature of a finalized MAVLink2 message.
            static void signOutgoingMessage (mavlink_message_t &mavlink_message);
            static mavlink_signing_t *s_link_signing;
            static mavlink_signing_streams_t *s_link_signing_streams;
            static uint32_t s_dropped_frames;
            std::thread m_threadRead;
            std::thread m_threadWrite;

    };

}
    
}

#endif // MAVLINK_COMMUNICATOR_H_
