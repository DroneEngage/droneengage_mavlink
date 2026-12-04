#include <iostream>

#include <mutex>
#include <unistd.h>  // UNIX standard function definitions

#include "./helpers/colors.h"
#include "./helpers/utils.h"
#include "mavlink_communicator.h"
#include "mavlink_sdk.h"



mavlink_signing_t* mavlinksdk::comm::CMavlinkCommunicator::s_link_signing = nullptr;
mavlink_signing_streams_t* mavlinksdk::comm::CMavlinkCommunicator::s_link_signing_streams = nullptr;
uint32_t mavlinksdk::comm::CMavlinkCommunicator::s_dropped_frames = 0;


mavlinksdk::comm::CMavlinkCommunicator::~CMavlinkCommunicator ()
{
    this->stop();
}


void mavlinksdk::comm::CMavlinkCommunicator::installLinkSigning (
						mavlink_signing_t *signing,
						mavlink_signing_streams_t *signing_streams)
{
	s_link_signing = signing;
	s_link_signing_streams = signing_streams;
}


uint32_t mavlinksdk::comm::CMavlinkCommunicator::linkSigningDroppedCount ()
{
	return s_dropped_frames;
}


/**
 * @brief sign a finalized MAVLink2 message in place so
 *  mavlink_msg_to_send_buffer() emits a signed frame.
 * @details Mirrors the finalize-time signing: sets MAVLINK_IFLAG_SIGNED,
 *  recomputes the checksum (the incompat flag is checksummed) and fills
 *  msg->signature via mavlink_sign_packet(). Call only when
 *  s_link_signing is armed for outgoing frames and the message is
 *  MAVLink2 (magic 0xFD).
 */
void mavlinksdk::comm::CMavlinkCommunicator::signOutgoingMessage (mavlink_message_t &mavlink_message)
{
	mavlink_message.incompat_flags |= MAVLINK_IFLAG_SIGNED;
	// mirror the trim mavlink_msg_to_send_buffer() applies at emit so the
	// checksum covers the exact bytes that go on the wire.
	mavlink_message.len = _mav_trim_payload(_MAV_PAYLOAD(&mavlink_message), mavlink_message.len);

	uint8_t header[MAVLINK_CORE_HEADER_LEN + 1];
	header[0] = mavlink_message.magic;
	header[1] = mavlink_message.len;
	header[2] = mavlink_message.incompat_flags;
	header[3] = mavlink_message.compat_flags;
	header[4] = mavlink_message.seq;
	header[5] = mavlink_message.sysid;
	header[6] = mavlink_message.compid;
	header[7] = (uint8_t)(mavlink_message.msgid & 0xFF);
	header[8] = (uint8_t)((mavlink_message.msgid >> 8) & 0xFF);
	header[9] = (uint8_t)((mavlink_message.msgid >> 16) & 0xFF);

	const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(mavlink_message.msgid);
	if (entry == nullptr)
	{
		return;
	}

	uint16_t checksum = crc_calculate(&header[1], MAVLINK_CORE_HEADER_LEN);
	crc_accumulate_buffer(&checksum, _MAV_PAYLOAD(&mavlink_message), mavlink_message.len);
	crc_accumulate(entry->crc_extra, &checksum);
	mavlink_message.checksum = checksum;
	uint8_t ck[MAVLINK_NUM_CHECKSUM_BYTES] =
	{
		(uint8_t)(checksum & 0xFF),
		(uint8_t)(checksum >> 8)
	};

	mavlink_sign_packet(s_link_signing, mavlink_message.signature,
						header, (uint8_t)sizeof(header),
						(const uint8_t *)_MAV_PAYLOAD(&mavlink_message),
						mavlink_message.len, ck);
}


void mavlinksdk::comm::CMavlinkCommunicator::start ()
{
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Mavlink Communicator Started" << _NORMAL_CONSOLE_TEXT_ << std::endl;    
 

	m_threadRead = std::thread {[&](){ readThread(); }};

	//m_threadWrite = std::thread {[&](){ writeThread(); }};
    
}

void mavlinksdk::comm::CMavlinkCommunicator::stop ()
{
    // --------------------------------------------------------------------------
	//   CLOSE THREADS
	// --------------------------------------------------------------------------
	std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Mavlink Communicator is Stopping Normally" << _NORMAL_CONSOLE_TEXT_ << std::endl;    
 
	// signal exit
	m_time_to_exit = true;

	// wait for exit (only if thread was started and is joinable)
	if (m_threadRead.joinable())
	{
		m_threadRead.join();
	}

	// now the read and write threads are closed
	std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Mavlink Communicator has Stopped" << _NORMAL_CONSOLE_TEXT_ << std::endl;    
 

	// still need to close the port separately

	return ;
}

const int mavlinksdk::comm::CMavlinkCommunicator::send_message (const mavlink_message_t& mavlink_message)
{
	if (s_link_signing != nullptr)
	{
		// MP-0460: signed FC link. Fail closed: a frame that cannot be
		// signed (MAVLink1, no entry, flag cleared) is dropped rather than
		// sent unsigned.
		if ((s_link_signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING) == 0
			|| mavlink_message.magic == MAVLINK_STX_MAVLINK1
			|| mavlink_get_msg_entry(mavlink_message.msgid) == nullptr)
		{
			s_dropped_frames++;
			return 0;
		}
		mavlink_message_t signed_message = mavlink_message;
		if ((signed_message.incompat_flags & MAVLINK_IFLAG_SIGNED) == 0)
		{
			signOutgoingMessage(signed_message);
		}
		return m_port->write_message(signed_message);
	}

	const int len = m_port->write_message(mavlink_message);

	return len;
}

/**
 * @brief called in a separate thread for loop on reading.
 * @details loop and process message by @link read_messages @endlink 
 */
void mavlinksdk::comm::CMavlinkCommunicator::readThread ()
{
    
	while ( ! m_time_to_exit )
	{
		read_messages();
		wait_time_nsec(1,0); // Read batches at 10Hz
	}

	return;
}


// void mavlinksdk::comm::CMavlinkCommunicator::writeThread ()
// {
//     std::cout << _SUCCESS_CONSOLE_TEXT_ << "_writeThread Started" << _NORMAL_CONSOLE_TEXT_ << std::endl;    

// 	while ( !m_time_to_exit )
// 	{
// 		wait_time_nsec(1,0); // Read batches at 10Hz
// 	}
// }


/**
 * @brief does actuall reading.
 * @details reads from port and sends CCallBack_Communicator::OnConnected CCallBack_Communicator::OnMessageRecieved
 * @see @link CCallBack_Communicator @endlink
 */
void mavlinksdk::comm::CMavlinkCommunicator::read_messages ()
{
	// Blocking wait for new data
	while ( !m_time_to_exit )
	{
        // ----------------------------------------------------------------------
		//   READ MESSAGE
		// ----------------------------------------------------------------------
		mavlink_message_t message = {};
		
		const bool success = m_port->read_message(message);

        if( success )
		{
			if (s_link_signing != nullptr)
			{
				// MP-0460: signed FC link - accept only frames with a valid
				// signature, unless the context's accept_unsigned callback
				// whitelists the msgid.
				const bool signature_ok =
					((message.incompat_flags & MAVLINK_IFLAG_SIGNED) != 0)
					&& mavlink_signature_check(s_link_signing,
									s_link_signing_streams, &message);
				const bool unsigned_ok =
					(s_link_signing->accept_unsigned_callback != nullptr)
					&& s_link_signing->accept_unsigned_callback(
									nullptr, message.msgid);
				if (!signature_ok && !unsigned_ok)
				{
					s_dropped_frames++;
					continue;
				}
			}
			if (m_connected == false)
			{
				m_connected = true;
				this->m_callback_communicator->OnConnected (true);
			}
            this->m_callback_communicator->OnMessageReceived (message);
        }
    }
}






