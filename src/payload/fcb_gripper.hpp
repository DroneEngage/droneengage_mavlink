#ifndef FCB_GRIPPER_H_
#define FCB_GRIPPER_H_

/**
 * @file fcb_gripper.hpp
 * @brief TASK-P3-05: "payload" capability provided by the FC gripper
 * (MAV_CMD_DO_GRIPPER). Off unless the config has
 * "payload_provider": "fc_gripper". ArduPilot needs GRIP_ENABLE=1 and a
 * GRIP_TYPE. droneengage_rpi_gpio can provide the same namespace from a pin
 * pulse ("payload_release"); configure one provider only.
 *
 * TASK-EV-PAY Part B: "payload_bays" configures several grippers
 * ([{"key","instance"}]); each bay is a payload.<key> action plus the
 * frozen release action's optional "bay" param. The MAVLink COMMAND_ACK
 * carries only the command id - never which gripper answered - so all
 * bays serialize on the single m_busy flag.
 */

#include <atomic>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "ack_waiter.hpp"
#include "gripper_advert.hpp"

namespace de
{
namespace fcb
{
namespace payload
{

    class CGripperProvider
    {
        public:

            static CGripperProvider& getInstance()
            {
                static CGripperProvider instance;
                return instance;
            }

            CGripperProvider(CGripperProvider const&)  = delete;
            void operator=(CGripperProvider const&)    = delete;

        private:
            CGripperProvider() {}

        public:

            /// read "payload_provider" / "gripper_instance" / "payload_bays"
            /// from the module config
            void init (const Json_de& config);

            inline bool isEnabled () const { return m_enabled; }

            /// ns "payload" advert (release {bay?}, per-bay actions,
            /// released event, armed_pin state)
            Json_de buildAdvert (const std::string& ver) const;

            /// call once the advert is registered
            void onAdvertised ();

            /// CAPABILITY_INVOKE for ns "payload" (invoke worker thread)
            Json_de onCapabilityInvoke (const std::string& act, const Json_de& params,
                                        std::string& err);

            /// every COMMAND_ACK from CFCBMain::OnACK
            void onAck (const int command, const int result);

        private:

            Json_de release (const PAYLOAD_BAY& bay, std::string& err);

        private:

            bool m_enabled = false;
            int  m_instance = 1;
            std::vector<PAYLOAD_BAY> m_bays = {{"main", 1}};
            // one shared busy flag: the COMMAND_ACK cannot name the
            // gripper instance, so two bays can never release concurrently
            std::atomic<bool> m_busy {false};
            CAckWaiter m_ack;
    };

}
}
}

#endif
