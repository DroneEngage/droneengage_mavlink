#ifndef FCB_GRIPPER_H_
#define FCB_GRIPPER_H_

/**
 * @file fcb_gripper.hpp
 * @brief TASK-P3-05: "payload" capability provided by the FC gripper
 * (MAV_CMD_DO_GRIPPER). Off unless the config has
 * "payload_provider": "fc_gripper". ArduPilot needs GRIP_ENABLE=1 and a
 * GRIP_TYPE. droneengage_rpi_gpio can provide the same namespace from a pin
 * pulse ("payload_release"); configure one provider only.
 */

#include <atomic>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "ack_waiter.hpp"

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

            /// read "payload_provider" / "gripper_instance" from the module config
            void init (const Json_de& config);

            inline bool isEnabled () const { return m_enabled; }

            /// ns "payload" advert (release {}, released event, armed_pin state)
            Json_de buildAdvert (const std::string& ver) const;

            /// call once the advert is registered
            void onAdvertised ();

            /// CAPABILITY_INVOKE for ns "payload" (invoke worker thread)
            Json_de onCapabilityInvoke (const std::string& act, std::string& err);

            /// every COMMAND_ACK from CFCBMain::OnACK
            void onAck (const int command, const int result);

        private:

            Json_de release (std::string& err);

        private:

            bool m_enabled = false;
            int  m_instance = 1;
            std::atomic<bool> m_busy {false};
            CAckWaiter m_ack;
    };

}
}
}

#endif
