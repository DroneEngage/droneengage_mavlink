#ifndef FCB_BETAFLIGHT_CONTROL_H_
#define FCB_BETAFLIGHT_CONTROL_H_

/**
 * @file fcb_betaflight_control.hpp
 * @brief stock-Betaflight ANGLE control conversion and control-session
 *  policy (MV-0075). The conversion uses the configured control-rate
 *  curve, RC channel map, trims, directions and limits. The session emits
 *  only fresh MSP_SET_RAW_RC channel frames; it has no queue and no replay.
 */

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_pilot/fcb_de_pilot_fc_adapter.hpp"

namespace de
{
namespace fcb
{
namespace betaflight
{

constexpr uint32_t BETAFLIGHT_ARMING_DISABLED_FAILSAFE = 1U << 1;
constexpr uint32_t BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE = 1U << 2;

enum class BetaflightRatesType
{
    BETAFLIGHT = 0,
    RACEFLIGHT = 1,
    KISS = 2,
    ACTUAL = 3,
    QUICK = 4
};

struct BetaflightAxisRates
{
    // These numbers use the same scaling as the stock Betaflight CLI:
    // rc_rate 7, rate 67 and expo 0 are the 2026.12.2 defaults.
    double rc_rate = 7.0;
    double expo = 0.0;
    double rate = 67.0;
    double rate_limit_degs = 1998.0;
};

struct BetaflightRatesConfig
{
    BetaflightRatesType type = BetaflightRatesType::ACTUAL;
    std::array<BetaflightAxisRates, 3> axis {};
    bool quick_rates_rc_expo = false;
    bool yaw_control_reversed = false;
};

struct BetaflightChannelScale
{
    uint16_t min_us = 1000;
    uint16_t trim_us = 1500;
    uint16_t max_us = 2000;
    uint16_t deadband_us = 0;
    bool reversed = false;
};

struct BetaflightAuxChannel
{
    // Channel numbers are one-based positions in the MSP_SET_RAW_RC input
    // frame, not logical AERT indexes. With the stock AETR1234 map the
    // first four positions are roll, pitch, throttle and yaw.
    uint8_t channel = 0;
    uint16_t low_us = 1000;
    uint16_t high_us = 2000;
    bool enabled = false;
};

struct BetaflightControlConfig
{
    bool enabled = false;
    bool valid = true;
    std::string invalid_reason;

    uint8_t channel_count = 16;
    uint8_t roll_channel = 1;
    uint8_t pitch_channel = 2;
    uint8_t throttle_channel = 3;
    uint8_t yaw_channel = 4;
    uint16_t unused_channel_us = 1000;
    uint16_t disarmed_throttle_us = 1000;
    double angle_limit_deg = 60.0;

    // true: a pilot receiver owns the base input and BOXMSPOVERRIDE shares
    // only masked channels. false: FEATURE_RX_MSP uses this MSP stream as
    // the receiver input itself.
    bool shared_receiver = true;

    BetaflightChannelScale roll;
    BetaflightChannelScale pitch;
    BetaflightChannelScale throttle;
    BetaflightChannelScale yaw;
    BetaflightAuxChannel arm_aux;
    BetaflightAuxChannel angle_aux;
    BetaflightRatesConfig rates;
};

struct BetaflightControlReadback
{
    bool link_connected = false;
    bool angle_mode = false;
    bool armed = false;
    bool arming_disable_valid = false;
    uint32_t arming_disable_flags = 0;
};

BetaflightControlConfig betaflightControlConfigFromJson(
    const nlohmann::json &jsonConfig);
bool validateBetaflightControlConfig(
    const BetaflightControlConfig &config,
    std::string *reason = nullptr);

double betaflightApplyRates(
    const BetaflightRatesConfig &rates,
    const size_t axis,
    const double rc_command);
double betaflightMaxRate(
    const BetaflightRatesConfig &rates,
    const size_t axis);
double betaflightRatesInputForRate(
    const BetaflightRatesConfig &rates,
    const size_t axis,
    const double rate_degs);
double betaflightAngleInput(
    const BetaflightRatesConfig &rates,
    const size_t axis,
    const double angle_deg,
    const double angle_limit_deg);
double betaflightYawPwmDeflection(
    const BetaflightRatesConfig &rates,
    const double yaw_rate_clockwise_degs);
uint16_t betaflightChannelUs(
    const BetaflightChannelScale &scale,
    const double signed_deflection);

bool buildBetaflightControlFrame(
    const BetaflightControlConfig &config,
    const depilot::FCAttitudeDemand &demand,
    const bool arm_requested,
    const bool angle_requested,
    const BetaflightControlReadback &readback,
    std::vector<uint16_t> &channels_us);

class CBetaflightControlSession
{
public:
    using FrameWriter = std::function<bool(const std::vector<uint16_t> &channels_us)>;

    bool sendAttitudeDemand(
        const BetaflightControlConfig &config,
        const depilot::FCAttitudeDemand &demand,
        const BetaflightControlReadback &readback,
        const FrameWriter &writer);
    bool setArmed(
        const bool armed,
        const BetaflightControlConfig &config,
        const BetaflightControlReadback &readback,
        const FrameWriter &writer);
    bool setAngleMode(
        const bool angle_mode,
        const BetaflightControlConfig &config,
        const BetaflightControlReadback &readback,
        const FrameWriter &writer);
    void releaseAttitudeControl();

    bool controlBlocked() const { return m_blocked; }
    bool controlActive() const { return m_session_active; }
    bool armRequested() const { return m_arm_requested; }
    bool angleRequested() const { return m_angle_requested; }

private:
    bool writeControlFrame(
        const BetaflightControlConfig &config,
        const depilot::FCAttitudeDemand &demand,
        const BetaflightControlReadback &readback,
        const FrameWriter &writer);
    void updateSafety(const BetaflightControlConfig &config,
                      const BetaflightControlReadback &readback);

private:
    bool m_session_active = false;
    bool m_blocked = false;
    bool m_link_was_connected = false;
    bool m_angle_confirmed = false;
    bool m_armed_confirmed = false;
    bool m_receiver_healthy_seen = false;
    bool m_receiver_ready_for_arm = false;
    bool m_arm_requested = false;
    bool m_angle_requested = false;
};

} // namespace betaflight
} // namespace fcb
} // namespace de

#endif // FCB_BETAFLIGHT_CONTROL_H_
