#ifndef FCB_DE_PILOT_BF_HEIGHT_HOLD_H_
#define FCB_DE_PILOT_BF_HEIGHT_HOLD_H_

/**
 * @file fcb_de_pilot_bf_height_hold.hpp
 * @brief height hold for a zero climb demand on stock Betaflight (MV-0079).
 *
 *  The Betaflight altitude loop controls climb speed only. Stock
 *  Betaflight also reports a vario below 0.1 m/s as zero, so a zero climb
 *  demand lets a slow sink go unseen. This step keeps the height at which
 *  the zero demand started and turns the height error into a small climb
 *  demand for that loop. Keep the gain low: in SITL, a gain of 0.5 gave
 *  a swing above 0.5 m, and more damping from the height samples made the
 *  swing grow.
 */

#include <algorithm>
#include <cmath>

#include "fcb_de_pilot_fc_adapter.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

class CBetaflightHeightHold
{
public:
    static constexpr double GAIN_PER_S = 0.25;
    static constexpr double MAX_CLIMB_RATE_MS = 0.5;
    // Below this height the craft can stand on the ground. A barometer
    // drift must not become a climb demand there.
    static constexpr double MIN_HOLD_HEIGHT_M = 1.0;

    void reset()
    {
        m_holding = false;
        m_target_m = 0.0;
    }

    /** @brief the climb rate that the altitude loop must follow. */
    double climbRateMs(const double demand_climb_rate_ms,
                       const FCAdapterScalarFeedback &altitude_m)
    {
        if (demand_climb_rate_ms != 0.0)
        {
            reset();
            return demand_climb_rate_ms;
        }

        // The loop freezes its throttle without a height, so keep the target.
        if (!altitude_m.valid || !std::isfinite(altitude_m.value)) return 0.0;

        if (!m_holding)
        {
            if (altitude_m.value < MIN_HOLD_HEIGHT_M) return 0.0;
            m_holding = true;
            m_target_m = altitude_m.value;
        }

        const double rate_ms = GAIN_PER_S * (m_target_m - altitude_m.value);
        return std::max(-MAX_CLIMB_RATE_MS,
                        std::min(MAX_CLIMB_RATE_MS, rate_ms));
    }

    bool holding() const { return m_holding; }
    double targetM() const { return m_target_m; }

private:
    bool m_holding = false;
    double m_target_m = 0.0;
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_BF_HEIGHT_HOLD_H_
