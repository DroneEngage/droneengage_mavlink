#include "./de_common/helpers/helpers.hpp"
#include "./de_common/helpers/colors.hpp"
#include "fcb_traffic_optimizer.hpp"


using namespace de::fcb;


void CMavlinkTrafficOptimizer::init(const Json_de &mavlink_messages_config)
{
    std::lock_guard<std::mutex> lock(m_lock);
    // clear so a runtime re-apply (CONFIG_ACTION_APPLY_CONFIG) replaces the
    // whole table; insert() alone would keep stale timeout values.
    m_message.clear();
    for(auto it=mavlink_messages_config.begin();it!=mavlink_messages_config.end();++it){
        //std::cout << it.key() << std::endl;
        try
        {
            int message_id = std::stoi (it.key());
            const std::vector<int> values = it.value();
            T_MessageOptimizeCard card{};

            if (!values.empty())
            {
                const std::uint64_t last_timeout_usec = static_cast<std::uint64_t>(std::max(values.back(), 0)) * 1000ULL;
                for (int i = 0; i < OPTIMIZE_LEVELS; ++i)
                {
                    const std::uint64_t timeout_usec = (i < static_cast<int>(values.size())) ? (static_cast<std::uint64_t>(std::max(values[i], 0)) * 1000ULL) : last_timeout_usec;
                    card.timeout[i] = timeout_usec;
                }
            }
            m_message.insert(std::make_pair(message_id,card));
        }
        catch (const std::exception& e)
        {
            std::cout << _ERROR_CONSOLE_TEXT_ << "message_timeouts[" << it.key() << "] invalid, skipping: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }

    std::cout << _INFO_CONSOLE_TEXT << "Loaded " << m_message.size() << " traffic-optimization rules" << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CMavlinkTrafficOptimizer::initAuto(const Json_de &auto_config)
{
    std::lock_guard<std::mutex> lock(m_lock);
    try
    {
        if (auto_config.contains("stall_us"))
        {
            m_auto_stall_us = std::max(auto_config["stall_us"].get<std::int64_t>(), (std::int64_t)0);
        }
        if (auto_config.contains("up_after_stalls"))
        {
            m_auto_up_after_stalls = std::max(auto_config["up_after_stalls"].get<int>(), 1);
        }
        if (auto_config.contains("min_level"))
        {
            m_auto_min_level = std::min(std::max(auto_config["min_level"].get<int>(), (int)OPTIMIZE_LEVEL_0), (int)OPTIMIZE_LEVEL_3);
        }
        if (auto_config.contains("start_level"))
        {
            m_auto_start_level = std::min(std::max(auto_config["start_level"].get<int>(), (int)OPTIMIZE_LEVEL_0), (int)OPTIMIZE_LEVEL_3);
        }
        // keep start_level above the floor; if AUTO is already running, raise
        // the live effective level to the new min_level.
        m_auto_start_level = std::max(m_auto_start_level, m_auto_min_level);
        if (m_auto_mode && (m_optimization_level < m_auto_min_level))
        {
            m_optimization_level = m_auto_min_level;
        }
        if (auto_config.contains("down_after_ms") && auto_config["down_after_ms"].is_array())
        {
            const std::vector<std::int64_t> values = auto_config["down_after_ms"];
            const std::int64_t last_value = values.empty() ? m_auto_down_after_ms[OPTIMIZE_LEVELS - 1] : std::max(values.back(), (std::int64_t)0);
            for (int i = 0; i < OPTIMIZE_LEVELS; ++i)
            {
                m_auto_down_after_ms[i] = (i < (int)values.size()) ? std::max(values[i], (std::int64_t)0) : last_value;
            }
        }
        std::cout << _INFO_CONSOLE_TEXT << "AUTO optimization: stall_us=" << m_auto_stall_us
                  << " up_after_stalls=" << m_auto_up_after_stalls
                  << " min_level=" << m_auto_min_level
                  << " start_level=" << m_auto_start_level << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    catch (const std::exception& e)
    {
        std::cout << _ERROR_CONSOLE_TEXT_ << "auto_optimization invalid, using defaults: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
}

bool CMavlinkTrafficOptimizer::recordSendFeedback (const std::int64_t& send_result_us)
{
    if (!m_auto_mode.load(std::memory_order_acquire))
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(m_lock);

    // Re-check under the lock: setOptimizationLevel may have switched AUTO off
    // between the first check and the lock acquisition.
    if (!m_auto_mode.load(std::memory_order_relaxed))
    {
        return false;
    }

    const std::uint64_t now = get_time_usec_monotonic();
    if (m_auto_last_change_us == 0)
    {
        m_auto_last_change_us = now;
    }

    if ((send_result_us < 0) || (send_result_us >= m_auto_stall_us))
    {
        // send() blocked on a full kernel buffer or failed: the link cannot
        // drain fast enough, raise optimization (one level per streak).
        m_auto_stall_count += 1;
        m_auto_last_stall_us = now;
        if ((m_auto_stall_count >= m_auto_up_after_stalls) &&
            (m_optimization_level < OPTIMIZE_LEVEL_3))
        {
            m_optimization_level += 1;
            m_auto_stall_count = 0;
            m_auto_last_change_us = now;
#ifdef DEBUG
            std::cout << _LOG_CONSOLE_BOLD_TEXT << "AUTO optimization level UP -> "
                      << m_optimization_level << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
            return true;
        }
    }
    else
    {
        m_auto_stall_count = 0;
        if (m_optimization_level > m_auto_min_level)
        {
            const std::uint64_t dwell_us =
                (std::uint64_t)m_auto_down_after_ms[m_optimization_level] * 1000ULL;
            const std::uint64_t since = std::max(m_auto_last_change_us, m_auto_last_stall_us);
            if ((now - since) >= dwell_us)
            {
                m_optimization_level -= 1;
                m_auto_last_change_us = now;
#ifdef DEBUG
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "AUTO optimization level DOWN -> "
                          << m_optimization_level << _NORMAL_CONSOLE_TEXT_ << std::endl;
#endif
                return true;
            }
        }
    }

    return false;
}

bool CMavlinkTrafficOptimizer::shouldForwardThisMessage (const mavlink_message_t& mavlink_message)
{
    std::lock_guard<std::mutex> lock(m_lock);
    const std::uint64_t now = get_time_usec_monotonic();
    auto it = m_message.find(mavlink_message.msgid);
    if (it != m_message.end())
    {
        if ((now - it->second.time_of_last_sent_message) >= it->second.timeout[m_optimization_level])
        {
            it->second.time_of_last_sent_message = now;
            return true;
        }
        else
        {
            return false;
        }
    }   

    return true;
}