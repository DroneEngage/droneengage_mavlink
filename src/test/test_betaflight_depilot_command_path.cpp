/**
 * @file test_betaflight_depilot_command_path.cpp
 * @brief tests the ChangeAltitude and DoYAW dispatch order in
 *  fcb_andruav_message_parser.cpp. The production helper validates the
 *  command fields first, uses the active DE-Pilot path next, and uses the
 *  controller-capability refusal only when DE-Pilot is not active.
 */
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <map>
#include <string>

static int depilot_change_altitude_calls = 0;
static double depilot_altitude = 0.0;
static bool depilot_change_altitude_enqueue = false;
static int depilot_set_yaw_calls = 0;
static double depilot_target_angle = 0.0;
static double depilot_turn_rate = 0.0;
static bool depilot_clockwise = false;
static bool depilot_relative = false;
static int depilot_set_active_calls = 0;
static int depilot_stabilize_calls = 0;
static int depilot_tracking_calls = 0;

static int mavlink_change_altitude_calls = 0;
static double mavlink_change_altitude_value = 0.0;
static int mavlink_takeoff_calls = 0;
static double mavlink_takeoff_value = 0.0;
static int mavlink_set_yaw_calls = 0;
static double mavlink_target_angle = 0.0;
static double mavlink_turn_rate = 0.0;
static bool mavlink_clockwise = false;
static bool mavlink_relative = false;

// Use a small test double for the DE-Pilot singleton. The real manager owns
// the module facade and the operation objects; neither is needed here.
#define FCB_DE_PILOT_MANAGER_H_
namespace de
{
namespace fcb
{
namespace depilot
{

class CDEPilotManager
{
public:
    static CDEPilotManager &getInstance()
    {
        static CDEPilotManager instance;
        return instance;
    }

    bool getActive() const
    {
        return m_active;
    }

    void setActive(const bool active)
    {
        ++depilot_set_active_calls;
        m_active = active;
    }

    void do_ChangeAltitude(const double target_altitude, const bool enqueue = false)
    {
        ++depilot_change_altitude_calls;
        depilot_altitude = target_altitude;
        depilot_change_altitude_enqueue = enqueue;
    }

    void do_SetYaw(const double angle, const double rate,
                   const bool is_clockwise, const bool is_relative)
    {
        ++depilot_set_yaw_calls;
        depilot_target_angle = angle;
        depilot_turn_rate = rate;
        depilot_clockwise = is_clockwise;
        depilot_relative = is_relative;
    }

    void do_Stabilize(const uint64_t duration_ms = 0, const bool enqueue = false)
    {
        (void)duration_ms;
        (void)enqueue;
        ++depilot_stabilize_calls;
    }

    void do_Stabilize(const bool enqueue)
    {
        (void)enqueue;
        ++depilot_stabilize_calls;
    }

    void do_Tracking(const bool enqueue = false)
    {
        (void)enqueue;
        ++depilot_tracking_calls;
    }

    int getCurrentOperation() const
    {
        return 0;
    }

private:
    bool m_active = false;
};

} // namespace depilot
} // namespace fcb
} // namespace de

// CVehicle owns a telemetry-log member. Replace that member type with a
// lightweight test type so the command-path test does not open file streams.
#define MAVLINK_TLOG_HPP_
namespace mavlinksdk
{
namespace tlog
{

class CMavlinkTlog
{
public:
    CMavlinkTlog() = default;
    ~CMavlinkTlog() = default;
};

} // namespace tlog
} // namespace mavlinksdk

// CVehicle has no test setter for m_is_flying. Expose the protected member
// only in this test translation unit so both direct MAVLink branches run.
#define protected public
#include "../../mavlink_sdk/src/vehicle.h"
#undef protected

#include "../fcb_andruav_message_parser.cpp"

namespace mavlinksdk
{

CVehicle::CVehicle()
{
}

CMavlinkSDK::~CMavlinkSDK()
{
}

void CMavlinkSDK::OnMessageReceived(const mavlink_message_t &mavlink_message)
{
    (void)mavlink_message;
}

void CMavlinkSDK::OnConnected(const bool &connected)
{
    (void)connected;
}

namespace comm
{

CMavlinkCommunicator::~CMavlinkCommunicator()
{
}

} // namespace comm

void CMavlinkCommand::changeAltitude(const float &altitude) const
{
    ++mavlink_change_altitude_calls;
    mavlink_change_altitude_value = altitude;
}

void CMavlinkCommand::takeOff(const float &altitude) const
{
    ++mavlink_takeoff_calls;
    mavlink_takeoff_value = altitude;
}

void CMavlinkCommand::setYawCondition(const double &target_angle,
                                      const double &turn_rate,
                                      const bool &is_clock_wise,
                                      const bool &is_relative) const
{
    ++mavlink_set_yaw_calls;
    mavlink_target_angle = target_angle;
    mavlink_turn_rate = turn_rate;
    mavlink_clockwise = is_clock_wise;
    mavlink_relative = is_relative;
}

} // namespace mavlinksdk

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))
#define ASSERT_NEAR(val1, val2, tol) ASSERT_TRUE(std::abs((val1) - (val2)) <= (tol))

static void resetCommandSpies()
{
    depilot_change_altitude_calls = 0;
    depilot_altitude = 0.0;
    depilot_change_altitude_enqueue = false;
    depilot_set_yaw_calls = 0;
    depilot_target_angle = 0.0;
    depilot_turn_rate = 0.0;
    depilot_clockwise = false;
    depilot_relative = false;
    depilot_set_active_calls = 0;
    depilot_stabilize_calls = 0;
    depilot_tracking_calls = 0;

    mavlink_change_altitude_calls = 0;
    mavlink_change_altitude_value = 0.0;
    mavlink_takeoff_calls = 0;
    mavlink_takeoff_value = 0.0;
    mavlink_set_yaw_calls = 0;
    mavlink_target_angle = 0.0;
    mavlink_turn_rate = 0.0;
    mavlink_clockwise = false;
    mavlink_relative = false;

    de::fcb::depilot::CDEPilotManager::getInstance().setActive(false);
    depilot_set_active_calls = 0;
    mavlinksdk::CVehicle::getInstance().m_is_flying = false;
}

static Json_de makeAltitudeCommand()
{
    Json_de cmd;
    cmd["a"] = static_cast<unsigned int>(8);
    return cmd;
}

static Json_de makeYawCommand()
{
    Json_de cmd;
    cmd["A"] = 90;
    cmd["R"] = 45;
    cmd["C"] = true;
    cmd["L"] = false;
    return cmd;
}

// The parser builds the error as "Command refused: " + the reason from
// CFCBMain, which is "Betaflight does not support " + the capability name.
// Pin both parts, so that the text a GCS shows stays the same.
static bool betaflightRefusesWithName(
    const de::fcb::betaflight::CommandCapability capability,
    const std::string &name)
{
    return !de::fcb::betaflight::betaflightCommandSupported(capability) &&
        (name == de::fcb::betaflight::commandCapabilityName(capability));
}

static bool test_change_altitude_depilot_active_betaflight()
{
    std::cout << "Testing: Betaflight DE-Pilot active ChangeAltitude reaches DE-Pilot..." << std::endl;

    resetCommandSpies();
    de::fcb::depilot::CDEPilotManager::getInstance().setActive(true);

    bool refusal_called = false;
    de::fcb::parser_detail::executeChangeAltitudeCommand(
        makeAltitudeCommand(),
        [&refusal_called]() {
            refusal_called = true;
            return true;
        });

    ASSERT_EQ(1, depilot_change_altitude_calls);
    ASSERT_NEAR(8.0, depilot_altitude, 0.0001);
    ASSERT_FALSE(refusal_called);
    ASSERT_EQ(0, mavlink_change_altitude_calls);
    ASSERT_EQ(0, mavlink_takeoff_calls);
    return true;
}

static bool test_change_altitude_depilot_inactive_betaflight_refuses()
{
    std::cout << "Testing: Betaflight DE-Pilot inactive ChangeAltitude refuses..." << std::endl;

    ASSERT_TRUE(betaflightRefusesWithName(
        de::fcb::betaflight::CommandCapability::ALTITUDE_CHANGE, "altitude change"));

    resetCommandSpies();

    int refusal_calls = 0;
    de::fcb::parser_detail::executeChangeAltitudeCommand(
        makeAltitudeCommand(),
        [&refusal_calls]() {
            ++refusal_calls;
            return true;
        });

    ASSERT_EQ(0, depilot_change_altitude_calls);
    ASSERT_EQ(1, refusal_calls);
    ASSERT_EQ(0, mavlink_change_altitude_calls);
    ASSERT_EQ(0, mavlink_takeoff_calls);
    return true;
}

static bool test_change_altitude_supported_family_keeps_direct_path()
{
    std::cout << "Testing: supported controller keeps direct ChangeAltitude path..." << std::endl;

    resetCommandSpies();
    mavlinksdk::CVehicle::getInstance().m_is_flying = true;

    int refusal_calls = 0;
    de::fcb::parser_detail::executeChangeAltitudeCommand(
        makeAltitudeCommand(),
        [&refusal_calls]() {
            ++refusal_calls;
            return false;
        });

    ASSERT_EQ(1, refusal_calls);
    ASSERT_EQ(1, mavlink_change_altitude_calls);
    ASSERT_NEAR(8.0, mavlink_change_altitude_value, 0.0001);
    ASSERT_EQ(0, mavlink_takeoff_calls);
    ASSERT_EQ(0, depilot_change_altitude_calls);

    resetCommandSpies();
    mavlinksdk::CVehicle::getInstance().m_is_flying = false;
    refusal_calls = 0;
    de::fcb::parser_detail::executeChangeAltitudeCommand(
        makeAltitudeCommand(),
        [&refusal_calls]() {
            ++refusal_calls;
            return false;
        });

    ASSERT_EQ(1, refusal_calls);
    ASSERT_EQ(0, mavlink_change_altitude_calls);
    ASSERT_EQ(1, mavlink_takeoff_calls);
    ASSERT_NEAR(8.0, mavlink_takeoff_value, 0.0001);
    ASSERT_EQ(0, depilot_change_altitude_calls);
    return true;
}

static bool test_change_altitude_validates_before_any_action()
{
    std::cout << "Testing: ChangeAltitude validates before any action..." << std::endl;

    resetCommandSpies();
    de::fcb::depilot::CDEPilotManager::getInstance().setActive(true);

    int refusal_calls = 0;
    de::fcb::parser_detail::executeChangeAltitudeCommand(
        Json_de::object(),
        [&refusal_calls]() {
            ++refusal_calls;
            return true;
        });

    ASSERT_EQ(0, depilot_change_altitude_calls);
    ASSERT_EQ(0, refusal_calls);
    ASSERT_EQ(0, mavlink_change_altitude_calls);
    ASSERT_EQ(0, mavlink_takeoff_calls);
    return true;
}

static bool test_do_yaw_depilot_active_betaflight()
{
    std::cout << "Testing: Betaflight DE-Pilot active DoYAW reaches DE-Pilot..." << std::endl;

    resetCommandSpies();
    de::fcb::depilot::CDEPilotManager::getInstance().setActive(true);

    bool refusal_called = false;
    de::fcb::parser_detail::executeDoYawCommand(
        makeYawCommand(),
        [&refusal_called]() {
            refusal_called = true;
            return true;
        });

    ASSERT_EQ(1, depilot_set_yaw_calls);
    ASSERT_NEAR(90.0, depilot_target_angle, 0.0001);
    ASSERT_NEAR(45.0, depilot_turn_rate, 0.0001);
    ASSERT_TRUE(depilot_clockwise);
    ASSERT_FALSE(depilot_relative);
    ASSERT_FALSE(refusal_called);
    ASSERT_EQ(0, mavlink_set_yaw_calls);
    return true;
}

static bool test_do_yaw_depilot_inactive_betaflight_refuses()
{
    std::cout << "Testing: Betaflight DE-Pilot inactive DoYAW refuses..." << std::endl;

    ASSERT_TRUE(betaflightRefusesWithName(
        de::fcb::betaflight::CommandCapability::YAW, "yaw"));

    resetCommandSpies();

    int refusal_calls = 0;
    de::fcb::parser_detail::executeDoYawCommand(
        makeYawCommand(),
        [&refusal_calls]() {
            ++refusal_calls;
            return true;
        });

    ASSERT_EQ(0, depilot_set_yaw_calls);
    ASSERT_EQ(1, refusal_calls);
    ASSERT_EQ(0, mavlink_set_yaw_calls);
    return true;
}

static bool test_do_yaw_supported_family_keeps_direct_path()
{
    std::cout << "Testing: supported controller keeps direct DoYAW path..." << std::endl;

    resetCommandSpies();

    int refusal_calls = 0;
    de::fcb::parser_detail::executeDoYawCommand(
        makeYawCommand(),
        [&refusal_calls]() {
            ++refusal_calls;
            return false;
        });

    ASSERT_EQ(1, refusal_calls);
    ASSERT_EQ(1, mavlink_set_yaw_calls);
    ASSERT_NEAR(90.0, mavlink_target_angle, 0.0001);
    ASSERT_NEAR(45.0, mavlink_turn_rate, 0.0001);
    ASSERT_TRUE(mavlink_clockwise);
    ASSERT_FALSE(mavlink_relative);
    ASSERT_EQ(0, depilot_set_yaw_calls);
    return true;
}

static bool test_do_yaw_validates_before_any_action()
{
    std::cout << "Testing: DoYAW validates before any action..." << std::endl;

    resetCommandSpies();
    de::fcb::depilot::CDEPilotManager::getInstance().setActive(true);

    Json_de cmd = makeYawCommand();
    cmd.erase("R");
    int refusal_calls = 0;
    de::fcb::parser_detail::executeDoYawCommand(
        cmd,
        [&refusal_calls]() {
            ++refusal_calls;
            return true;
        });

    ASSERT_EQ(0, depilot_set_yaw_calls);
    ASSERT_EQ(0, refusal_calls);
    ASSERT_EQ(0, mavlink_set_yaw_calls);
    return true;
}

static std::string readTextFile(const std::string &relative_path)
{
    const std::string path = std::string(DE_TEST_SOURCE_ROOT) + "/" + relative_path;
    FILE *file = std::fopen(path.c_str(), "rb");
    if (file == nullptr) return std::string();

    std::string contents;
    char buffer[4096];
    size_t read_count = 0;
    while ((read_count = std::fread(buffer, 1, sizeof(buffer), file)) > 0)
    {
        contents.append(buffer, read_count);
    }
    std::fclose(file);
    return contents;
}

static bool test_production_cases_use_the_tested_helpers()
{
    std::cout << "Testing: parser cases use the tested helpers..." << std::endl;

    const std::string source = readTextFile("src/fcb_andruav_message_parser.cpp");
    ASSERT_FALSE(source.empty());

    const size_t altitude_case = source.find("case TYPE_AndruavMessage_ChangeAltitude");
    const size_t altitude_case_end = source.find("case TYPE_AndruavMessage_Land", altitude_case);
    ASSERT_TRUE(altitude_case != std::string::npos);
    ASSERT_TRUE(altitude_case_end != std::string::npos);
    const std::string altitude_branch = source.substr(
        altitude_case, altitude_case_end - altitude_case);
    ASSERT_TRUE(altitude_branch.find("parser_detail::executeChangeAltitudeCommand") != std::string::npos);
    ASSERT_TRUE(altitude_branch.find("betaflight::CommandCapability::ALTITUDE_CHANGE") != std::string::npos);

    const size_t yaw_case = source.find("case TYPE_AndruavMessage_DoYAW");
    const size_t yaw_case_end = source.find("case TYPE_AndruavMessage_ChangeSpeed", yaw_case);
    ASSERT_TRUE(yaw_case != std::string::npos);
    ASSERT_TRUE(yaw_case_end != std::string::npos);
    const std::string yaw_branch = source.substr(
        yaw_case, yaw_case_end - yaw_case);
    ASSERT_TRUE(yaw_branch.find("parser_detail::executeDoYawCommand") != std::string::npos);
    ASSERT_TRUE(yaw_branch.find("betaflight::CommandCapability::YAW") != std::string::npos);
    return true;
}

#define RUN_TEST(test_func) \
    do { \
        if (!(test_func)()) { \
            std::cerr << "Test failed: " << #test_func << std::endl; \
            ++failures; \
        } \
    } while(0)

int main()
{
    int failures = 0;

    RUN_TEST(test_change_altitude_depilot_active_betaflight);
    RUN_TEST(test_change_altitude_depilot_inactive_betaflight_refuses);
    RUN_TEST(test_change_altitude_supported_family_keeps_direct_path);
    RUN_TEST(test_change_altitude_validates_before_any_action);
    RUN_TEST(test_do_yaw_depilot_active_betaflight);
    RUN_TEST(test_do_yaw_depilot_inactive_betaflight_refuses);
    RUN_TEST(test_do_yaw_supported_family_keeps_direct_path);
    RUN_TEST(test_do_yaw_validates_before_any_action);
    RUN_TEST(test_production_cases_use_the_tested_helpers);

    if (failures == 0)
    {
        std::cout << "test_betaflight_depilot_command_path: all checks passed" << std::endl;
    }
    return failures == 0 ? 0 : 1;
}
