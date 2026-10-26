/**
 * @file test_fc_io.cpp
 * @brief B9 (MV-0020): the "fc_io" surface - fc_io_pins parsing, the
 *        verb table (relay on/off/toggle/pulse, servo on/off/set), edge
 *        facts went_on/went_off/changed {v,src}, rc-input debounce with
 *        silent baseline, command dedupe key and the ns "fc_io" advert
 *        shape (resources, event_patterns, per-resource actions with
 *        claim:"action").
 */

#include <iostream>

#include "../fc_io/fc_io_caps.hpp"
#include "../fc_io/fc_io_events.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

using namespace de::fcb::fcio;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static const Json_de CFG = Json_de::parse(R"({
    "fc_io_pins": [
        { "kind": "relay", "index": 0 },
        { "name": "winch", "kind": "relay", "index": 1, "active_low": true, "pulse_ms": 750 },
        { "kind": "servo", "index": 9, "min_us": 1000, "max_us": 2000, "on_width": 1500 },
        { "name": "rc_7",  "kind": "rc", "index": 7, "threshold": 1700, "debounce_ms": 50 },
        { "name": "write", "kind": "relay", "index": 2 },
        { "name": "bad name", "kind": "relay", "index": 3 },
        { "name": "winch", "kind": "relay", "index": 4 },
        { "kind": "wheel", "index": 5 },
        { "kind": "rc", "index": 99 }
    ]
})");

static void testSurfaces ()
{
    std::vector<std::string> warnings;
    const auto surfaces = fcioBuildSurfaces(CFG["fc_io_pins"], warnings);

    // usable: relay_0, winch, servo_9, rc_7, write, relay_3 (bad name -> fallback)
    // skipped: duplicate winch, unknown kind wheel, rc index 99 out of range
    CHECK(surfaces.size() == 6, "six usable surfaces, got " + std::to_string(surfaces.size()));
    if (surfaces.size() < 6) return;

    CHECK(surfaces[0].key == "relay_0" && surfaces[0].kind == FCIO_SURFACE::RELAY_OUT,
          "relay index 0 -> key relay_0");
    CHECK(surfaces[1].key == "winch" && surfaces[1].active_low
          && surfaces[1].pulse_ms == 750, "named relay keeps options");
    CHECK(surfaces[2].key == "servo_9" && surfaces[2].kind == FCIO_SURFACE::SERVO_PWM
          && surfaces[2].min_us == 1000 && surfaces[2].max_us == 2000
          && surfaces[2].on_us == 1500, "servo keeps range + on_width");
    CHECK(surfaces[3].key == "rc_7" && surfaces[3].kind == FCIO_SURFACE::RC_IN
          && surfaces[3].index == 7 && surfaces[3].threshold_us == 1700 && surfaces[3].debounce_ms == 50,
          "rc keeps threshold + debounce");
    CHECK(surfaces[4].key == "write", "reserved key keeps its surface");
    CHECK(surfaces[5].key == "relay_3", "bad name falls back to relay_3");

    bool warned = false;
    for (const auto& w : warnings) if (w.find("reserved") != std::string::npos) warned = true;
    CHECK(warned, "reserved key warned");
}

static void testEventName ()
{
    std::string key, verb;
    CHECK(fcioParseEventName("fc_io.relay_0.pulse", key, verb)
          && key == "relay_0" && verb == "pulse", "parse fc_io.relay_0.pulse");
    CHECK(!fcioParseEventName("gpio.relay_0.pulse", key, verb), "other ns rejected");
    CHECK(!fcioParseEventName("fc_io.relay_0", key, verb), "missing verb rejected");
    CHECK(!fcioParseEventName("fc_io..pulse", key, verb), "empty key rejected");
}

static void testRelayPlan ()
{
    FCIO_SURFACE relay;
    relay.kind = FCIO_SURFACE::RELAY_OUT;
    relay.active_low = false;
    relay.pulse_ms = 500;

    std::string why;
    auto op = fcioPlanCommand(relay, 0, "on", Json_de::object(), why);
    CHECK(op.has_value() && op->op == FCIO_WRITE_OP::WRITE_LEVEL && op->value == 1,
          "relay on -> wire 1");
    op = fcioPlanCommand(relay, 1, "toggle", Json_de::object(), why);
    CHECK(op.has_value() && op->value == 0, "toggle from on -> wire 0");
    op = fcioPlanCommand(relay, 0, "pulse", {{"ms", 250}}, why);
    CHECK(op.has_value() && op->op == FCIO_WRITE_OP::PULSE && op->pulse_ms == 250,
          "pulse {ms:250}");
    op = fcioPlanCommand(relay, 0, "pulse", Json_de::object(), why);
    CHECK(op.has_value() && op->pulse_ms == 500, "pulse default = configured pulse_ms");
    op = fcioPlanCommand(relay, 0, "pulse", {{"ms", 9999}}, why);
    CHECK(!op.has_value(), "pulse ms out of range refused");
    op = fcioPlanCommand(relay, 0, "set", {{"v", 3}}, why);
    CHECK(!op.has_value(), "set is not a relay verb");

    relay.active_low = true;
    op = fcioPlanCommand(relay, 0, "on", Json_de::object(), why);
    CHECK(op.has_value() && op->value == 0, "active_low on -> wire 0");
    op = fcioPlanCommand(relay, 0, "off", Json_de::object(), why);
    CHECK(op.has_value() && op->value == 1, "active_low off -> wire 1");
}

static void testServoPlan ()
{
    FCIO_SURFACE servo;
    servo.kind = FCIO_SURFACE::SERVO_PWM;
    servo.min_us = 1000; servo.max_us = 2000; servo.on_us = 1500;

    std::string why;
    auto op = fcioPlanCommand(servo, 0, "set", {{"v", 512}}, why);
    CHECK(op.has_value() && op->op == FCIO_WRITE_OP::WRITE_PWM && op->value == 512,
          "set {v:512} kept abstract");
    op = fcioPlanCommand(servo, 0, "set", {{"v", 2048}}, why);
    CHECK(!op.has_value(), "set v > 1024 refused");
    op = fcioPlanCommand(servo, 0, "set", Json_de::object(), why);
    CHECK(!op.has_value(), "set without v refused");
    op = fcioPlanCommand(servo, 0, "off", Json_de::object(), why);
    CHECK(op.has_value() && op->value == 0, "off -> width 0");
    op = fcioPlanCommand(servo, 0, "on", Json_de::object(), why);
    // on_width 1500 in 1000..2000 -> abstract ~512
    CHECK(op.has_value() && op->value >= 500 && op->value <= 524,
          "on -> on_width mapped back to abstract width");

    servo.on_us = 0;
    op = fcioPlanCommand(servo, 0, "on", Json_de::object(), why);
    CHECK(!op.has_value(), "servo on with no on_width refused");
    op = fcioPlanCommand(servo, 0, "pulse", {{"ms", 100}}, why);
    CHECK(!op.has_value(), "pulse is not a servo verb");

    // µs mapping on the wire
    servo.on_us = 1500;
    CHECK(fcioServoUs(servo, 0) == 1000, "v 0 -> min_us");
    CHECK(fcioServoUs(servo, 1024) == 2000, "v 1024 -> max_us");
    CHECK(fcioServoUs(servo, 512) >= 1495 && fcioServoUs(servo, 512) <= 1505,
          "v 512 ~ mid range");
}

static void testEdges ()
{
    FCIO_SURFACE relay;
    relay.kind = FCIO_SURFACE::RELAY_OUT;
    relay.active_low = false;

    auto facts = fcioEdgeEvents(relay, {0, 1, CAUSE_INVOKE});
    CHECK(facts.size() == 1 && facts[0].first == "went_on"
          && facts[0].second["v"] == 1 && facts[0].second["src"] == "invoke",
          "0->1 relay went_on {v:1,src:invoke}");
    facts = fcioEdgeEvents(relay, {1, 0, CAUSE_PULSE});
    CHECK(facts.size() == 1 && facts[0].first == "went_off"
          && facts[0].second["src"] == "pulse", "1->0 relay went_off src pulse");
    facts = fcioEdgeEvents(relay, {1, 1, CAUSE_EVENT});
    CHECK(facts.empty(), "no edge -> no fact");

    FCIO_SURFACE servo;
    servo.kind = FCIO_SURFACE::SERVO_PWM;
    facts = fcioEdgeEvents(servo, {0, 512, CAUSE_EVENT});
    CHECK(facts.size() == 1 && facts[0].first == "went_on"
          && facts[0].second["v"] == 512, "servo 0->512 went_on v=width");
    facts = fcioEdgeEvents(servo, {512, 700, CAUSE_EVENT});
    CHECK(facts.size() == 1 && facts[0].first == "changed"
          && facts[0].second["v"] == 700, "servo 512->700 changed");
    facts = fcioEdgeEvents(servo, {512, 0, CAUSE_EVENT});
    CHECK(facts.size() == 1 && facts[0].first == "went_off", "servo ->0 went_off");

    CHECK(std::string(fcioCauseName(CAUSE_EMERGENCY)) == "emergency",
          "emergency src name");
    CHECK(std::string(fcioCauseName(CAUSE_INPUT)) == "input", "input src name");
}

static void testRcInput ()
{
    FCIO_SURFACE rc;
    rc.kind = FCIO_SURFACE::RC_IN;
    rc.threshold_us = 1700;

    CHECK(fcioRcLevel(rc, 1600) == 0 && fcioRcLevel(rc, 1800) == 1,
          "rc level vs threshold");

    std::string why;
    CHECK(!fcioPlanCommand(rc, 0, "on", Json_de::object(), why).has_value(),
          "rc input takes no commands");

    DEBOUNCE d;
    // first reading is the silent baseline - even a high one emits nothing
    CHECK(fcioDebounce(d, 1, 1000, 50) == DEBOUNCE_BASELINE, "first reading = baseline");
    // a held new level within the window is not an edge yet
    CHECK(fcioDebounce(d, 0, 1010, 50) == DEBOUNCE_NONE, "inside window no edge");
    CHECK(fcioDebounce(d, 0, 1040, 50) == DEBOUNCE_NONE, "still inside window");
    // past the window the stable level flips -> edge
    CHECK(fcioDebounce(d, 0, 1060, 50) == DEBOUNCE_EDGE, "past window -> edge");
    // flapping back inside the window resets the candidate
    CHECK(fcioDebounce(d, 1, 1070, 50) == DEBOUNCE_NONE, "flap back no edge");
}

static void testDedupe ()
{
    CHECK(fcioDedupeKey("fc_io.r.on", "1-2") == "fc_io.r.on|1-2", "dedupe d|n");
    CNonceRing ring(4);
    CHECK(!ring.seen("a|1"), "ring miss");
    ring.add("a|1");
    CHECK(ring.seen("a|1"), "ring hit");
    ring.add("b|1"); ring.add("c|1"); ring.add("d|1"); ring.add("e|1");
    CHECK(!ring.seen("a|1"), "ring evicts oldest past capacity");
    CHECK(ring.seen("e|1"), "ring keeps newest");
}

static void testAdvert ()
{
    std::vector<std::string> warnings;
    const auto surfaces = fcioBuildSurfaces(CFG["fc_io_pins"], warnings);
    warnings.clear();
    const Json_de advert = fcioBuildAdvert(surfaces, "1.0-test", warnings);

    CHECK(advert["schema"] == "de.cap/1", "advert schema");
    CHECK(advert["ns"] == "fc_io", "advert ns");
    CHECK(advert["module"] == "droneengage_mavlink", "advert module");
    {
        std::string schema_err;
        CHECK(de::comm::capValidateAdvert(advert, schema_err),
              "advert passes the cap_schema validator: " + schema_err);
    }

    CHECK(advert["actions"].contains("write"), "generic write action");
    CHECK(advert["actions"].contains("pulse"), "generic pulse action");
    CHECK(advert["actions"].contains("relay_0"), "per-resource relay action");
    CHECK(advert["actions"]["relay_0"]["claim"] == "action", "relay action claim");
    CHECK(advert["actions"]["relay_0"]["params"].contains("on"), "relay action on param");
    CHECK(advert["actions"]["relay_0"]["params"].contains("pulse_ms"),
          "relay action pulse_ms param");
    CHECK(advert["actions"].contains("servo_9")
          && advert["actions"]["servo_9"]["params"]["pwm"]["max"] == 1024,
          "servo action pwm 0..1024");
    CHECK(!advert["actions"].contains("rc_7"), "rc input gets no action");
    CHECK(!advert["actions"].contains("write")
          || advert["actions"]["write"]["params"].contains("pin"),
          "reserved 'write' stayed the generic action");

    CHECK(advert["resources"]["relay_0"] == "out", "relay resource class out");
    CHECK(advert["resources"]["servo_9"] == "pwm", "servo resource class pwm");
    CHECK(advert["resources"]["rc_7"] == "in", "rc resource class in");

    CHECK(advert["event_patterns"]["*.on"]["kind"] == "command", "*.on command");
    CHECK(advert["event_patterns"]["*.on"]["res"]
              == Json_de::parse("[\"out\",\"pwm\"]"), "*.on res out+pwm");
    CHECK(advert["event_patterns"]["*.set"]["res"] == Json_de::parse("[\"pwm\"]"),
          "*.set res pwm");
    CHECK(advert["event_patterns"]["*.went_on"]["kind"] == "fact", "went_on fact");
    CHECK(advert["event_patterns"]["*.changed"]["res"] == Json_de::parse("[\"pwm\"]"),
          "changed fact pwm only");
    CHECK(advert["state"].contains("rc_7"), "state lists rc resource");
}

int main ()
{
    testSurfaces();
    testEventName();
    testRelayPlan();
    testServoPlan();
    testEdges();
    testRcInput();
    testDedupe();
    testAdvert();

    if (failures == 0)
    {
        std::cout << "PASS: test_fc_io" << std::endl;
        return 0;
    }
    std::cerr << failures << " failure(s)" << std::endl;
    return 1;
}
