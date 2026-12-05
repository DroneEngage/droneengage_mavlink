#include <atomic>
#include <cstdint>
#include <iostream>
#include <thread>

#include "../tracking/fcb_tracking_run_state.hpp"

using namespace de::fcb::tracking;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

bool test_status_transitions_and_track_gate ()
{
    std::cout << "Testing: status transitions control the track gate..." << std::endl;

    CTrackingRunState state;
    int prepare_calls = 0;
    int tracker_calls = 0;

    state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_ENABLED, 1000,
        [&] {
            ++prepare_calls;
        },
        [&] { return false; },
        [&] {
            ++tracker_calls;
        });

    ASSERT_TRUE(prepare_calls == 1);
    ASSERT_TRUE(tracker_calls == 1);
    ASSERT_TRUE(state.trackingRunning());
    ASSERT_FALSE(state.objectDetected());

    bool track_ran = false;
    ASSERT_FALSE(state.applyTrack(
        [] {},
        [&] {
            track_ran = true;
        }));
    ASSERT_FALSE(track_ran);

    state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_DETECTED, 2000,
        [] {},
        [&] { return false; },
        [&] {
            ++tracker_calls;
        });

    ASSERT_TRUE(state.trackingRunning());
    ASSERT_TRUE(state.objectDetected());
    ASSERT_TRUE(state.applyTrack(
        [] {},
        [&] {
            track_ran = true;
        }));
    ASSERT_TRUE(track_ran);

    track_ran = false;
    state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_STOPPED, 3000,
        [] {},
        [&] { return false; },
        [&] {
            ++tracker_calls;
        });

    ASSERT_FALSE(state.trackingRunning());
    ASSERT_FALSE(state.objectDetected());
    ASSERT_FALSE(state.applyTrack(
        [] {},
        [&] {
            track_ran = true;
        }));
    ASSERT_FALSE(track_ran);
    ASSERT_TRUE(tracker_calls == 3);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_lost_debounce_and_expiry ()
{
    std::cout << "Testing: LOST debounce holds and expires..." << std::endl;

    constexpr uint64_t start_us = 1000000;
    CTrackingRunState state;

    state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_DETECTED, start_us,
        [] {},
        [&] { return false; },
        [] {});

    int tracker_calls = 0;
    state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_LOST, start_us + 10,
        [] {},
        [&] { return true; },
        [&] {
            ++tracker_calls;
        });

    ASSERT_TRUE(tracker_calls == 1);
    ASSERT_FALSE(state.objectDetected());
    ASSERT_TRUE(state.trackingStatus(start_us + 10 + CTrackingRunState::LOST_HOLD_US - 1) ==
                TrackingTarget_STATUS_TRACKING_DETECTED);
    ASSERT_TRUE(state.trackingStatus(start_us + 10 + CTrackingRunState::LOST_HOLD_US) ==
                TrackingTarget_STATUS_TRACKING_LOST);

    CTrackingRunState immediate_state;
    immediate_state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_DETECTED, start_us,
        [] {},
        [&] { return false; },
        [] {});
    immediate_state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_LOST, start_us + 20,
        [] {},
        [&] { return false; },
        [] {});
    ASSERT_TRUE(immediate_state.trackingStatus(start_us + 20) ==
                TrackingTarget_STATUS_TRACKING_LOST);

    std::cout << "passed" << std::endl;
    return true;
}

struct CriticalProbe {
    std::atomic<int> inside{0};
    std::atomic<bool> overlapped{false};

    template <typename Callback>
    void run (Callback&& callback)
    {
        if (inside.fetch_add(1) != 0)
        {
            overlapped.store(true);
        }
        callback();
        inside.fetch_sub(1);
    }
};

struct ControllerModel {
    double gain = 0.5;
    double integral = 0.0;
    uint64_t ticks = 0;
    uint64_t resets = 0;
    uint64_t prepares = 0;
};

bool test_concurrent_reload_stop_and_message_paths_are_serialized ()
{
    std::cout << "Testing: concurrent reload, stop and message callbacks are serialized..." << std::endl;

    CTrackingRunState state;
    ControllerModel controller;
    CriticalProbe probe;
    std::atomic<bool> start{false};
    std::atomic<int> config_rewrites{0};
    std::atomic<int> status_callbacks{0};
    std::atomic<int> track_callbacks{0};

    state.applyStatusChanged(
        TrackingTarget_STATUS_TRACKING_DETECTED, 1,
        [] {},
        [&] { return false; },
        [] {});

    std::thread scheduler([&]() {
        while (!start.load()) std::this_thread::yield();
        for (int i = 0; i < 300; ++i)
        {
            state.runExclusive([&] {
                probe.run([&] {
                    controller.gain += 0.001;
                    controller.integral = 0.0;
                });
            });
            config_rewrites.fetch_add(1);

            if ((i % 20) == 0)
            {
                state.applyStatusChanged(
                    TrackingTarget_STATUS_TRACKING_STOPPED, static_cast<uint64_t>(i + 2),
                    [] {},
                    [&] { return false; },
                    [&] {
                        probe.run([&] {
                            controller.integral = 0.0;
                            ++controller.resets;
                        });
                        status_callbacks.fetch_add(1);
                    });
            }
        }
    });

    std::thread bus([&]() {
        while (!start.load()) std::this_thread::yield();
        for (int i = 0; i < 3000; ++i)
        {
            if ((i % 10) == 0)
            {
                state.applyStatusChanged(
                    TrackingTarget_STATUS_TRACKING_DETECTED, static_cast<uint64_t>(i + 2),
                    [] {},
                    [&] { return false; },
                    [&] {
                        probe.run([&] {
                            ++controller.resets;
                        });
                        status_callbacks.fetch_add(1);
                    });
            }

            state.applyTrack(
                [&] {
                    probe.run([&] {
                        ++controller.prepares;
                    });
                },
                [&] {
                    probe.run([&] {
                        controller.integral += controller.gain * 0.01;
                        ++controller.ticks;
                    });
                    track_callbacks.fetch_add(1);
                });
        }
    });

    start.store(true);
    scheduler.join();
    bus.join();

    ASSERT_FALSE(probe.overlapped.load());
    ASSERT_TRUE(config_rewrites.load() == 300);
    ASSERT_TRUE(status_callbacks.load() > 0);
    ASSERT_TRUE(track_callbacks.load() > 0);
    ASSERT_TRUE(controller.prepares == 3000);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int failures = 0;

    if (!test_status_transitions_and_track_gate()) ++failures;
    if (!test_lost_debounce_and_expiry()) ++failures;
    if (!test_concurrent_reload_stop_and_message_paths_are_serialized()) ++failures;

    if (failures == 0)
    {
        std::cout << "All tracking run-state race tests passed!" << std::endl;
        return 0;
    }

    std::cerr << failures << " test(s) failed" << std::endl;
    return 1;
}
