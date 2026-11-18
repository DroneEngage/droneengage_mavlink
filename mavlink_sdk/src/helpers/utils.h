#ifndef UTILS_H_
#define UTILS_H_

#include <sys/time.h>
#include <time.h>
#include <cstdint>

// GL-0201: these names are declared only. The single definition lives in
// de_common helpers/helpers.cpp - the SDK links the same object, so one
// clock path serves module and SDK and there is no ODR collision.
// wait_time_nsec rides the sim clock seam (GL-0189); the two readers use
// CLOCK_MONOTONIC / gettimeofday like the de_common originals did.

uint64_t get_time_usec();
uint64_t get_time_usec_monotonic();
int wait_time_nsec (const time_t& seconds, const long& nano_seconds);

#endif
