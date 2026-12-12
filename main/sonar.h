#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum { SONAR_PENDING, SONAR_DISTANCE, SONAR_OPEN, SONAR_FAULT, SONAR_STALE, SONAR_HELD } sonar_state_t;
enum { SONAR_RANGE_US = 23500, SONAR_STUCK_HIGH_US = 300000 };

static inline sonar_state_t sonar_classify(int width_us, bool echo_high, int64_t triggered_high_us)
{
    if (echo_high) {
        // A pulse known to have risen after our trigger can outlast the ranging window.
        if (triggered_high_us <= SONAR_RANGE_US) return SONAR_FAULT;
        return triggered_high_us < SONAR_STUCK_HIGH_US ? SONAR_OPEN : SONAR_HELD;
    }
    if (width_us > 0 && width_us < 100) return SONAR_FAULT;
    return width_us == 0 || width_us > SONAR_RANGE_US ? SONAR_OPEN : SONAR_DISTANCE;
}

static inline bool sonar_can_guard(sonar_state_t state)
{
    return state == SONAR_DISTANCE || state == SONAR_OPEN;
}

static inline bool sonar_obstacle(sonar_state_t state, int cm, int minimum_cm)
{
    return state == SONAR_DISTANCE && cm < minimum_cm;
}

static inline int sonar_voice_clearance(int stop_cm)
{
    // Allow for another range sample and braking when approaching a target.
    return stop_cm + 8;
}

static inline int sonar_approach_clearance(int stop_cm)
{
    int clearance = stop_cm + 8;
    return clearance < 25 ? 25 : clearance;
}

static inline int sonar_roam_clearance(int stop_cm)
{
    return stop_cm < 25 ? 25 : stop_cm;
}

static inline bool sonar_roam_can_turn(sonar_state_t state, int cm)
{
    return !sonar_obstacle(state, cm, 6);
}

static inline const char *sonar_state_name(sonar_state_t state)
{
    const char *const names[] = {"pending", "distance", "open", "fault", "stale", "held"};
    return names[state];
}
