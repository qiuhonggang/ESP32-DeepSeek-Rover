#pragma once
#include <stdbool.h>

typedef enum { SONAR_PENDING, SONAR_DISTANCE, SONAR_OPEN, SONAR_FAULT, SONAR_STALE } sonar_state_t;

static inline sonar_state_t sonar_classify(bool idle_high, int width_us, bool echo_high)
{
    if (idle_high || echo_high || (width_us > 0 && width_us < 100)) return SONAR_FAULT;
    return width_us == 0 || width_us > 23500 ? SONAR_OPEN : SONAR_DISTANCE;
}

static inline bool sonar_can_guard(sonar_state_t state)
{
    return state == SONAR_DISTANCE || state == SONAR_OPEN;
}

static inline bool sonar_obstacle(sonar_state_t state, int cm, int minimum_cm)
{
    return state == SONAR_DISTANCE && cm < minimum_cm;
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
    const char *const names[] = {"pending", "distance", "open", "fault", "stale"};
    return names[state];
}
