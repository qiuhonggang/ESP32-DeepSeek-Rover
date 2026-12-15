#pragma once
#include <stdbool.h>
#include <stdint.h>

// Retain only across warm resets. A successful run or deliberate restart
// breaks the streak. A single outage must not permanently disable speech.
enum { BOOT_FAILURE_LIMIT = 2, BOOT_STABLE_US = 90000000 };

static inline unsigned boot_failure_count(unsigned previous, bool abnormal)
{
    if (!abnormal) return 0;
    return previous < BOOT_FAILURE_LIMIT ? previous + 1 : BOOT_FAILURE_LIMIT;
}

static inline bool boot_streak_expired(unsigned failures, int64_t uptime_us)
{
    return failures && failures < BOOT_FAILURE_LIMIT && uptime_us >= BOOT_STABLE_US;
}
