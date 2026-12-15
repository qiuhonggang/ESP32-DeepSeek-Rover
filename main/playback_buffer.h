#pragma once
#include "robot.h"

enum {
    // Hold short answers until an intact end marker. Bound the hold even if
    // a short prompt produces much longer audio than its text suggests.
    CLOUD_HOLD_SAMPLES = SAMPLE_RATE * 6,
    PLAY_CAPACITY = CLOUD_HOLD_SAMPLES + SAMPLE_RATE,
    PLAY_DRAIN_US = PLAY_CAPACITY * 1000000LL / SAMPLE_RATE + 1500000,
    PLAY_START_SAMPLES = SAMPLE_RATE * 680 / 1000,
    STREAM_PLAY_START_SAMPLES = SAMPLE_RATE * 880 / 1000,
    LOCAL_PLAY_START_SAMPLES = SAMPLE_RATE * 320 / 1000,
};

static inline size_t playback_buffer_target(size_t start_samples, bool refill, size_t samples, size_t initial_samples,
                                            int64_t elapsed_us, int64_t longest_gap_us)
{
    if (!refill && start_samples == CLOUD_HOLD_SAMPLES) return CLOUD_HOLD_SAMPLES;
    if (start_samples == LOCAL_PLAY_START_SAMPLES) return start_samples;
    int64_t buffered_us = (int64_t)samples * 1000000 / SAMPLE_RATE;
    int64_t added_us = (int64_t)(samples - initial_samples) * 1000000 / SAMPLE_RATE;
    // Judge only the current buffering interval. Ignore a preceding healthy
    // burst when the next packets arrive slowly or far apart.
    size_t target = refill ? SAMPLE_RATE * 896 / 1000 : start_samples;
    if (elapsed_us > 0 && buffered_us < elapsed_us * 5 / 4)
        target = SAMPLE_RATE * 3 / 2;
    if (longest_gap_us >= 250000) {
        // Keep two observed gaps in reserve, bounded so a long stall does
        // not turn into an equally long startup delay. EOF always wins.
        int64_t max_gap = refill ? 1000000 : 750000;
        int64_t gap = longest_gap_us < max_gap ? longest_gap_us : max_gap;
        size_t reserve = gap * SAMPLE_RATE / 500000;
        if (reserve > target) target = reserve;
    }
    if (!refill && elapsed_us >= 160000 &&
        longest_gap_us <= 80000 && added_us >= elapsed_us * 2)
        return SAMPLE_RATE * 480 / 1000;
    return target;
}
