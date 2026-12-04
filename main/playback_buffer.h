#pragma once
#include "robot.h"

enum {
    PLAY_START_SAMPLES = SAMPLE_RATE * 680 / 1000,
    STREAM_PLAY_START_SAMPLES = SAMPLE_RATE * 880 / 1000,
    LOCAL_PLAY_START_SAMPLES = SAMPLE_RATE * 320 / 1000,
};

static inline size_t playback_buffer_target(size_t start_samples, bool refill, size_t samples, size_t initial_samples,
                                            int64_t elapsed_us, int64_t longest_gap_us)
{
    if (start_samples == LOCAL_PLAY_START_SAMPLES) return start_samples;
    int64_t buffered_us = (int64_t)samples * 1000000 / SAMPLE_RATE;
    int64_t added_us = (int64_t)(samples - initial_samples) * 1000000 / SAMPLE_RATE;
    // Judge only the current buffering interval. A brief gap in a fast stream
    // must not make every subsequent refill wait for 1.5 seconds of audio.
    if (elapsed_us > 0 && buffered_us < elapsed_us * 5 / 4) return SAMPLE_RATE * 3 / 2;
    if (start_samples == PLAY_START_SAMPLES && !refill && elapsed_us >= 160000 &&
        longest_gap_us <= 80000 && added_us >= elapsed_us * 2)
        return SAMPLE_RATE * 480 / 1000;
    return refill ? SAMPLE_RATE * 896 / 1000 : start_samples;
}
