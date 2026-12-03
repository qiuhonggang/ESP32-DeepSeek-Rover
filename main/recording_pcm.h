#pragma once

#include "robot.h"

enum { RECORDING_MAX_BYTES = SAMPLE_RATE * 2 * 12 };

typedef struct recording_pages recording_pages_t;
typedef struct {
    recording_pages_t *pages;
    bool enabled;
} recording_raw_t;

// Primary PCM stays contiguous for normalization, denoising and HTTPS. The raw
// track shares every page until the two inputs differ on that page.
void recording_raw_append(recording_raw_t *raw, const uint8_t *primary, size_t offset,
                          const uint8_t *original, size_t bytes);
void recording_raw_clear(recording_raw_t *raw);
void recording_raw_trim(recording_raw_t *raw, const uint8_t *primary, size_t bytes);
bool recording_raw_protect(recording_raw_t *raw, const uint8_t *primary, size_t bytes,
                           size_t first, size_t end);
void recording_raw_swap(recording_raw_t *raw, uint8_t *primary, size_t bytes);
void recording_raw_restore(recording_raw_t *raw, uint8_t *primary, size_t bytes);
asr_window_t recording_window(const recording_raw_t *raw, const uint8_t *primary,
                              size_t samples, int room_rms);
