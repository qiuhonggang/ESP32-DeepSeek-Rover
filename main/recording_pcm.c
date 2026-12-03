#include "recording_pcm.h"
#include "esp_heap_caps.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { PAGE_BYTES = 2048, PAGE_COUNT = (RECORDING_MAX_BYTES + PAGE_BYTES - 1) / PAGE_BYTES };
struct recording_pages {
    uint8_t *page[PAGE_COUNT];
};

static size_t page_size(size_t index, size_t end)
{
    size_t remaining = end - index * PAGE_BYTES;
    return remaining < PAGE_BYTES ? remaining : PAGE_BYTES;
}

void recording_raw_clear(recording_raw_t *raw)
{
    if (raw->pages) {
        for (size_t i = 0; i < PAGE_COUNT; ++i) free(raw->pages->page[i]);
        free(raw->pages);
    }
    *raw = (recording_raw_t){0};
}

void recording_raw_append(recording_raw_t *raw, const uint8_t *primary, size_t offset,
                          const uint8_t *original, size_t bytes)
{
    if (!raw->enabled) return;
    if (offset > RECORDING_MAX_BYTES || bytes > RECORDING_MAX_BYTES - offset) {
        recording_raw_clear(raw);
        return;
    }
    while (bytes) {
        size_t index = offset / PAGE_BYTES;
        size_t within = offset % PAGE_BYTES;
        size_t count = PAGE_BYTES - within;
        if (count > bytes) count = bytes;
        uint8_t *page = raw->pages ? raw->pages->page[index] : NULL;
        if (!page && original != primary + offset && memcmp(original, primary + offset, count)) {
            if (!raw->pages) raw->pages = heap_caps_calloc(1, sizeof(*raw->pages), MALLOC_CAP_SPIRAM);
            if (raw->pages) {
                page = heap_caps_malloc(page_size(index, RECORDING_MAX_BYTES), MALLOC_CAP_SPIRAM);
                raw->pages->page[index] = page;
            }
            if (!page) {
                // Keep the complete processed track. An incomplete raw track must never reach ASR.
                recording_raw_clear(raw);
                return;
            }
            // Only the current page can require a prefix copy on the capture task.
            memcpy(page, primary + offset - within, within);
        }
        if (page) memcpy(page + within, original, count);
        offset += count;
        original += count;
        bytes -= count;
    }
}

// The capture's trailing silence can contain the only difference, including
// partway through the final retained page. Drop it before deciding to compare.
void recording_raw_trim(recording_raw_t *raw, const uint8_t *primary, size_t bytes)
{
    if (!raw->pages) return;
    size_t last = bytes / PAGE_BYTES, kept = bytes % PAGE_BYTES;
    bool different = false;
    for (size_t i = 0; i < PAGE_COUNT; ++i) {
        uint8_t *page = raw->pages->page[i];
        if (!page) continue;
        if (i < last || (i == last && kept && memcmp(page, primary + i * PAGE_BYTES, kept))) {
            different = true;
        } else {
            free(page);
            raw->pages->page[i] = NULL;
        }
    }
    if (!different) recording_raw_clear(raw);
}

// Before the worker changes a span of the primary track in place, detach its
// shared pages. The complete alternate still fits in one recording's worth of
// pages. There is no third full-track allocation during retries.
bool recording_raw_protect(recording_raw_t *raw, const uint8_t *primary, size_t bytes,
                           size_t first, size_t end)
{
    if (bytes > RECORDING_MAX_BYTES || first > end || end > bytes) return false;
    if (!raw->pages) return true;
    for (size_t i = first / PAGE_BYTES; i * PAGE_BYTES < end; ++i) {
        if (raw->pages->page[i]) continue;
        size_t count = page_size(i, bytes);
        uint8_t *page = heap_caps_malloc(count, MALLOC_CAP_SPIRAM);
        if (!page) return false;
        memcpy(page, primary + i * PAGE_BYTES, count);
        raw->pages->page[i] = page;
    }
    return true;
}

void recording_raw_swap(recording_raw_t *raw, uint8_t *primary, size_t bytes)
{
    if (!raw->pages) return;
    for (size_t i = 0; i * PAGE_BYTES < bytes; ++i) {
        uint8_t *other = raw->pages->page[i];
        if (!other) continue;
        uint8_t *current = primary + i * PAGE_BYTES;
        size_t count = page_size(i, bytes);
        for (size_t n = 0; n < count; ++n) {
            uint8_t saved = current[n];
            current[n] = other[n];
            other[n] = saved;
        }
    }
}

void recording_raw_restore(recording_raw_t *raw, uint8_t *primary, size_t bytes)
{
    if (!raw->pages) return;
    for (size_t i = 0; i * PAGE_BYTES < bytes; ++i) {
        const uint8_t *other = raw->pages->page[i];
        if (other) memcpy(primary + i * PAGE_BYTES, other, page_size(i, bytes));
    }
    recording_raw_clear(raw);
}

typedef struct {
    const recording_pages_t *pages;
    const uint8_t *primary;
} alternate_view_t;

static int alternate_rms(const void *context, size_t first, size_t samples)
{
    const alternate_view_t *view = context;
    size_t offset = first * sizeof(int16_t);
    size_t remaining = samples;
    int64_t power = 0;
    while (remaining) {
        size_t within = offset % PAGE_BYTES;
        size_t count = (PAGE_BYTES - within) / sizeof(int16_t);
        if (count > remaining) count = remaining;
        const uint8_t *page = view->pages->page[offset / PAGE_BYTES];
        const int16_t *pcm = (const int16_t *)(page ? page + within : view->primary + offset);
        for (size_t i = 0; i < count; ++i) power += (int32_t)pcm[i] * pcm[i];
        offset += count * sizeof(int16_t);
        remaining -= count;
    }
    return (int)sqrtf((float)power / samples);
}

asr_window_t recording_window(const recording_raw_t *raw, const uint8_t *primary,
                              size_t samples, int room_rms)
{
    alternate_view_t view = {.pages = raw->pages, .primary = primary};
    return pcm_asr_window_read((const int16_t *)primary, raw->pages ? alternate_rms : NULL,
                               &view, samples, room_rms);
}
