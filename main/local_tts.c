#include "local_tts.h"
#include "robot.h"
#include "tts_text.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "esp_tts_voice_template.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <limits.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "local_tts";
enum { XIAOLE_SPEED = 2 };
static atomic_bool engine_busy;

void local_tts_release(local_tts_t *stream)
{
    if (atomic_fetch_sub(&stream->refs, 1) == 1) free(stream);
}

static bool active(const local_tts_t *stream)
{
    return !atomic_load(&stream->cancelled) && audio_turn_is_current(stream->id);
}

static bool play_segment(local_tts_t *stream, esp_tts_handle_t engine, const char *text,
                         int64_t start)
{
    if (!esp_tts_parse_chinese(engine, text)) {
        esp_tts_stream_reset(engine);
        return false;
    }
    while (active(stream)) {
        int count = 0;
        const int16_t *pcm = esp_tts_stream_play(engine, &count, XIAOLE_SPEED);
        if (!count) {
            esp_tts_stream_reset(engine);
            return true;
        }
        if (!pcm || count < 0) break;
        if (!atomic_load(&stream->started)) {
            if (!audio_begin_local_play(stream->id, &stream->cancelled)) break;
            int first_ms = (esp_timer_get_time() - start + 999) / 1000;
            atomic_store(&stream->first_ms, first_ms);
            atomic_store(&stream->started, true);
        }
        for (int offset = 0; offset < count;) {
            size_t bytes = (count - offset) * sizeof(*pcm);
            if (bytes > MAX_WIRE_BYTES) bytes = MAX_WIRE_BYTES;
            int64_t deadline = esp_timer_get_time() + 1600000;
            bool queued = false;
            while (active(stream) && esp_timer_get_time() < deadline) {
                if ((queued = audio_push_local_play(stream->id, pcm + offset, bytes, &stream->cancelled))) break;
                vTaskDelay(1);
            }
            if (!queued) return false;
            offset += bytes / sizeof(*pcm);
            atomic_fetch_add(&stream->progress, 1);
        }
    }
    return false;
}

static void synthesize(void *context)
{
    local_tts_t *stream = context;
    int64_t start = esp_timer_get_time();
    const esp_partition_t *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
        ESP_PARTITION_SUBTYPE_DATA_FAT, "voice_data");
    const void *data = NULL;
    esp_partition_mmap_handle_t mapping = 0;
    esp_tts_voice_t *voice = NULL;
    esp_tts_handle_t engine = NULL;
    if (active(stream) && part && part->size >= XIAOLE_VOICE_BYTES &&
        esp_partition_mmap(part, 0, XIAOLE_VOICE_BYTES, ESP_PARTITION_MMAP_DATA,
                           &data, &mapping) == ESP_OK && !memcmp(data, "xiaole_", 7)) {
        // The parser requests "long" for sentence punctuation. The separate
        // data image uses the template's labels; xiaole calls that entry "pause".
        voice = esp_tts_voice_set_init(&esp_tts_voice_template, (void *)data);
        if (voice && active(stream)) engine = esp_tts_create(voice);
    }
    if (!engine && active(stream)) ESP_LOGW(TAG, "Local TTS initialization failed; check the voice_data image");

    size_t offset = 0;
    while (engine && active(stream)) {
        bool final = atomic_load(&stream->final);
        size_t available = atomic_load(&stream->available);
        if (offset > available || available > stream->capacity) break;
        size_t remaining = available - offset;
        size_t bytes = tts_text_segment(stream->text + offset, remaining, final);
        if (bytes > remaining) break;
        if (!bytes) {
            if (final) {
                stream->success = offset == available && atomic_load(&stream->started);
                break;
            }
            vTaskDelay(1);
            continue;
        }
        char segment[TTS_SEGMENT_BYTES + 4] = {0};
        // Each Unicode entry has two shorts (default syllable and phrase offset).
        size_t entries = ((uintptr_t)voice->phrase_dict - (uintptr_t)voice->pinyin_idx) /
                         (2 * sizeof(*voice->pinyin_idx));
        if (tts_text_for_voice(stream->text + offset, bytes, voice->pinyin_idx, entries,
                               voice->syll_num, segment, sizeof(segment) - 3) &&
            !play_segment(stream, engine, segment, start)) break;
        offset += bytes;
        atomic_fetch_add(&stream->progress, 1);
    }
    if (engine) esp_tts_destroy(engine);
    if (voice) esp_tts_voice_set_free(voice);
    if (data) esp_partition_munmap(mapping);
    atomic_store(&engine_busy, false);
    atomic_store(&stream->done, true);
    local_tts_release(stream);
    vTaskDelete(NULL);
}

esp_err_t local_tts_start(local_tts_t **result, uint32_t id, size_t capacity)
{
    *result = NULL;
    if (!capacity || capacity > UINT_MAX || capacity > SIZE_MAX - sizeof(local_tts_t)) return ESP_ERR_INVALID_SIZE;
    if (atomic_exchange(&engine_busy, true)) return ESP_ERR_INVALID_STATE;
    local_tts_t *stream = heap_caps_malloc_prefer(sizeof(*stream) + capacity, 2,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
    if (stream) {
        *stream = (local_tts_t){.id = id, .capacity = capacity, .refs = 2};
        if (xTaskCreate(synthesize, "local_tts", 6144, stream, 4, NULL) == pdPASS) {
            *result = stream;
            return ESP_OK;
        }
        free(stream);
    }
    atomic_store(&engine_busy, false);
    return ESP_ERR_NO_MEM;
}

bool local_tts_publish(local_tts_t *stream, const char *text, size_t bytes, bool final)
{
    size_t available = atomic_load(&stream->available);
    if (bytes < available || bytes > stream->capacity || atomic_load(&stream->final)) return false;
    if (bytes != available) memcpy(stream->text + available, text + available, bytes - available);
    atomic_store(&stream->available, bytes);
    if (final) atomic_store(&stream->final, true);
    return true;
}
