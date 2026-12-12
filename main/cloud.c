#include "cloud.h"
#include "audio_wire.h"
#include "harness.h"
#include "intent.h"
#include "local_tts.h"
#include "nav.h"
#include "rover_control.h"
#include "robot.h"
#include "recording_pcm.h"
#include "tts_pcm_queue.h"
#include "tts_text.h"
#include <ctype.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_ns.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_websocket_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define ASR_URL "https://api.deepseek.com/v1/tools/asr"
#define FLASH_URL "https://api.deepseek.com/chat/completions"
#define TTS_URL "https://api.deepseek.com/v1/tools/tts"
#define TTS_WS_URL "wss://api.deepseek.com/v1/tools/tts"
#define JSON_CAPACITY 8192
#define TTS_MAX_BYTES (PCM_TTS_INPUT_RATE * 2 * 180)
#define TTS_QUEUE_LIMIT (PCM_TTS_INPUT_RATE * 2 * 25)
#define TTS_QUEUE_TARGET (PCM_TTS_INPUT_RATE * 2 * 4)
#define TTS_WS_STACK_BYTES 6144
#define HTTP_POST_TIMEOUT_MS 7000
#define ASR_WRITE_TIMEOUT_MS 3000
#define HTTP_BODY_POLL_MS 250
#define HTTP_WRITE_CHUNK 1400
#define HTTP_AUDIO_WRITE_CHUNK 4096
#define FLASH_STREAM_READ_MS 20
#define HTTP_REUSE_MS 12000
#define FLASH_TEXT_IDLE_US 15000000
#define TTS_AUDIO_IDLE_US 15000000
#define BOUNDARY "ESP32Rover-a77b2f2d16b64050"
_Static_assert((int)SAMPLE_RATE == (int)PCM_TTS_OUTPUT_RATE, "TTS output must match the I2S sample rate");
static const char *TAG = "cloud";

typedef enum { JOB_VOICE, JOB_ASR_ONLY, JOB_VOLUME, JOB_TEXT_CHAT, JOB_TEXT_TTS, JOB_TEXT_STREAM, JOB_TEXT_INTENT } job_type_t;
typedef enum { TTS_NONE, TTS_DEEPSEEK_WS, TTS_DEEPSEEK_HTTP, TTS_LOCAL } tts_path_t;
typedef struct {
    uint32_t id;
    size_t bytes;
    int64_t captured_at;
    uint32_t speech_end_ms;
    uint16_t wake_at_ms;
    int noise_rms;
    direction_t direction;
    job_type_t type;
    voice_command_t command;
    bool wake_detected, stop_only, compare_asr, acoustic_forward, followup, hands_free, named_capture;
    recording_raw_t raw;
    uint8_t *data;
} utterance_t;

typedef struct { const void *data; size_t length; } part_t;
typedef struct { esp_http_client_handle_t client; int http_status; bool upload_failed; } post_t;

static utterance_t recording;
static QueueHandle_t jobs, retired_tts;
static SemaphoreHandle_t jobs_lock;
static atomic_bool tts_reaper_ready, tts_ws_busy;
static SemaphoreHandle_t status_lock;
static TaskHandle_t cloud_worker;
static char phase[32] = "idle", last_text[243], short_preview[301];
static char *long_preview;
static bool preview_truncated;
static uint32_t memory_failures;
static const char *last_memory_failure = "";
static void memory_error(const char *stage)
{
    xSemaphoreTake(status_lock, portMAX_DELAY);
    ++memory_failures;
    last_memory_failure = stage;
    strlcpy(phase, "no_memory", sizeof(phase));
    xSemaphoreGive(status_lock);
}

static char last_intent[32];
static bool last_intent_local;
static int last_http;
static hardware_context_t last_hardware;
static bool has_hardware;
static atomic_int voice_pace = PACE_NORMAL;
static atomic_uint playback_done, playback_failed;
static atomic_uint asr_failures;
static atomic_int asr_audio_bytes, asr_audio_hz;
static atomic_int asr_requests, asr_connect_ms, asr_upload_ms, asr_headers_ms;
static atomic_bool initialized, text_debug_busy;
static atomic_int flash_first_ms, flash_complete_ms, tts_first_ms;
static atomic_int tts_path;
static atomic_bool tts_retried;
static atomic_int asr_ms, asr_preprocess_ms, first_play_ms, tts_ws_ms;
static atomic_int endpoint_ms, queue_ms, intent_ms;
static atomic_int prompt_tokens = -1, completion_tokens = -1, cached_tokens = -1;
static atomic_uint timing_id, timing_origin_ms;
static atomic_bool http_reused, asr_reused;
// Only the cloud worker borrows this connection, for ASR and Flash on the same host.
static esp_http_client_handle_t api_connection;
static int64_t api_expires_us;

static int elapsed_ms(uint32_t start)
{
    return (int)((uint32_t)(esp_timer_get_time() / 1000) - start);
}

static void record_usage(const cJSON *body)
{
    const cJSON *usage = cJSON_GetObjectItemCaseSensitive(body, "usage");
    if (!cJSON_IsObject(usage)) return;
    const cJSON *input = cJSON_GetObjectItemCaseSensitive(usage, "prompt_tokens");
    const cJSON *output = cJSON_GetObjectItemCaseSensitive(usage, "completion_tokens");
    const cJSON *cached = cJSON_GetObjectItemCaseSensitive(usage, "prompt_cache_hit_tokens");
    if (cJSON_IsNumber(input)) atomic_store(&prompt_tokens, input->valueint);
    if (cJSON_IsNumber(output)) atomic_store(&completion_tokens, output->valueint);
    if (cJSON_IsNumber(cached)) atomic_store(&cached_tokens, cached->valueint);
}

static void status(const char *state, int http, const char *text, const char *answer)
{
    xSemaphoreTake(status_lock, portMAX_DELAY);
    bool keep_memory_error = !strcmp(phase, "no_memory") &&
        (!strcmp(state, "audio_abort") || !strcmp(state, "asr_response") || !strcmp(state, "asr_error") ||
         !strcmp(state, "flash_error") || !strcmp(state, "tts_error") ||
         !strcmp(state, "tts_stream_incomplete") || !strcmp(state, "tts_playback_error"));
    if (!keep_memory_error) strlcpy(phase, state, sizeof(phase));
    last_http = http;
    if (text) text_copy(last_text, sizeof(last_text), text);
    if (answer) {
        size_t bytes = strlen(answer);
        if (bytes < sizeof(short_preview)) {
            free(long_preview);
            long_preview = NULL;
            preview_truncated = false;
        } else if (!long_preview && !preview_truncated) {
            long_preview = heap_caps_malloc(ROVER_REPLY_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!long_preview) {
                preview_truncated = true;
                ++memory_failures;
                last_memory_failure = "reply_preview";
            }
        }
        text_copy(long_preview ? long_preview : short_preview,
                  long_preview ? ROVER_REPLY_BYTES : sizeof(short_preview), answer);
    }
    xSemaphoreGive(status_lock);
}

static hardware_context_t snapshot_hardware(direction_t direction)
{
    hardware_context_t hardware = {
        .speech_direction = direction, .chassis = motion_status(), .volume = audio_volume(),
        .max_pwm = robot_config.speed, .pace = atomic_load(&voice_pace),
    };
    xSemaphoreTake(status_lock, portMAX_DELAY);
    last_hardware = hardware;
    has_hardware = true;
    xSemaphoreGive(status_lock);
    return hardware;
}

static void add_memory_status_locked(cJSON *json)
{
    cJSON_AddNumberToObject(json, "memory_failures", memory_failures);
    cJSON_AddStringToObject(json, "last_memory_failure", last_memory_failure);
}

cJSON *cloud_memory_json(void)
{
    cJSON *json = cJSON_CreateObject();
    if (json) {
        xSemaphoreTake(status_lock, portMAX_DELAY);
        add_memory_status_locked(json);
        xSemaphoreGive(status_lock);
    }
    return json;
}

static cJSON *cloud_status_json(bool diagnostics, bool details)
{
    cJSON *json = cJSON_CreateObject();
    if (!json) return NULL;
    xSemaphoreTake(status_lock, portMAX_DELAY);
    cJSON_AddStringToObject(json, "phase", phase);
    cJSON_AddNumberToObject(json, "http", last_http);
    cJSON_AddStringToObject(json, "transcript", last_text);
    cJSON_AddStringToObject(json, "reply", long_preview ? long_preview : short_preview);
    cJSON_AddBoolToObject(json, "reply_preview_truncated", preview_truncated);
    cJSON_AddStringToObject(json, "intent", last_intent);
    cJSON_AddBoolToObject(json, "intent_local", last_intent_local);
    bool include_hardware = has_hardware;
    hardware_context_t hardware_snapshot = last_hardware;
    if (diagnostics) add_memory_status_locked(json);
    xSemaphoreGive(status_lock);
    cJSON_AddBoolToObject(json, "worker_ready", atomic_load(&initialized));
    cJSON_AddBoolToObject(json, "ready", network_ready() && atomic_load(&initialized));
    cJSON_AddBoolToObject(json, "debug_busy", atomic_load(&text_debug_busy));
    const char *paths[] = {"", "deepseek_ws", "deepseek_http", "local"};
    cJSON_AddStringToObject(json, "tts_path", paths[atomic_load(&tts_path)]);
    cJSON_AddBoolToObject(json, "tts_retried", atomic_load(&tts_retried));
    cJSON_AddBoolToObject(json, "tts_local", robot_config.tts_local);
    if (!details) return json;
    cJSON_AddNumberToObject(json, "flash_first_ms", atomic_load(&flash_first_ms));
    cJSON_AddNumberToObject(json, "flash_complete_ms", atomic_load(&flash_complete_ms));
    cJSON_AddNumberToObject(json, "tts_first_ms", atomic_load(&tts_first_ms));
    cJSON_AddNumberToObject(json, "endpoint_ms", atomic_load(&endpoint_ms));
    cJSON_AddNumberToObject(json, "queue_ms", atomic_load(&queue_ms));
    cJSON_AddNumberToObject(json, "intent_ms", atomic_load(&intent_ms));
    cJSON_AddNumberToObject(json, "asr_ms", atomic_load(&asr_ms));
    cJSON_AddNumberToObject(json, "asr_requests", atomic_load(&asr_requests));
    cJSON_AddNumberToObject(json, "asr_connect_ms", atomic_load(&asr_connect_ms));
    cJSON_AddNumberToObject(json, "asr_upload_ms", atomic_load(&asr_upload_ms));
    cJSON_AddNumberToObject(json, "asr_headers_ms", atomic_load(&asr_headers_ms));
    if (diagnostics) {
        if (cloud_worker) cJSON_AddNumberToObject(json, "worker_stack_free", uxTaskGetStackHighWaterMark(cloud_worker));
        cJSON_AddNumberToObject(json, "asr_preprocess_ms", atomic_load(&asr_preprocess_ms));
        cJSON_AddNumberToObject(json, "asr_audio_bytes", atomic_load(&asr_audio_bytes));
        cJSON_AddNumberToObject(json, "asr_audio_hz", atomic_load(&asr_audio_hz));
    }
    cJSON_AddNumberToObject(json, "first_play_ms", atomic_load(&first_play_ms));
    cJSON_AddNumberToObject(json, "tts_ws_ms", atomic_load(&tts_ws_ms));
    cJSON_AddBoolToObject(json, "http_reused", atomic_load(&http_reused));
    cJSON_AddBoolToObject(json, "asr_reused", atomic_load(&asr_reused));
    cJSON_AddNumberToObject(json, "prompt_tokens", atomic_load(&prompt_tokens));
    cJSON_AddNumberToObject(json, "completion_tokens", atomic_load(&completion_tokens));
    cJSON_AddNumberToObject(json, "cached_tokens", atomic_load(&cached_tokens));
    cJSON_AddStringToObject(json, "voice_pace", voice_pace_name(atomic_load(&voice_pace)));
    if (include_hardware) {
        cJSON *hardware = harness_hardware_json(&hardware_snapshot);
        if (!hardware || !cJSON_AddItemToObjectCS(json, "hardware", hardware)) {
            cJSON_Delete(hardware);
            cJSON_Delete(json);
            json = NULL;
        }
    }
    return json;
}

cJSON *cloud_json(bool diagnostics)
{
    return cloud_status_json(diagnostics, true);
}

cJSON *cloud_voice_json(bool details)
{
    return cloud_status_json(false, details);
}

static void release_payload(utterance_t *job)
{
    recording_raw_clear(&job->raw);
    free(job->data);
    job->data = NULL;
    job->bytes = 0;
}

static void release_job(utterance_t *job)
{
    if (job->type >= JOB_TEXT_CHAT) {
        audio_end_dialog(job->id);
        atomic_store(&text_debug_busy, false);
    }
    release_payload(job);
}

// Only producers take jobs_lock. The worker either takes the queued job first
// or leaves it for cancellation. A newer producer cannot replace it mid-check.
static void discard_stale_job_locked(uint32_t cancelled)
{
    utterance_t queued;
    if (xQueuePeek(jobs, &queued, 0) == pdTRUE &&
        (queued.id == cancelled || !audio_turn_is_current(queued.id)) &&
        xQueueReceive(jobs, &queued, 0) == pdTRUE) release_job(&queued);
}

bool cloud_debug_text(const char *text, const char *command)
{
    bool speak_only = !strcmp(command, "debug_tts");
    bool intent_test = !strcmp(command, "debug_intent");
    if (!text || !text[0] || !atomic_load(&initialized) ||
        (!network_ready() && !intent_test && !(speak_only && robot_config.tts_local))) return false;
    size_t bytes = strlen(text);
    if (bytes > (speak_only ? 300 : sizeof(last_text) - 1) ||
        atomic_exchange(&text_debug_busy, true)) return false;
    utterance_t job = {.type = speak_only ? JOB_TEXT_TTS :
        !strcmp(command, "debug_stream") ? JOB_TEXT_STREAM :
        !strcmp(command, "debug_intent") ? JOB_TEXT_INTENT : JOB_TEXT_CHAT,
        .data = (uint8_t *)strdup(text)};
    if (!job.data) {
        memory_error("debug_text");
        atomic_store(&text_debug_busy, false);
        return false;
    }
    bool queued = false;
    xSemaphoreTake(jobs_lock, portMAX_DELAY);
    discard_stale_job_locked(0);
    if (uxQueueSpacesAvailable(jobs)) {
        job.id = audio_begin_debug_turn();
        queued = job.id && xQueueSend(jobs, &job, 0) == pdTRUE;
        if (job.id && !queued) audio_cancel_turn(job.id);
    }
    xSemaphoreGive(jobs_lock);
    if (!queued) release_job(&job);
    return queued;
}

bool cloud_uplink(const uplink_t *packet)
{
    if (!atomic_load(&initialized)) return false;
    if (packet->type == UP_PLAY_BEGIN) {
        if (packet->id == atomic_load(&timing_id)) {
            atomic_store(&first_play_ms, (int)(packet->at_ms - atomic_load(&timing_origin_ms)));
        }
        return true;
    }
    if (packet->type == UP_PLAY_DONE || packet->type == UP_PLAY_ABORT) {
        if (packet->type == UP_PLAY_DONE) atomic_store(&playback_done, packet->id);
        else atomic_store(&playback_failed, packet->id);
        return true;
    }
    // Recording ownership is confined to the I2S/audio task. The job transfers
    // ownership to the HTTPS task only after its audio_end.
    if (packet->type == UP_WAKE) {
        release_payload(&recording);
        xSemaphoreTake(jobs_lock, portMAX_DELAY);
        discard_stale_job_locked(0);
        xSemaphoreGive(jobs_lock);
        if (!network_ready()) return false;
        uint8_t *pcm = heap_caps_malloc(RECORDING_MAX_BYTES, MALLOC_CAP_SPIRAM);
        if (!pcm) { memory_error("recording"); return false; }
        recording = (utterance_t){.data = pcm, .id = packet->id, .type = packet->asr_only ? JOB_ASR_ONLY : JOB_VOICE,
                                   .compare_asr = packet->asr_only && packet->compare_asr,
                                   .hands_free = packet->hands_free,
                                   .named_capture = packet->named_capture,
                                   .raw.enabled = packet->keep_unseparated};
        xSemaphoreTake(status_lock, portMAX_DELAY);
        has_hardware = false;
        xSemaphoreGive(status_lock);
        status("listening", 0, "", "");
        return true;
    }
    if (packet->type == UP_INTERRUPT || packet->type == UP_ABORT || packet->type == UP_LOCAL_REWAKE) {
        if (packet->id == 0 || packet->id == recording.id) release_payload(&recording);
        xSemaphoreTake(jobs_lock, portMAX_DELAY);
        discard_stale_job_locked(packet->id);
        xSemaphoreGive(jobs_lock);
        if (packet->type == UP_LOCAL_REWAKE) {
            atomic_store(&asr_failures, 0);
            status("rewake", 0, "", "");
        }
        else status(packet->type == UP_INTERRUPT ? "interrupted" : "audio_abort", 0, NULL, NULL);
        return true;
    }
    if (!recording.data || packet->id != recording.id) return false;
    if (packet->type == UP_AUDIO) {
        if (!packet->pcm || !packet->bytes || packet->bytes > RECORDING_MAX_BYTES - recording.bytes) return false;
        uint8_t *stored = recording.data + recording.bytes;
        memcpy(stored, packet->pcm, packet->bytes);
        const uint8_t *raw = packet->unseparated_pcm && packet->unseparated_pcm != packet->pcm
            ? (const uint8_t *)packet->unseparated_pcm : stored;
        recording_raw_append(&recording.raw, recording.data, recording.bytes, raw, packet->bytes);
        recording.bytes += packet->bytes;
        return true;
    }
    if (packet->type == UP_END) {
        utterance_t job = recording;
        recording = (utterance_t){0};
        if (job.named_capture && !packet->name_confirmed) {
            release_job(&job);
            status("audio_abort", 0, NULL, NULL);
            return false;
        }
        job.captured_at = esp_timer_get_time();
        job.speech_end_ms = packet->at_ms;
        job.direction = packet->direction;
        job.wake_detected = packet->wake_detected;
        job.hands_free = job.named_capture || (job.hands_free && !job.wake_detected);
        job.stop_only = packet->stop_only;
        job.acoustic_forward = packet->acoustic_forward;
        job.followup = packet->followup;
        job.wake_at_ms = packet->wake_at_ms;
        job.noise_rms = audio_status(false).noise_rms;
        size_t tail = (size_t)packet->tail_ms * (SAMPLE_RATE / 1000) * sizeof(int16_t);
        if (tail && tail < job.bytes && job.bytes - tail >= 4800) {
            job.bytes -= tail;
            recording_raw_trim(&job.raw, job.data, job.bytes);
        }
        if (job.bytes < 4800 || !network_ready()) {
            release_job(&job);
            status("audio_abort", 0, NULL, NULL);
            return false;
        }
        xSemaphoreTake(jobs_lock, portMAX_DELAY);
        discard_stale_job_locked(0);
        bool queued = audio_turn_is_current(job.id) && xQueueSend(jobs, &job, 0) == pdTRUE;
        xSemaphoreGive(jobs_lock);
        if (!queued) release_job(&job);
        return queued;
    }
    return false;
}

static bool current(uint32_t id)
{
    return network_ready() && audio_turn_is_current(id);
}

static bool write_parts(esp_http_client_handle_t client, const part_t *parts, size_t count, uint32_t id,
                        size_t max_chunk)
{
    for (size_t i = 0; i < count; ++i) {
        const char *data = parts[i].data;
        size_t sent = 0;
        while (sent < parts[i].length && current(id)) {
            size_t left = parts[i].length - sent;
            // Check for a canceled turn between bounded TLS writes.
            int chunk = (int)(left > max_chunk ? max_chunk : left);
            int written = esp_http_client_write(client, data + sent, chunk);
            if (written <= 0) return false;
            sent += written;
        }
        if (sent != parts[i].length) return false;
    }
    return true;
}

static void close_api_connection(void)
{
    if (api_connection) esp_http_client_cleanup(api_connection);
    api_connection = NULL;
}

static int api_idle_ms(void)
{
    if (!api_connection) return 0;
    int64_t remaining = api_expires_us - esp_timer_get_time();
    if (remaining < 1000 || !network_ready()) {
        close_api_connection();
        return 0;
    }
    return (int)(remaining / 1000);
}

static void release_api_response(esp_http_client_handle_t client, bool keep)
{
    if (keep && esp_http_client_is_complete_data_received(client) &&
        esp_http_client_is_persistent_connection(client)) {
        api_connection = client;
        api_expires_us = esp_timer_get_time() + HTTP_REUSE_MS * 1000;
    } else {
        esp_http_client_cleanup(client);
    }
}

static post_t open_post(const char *url, const char *type, const part_t *parts,
                        size_t count, uint32_t id)
{
    post_t result = {0};
    if (!current(id)) return result;
    size_t length = 0;
    for (size_t i = 0; i < count; ++i) length += parts[i].length;
    esp_http_client_config_t config = {
        .url = url, .method = HTTP_METHOD_POST, .timeout_ms = HTTP_POST_TIMEOUT_MS,
        .transport_type = HTTP_TRANSPORT_OVER_SSL, .crt_bundle_attach = esp_crt_bundle_attach,
        .disable_auto_redirect = true, .buffer_size = 4096, .buffer_size_tx = 4096,
    };
    char authorization[sizeof(robot_config.api_key) + 8];
    snprintf(authorization, sizeof(authorization), "Bearer %s", robot_config.api_key);
    bool asr = !strcmp(url, ASR_URL);
    esp_http_client_handle_t client = NULL;
    if (!asr && strcmp(url, FLASH_URL)) {
        close_api_connection();
    } else if (api_idle_ms()) {
        client = api_connection;
        api_connection = NULL;
    }
    bool reused = client != NULL;
    for (;;) {
        uint32_t started = esp_timer_get_time() / 1000;
        if (!client) client = esp_http_client_init(&config);
        if (!client) break;
        if (asr) atomic_fetch_add(&asr_requests, 1);
        esp_err_t error = reused ? esp_http_client_set_url(client, url) : ESP_OK;
        if (error == ESP_OK && reused) error = esp_http_client_set_timeout_ms(client, HTTP_POST_TIMEOUT_MS);
        if (error == ESP_OK) error = esp_http_client_set_header(client, "Authorization", authorization);
        if (error == ESP_OK) error = esp_http_client_set_header(client, "Content-Type", type);
        if (error == ESP_OK) error = esp_http_client_open(client, (int)length);
        uint32_t connected = esp_timer_get_time() / 1000;
        if (asr) atomic_fetch_add(&asr_connect_ms, connected - started);
        if (asr && error == ESP_OK) esp_http_client_set_timeout_ms(client, ASR_WRITE_TIMEOUT_MS);
        // WAV bodies are large enough to use the full TLS output buffer and
        // avoid a separate record for every small write.
        bool sent = error == ESP_OK && write_parts(client, parts, count, id,
                                                  asr ? HTTP_AUDIO_WRITE_CHUNK : HTTP_WRITE_CHUNK);
        result.upload_failed = error == ESP_OK && !sent && current(id);
        uint32_t uploaded = esp_timer_get_time() / 1000;
        if (asr) atomic_fetch_add(&asr_upload_ms, uploaded - connected);
        bool received = false;
        if (sent && current(id)) {
            if (asr) esp_http_client_set_timeout_ms(client, HTTP_POST_TIMEOUT_MS);
            received = esp_http_client_fetch_headers(client) >= 0;
            if (asr) atomic_fetch_add(&asr_headers_ms, elapsed_ms(uploaded));
        }
        if (received) {
            result.http_status = esp_http_client_get_status_code(client);
            if (result.http_status == 200) {
                // Keep long provider gaps within the overall response deadline,
                // while letting a cancellation release this worker promptly.
                esp_http_client_set_timeout_ms(client, HTTP_BODY_POLL_MS);
                result.client = client;
                if (reused) atomic_store(&http_reused, true);
                if (asr && reused) atomic_store(&asr_reused, true);
                break;
            }
        }
        if (current(id) && !result.http_status) {
            ESP_LOGW(TAG, "%s request %s failed after %d ms (%s, socket %d, reused %d)",
                     asr ? "ASR" : !strcmp(url, FLASH_URL) ? "Flash" : "TTS",
                     error != ESP_OK ? "open" : sent ? "headers" : "write",
                     elapsed_ms(started), esp_err_to_name(error), esp_http_client_get_errno(client), reused);
        }
        esp_http_client_cleanup(client);
        client = NULL;
        // Retry a stale reused socket only before the full request was transmitted.
        if (!reused || sent || !current(id)) break;
        reused = false;
    }
    memset(authorization, 0, sizeof(authorization));
    return result;
}

static cJSON *read_json(post_t post, uint32_t id, bool keep_connection)
{
    if (!post.client) return NULL;
    char *response = heap_caps_malloc(JSON_CAPACITY, MALLOC_CAP_SPIRAM);
    cJSON *answer = NULL;
    if (!response) memory_error("http_json");
    if (response) {
        size_t offset = 0;
        int64_t deadline = esp_timer_get_time() + 12000000;
        while (current(id) && offset < JSON_CAPACITY - 1 && esp_timer_get_time() < deadline) {
            int size = esp_http_client_read(post.client, response + offset, JSON_CAPACITY - 1 - offset);
            if (size > 0) offset += size;
            if (offset && esp_http_client_is_complete_data_received(post.client)) {
                response[offset] = 0;
                answer = cJSON_ParseWithOpts(response, NULL, true);
                break;
            }
            if (size <= 0 && size != -ESP_ERR_HTTP_EAGAIN) break;
        }
        free(response);
    }
    release_api_response(post.client, answer && keep_connection && current(id));
    return answer;
}

static int request_transcript(const utterance_t *job, const uint8_t *pcm, size_t length, char *text, size_t size,
                              bool transport_retry, bool *has_text_field)
{
    static const char preamble[] =
        "--" BOUNDARY "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"speech.wav\"\r\n"
        "Content-Type: audio/wav\r\n\r\n";
    static const char closing[] = "\r\n--" BOUNDARY "--\r\n";
    uint8_t header[44];
    pcm_wav_header(header, (uint32_t)length, SAMPLE_RATE);
    part_t parts[] = {
        {preamble, sizeof(preamble) - 1}, {header, sizeof(header)},
        {pcm, length}, {closing, sizeof(closing) - 1},
    };
    atomic_store(&asr_audio_bytes, length + sizeof(header));
    atomic_store(&asr_audio_hz, SAMPLE_RATE);
    post_t post = open_post(ASR_URL, "multipart/form-data; boundary=" BOUNDARY,
                            parts, sizeof(parts) / sizeof(parts[0]), job->id);
    if (!post.client && transport_retry && current(job->id) &&
        (post.http_status == 0 || post.http_status == 429 || post.http_status == 503 || post.http_status == 504)) {
        int16_t *retry_pcm = post.upload_failed ? heap_caps_malloc(length / 2, MALLOC_CAP_SPIRAM) : NULL;
        if (retry_pcm) {
            size_t bytes = pcm_decimate_by_two((const int16_t *)pcm, length / sizeof(int16_t), retry_pcm) * sizeof(int16_t);
            pcm_wav_header(header, (uint32_t)bytes, SAMPLE_RATE / 2);
            parts[2] = (part_t){retry_pcm, bytes};
            atomic_store(&asr_audio_bytes, bytes + sizeof(header));
            atomic_store(&asr_audio_hz, SAMPLE_RATE / 2);
            ESP_LOGI(TAG, "Retrying stalled ASR upload at %u Hz (%u bytes)", SAMPLE_RATE / 2, (unsigned)bytes);
        }
        vTaskDelay(pdMS_TO_TICKS(160));
        post = open_post(ASR_URL, "multipart/form-data; boundary=" BOUNDARY,
                         parts, sizeof(parts) / sizeof(parts[0]), job->id);
        free(retry_pcm);
    }
    cJSON *body = read_json(post, job->id, job->type == JOB_VOICE);
    const char *message = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(body, "text"));
    *has_text_field = message != NULL;
    while (message && isspace((unsigned char)*message)) ++message;
    text_copy(text, size, message);
    cJSON_Delete(body);
    return post.http_status;
}

static int asr_gain(const int16_t *pcm, size_t samples, size_t speech_start)
{
    int loudest = 0, peak = 0;
    for (size_t i = speech_start; i < samples; i += 320) {
        size_t count = samples - i < 320 ? samples - i : 320;
        int rms = pcm_rms(pcm + i, count);
        if (rms > loudest) loudest = rms;
    }
    if (loudest > 0 && loudest < 3000) {
        for (size_t i = 0; i < samples; ++i) {
            int magnitude = abs((int)pcm[i]);
            if (magnitude > peak) peak = magnitude;
        }
        int gain = 3000 * 256 / loudest;
        // Quiet wake commands can arrive at only a few hundred PCM counts.
        // Scale the recording uniformly and keep its largest sample in range.
        if (gain > 8 * 256) gain = 8 * 256;
        if (peak && gain > INT16_MAX * 256 / peak) gain = INT16_MAX * 256 / peak;
        return gain;
    }
    return 256;
}

static void apply_asr_gain(int16_t *pcm, size_t samples, int gain)
{
    if (gain == 256) return;
    for (size_t i = 0; i < samples; ++i) pcm[i] = (int32_t)pcm[i] * gain / 256;
}

static void normalize_asr_pcm(int16_t *pcm, size_t samples, size_t speech_start)
{
    apply_asr_gain(pcm, samples, asr_gain(pcm, samples, speech_start));
}

static asr_window_t capture_window(const utterance_t *job, size_t samples)
{
    asr_window_t window = job->compare_asr ? (asr_window_t){.end = samples} :
        recording_window(&job->raw, job->data, samples, job->noise_rms);
    if (job->wake_detected) {
        // Keep at least one second before WakeNet's hit for joined wake and command syllables.
        size_t hit = (size_t)job->wake_at_ms * (SAMPLE_RATE / 1000);
        size_t earliest = hit > SAMPLE_RATE ? hit - SAMPLE_RATE : 0;
        if (window.first > earliest) window.first = earliest;
        if (window.end < hit && hit <= samples) window.end = samples;
    }
    return window;
}

static bool transcribe(utterance_t *job, char *text, size_t size)
{
    uint32_t clean_started = esp_timer_get_time() / 1000;
    size_t wake_trim = job->type == JOB_VOICE && job->wake_detected ?
        pcm_wake_trim(job->bytes, job->wake_at_ms, SAMPLE_RATE) : 0;
    size_t samples = job->bytes / sizeof(int16_t);
    bool short_control = (job->followup || job->stop_only) && !job->wake_detected &&
                         samples <= SAMPLE_RATE * 2;
    bool short_wake = job->wake_detected && samples <= SAMPLE_RATE * 3;
    // Preserve consonants in short controls, including stop while roaming.
    bool raw_first = short_control && !job->compare_asr && job->raw.pages;
    if (raw_first) recording_raw_swap(&job->raw, job->data, job->bytes);
    asr_window_t window;
    ns_handle_t denoiser;
    uint8_t *primary;
    size_t selected;
    int gain;
    bool clean_separated;
    for (;;) {
        window = capture_window(job, samples);
        selected = window.end - window.first;
        primary = job->data + window.first * sizeof(int16_t);
        size_t post_wake = wake_trim / sizeof(int16_t);
        size_t speech_start = post_wake > window.first ? post_wake - window.first : 0;
        gain = asr_gain((const int16_t *)primary, selected, speech_start < selected ? speech_start : 0);
        clean_separated = job->raw.pages && !raw_first && window.clear_voice;
        denoiser = short_wake || short_control || clean_separated ? NULL : ns_pro_create(10, 0, SAMPLE_RATE);
        if ((gain == 256 && !denoiser) || recording_raw_protect(&job->raw, job->data, job->bytes,
                window.first * sizeof(int16_t), window.end * sizeof(int16_t))) break;
        // Still unmodified here. If preserving a second view failed, retry DSP once
        // with the intact processed recording, exactly like a single-track capture.
        if (denoiser) ns_destroy(denoiser);
        if (raw_first) recording_raw_swap(&job->raw, job->data, job->bytes);
        recording_raw_clear(&job->raw);
        raw_first = false;
    }
    apply_asr_gain((int16_t *)primary, selected, gain);
    if (denoiser) {
        int16_t input[160], output[160];
        for (size_t i = 0; i + sizeof(input) <= selected * sizeof(int16_t) && current(job->id); i += sizeof(input)) {
            memcpy(input, primary + i, sizeof(input));
            ns_process(denoiser, input, output);
            memcpy(primary + i, output, sizeof(output));
        }
        ns_destroy(denoiser);
    }
    atomic_store(&asr_preprocess_ms, elapsed_ms(clean_started));

    bool has_text_field;
    ESP_LOGI(TAG, "ASR input %u/%u ms, leading trim %u ms, clear separated=%d",
             (unsigned)(selected / (SAMPLE_RATE / 1000)), (unsigned)(samples / (SAMPLE_RATE / 1000)),
             (unsigned)(window.first / (SAMPLE_RATE / 1000)), clean_separated);
    int http = request_transcript(job, primary, selected * sizeof(int16_t), text, size, true, &has_text_field);
    bool only_wake = *text && wake_trim &&
        intent_from_heard_wake(text, audio_selected_wake()).type == INTENT_REPEAT_WAKE;
    bool alternate_track = job->raw.pages != NULL;
    if (!job->compare_asr && http == 200 && (alternate_track || wake_trim) &&
        (!*text || only_wake) && current(job->id)) {
        // The first request retains the complete utterance. If it only
        // recognized the wake word, emphasize the remaining speech in the
        // retry, keeping the overlap before WakeNet's hit in pcm_wake_trim.
        uint8_t *data = job->data;
        if (alternate_track) {
            recording_raw_restore(&job->raw, data, job->bytes);
            normalize_asr_pcm((int16_t *)data, samples, wake_trim / sizeof(int16_t));
        }
        char alternate[243] = {0};
        bool alternate_has_text;
        int alternate_http = request_transcript(job, data + wake_trim, job->bytes - wake_trim,
                                                alternate, sizeof(alternate), false, &alternate_has_text);
        ESP_LOGI(TAG, "ASR fallback %s, skipped %u ms, returned HTTP %d, %s",
                 raw_first ? "separated" : alternate_track ? "unseparated" : "original channel",
                 (unsigned)(wake_trim * 1000 / (SAMPLE_RATE * sizeof(int16_t))),
                 alternate_http, *alternate ? "text" : "no text");
        if (*alternate && (!only_wake ||
            intent_from_heard_wake(alternate, audio_selected_wake()).type != INTENT_REPEAT_WAKE)) {
            text_copy(text, size, alternate);
            http = alternate_http;
            has_text_field = alternate_has_text;
        }
    }
    if (!text[0] && !job->compare_asr && current(job->id)) {
        ESP_LOGW(TAG, "ASR returned no text (HTTP %d, %u bytes, internal heap %u)",
                 http, (unsigned)job->bytes, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        const char *result = http != 200 ? "asr_error" : has_text_field ? "asr_empty" : "asr_response";
        status(result, http, "", "");
    }
    return text[0] != 0;
}

static int compare_original(utterance_t *job, char *text, size_t capacity)
{
    if (!job->raw.pages) return 0;
    recording_raw_restore(&job->raw, job->data, job->bytes);
    normalize_asr_pcm((int16_t *)job->data, job->bytes / sizeof(int16_t), 0);
    bool has_text;
    return request_transcript(job, job->data, job->bytes, text, capacity, false, &has_text);
}

static const char *flash_finish_failure(const char *reason)
{
    if (!strcmp(reason, "length")) return "reply_incomplete";
    if (!strcmp(reason, "content_filter")) return "reply_filtered";
    return "flash_generation_stopped";
}

static bool chat(const char *text, bool action_only, uint32_t id,
                 const hardware_context_t *hardware, char *reply, size_t reply_size,
                 char *action, size_t action_size, char *pace, size_t pace_size)
{
    uint32_t flash_at = esp_timer_get_time() / 1000;
    char *payload = harness_request(text, action_only, false, false, hardware);
    if (!payload) { memory_error("request_json"); return false; }
    part_t part = {payload, strlen(payload)};
    post_t post = open_post(FLASH_URL, "application/json", &part, 1, id);
    cJSON_free(payload);
    cJSON *body = read_json(post, id, action_only);
    record_usage(body);
    cJSON *choices = cJSON_GetObjectItemCaseSensitive(body, "choices");
    cJSON *item = cJSON_GetArrayItem(choices, 0);
    cJSON *message = cJSON_GetObjectItemCaseSensitive(item, "message");
    const char *content = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "content"));
    cJSON *result = content ? cJSON_ParseWithOpts(content, NULL, true) : NULL;
    const char *reason = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(item, "finish_reason"));
    const char *failure = "flash_error";
    bool valid = false;
    if (action_only && cJSON_IsObject(result)) {
        const char *name = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(result, "action"));
        cJSON *pace_node = cJSON_GetObjectItemCaseSensitive(result, "pace");
        const char *speed = cJSON_GetStringValue(pace_node);
        valid = name && name[0] && strlen(name) < action_size &&
                cJSON_GetArraySize(result) == (pace_node ? 2 : 1) &&
                (!pace_node || (speed && (!strcmp(speed, "slow") || !strcmp(speed, "normal") ||
                                          !strcmp(speed, "fast"))));
        if (valid) {
            text_copy(action, action_size, name);
            text_copy(pace, pace_size, speed);
        }
    } else if (!action_only) {
        const char *answer = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(result, "reply"));
        if (answer && strlen(answer) >= reply_size) failure = "reply_too_long";
        else if (answer && *answer) {
            strcpy(reply, answer);
            valid = true;
        }
    }
    if (reason && strcmp(reason, "stop")) {
        valid = false;
        failure = flash_finish_failure(reason);
    }
    cJSON_Delete(result);
    cJSON_Delete(body);
    if (action_only && current(id)) atomic_store(&intent_ms, elapsed_ms(flash_at));
    else if (valid && !action_only) atomic_store(&flash_complete_ms, elapsed_ms(flash_at));
    if (!valid && current(id)) status(failure, post.http_status, NULL, NULL);
    return valid;
}

static bool enqueue_pcm(uint32_t id, const int16_t *pcm, size_t samples)
{
    int64_t deadline = esp_timer_get_time() + 1600000;
    while (samples && current(id) && esp_timer_get_time() < deadline) {
        if (audio_push_play(id, pcm, samples * sizeof(int16_t))) return true;
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    return samples == 0;
}

static bool finish_playback(uint32_t id)
{
    audio_end_play(id);
    int64_t deadline = esp_timer_get_time() + 3500000;
    while (esp_timer_get_time() < deadline) {
        if (atomic_load(&playback_done) == id) return true;
        if (atomic_load(&playback_failed) == id || !audio_turn_is_current(id)) break;
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    return false;
}

static bool begin_tts_retry(uint32_t id, const char *reply)
{
    if (!current(id) || !audio_prepare_playback_retry(id)) return false;
    atomic_store(&tts_retried, true);
    status("tts_retry", 0, NULL, reply);
    return true;
}

static bool speak_http_once(const char *reply, uint32_t id, bool *retryable)
{
    *retryable = false;
    atomic_store(&tts_path, TTS_DEEPSEEK_HTTP);
    uint32_t tts_at = esp_timer_get_time() / 1000;
    cJSON *payload = cJSON_CreateObject();
    if (!payload) { memory_error("request_json"); return false; }
    cJSON_AddStringToObject(payload, "text", reply);
    cJSON_AddStringToObject(payload, "voice_id", robot_config.voice);
    cJSON_AddStringToObject(payload, "format", "pcm");
    char *encoded = cJSON_PrintUnformatted(payload);
    cJSON_Delete(payload);
    if (!encoded) { memory_error("tts_request"); return false; }
    part_t part = {encoded, strlen(encoded)};
    post_t post = open_post(TTS_URL, "application/json", &part, 1, id);
    cJSON_free(encoded);
    if (!post.client) {
        if (current(id)) status("tts_error", post.http_status, NULL, NULL);
        return false;
    }
    atomic_store(&playback_done, 0);
    atomic_store(&playback_failed, 0);
    bool ok = audio_begin_cloud_play(id, false);
    size_t total = 0;
    int read_result = 0;
    bool complete = false;
    bool oversized = false;
    const char *failure = "open playback";
    const char *failure_phase = "tts_playback_error";
    if (ok) {
        status("speaking", 200, NULL, NULL);
        uint8_t input[1536];
        int16_t output[(sizeof(input) + 2) / 3];
        pcm_resampler_t resampler = {0};
        failure = "receive or queue PCM";
        int64_t deadline = esp_timer_get_time() + TTS_AUDIO_IDLE_US;
        while (ok && current(id) && atomic_load(&playback_failed) != id && esp_timer_get_time() < deadline) {
            int bytes = esp_http_client_read(post.client, (char *)input, sizeof(input));
            read_result = bytes;
            if (bytes == -ESP_ERR_HTTP_EAGAIN) continue;
            if (bytes <= 0) break;
            if (total + (size_t)bytes > TTS_MAX_BYTES) {
                oversized = true;
                break;
            }
            if (!total) atomic_store(&tts_first_ms, elapsed_ms(tts_at));
            total += bytes;
            size_t samples = pcm_resample_24_to_16(&resampler, input, bytes, output,
                                                   sizeof(output) / sizeof(output[0]));
            ok = enqueue_pcm(id, output, samples);
            deadline = esp_timer_get_time() + TTS_AUDIO_IDLE_US;
        }
        complete = esp_http_client_is_complete_data_received(post.client);
        bool audio_complete = !oversized && complete && read_result >= 0 && total >= 6 && !resampler.has_partial;
        bool can_continue = ok && current(id) && atomic_load(&playback_failed) != id;
        if (can_continue && !audio_complete) {
            failure_phase = oversized ? "tts_audio_too_long" : "tts_stream_incomplete";
            *retryable = !oversized;
        }
        ok = can_continue && audio_complete;
        if (ok) ok = enqueue_pcm(id, output, pcm_resampler_finish_16(&resampler, output));
        // TLS teardown may block. Let the speaker drain the last partial frame
        // as soon as all PCM has been queued.
        if (ok) audio_end_play(id);
    }
    esp_http_client_cleanup(post.client);
    if (ok) {
        failure = "drain playback";
        if (finish_playback(id)) return true;
    }
    if (current(id)) {
        ESP_LOGW(TAG, "TTS failed at %s: HTTP %d, PCM %u bytes, read %d, complete %d",
                 failure, post.http_status, (unsigned)total, read_result, complete);
        status(failure_phase, post.http_status, NULL, NULL);
    }
    return false;
}

static bool speak_http(const char *reply, uint32_t id, bool allow_retry)
{
    bool retryable;
    if (speak_http_once(reply, id, &retryable)) return true;
    if (allow_retry && retryable && begin_tts_retry(id, reply) && speak_http_once(reply, id, &retryable)) return true;
    audio_recover_playback(id);
    return false;
}

static local_tts_t *begin_local_tts(uint32_t id, size_t capacity, const char **failure)
{
    atomic_store(&tts_path, TTS_LOCAL);
    atomic_store(&playback_done, 0);
    atomic_store(&playback_failed, 0);
    local_tts_t *stream;
    esp_err_t err = local_tts_start(&stream, id, capacity);
    if (err == ESP_ERR_NO_MEM) {
        memory_error("local_tts_task");
        *failure = "no_memory";
    } else if (err == ESP_ERR_INVALID_STATE) {
        *failure = "tts_busy";
    }
    return stream;
}

static void report_local_playback(const local_tts_t *stream)
{
    if (atomic_load(&stream->started) && !atomic_load(&tts_first_ms) &&
        audio_turn_is_current(stream->id)) {
        atomic_store(&tts_first_ms, atomic_load(&stream->first_ms));
        status("speaking", 0, NULL, NULL);
    }
}

static bool drain_local_tts(local_tts_t *stream, const char *text, size_t length, bool valid,
                            const char **failure)
{
    const int64_t stall_us = 12000000, limit_us = 185000000;
    int64_t start = esp_timer_get_time(), progressed_at = start;
    unsigned progress = atomic_load(&stream->progress);
    bool waiting = valid && local_tts_publish(stream, text, length, true);
    while (waiting && !atomic_load(&stream->done) && audio_turn_is_current(stream->id)) {
        report_local_playback(stream);
        int64_t now = esp_timer_get_time();
        unsigned updated = atomic_load(&stream->progress);
        if (updated != progress) {
            progress = updated;
            progressed_at = now;
        }
        if (now - progressed_at >= stall_us || now - start >= limit_us) {
            *failure = "tts_timeout";
            ESP_LOGW(TAG, "Local TTS timed out (turn %" PRIu32 ")", stream->id);
            waiting = false;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    bool completed = waiting && atomic_load(&stream->done);
    if (!completed) atomic_store(&stream->cancelled, true);
    if (completed) report_local_playback(stream);
    bool played = completed && stream->success && finish_playback(stream->id);
    local_tts_release(stream);
    return played;
}

static bool speak_local(const char *reply, uint32_t id)
{
    size_t length = strlen(reply);
    const char *failure = "tts_error";
    local_tts_t *stream = begin_local_tts(id, length, &failure);
    if (stream && drain_local_tts(stream, reply, length, true, &failure)) return true;
    if (audio_turn_is_current(id)) {
        status(failure, 0, NULL, NULL);
        audio_recover_playback(id);
    }
    return false;
}

static bool speak(const char *reply, uint32_t id)
{
    return robot_config.tts_local ? speak_local(reply, id) : speak_http(reply, id, true);
}

typedef struct {
    esp_websocket_client_handle_t client;
    tts_pcm_queue_t pcm;
    SemaphoreHandle_t pcm_lock;
    bool pcm_closed;
    size_t queued_bytes;
    atomic_bool input_finished;
    atomic_uint pcm_bytes;
    atomic_uint first_pcm_at;
    uint32_t open_at, first_text_at;
    atomic_bool connected, failed, finished;
    unsigned opcode;
    size_t notice_bytes;
    char notice[512];
} tts_stream_t;

static void tts_stream_event(void *context, esp_event_base_t base, int32_t event, void *payload)
{
    (void)base;
    tts_stream_t *stream = context;
    if (event == WEBSOCKET_EVENT_CONNECTED || event == WEBSOCKET_EVENT_FINISH) {
        // These two events are dispatched synchronously from the socket task.
        ESP_LOGI(TAG, "TTS WebSocket %s; minimum free stack %u/%u bytes",
                 event == WEBSOCKET_EVENT_CONNECTED ? "connected" : "finished",
                 (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)TTS_WS_STACK_BYTES);
    }
    if (event == WEBSOCKET_EVENT_CONNECTED) {
        atomic_store(&tts_ws_ms, elapsed_ms(stream->open_at));
        atomic_store(&stream->connected, true);
    } else if (event == WEBSOCKET_EVENT_ERROR || event == WEBSOCKET_EVENT_DISCONNECTED ||
               event == WEBSOCKET_EVENT_CLOSED) {
        if (!atomic_load(&stream->finished)) atomic_store(&stream->failed, true);
    }
    if (event != WEBSOCKET_EVENT_DATA || atomic_load(&stream->failed) ||
        atomic_load(&stream->finished)) return;

    const esp_websocket_event_data_t *data = payload;
    if (data->op_code == 1 || data->op_code == 2) stream->opcode = data->op_code;
    else if (data->op_code != 0) return;
    if (data->data_len < 0) return;
    size_t bytes = data->data_len;
    if (stream->opcode == 2) {
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        // After finish_text the cloud worker only drains PCM. Propagate
        // backpressure to the socket without holding our queue lock. Before
        // finish_text this callback shares the driver's receive/send mutex:
        // retain a hard bound and never block a pending text send on itself.
        while (!stream->pcm_closed && !atomic_load(&stream->failed) &&
               atomic_load(&stream->input_finished) && stream->queued_bytes + bytes > TTS_QUEUE_TARGET) {
            xSemaphoreGive(stream->pcm_lock);
            vTaskDelay(pdMS_TO_TICKS(15));
            xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        }
        if (!stream->pcm_closed && !atomic_load(&stream->failed) && bytes) {
            size_t offset = atomic_load(&stream->pcm_bytes);
            if (bytes > TTS_MAX_BYTES - offset || bytes > TTS_QUEUE_LIMIT - stream->queued_bytes) {
                atomic_store(&stream->failed, true);
            } else if (!tts_pcm_append(&stream->pcm, (const uint8_t *)data->data_ptr, bytes)) {
                memory_error("tts_audio_queue");
                atomic_store(&stream->failed, true);
            } else {
                stream->queued_bytes += bytes;
                if (!offset) atomic_store(&stream->first_pcm_at, esp_timer_get_time() / 1000);
                atomic_store(&stream->pcm_bytes, offset + bytes);
            }
        }
        xSemaphoreGive(stream->pcm_lock);
    } else if (stream->opcode == 1) {
        if (bytes >= sizeof(stream->notice) - stream->notice_bytes) {
            atomic_store(&stream->failed, true);
            return;
        }
        if (bytes) memcpy(stream->notice + stream->notice_bytes, data->data_ptr, bytes);
        stream->notice_bytes += bytes;
        if (data->fin && data->payload_offset + data->data_len == data->payload_len) {
            stream->notice[stream->notice_bytes] = 0;
            cJSON *message = cJSON_Parse(stream->notice);
            const char *kind = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "event"));
            const char *code = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "code"));
            if (kind && !strcmp(kind, "finish")) {
                if (code && !strcmp(code, "success")) atomic_store(&stream->finished, true);
                else {
                    ESP_LOGW(TAG, "TTS WebSocket finish: %s", code ? code : "(missing code)");
                    atomic_store(&stream->failed, true);
                }
            }
            cJSON_Delete(message);
            stream->notice_bytes = 0;
        }
    }
}

static tts_stream_t *tts_stream_open(void)
{
    if (!atomic_load(&tts_reaper_ready) || atomic_exchange(&tts_ws_busy, true)) return NULL;
    tts_stream_t *stream = calloc(1, sizeof(*stream));
    if (stream) stream->pcm_lock = xSemaphoreCreateMutex();
    if (!stream || !stream->pcm_lock) {
        memory_error("tts_websocket");
        free(stream);
        atomic_store(&tts_ws_busy, false);
        return NULL;
    }
    stream->open_at = esp_timer_get_time() / 1000;
    char uri[112];
    snprintf(uri, sizeof(uri), TTS_WS_URL "?voice_id=%s&format=pcm", robot_config.voice);
    char headers[sizeof(robot_config.api_key) + 32];
    snprintf(headers, sizeof(headers), "Authorization: Bearer %s\r\n", robot_config.api_key);
    esp_websocket_client_config_t config = {
        .uri = uri, .headers = headers, .crt_bundle_attach = esp_crt_bundle_attach,
        .network_timeout_ms = 5500, .disable_auto_reconnect = true,
        .task_stack = TTS_WS_STACK_BYTES, .buffer_size = 2048,
    };
    stream->client = esp_websocket_client_init(&config);
    memset(headers, 0, sizeof(headers));
    esp_err_t error = stream->client ? esp_websocket_register_events(stream->client, WEBSOCKET_EVENT_ANY,
                                                                      tts_stream_event, stream) : ESP_ERR_NO_MEM;
    if (error == ESP_OK) error = esp_websocket_client_start(stream->client);
    if (error != ESP_OK) {
        const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        ESP_LOGW(TAG, "TTS WebSocket startup failed (%s); internal heap free=%u largest=%u (stack=%d)",
                 esp_err_to_name(error), (unsigned)heap_caps_get_free_size(caps),
                 (unsigned)heap_caps_get_largest_free_block(caps), config.task_stack);
        atomic_store(&stream->failed, true);
    }
    return stream;
}

static void tts_reap(void *unused)
{
    (void)unused;
    while (true) {
        tts_stream_t *stream;
        if (xQueueReceive(retired_tts, &stream, portMAX_DELAY) != pdTRUE) continue;
        // esp_websocket_client_destroy waits for the socket task to exit.
        // A stalled socket must not block ASR and Flash for the next turn.
        if (stream->client) esp_websocket_client_destroy(stream->client);
        vSemaphoreDelete(stream->pcm_lock);
        free(stream);
        atomic_store(&tts_ws_busy, false);
    }
}

static bool tts_stream_send(tts_stream_t *stream, const char *text)
{
    cJSON *body = cJSON_CreateObject();
    if (!body) return false;
    cJSON_AddStringToObject(body, "event", text ? "text" : "finish_text");
    if (text) cJSON_AddStringToObject(body, "text", text);
    char *encoded = cJSON_PrintUnformatted(body);
    cJSON_Delete(body);
    if (!encoded) { memory_error("tts_request"); return false; }
    if (text && !stream->first_text_at) stream->first_text_at = esp_timer_get_time() / 1000;
    int bytes = strlen(encoded);
    bool ok = esp_websocket_client_send_text(stream->client, encoded, bytes, pdMS_TO_TICKS(650)) == bytes;
    cJSON_free(encoded);
    return ok;
}

static bool tts_stream_pump(tts_stream_t *stream, uint32_t id, bool *started,
                            size_t *consumed, pcm_resampler_t *resampler)
{
    if (atomic_load(&stream->failed) || atomic_load(&playback_failed) == id || !current(id)) return false;
    size_t available = atomic_load(&stream->pcm_bytes);
    if (available > 0 && !*started) {
        if (!audio_begin_cloud_play(id, true)) return false;
        *started = true;
        if (stream->first_text_at) {
            atomic_store(&tts_first_ms, (int)(atomic_load(&stream->first_pcm_at) - stream->first_text_at));
        }
        status("speaking", 200, NULL, NULL);
    }
    enum { CHUNK_BYTES = 1024 };
    while (*consumed < available && current(id)) {
        const uint8_t *data;
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        size_t bytes = tts_pcm_peek(&stream->pcm, &data);
        xSemaphoreGive(stream->pcm_lock);
        if (!bytes) return false;
        if (bytes > available - *consumed) bytes = available - *consumed;
        if (bytes > CHUNK_BYTES) bytes = CHUNK_BYTES;
        int16_t output[(CHUNK_BYTES + 2) / 3];
        pcm_resampler_t next = *resampler;
        size_t count = pcm_resample_24_to_16(&next, data, bytes,
                                              output, sizeof(output) / sizeof(output[0]));
        if (count && !audio_push_play(id, output, count * sizeof(int16_t))) break;
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        tts_pcm_consume(&stream->pcm, bytes);
        stream->queued_bytes -= bytes;
        xSemaphoreGive(stream->pcm_lock);
        *resampler = next;
        *consumed += bytes;
    }
    return !atomic_load(&stream->failed) && atomic_load(&playback_failed) != id && current(id);
}

static bool flush_stream_text(tts_stream_t *stream, char *reply, size_t *sent, size_t length,
                              bool final)
{
    if (atomic_load(&stream->failed) || !atomic_load(&stream->connected)) return false;
    size_t ready = *sent;
    while (ready < length) {
        size_t segment = tts_text_segment(reply + ready, length - ready, final);
        if (!segment) break;
        ready += segment;
    }
    if (ready > *sent) {
        char next = reply[ready];
        reply[ready] = 0;
        bool sent_now = tts_stream_send(stream, reply + *sent);
        reply[ready] = next;
        if (!sent_now) return false;
        *sent = ready;
    }
    if (!final) return true;
    if (*sent != length || !tts_stream_send(stream, NULL)) return false;
    atomic_store(&stream->input_finished, true);
    return true;
}

static bool flash_stream_event(char *line, char *reply, size_t capacity, size_t *length,
                               bool *done, bool *stopped, const char **failure)
{
    if (strncmp(line, "data:", 5)) return true;
    const char *event = line + 5;
    while (*event == ' ') ++event;
    if (!strcmp(event, "[DONE]")) {
        *done = true;
        return true;
    }
    cJSON *body = cJSON_ParseWithOpts(event, NULL, true);
    if (!body || cJSON_GetObjectItemCaseSensitive(body, "error")) {
        cJSON_Delete(body);
        return false;
    }
    record_usage(body);
    cJSON *choice = cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(body, "choices"), 0);
    const char *finish = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(choice, "finish_reason"));
    const char *content = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(
        cJSON_GetObjectItemCaseSensitive(choice, "delta"), "content"));
    bool ok = true;
    if (content) {
        size_t bytes = strlen(content);
        if (bytes >= capacity - *length) {
            *failure = "reply_too_long";
            ok = false;
        } else {
            memcpy(reply + *length, content, bytes + 1);
            *length += bytes;
        }
    }
    if (finish) {
        *stopped = !strcmp(finish, "stop");
        if (!*stopped) {
            *failure = flash_finish_failure(finish);
            ok = false;
        }
    }
    cJSON_Delete(body);
    return ok;
}

enum { FLASH_LINE_BYTES = 2048, FLASH_MAX_LINE_BYTES = 8192 };
typedef struct {
    char small[FLASH_LINE_BYTES];
    char *large;
    size_t used;
    bool skipping;
} flash_line_t;

static bool flash_line_append(flash_line_t *line, char byte, const char **failure)
{
    if (line->skipping) return true;
    if (line->used < sizeof(line->small) - 1) {
        line->small[line->used++] = byte;
        return true;
    }
    if (memcmp(line->small, "data:", 5)) {
        line->skipping = true;
        return true;
    }
    if (line->used == sizeof(line->small) - 1) {
        if (!line->large) line->large = heap_caps_malloc(FLASH_MAX_LINE_BYTES, MALLOC_CAP_SPIRAM);
        if (!line->large) {
            memory_error("sse_line");
            *failure = "no_memory";
            return false;
        }
        memcpy(line->large, line->small, line->used);
    }
    if (line->used == FLASH_MAX_LINE_BYTES - 1) {
        *failure = "sse_line_too_long";
        return false;
    }
    line->large[line->used++] = byte;
    return true;
}

static char *flash_line_end(flash_line_t *line)
{
    char *event = NULL;
    if (!line->skipping) {
        event = line->used < sizeof(line->small) ? line->small : line->large;
        event[line->used] = 0;
    }
    line->used = 0;
    line->skipping = false;
    return event;
}

static bool stream_chat(const char *text, uint32_t id, bool include_context,
                        const hardware_context_t *hardware, char *reply, size_t capacity)
{
    int64_t start = esp_timer_get_time();
    atomic_store(&flash_first_ms, 0);
    atomic_store(&flash_complete_ms, 0);
    atomic_store(&tts_first_ms, 0);
    atomic_store(&playback_done, 0);
    atomic_store(&playback_failed, 0);
    char *request = harness_request(text, false, include_context, true, hardware);
    if (!request) { memory_error("chat_request"); return false; }
    bool local = robot_config.tts_local;
    local_tts_t *local_stream = NULL;
    bool local_failed = false;
    const char *local_error = "tts_error";
    tts_stream_t *stream = local ? NULL : tts_stream_open();
    if (stream) atomic_store(&tts_path, TTS_DEEPSEEK_WS);
    part_t part = {request, strlen(request)};
    post_t post = open_post(FLASH_URL, "application/json", &part, 1, id);
    cJSON_free(request);

    bool started = false, done = false, stopped = false, valid = post.client != NULL;
    const char *response_error = "flash_error";
    size_t length = 0, sent = 0, consumed = 0;
    pcm_resampler_t resampler = {0};
    if (post.client) {
        // The IDF read waits for its requested size or a timeout. Bound how
        // long partial SSE text and ready WebSocket audio can sit unprocessed.
        esp_http_client_set_timeout_ms(post.client, FLASH_STREAM_READ_MS);
        flash_line_t line = {0};
        char input[192];
        int64_t last_preview = 0;
        int64_t deadline = esp_timer_get_time() + FLASH_TEXT_IDLE_US;
        while (valid && !done && !stopped && current(id) && esp_timer_get_time() < deadline) {
            int bytes = esp_http_client_read(post.client, input, sizeof(input));
            if (bytes == 0 || (bytes < 0 && bytes != -ESP_ERR_HTTP_EAGAIN)) break;
            size_t before = length;
            for (int i = 0; i < bytes && valid && !done; ++i) {
                if (input[i] == '\r') continue;
                if (input[i] == '\n') {
                    char *event = flash_line_end(&line);
                    if (event) valid = flash_stream_event(event, reply, capacity, &length, &done, &stopped, &response_error);
                } else {
                    valid = flash_line_append(&line, input[i], &response_error);
                }
            }
            if (length != before) {
                int64_t now = esp_timer_get_time();
                deadline = now + FLASH_TEXT_IDLE_US;
                if (!before) atomic_store(&flash_first_ms, (int)((now - start) / 1000));
                if (!last_preview || now - last_preview >= 100000) {
                    status(started ? "speaking" : "flash", local && started ? 0 : 200, NULL, reply);
                    last_preview = now;
                }
            }
            if (local) {
                if (valid && length != before && !local_failed) {
                    if (!local_stream) local_stream = begin_local_tts(id, capacity, &local_error);
                    local_failed = !local_stream || !local_tts_publish(local_stream, reply, length, false);
                }
                if (local_stream) {
                    report_local_playback(local_stream);
                    started = atomic_load(&local_stream->started);
                    if (atomic_load(&local_stream->done)) local_failed = true;
                }
            } else if (stream) {
                if (valid && atomic_load(&stream->connected) && !atomic_load(&stream->failed) &&
                    !flush_stream_text(stream, reply, &sent, length, false)) atomic_store(&stream->failed, true);
                if (!atomic_load(&stream->failed) &&
                    !tts_stream_pump(stream, id, &started, &consumed, &resampler)) {
                    atomic_store(&stream->failed, true);
                }
            }
        }
        if (valid && !stopped && current(id)) {
            response_error = !done && esp_timer_get_time() >= deadline ?
                "flash_stream_timeout" : "flash_stream_incomplete";
        }
        free(line.large);
        // A short spoken reply can finish before the next follow-up. Drain
        // at most one more read for trailing SSE metadata and [DONE]. A
        // complete HTTP response can still have unread bytes cached by IDF.
        bool reuse = include_context && valid && stopped && length && length <= 120 && current(id);
        if (reuse) {
            int tail = esp_http_client_read(post.client, line.small, sizeof(line.small));
            reuse = tail >= 0 && tail < (int)sizeof(line.small) && current(id);
        }
        release_api_response(post.client, reuse);
    }
    // DeepSeek marks the final content frame with stop. An EOF before that
    // frame is incomplete; losing the subsequent [DONE] marker isn't.
    valid = valid && stopped && length && current(id);
    if (valid) {
        atomic_store(&flash_complete_ms, (int)((esp_timer_get_time() - start) / 1000));
        status(started ? "speaking" : "flash", 200, NULL, reply);
    }
    if (local) {
        if (valid && !local_stream && !local_failed) local_stream = begin_local_tts(id, capacity, &local_error);
        const char *failure = valid ? local_error : response_error;
        bool played = local_stream && drain_local_tts(local_stream, reply, length, valid && !local_failed, &failure);
        if (!played && current(id)) {
            status(failure, post.http_status, NULL, reply);
            audio_recover_playback(id);
        }
        return played;
    }
    bool spoken = false, stream_complete = false;
    if (stream && valid) {
        // Flash can finish a short reply while the parallel TLS upgrade is still in flight.
        int64_t connect_deadline = esp_timer_get_time() + 750000;
        while (!atomic_load(&stream->connected) && !atomic_load(&stream->failed) &&
               current(id) && esp_timer_get_time() < connect_deadline) vTaskDelay(pdMS_TO_TICKS(15));
        valid = current(id);
    }
    if (stream && valid && flush_stream_text(stream, reply, &sent, length, true)) {
        int64_t deadline = esp_timer_get_time() + TTS_AUDIO_IDLE_US;
        while (esp_timer_get_time() < deadline) {
            size_t before = consumed;
            if (!tts_stream_pump(stream, id, &started, &consumed, &resampler)) break;
            if (consumed != before) deadline = esp_timer_get_time() + TTS_AUDIO_IDLE_US;
            if (atomic_load(&stream->finished) && consumed == atomic_load(&stream->pcm_bytes)) {
                int16_t tail[PCM_TTS_TAIL_SAMPLES];
                stream_complete = consumed >= 6 && !resampler.has_partial;
                spoken = stream_complete && enqueue_pcm(id, tail, pcm_resampler_finish_16(&resampler, tail));
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
    if (spoken) audio_end_play(id);
    if (stream) {
        // Drop unplayed bytes on cancellation, even if TLS teardown is delayed.
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        stream->pcm_closed = true;
        tts_pcm_clear(&stream->pcm);
        xSemaphoreGive(stream->pcm_lock);
        // Only one allocated WebSocket exists until the reaper relinquishes
        // its slot. No other producer can fill this one-entry queue.
        BaseType_t queued = xQueueSend(retired_tts, &stream, 0);
        assert(queued == pdTRUE);
    }
    if (spoken && finish_playback(id)) return true;
    if (!current(id)) return false;
    bool player_failed = stream_complete || atomic_load(&playback_failed) == id;
    if (valid && !player_failed && begin_tts_retry(id, reply)) {
        ESP_LOGW(TAG, "Streaming TTS did not finish (%u PCM bytes consumed); replaying via HTTP TTS",
                 (unsigned)consumed);
        return speak_http(reply, id, false);
    }
    const char *failure = player_failed ? "tts_playback_error" : "tts_stream_incomplete";
    status(valid ? failure : response_error, valid ? 0 : post.http_status, NULL, reply);
    audio_recover_playback(id);
    return false;
}

static const char *motion_feedback_reply(motion_feedback_t feedback)
{
    if (feedback == MOTION_FEEDBACK_DIRECTION) return "往哪个方向走？";
    if (feedback == MOTION_FEEDBACK_DECLINED) return "好，不做这个动作。";
    return NULL;
}

static const char *intent_name(intent_t intent)
{
    if (intent.feedback == MOTION_FEEDBACK_DIRECTION) return "clarify_direction";
    if (intent.feedback == MOTION_FEEDBACK_DECLINED) return "declined";
    switch (intent.type) {
        case INTENT_DRIVE: return action_name(intent.action);
        case INTENT_STOP: return "stop";
        case INTENT_EXPLORE: return "explore";
        case INTENT_GOTO: return "navigate";
        case INTENT_MARK: return "mark";
        case INTENT_REMEMBER: return "remember";
        case INTENT_FACE_SOUND: return "face_sound";
        case INTENT_APPROACH: return "approach";
        case INTENT_SUSTAIN_FORWARD: return "forward_until_blocked";
        case INTENT_ROAM: return "roam";
        case INTENT_REPEAT_WAKE: return "wake";
        case INTENT_VOLUME_SET:
        case INTENT_VOLUME_CHANGE: return "volume";
        case INTENT_VOICE_PACE: return "voice_pace";
        case INTENT_MOTOR_LOCK: return "emergency";
        case INTENT_MOTOR_ENABLE: return "motor_enable";
        case INTENT_END_DIALOG: return "end_dialog";
        case INTENT_CHAT: return "none";
    }
    return "none";
}

static int voice_pwm(voice_pace_t pace)
{
    if (pace == PACE_CURRENT) pace = atomic_load(&voice_pace);
    if (pace == PACE_SLOW) return 160;
    if (pace == PACE_FAST) return MOTOR_MAX_PWM;
    return VOICE_NORMAL_PWM;
}

static const char *drive_block_reason(action_t action)
{
    motion_status_t chassis = motion_status();
    if (chassis.output_fault) return "轮子的驱动出了点问题，请大人帮我看看。";
    if (action != BACK && chassis.blocked && !sonar_can_guard(chassis.sonar))
        return "车头还没量清前方距离，我先停在这儿。";
    if (!chassis.armed) {
        return chassis.blocked ? "前面有东西挡着，轮子还锁着呢。" :
            "我的轮子还锁着呢，请大人在网页上启用。";
    }
    if (action != BACK && chassis.blocked) {
        return "前面有东西挡着，我先停在这儿。";
    }
    return NULL;
}

static uint32_t start_voice_drive(intent_t intent, uint32_t turn, const char **reason)
{
    *reason = drive_block_reason(intent.action);
    if (*reason) return 0;
    uint32_t ticket = nav_voice_drive(intent.action, voice_pwm(intent.pace), intent.move, turn);
    if (!ticket) {
        *reason = drive_block_reason(intent.action);
        motion_status_t front = motion_status();
        if (!*reason && intent.action == FORWARD && front.valid && !voice_forward_room_cm(front.cm)) {
            *reason = "前面离得太近了，我先停在这儿。";
        }
        if (!*reason) *reason = "车轮未就绪，动作未启动";
    }
    return ticket;
}

static const char *try_drive(intent_t intent, uint32_t turn)
{
    const char *reason;
    uint32_t ticket = start_voice_drive(intent, turn, &reason);
    if (!ticket) return reason;
    int duration = motion_status().duration_ms;
    const int64_t deadline = esp_timer_get_time() + (duration + 360) * 1000;
    while (current(turn) && esp_timer_get_time() < deadline) {
        motion_status_t chassis = motion_status();
        if (chassis.ticket != ticket) break;
        if (chassis.result == MOTION_DONE) {
            switch (intent.action) {
                case FORWARD: return "好，往前走了。";
                case BACK: return "好，往后退了。";
                case LEFT: return "好，向左转了。";
                case RIGHT: return "好，向右转了。";
                case WIGGLE: return "好，扭一下。";
                case STOP: break;
            }
        }
        if (chassis.result == MOTION_ABORTED) {
            if (chassis.stop_reason && !strcmp(chassis.stop_reason, "obstacle")) {
                return "前面有东西，我先停下啦。";
            }
            if (chassis.stop_reason && (!strcmp(chassis.stop_reason, "echo") ||
                !strcmp(chassis.stop_reason, "echo_range") || !strcmp(chassis.stop_reason, "stale"))) {
                return "我没量清前面有多远，先停下啦。";
            }
            return "轮子刚才停下了，等一下再试吧。";
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return "我还没确认轮子转好了，请大人帮我看看。";
}

typedef struct { const char *text; const uint8_t *start, *end; } local_clip_t;
#define LOCAL_CLIP(name, phrase) \
    extern const uint8_t reply_##name##_start[] asm("_binary_reply_" #name "_pcm_start"); \
    extern const uint8_t reply_##name##_end[] asm("_binary_reply_" #name "_pcm_end"); \
    static const local_clip_t name##_clip = {phrase, reply_##name##_start, reply_##name##_end}
LOCAL_CLIP(lock, "轮子锁好了。");
LOCAL_CLIP(soft, "我小声一点。");
LOCAL_CLIP(loud, "我大声一点。");
LOCAL_CLIP(volume, "音量调好啦。");
LOCAL_CLIP(slow, "下次慢一点。");
LOCAL_CLIP(fast, "下次快一点。");
LOCAL_CLIP(normal, "恢复正常速度。");
LOCAL_CLIP(bye, "好，下次聊。");
#undef LOCAL_CLIP

static bool speak_clip(const local_clip_t *clip, uint32_t id)
{
    atomic_store(&playback_done, 0);
    atomic_store(&playback_failed, 0);
    if (!audio_begin_play(id, false)) {
        if (current(id)) status("tts_error", 0, NULL, NULL);
        return false;
    }
    for (const uint8_t *pcm = clip->start; pcm < clip->end;) {
        size_t bytes = clip->end - pcm;
        if (bytes > MAX_WIRE_BYTES) bytes = MAX_WIRE_BYTES;
        if (!enqueue_pcm(id, (const int16_t *)pcm, bytes / sizeof(int16_t))) break;
        pcm += bytes;
        if (pcm == clip->end && finish_playback(id)) return true;
    }
    if (current(id)) status("tts_error", 0, NULL, NULL);
    audio_recover_playback(id);
    return false;
}

static const char *perform_local(intent_t intent, uint32_t id, const local_clip_t **clip)
{
    switch (intent.type) {
        case INTENT_MOTOR_LOCK:
            control_stop(SRC_VOICE, true);
            *clip = &lock_clip;
            break;
        case INTENT_END_DIALOG:
            audio_end_dialog(id);
            *clip = &bye_clip;
            break;
        case INTENT_MOTOR_ENABLE:
            return motion_status().armed ? "我的轮子已经准备好啦。你想让我往哪边走？" :
                "请大人在我的网页上开启电机。我在这儿等你。";
        case INTENT_VOICE_PACE:
            atomic_store(&voice_pace, intent.pace);
            *clip = intent.pace == PACE_SLOW ? &slow_clip : intent.pace == PACE_FAST ? &fast_clip : &normal_clip;
            break;
        case INTENT_VOLUME_SET:
        case INTENT_VOLUME_CHANGE: {
            int applied;
            if (!network_change_volume(intent.volume, intent.type == INTENT_VOLUME_CHANGE, &applied)) {
                return "我刚才没调好声音，再试一下吧。";
            }
            if (applied == 0) return "好，我先安静一会儿。";
            if (applied == SPEAKER_MAX_VOLUME || intent.type == INTENT_VOLUME_SET) *clip = &volume_clip;
            else *clip = intent.volume > 0 ? &loud_clip : &soft_clip;
            break;
        }
        default: return NULL;
    }
    return (*clip)->text;
}

static const char *start_approach(direction_t direction, uint32_t turn)
{
    if (nav_approach_for_turn(direction, voice_pwm(PACE_SLOW), turn)) {
        return direction == DIR_UNKNOWN ? "再叫一声，我在听方向。" : "我朝你这边来。";
    }
    const char *blocked = drive_block_reason(FORWARD);
    return blocked ? blocked : "车轮正忙，等停稳再叫我。";
}

static const char *perform(intent_t intent, const char *text, direction_t direction, uint32_t turn)
{
    bool accepted;
    if (intent.type != INTENT_REMEMBER && intent.type != INTENT_MARK &&
        (intent.type == INTENT_SUSTAIN_FORWARD ? nav_stop_other_continuous() : nav_stop_continuous())) {
        int64_t deadline = esp_timer_get_time() + 250000;
        while (current(turn) && esp_timer_get_time() < deadline && motion_status().braking) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    if (!current(turn)) return NULL;
    switch (intent.type) {
        case INTENT_DRIVE:
            return try_drive(intent, turn);
        case INTENT_SUSTAIN_FORWARD: {
            const char *blocked = drive_block_reason(FORWARD);
            if (blocked) return blocked;
            return nav_forward_for_turn(voice_pwm(intent.pace), turn)
                ? "我沿着车头方向往前走，有障碍就停。"
                : "我现在还不能往前走，等我停稳再试吧。";
        }
        case INTENT_ROAM:
            return nav_roam_for_turn(voice_pwm(intent.pace), turn)
                ? "我去附近转转。你说停，我就停。"
                : "轮子还没准备好，等我停稳再试吧。";
        case INTENT_APPROACH:
            return start_approach(intent_approach_direction(text, direction), turn);
        case INTENT_EXPLORE:
            return nav_explore_for_turn(turn) ? "好呀，我慢慢看看周围。" : "我还没准备好。请大人帮我准备一下吧。";
        case INTENT_GOTO:
            return nav_go_name_for_turn(intent.argument, turn) ? "好呀，我试着开过去。" :
                "我还没找到路。请大人帮我看看吧。";
        case INTENT_MARK:
            return nav_mark_for_turn(intent.argument, turn) && nav_save() ? "好呀，我记住这个地方了。" :
                "我现在还记不下这个地方。我们等一等吧。";
        case INTENT_REMEMBER:
            return harness_remember(intent.argument) ? "好呀，我记住啦。" : "我现在没记下来。我们等会儿再试吧。";
        case INTENT_FACE_SOUND:
            if (direction == DIR_CENTER) return "你的声音在车身中线上，我听不出是在前面还是后面。";
            if (direction != DIR_LEFT && direction != DIR_RIGHT) return "我还没听出你在哪边。可以再叫我一声吗？";
            accepted = nav_voice_drive(direction == DIR_LEFT ? LEFT : RIGHT, voice_pwm(PACE_CURRENT),
                                       VOICE_MOVE_FACE, turn) != 0;
            return accepted ? "好呀，我试着转过来。" : "我现在还不能转。我们等一等吧。";
        default: return NULL;
    }
}

static void finish_dialog(uint32_t id)
{
    if (current(id)) status("idle", 200, NULL, NULL);
}

static void report_intent(intent_t intent, bool local)
{
    xSemaphoreTake(status_lock, portMAX_DELAY);
    text_copy(last_intent, sizeof(last_intent), intent_name(intent));
    last_intent_local = local;
    xSemaphoreGive(status_lock);
}

static void reset_timing(uint32_t id, uint32_t origin_ms)
{
    atomic_store(&timing_id, 0);
    atomic_store(&endpoint_ms, 0);
    atomic_store(&queue_ms, 0);
    atomic_store(&intent_ms, 0);
    atomic_store(&asr_ms, 0);
    atomic_store(&asr_preprocess_ms, 0);
    atomic_store(&asr_audio_bytes, 0);
    atomic_store(&asr_audio_hz, 0);
    atomic_store(&asr_requests, 0);
    atomic_store(&asr_connect_ms, 0);
    atomic_store(&asr_upload_ms, 0);
    atomic_store(&asr_headers_ms, 0);
    atomic_store(&first_play_ms, 0);
    atomic_store(&tts_ws_ms, 0);
    atomic_store(&prompt_tokens, -1);
    atomic_store(&completion_tokens, -1);
    atomic_store(&cached_tokens, -1);
    atomic_store(&http_reused, false);
    atomic_store(&asr_reused, false);
    atomic_store(&timing_origin_ms, origin_ms);
    atomic_store(&timing_id, id);
    atomic_store(&flash_first_ms, 0);
    atomic_store(&flash_complete_ms, 0);
    atomic_store(&tts_first_ms, 0);
    atomic_store(&tts_path, TTS_NONE);
    atomic_store(&tts_retried, false);
}

static bool local_motion(intent_t intent)
{
    return intent.type == INTENT_APPROACH || intent.type == INTENT_STOP || (intent.type == INTENT_DRIVE &&
        intent.action >= FORWARD && intent.action <= RIGHT);
}

static void execute_silent_motion(intent_t intent, uint32_t id, const char *text, direction_t direction,
                                  bool offline_recognized, bool parsed_locally)
{
    if (!audio_turn_is_current(id)) return;
    const char *result;
    if (intent.type == INTENT_STOP || intent.type == INTENT_MOTOR_LOCK) {
        control_stop(SRC_VOICE, intent.type == INTENT_MOTOR_LOCK);
        result = intent.type == INTENT_MOTOR_LOCK ? "已急停并锁定电机" : "已停车";
    } else if (intent.type == INTENT_SUSTAIN_FORWARD) {
        nav_stop_other_continuous();
        result = nav_forward_for_turn(voice_pwm(intent.pace), id) ? "已持续前进" : "车轮未就绪，持续前进未启动";
    } else if (intent.type == INTENT_APPROACH) {
        nav_stop_continuous();
        result = start_approach(intent_approach_direction(text, direction), id);
    } else {
        nav_stop_continuous();
        if (start_voice_drive(intent, id, &result)) result = "动作已下发";
    }
    if (audio_turn_is_current(id)) {
        snapshot_hardware(direction);
        report_intent(intent, parsed_locally);
        status(offline_recognized ? "local_command" : "silent_command", offline_recognized ? 0 : 200, text, result);
        if (offline_recognized) ESP_LOGI("voice_cmd", "%s: %s", intent_name(intent), result);
        audio_offer_followup(id);
    }
}

void cloud_local_voice_command(uint32_t id, voice_command_t command, direction_t direction, voice_move_t move)
{
    static const struct { action_t action; const char *text; intent_type_t type; } basic[] = {
        [VOICE_CMD_FORWARD] = {FORWARD, "前进", INTENT_DRIVE},
        [VOICE_CMD_BACK] = {BACK, "后退", INTENT_DRIVE},
        [VOICE_CMD_LEFT] = {LEFT, "左转", INTENT_DRIVE},
        [VOICE_CMD_RIGHT] = {RIGHT, "右转", INTENT_DRIVE},
        [VOICE_CMD_STOP] = {STOP, "停车", INTENT_STOP},
        [VOICE_CMD_EMERGENCY] = {STOP, "急停", INTENT_MOTOR_LOCK},
        [VOICE_CMD_SUSTAIN] = {FORWARD, "一直往前走", INTENT_SUSTAIN_FORWARD},
        [VOICE_CMD_APPROACH] = {STOP, "往我这边走", INTENT_APPROACH},
    };
    if (command < VOICE_CMD_FORWARD || command == VOICE_CMD_NON_MOTION || command > VOICE_CMD_MAX_VOLUME) return;
    // This capture may have a RAM buffer for cloud fallback. Release it without
    // handing it to HTTPS, and leave no timing values from the previous turn.
    if (recording.id == id) release_payload(&recording);
    reset_timing(id, esp_timer_get_time() / 1000);
    atomic_store(&asr_failures, 0);
    if (command >= VOICE_CMD_LOUDER) {
        // Capture runs with a PSRAM stack. The internal-stack worker owns NVS writes.
        utterance_t job = {.id = id, .type = JOB_VOLUME, .command = command};
        if (atomic_load(&initialized)) {
            xSemaphoreTake(jobs_lock, portMAX_DELAY);
            discard_stale_job_locked(0);
            bool queued = audio_turn_is_current(id) && xQueueSend(jobs, &job, 0) == pdTRUE;
            xSemaphoreGive(jobs_lock);
            if (queued) return;
        }
        audio_offer_followup(id);
        return;
    }
    execute_silent_motion((intent_t){
        .type = basic[command].type,
        .action = basic[command].action, .pace = PACE_CURRENT, .direct = true, .move = move,
    }, id, basic[command].text, direction, true, true);
}

static void finish_silent_motion(intent_t intent, utterance_t *job, const char *text, bool parsed_locally)
{
    if (intent.type == INTENT_STOP || intent.type == INTENT_MOTOR_LOCK || esp_timer_get_time() - job->captured_at <= 12000000) {
        execute_silent_motion(intent, job->id, text, job->direction, false, parsed_locally);
    } else {
        report_intent(intent, parsed_locally);
        status("silent_command", 200, text, "动作指令已过期");
        audio_offer_followup(job->id);
    }
}

static intent_t parse_command(const char *text, bool confirmed_wake)
{
    intent_t intent = confirmed_wake ? intent_from_heard_wake(text, audio_selected_wake()) :
                                     intent_from_transcript(text, audio_selected_wake());
    if (intent.feedback == MOTION_FEEDBACK_DECLINED && intent.action != STOP) {
        motion_status_t chassis = motion_status();
        if ((chassis.moving || chassis.result == MOTION_RUNNING) && chassis.action == intent.action)
            return (intent_t){.type = INTENT_STOP};
    }
    return intent;
}

static bool firmware_intent(intent_t parsed)
{
    return parsed.direct || parsed.feedback || parsed.type == INTENT_REPEAT_WAKE || parsed.type == INTENT_STOP ||
        parsed.type == INTENT_MOTOR_LOCK || parsed.type == INTENT_MOTOR_ENABLE || parsed.type == INTENT_END_DIALOG ||
        parsed.type == INTENT_VOICE_PACE || parsed.type == INTENT_VOLUME_CHANGE || parsed.type == INTENT_VOLUME_SET;
}

static void handle_volume_command(const utterance_t *job)
{
    static const struct { const char *text; int amount; bool relative; } commands[] = {
        {"大声一点", 8, true}, {"小声一点", -8, true}, {"静音", 0, false},
        {"恢复声音", SPEAKER_DEFAULT_VOLUME, false}, {"音量调到最大", SPEAKER_MAX_VOLUME, false},
    };
    const unsigned index = job->command - VOICE_CMD_LOUDER;
    if (index >= sizeof(commands) / sizeof(*commands)) return;
    const char *text = commands[index].text;
    intent_t intent = {.type = commands[index].relative ? INTENT_VOLUME_CHANGE : INTENT_VOLUME_SET,
                        .volume = commands[index].amount};
    if (!audio_turn_is_current(job->id)) return;
    const local_clip_t *clip = NULL;
    const char *reply = perform_local(intent, job->id, &clip);
    report_intent(intent, true);
    status("local_command", 0, text, reply);
    if (clip && network_ready() && speak_clip(clip, job->id)) finish_dialog(job->id);
    else audio_offer_followup(job->id);
}

static void handle(utterance_t *job, char *reply)
{
    uint32_t id = job->id;
    bool local_test = job->type == JOB_TEXT_TTS && robot_config.tts_local;
    bool offline_allowed = local_test || job->type == JOB_TEXT_INTENT;
    if (!(offline_allowed ? audio_turn_is_current(id) : current(id))) return;
    char text[243] = {0}, action[32] = {0}, pace[8] = {0};
    reply[0] = 0;
    reset_timing(id, job->type <= JOB_ASR_ONLY ? job->speech_end_ms : esp_timer_get_time() / 1000);
    if (job->type <= JOB_ASR_ONLY) {
        uint32_t captured_ms = job->captured_at / 1000;
        atomic_store(&endpoint_ms, (int)(captured_ms - job->speech_end_ms));
        atomic_store(&queue_ms, elapsed_ms(captured_ms));
    }
    if (job->type == JOB_TEXT_STREAM) {
        const char *prompt = (const char *)job->data;
        hardware_context_t hardware = snapshot_hardware(DIR_UNKNOWN);
        status("flash", 0, prompt, "");
        if (stream_chat(prompt, id, false, &hardware, reply, ROVER_REPLY_BYTES) && current(id)) {
            status("tts_done", 200, NULL, reply);
        }
        return;
    }
    if (job->type == JOB_TEXT_CHAT) {
        const char *prompt = (const char *)job->data;
        hardware_context_t hardware = snapshot_hardware(DIR_UNKNOWN);
        status("flash", 0, prompt, "");
        if (chat(prompt, false, id, &hardware, reply, ROVER_REPLY_BYTES, action, sizeof(action), pace, sizeof(pace)) && current(id)) {
            status("flash_done", 200, NULL, reply);
        }
        return;
    }
    if (job->type == JOB_TEXT_INTENT) {
        const char *prompt = (const char *)job->data;
        report_intent((intent_t){.type = INTENT_CHAT}, true);
        intent_t parsed = parse_command(prompt, false);
        const char *feedback = motion_feedback_reply(parsed.feedback);
        if (feedback) {
            report_intent(parsed, true);
            status("intent_done", 200, prompt, feedback);
            return;
        }
        if (firmware_intent(parsed)) {
            report_intent(parsed, true);
            snprintf(reply, ROVER_REPLY_BYTES, "固件直接识别 %s%s", intent_name(parsed),
                     parsed.needs_acoustic_forward ? "；实际行驶还需 MultiNet 同时确认" : "");
            status("intent_done", 200, prompt, reply);
            return;
        }
        if (!intent_model_candidate(prompt, parsed)) {
            status("intent_done", 200, prompt, "普通对话，无行驶指令");
            return;
        }
        if (!network_ready()) {
            status("intent_offline", 0, prompt, "这句需要联网后用 Flash 校验");
            return;
        }
        status("flash", 0, prompt, "");
        if (chat(prompt, true, id, NULL, reply, ROVER_REPLY_BYTES, action, sizeof(action), pace, sizeof(pace)) && current(id)) {
            intent_t checked = intent_from_model(prompt, parsed, action, pace);
            report_intent(checked, false);
            snprintf(reply, ROVER_REPLY_BYTES, "Flash 判定 %s · 固件校验 %s", action, intent_name(checked));
            status("intent_done", 200, NULL, reply);
        }
        return;
    }
    if (job->type == JOB_TEXT_TTS) {
        const char *prompt = (const char *)job->data;
        status("tts", 0, "", prompt);
        if (speak(prompt, id) && audio_turn_is_current(id)) status("tts_done", local_test ? 0 : 200, NULL, NULL);
        return;
    }
    status("asr", 0, "", "");
    report_intent((intent_t){.type = INTENT_CHAT}, false);
    uint32_t asr_at = esp_timer_get_time() / 1000;
    bool transcribed = transcribe(job, text, sizeof(text));
    atomic_store(&asr_ms, elapsed_ms(asr_at));
    if (!current(id)) return;
    if (job->compare_asr) {
        // This manual debug action compares the two buffers from the same
        // recording. Neither transcript is passed to the motion controller.
        int raw_http = compare_original(job, reply, ROVER_REPLY_BYTES);
        if (current(id)) {
            atomic_store(&asr_ms, elapsed_ms(asr_at));
            status("asr_compare_done", raw_http, text, reply);
        }
        return;
    }
    // Retries and the manual A/B comparison above are the last PCM readers.
    // Keep only the command metadata during classification, driving and TTS.
    release_payload(job);
    if (!transcribed) {
        if (job->stop_only) {
            audio_end_dialog(id);
        } else if (job->type == JOB_VOICE) {
            if (job->wake_detected && audio_rewake_for_turn(id)) {
                atomic_store(&asr_failures, 0);
            } else if (atomic_fetch_add(&asr_failures, 1) == 0) {
                audio_offer_followup(id);
            } else {
                audio_end_dialog(id);
            }
        }
        return;
    }
    atomic_store(&asr_failures, 0);
    status("asr_done", 200, text, "");
    if (job->type == JOB_ASR_ONLY) {
        snapshot_hardware(job->direction);
        status("asr_done", 200, text, "");
        return;
    }
    intent_t parsed = parse_command(text, job->wake_detected);
    if (job->stop_only) {
        if (parsed.type == INTENT_STOP || parsed.type == INTENT_MOTOR_LOCK) finish_silent_motion(parsed, job, text, true);
        audio_end_dialog(id);
        return;
    }
    if (parsed.type == INTENT_REPEAT_WAKE && !job->hands_free) {
        report_intent(parsed, true);
        status("rewake", 200, text, "");
        if (!audio_rewake_for_turn(id)) audio_offer_followup(id);
        return;
    }
    bool needs_wake = job->hands_free && !intent_hands_free_allows(parsed.type);
    const char *local = motion_feedback_reply(parsed.feedback);
    if (needs_wake) local = robot_config.wake_mode == VOICE_WAKE_NAME ? "动作没听清，请朝我说一遍。" :
                           "请先说唤醒词，再告诉我要做什么。";
    if (!needs_wake && parsed.needs_acoustic_forward && !job->acoustic_forward) {
        parsed = (intent_t){.type = INTENT_CHAT};
        local = robot_config.wake_mode == VOICE_WAKE_EVERY_TURN ? "没听清，请唤醒我后说往前走。" : "没听清，请再说一次往前走。";
    } else if (!needs_wake && job->acoustic_forward && parsed.type == INTENT_DRIVE && parsed.action != FORWARD) {
        parsed = (intent_t){.type = INTENT_CHAT};
        local = "方向没听清，请再说一次。";
    }
    if (!local && local_motion(parsed) && (parsed.direct || parsed.type == INTENT_STOP)) {
        finish_silent_motion(parsed, job, text, true);
        return;
    }
    intent_t intent = parsed;
    const local_clip_t *clip = NULL;
    if (!local) local = perform_local(parsed, id, &clip);
    if (local || parsed.direct) report_intent(parsed, true);
    if (!local && parsed.direct) {
        local = esp_timer_get_time() - job->captured_at > 12000000 ?
            "等得有点久，你再叫我一次吧。" : perform(parsed, text, job->direction, id);
    }
    if (!local && !job->hands_free && intent_model_candidate(text, parsed)) {
        status("flash", 0, text, "");
        bool classified = chat(text, true, id, NULL, reply, ROVER_REPLY_BYTES, action, sizeof(action), pace, sizeof(pace));
        if (!current(id)) return;
        if (!classified) {
            local = "刚才没听明白。你可以再说一次。";
        } else {
            intent = intent_from_model(text, parsed, action, pace);
            report_intent(intent, false);
            if (local_motion(intent)) {
                finish_silent_motion(intent, job, text, false);
                return;
            }
            if (intent.type != INTENT_CHAT) {
                local = esp_timer_get_time() - job->captured_at > 12000000 ?
                    "等得有点久，你再叫我一次吧。" : perform(intent, text, job->direction, id);
            }
        }
    }
    if (!current(id)) return;
    hardware_context_t hardware = snapshot_hardware(job->direction);
    if (local) {
        close_api_connection();
        if (!audio_volume()) {
            status("idle", 200, text, local);
            audio_offer_followup(id);
        } else if (clip) {
            status("speaking", 0, text, local);
            if (speak_clip(clip, id)) finish_dialog(id);
        } else {
            status("tts", 0, text, local);
            bool played = parsed.feedback ? speak_local(local, id) : speak(local, id);
            if (played) finish_dialog(id);
            else audio_recover_playback(id);
        }
        return;
    }
    status("flash", 0, text, "");
    if (stream_chat(text, id, true, &hardware, reply, ROVER_REPLY_BYTES)) {
        if (harness_add_turn(text, reply)) finish_dialog(id);
        else if (current(id)) status("history_error", 200, text, reply);
    } else {
        audio_recover_playback(id);
    }
}

static void cloud_task(void *unused)
{
    (void)unused;
    while (true) {
        utterance_t job;
        int idle_ms = api_idle_ms();
        if (xQueueReceive(jobs, &job, idle_ms ? pdMS_TO_TICKS(idle_ms) : portMAX_DELAY) == pdTRUE) {
            if (job.type == JOB_VOLUME) {
                handle_volume_command(&job);
                close_api_connection();
                continue;
            }
            char *reply = heap_caps_malloc_prefer(ROVER_REPLY_BYTES, 2,
                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
            if (reply) {
                handle(&job, reply);
                free(reply);
            } else {
                if (audio_turn_is_current(job.id)) {
                    memory_error("turn_reply");
                    audio_recover_playback(job.id);
                }
            }
            release_job(&job);
        } else {
            close_api_connection();
        }
    }
}

void cloud_start(void)
{
    static StaticSemaphore_t status_storage, jobs_storage;
    static StaticQueue_t queue_storage;
    static uint8_t job_buffer[sizeof(utterance_t)];
    status_lock = xSemaphoreCreateMutexStatic(&status_storage);
    jobs_lock = xSemaphoreCreateMutexStatic(&jobs_storage);
    jobs = xQueueCreateStatic(1, sizeof(utterance_t), job_buffer, &queue_storage);
    retired_tts = xQueueCreate(1, sizeof(tts_stream_t *));
    if (retired_tts && xTaskCreateWithCaps(tts_reap, "tts_close", 4096, NULL, 4, NULL,
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS) {
        atomic_store(&tts_reaper_ready, true);
    }
    // The cloud task also writes NVS. Its stack must be available with flash cache disabled.
    if (xTaskCreate(cloud_task, "deepseek", 11776, NULL, 4, &cloud_worker) == pdPASS) {
        atomic_store(&initialized, true);
    } else {
        memory_error("cloud_worker");
        ESP_LOGE(TAG, "Cloud worker unavailable");
    }
}
