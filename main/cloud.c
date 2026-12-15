#include "cloud.h"
#include "cues.h"
#include "crash_trace.h"
#include "audio_wire.h"
#include "harness.h"
#include "intent.h"
#include "local_tts.h"
#include "playback_buffer.h"
#include "nav.h"
#include "rover_control.h"
#include "robot.h"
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
// TLS reuse starts at the last SSE frame, before TTS and listening.
#define HTTP_REUSE_MS 20000
#define FLASH_TEXT_IDLE_US 15000000
#define TTS_AUDIO_IDLE_US 15000000
#define TTS_SHORT_IDLE_US 4000000
#define TTS_SHORT_START_US 8000000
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
    job_type_t type;
    voice_command_t command;
    bool wake_detected, stop_only, acoustic_forward, followup;
    uint8_t *data;
} utterance_t;

typedef struct { const void *data; size_t length; } part_t;
typedef struct { esp_http_client_handle_t client; int http_status; bool upload_failed; } post_t;

static utterance_t recording;
// Published before the first capture. Only a worker still uploading a previous
// utterance can force a second allocation. Never reuse PCM before release.
static uint8_t *reserved_pcm;
static atomic_bool reserved_busy;
static atomic_uint pcm_fallbacks;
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
    trace_cloud_phase(phase);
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
    trace_cloud_phase(phase);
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

static hardware_context_t snapshot_hardware(void)
{
    hardware_context_t hardware = {
        .chassis = motion_status(), .volume = audio_volume(),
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
    cJSON_AddBoolToObject(json, "pcm_reserved", reserved_pcm != NULL);
    cJSON_AddNumberToObject(json, "pcm_fallbacks", atomic_load(&pcm_fallbacks));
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
    if (job->data && job->data == reserved_pcm) atomic_store(&reserved_busy, false);
    else free(job->data);
    job->data = NULL;
    job->bytes = 0;
}

void cloud_prepare_capture(void)
{
    if (atomic_load(&initialized) && !reserved_pcm)
        reserved_pcm = heap_caps_malloc(RECORDING_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static uint8_t *capture_buffer(void)
{
    if (reserved_pcm && !atomic_exchange(&reserved_busy, true)) return reserved_pcm;
    atomic_fetch_add(&pcm_fallbacks, 1);
    return heap_caps_malloc(RECORDING_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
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
            // A failed WebSocket may be followed by HTTP or local playback
            // for the same turn. Keep the first submission, not the restart.
            int unset = 0;
            int elapsed = (int)(packet->at_ms - atomic_load(&timing_origin_ms));
            atomic_compare_exchange_strong(&first_play_ms, &unset, elapsed);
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
        uint8_t *pcm = capture_buffer();
        if (!pcm) { memory_error("recording"); return false; }
        recording = (utterance_t){.data = pcm, .id = packet->id, .type = packet->asr_only ? JOB_ASR_ONLY : JOB_VOICE};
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
        recording.bytes += packet->bytes;
        return true;
    }
    if (packet->type == UP_END) {
        utterance_t job = recording;
        recording = (utterance_t){0};
        job.captured_at = esp_timer_get_time();
        job.speech_end_ms = packet->at_ms;
        job.wake_detected = packet->wake_detected;
        job.stop_only = packet->stop_only;
        job.acoustic_forward = packet->acoustic_forward;
        job.followup = packet->followup;
        job.wake_at_ms = packet->wake_at_ms;
        job.noise_rms = audio_status(false).noise_rms;
        size_t tail = (size_t)packet->tail_ms * (SAMPLE_RATE / 1000) * sizeof(int16_t);
        if (tail && tail < job.bytes && job.bytes - tail >= 4800) {
            job.bytes -= tail;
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
                              bool transport_retry, bool compact, bool *has_text_field)
{
    static const char preamble[] =
        "--" BOUNDARY "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"speech.wav\"\r\n"
        "Content-Type: audio/wav\r\n\r\n";
    static const char closing[] = "\r\n--" BOUNDARY "--\r\n";
    enum { WAV_HEADER = 44, PREFIX = sizeof(preamble) - 1 + WAV_HEADER, SUFFIX = sizeof(closing) - 1 };
    uint8_t prefix[PREFIX];
    memcpy(prefix, preamble, sizeof(preamble) - 1);
    for (unsigned attempt = 0;; ++attempt) {
        const void *data = pcm;
        size_t bytes = length;
        int rate = SAMPLE_RATE;
        uint8_t *allocated = NULL, *multipart = NULL;
        if (compact) {
            uint32_t convert_at = esp_timer_get_time() / 1000;
            // UP_WAKE always reserves RECORDING_MAX_BYTES. Use the spare tail of
            // the worker-owned recording, leaving the original intact for retry.
            // Build the multipart body around the downsampled output. Align
            // the PCM, not the HTTP preamble, and avoid copying the recording.
            size_t needed = (PREFIX % 2) + PREFIX + length / 2 + SUFFIX;
            if (job->bytes % 2 == 0 && needed <= RECORDING_MAX_BYTES - job->bytes)
                multipart = job->data + job->bytes;
            else
                multipart = allocated = heap_caps_malloc(needed, MALLOC_CAP_SPIRAM);
            if (multipart) {
                multipart += PREFIX % 2;
                int16_t *half = (int16_t *)(multipart + PREFIX);
                bytes = pcm_decimate_by_two((const int16_t *)pcm, length / sizeof(int16_t), half) * sizeof(int16_t);
                memcpy(multipart + PREFIX + bytes, closing, SUFFIX);
                rate = SAMPLE_RATE / 2;
            }
            atomic_fetch_add(&asr_preprocess_ms, elapsed_ms(convert_at));
        }
        pcm_wav_header(prefix + sizeof(preamble) - 1, (uint32_t)bytes, rate);
        part_t parts[] = {{prefix, PREFIX}, {data, bytes}, {closing, SUFFIX}};
        if (multipart) {
            memcpy(multipart, prefix, PREFIX);
            parts[0] = (part_t){multipart, PREFIX + bytes + SUFFIX};
        }
        atomic_store(&asr_audio_bytes, bytes + WAV_HEADER);
        atomic_store(&asr_audio_hz, rate);
        post_t post = open_post(ASR_URL, "multipart/form-data; boundary=" BOUNDARY,
                                parts, multipart ? 1 : sizeof(parts) / sizeof(parts[0]), job->id);
        free(allocated);
        cJSON *body = read_json(post, job->id, job->type == JOB_VOICE);
        const char *message = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(body, "text"));
        *has_text_field = message != NULL;
        while (message && isspace((unsigned char)*message)) ++message;
        text_copy(text, size, message);
        cJSON_Delete(body);
        int http = post.http_status;
        if (!transport_retry || !current(job->id)) return http;
        if (rate < SAMPLE_RATE && http == 200) {
            // Never act on a newly inferred drive command from a reduced-bandwidth
            // question. Stops remain immediate. Confirm actions or empty results
            // with the original 16 kHz audio, using the same single retry budget.
            intent_t parsed = intent_from_transcript(text, audio_selected_wake());
            if (parsed.type == INTENT_STOP || parsed.type == INTENT_MOTOR_LOCK) return http;
            if (*text && parsed.type == INTENT_CHAT && !intent_model_candidate(text, parsed)) return http;
            text[0] = 0;
        } else if (http != 0 && http != 408 && http != 429 && http != 503 && http != 504 &&
                   !(rate < SAMPLE_RATE && http == 400)) {
            return http;
        }
        if (attempt) return http;
        compact = rate == SAMPLE_RATE && post.upload_failed;
        if (http != 200) vTaskDelay(pdMS_TO_TICKS(160));
    }
}

static int asr_gain(const int16_t *pcm, size_t samples, size_t speech_start, int room_rms, bool *clear)
{
    int loudest = 0, peak = 0;
    unsigned strong = 0;
    bool quiet_room = room_rms > 0 && room_rms <= 96;
    for (size_t i = speech_start; i < samples; i += 320) {
        size_t count = samples - i < 320 ? samples - i : 320;
        int rms = pcm_rms(pcm + i, count);
        if (rms > loudest) loudest = rms;
        if (quiet_room && count == 320 && rms >= 320 && rms >= 6 * room_rms) ++strong;
        // Neither unity gain nor a confirmed clear signal can change again.
        if (loudest >= 3000 && (!quiet_room || strong >= 30)) break;
    }
    // Require sustained contrast (600 ms total) and a measured quiet room.
    // A single impulse should never switch a recording to the faster path.
    *clear = strong >= 30;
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

static asr_window_t capture_window(const utterance_t *job, size_t samples)
{
    asr_window_t window = pcm_asr_window((const int16_t *)job->data, samples, job->noise_rms);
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
    asr_window_t window = capture_window(job, samples);
    size_t selected = window.end - window.first;
    uint8_t *primary = job->data + window.first * sizeof(int16_t);
    size_t post_wake = wake_trim / sizeof(int16_t);
    size_t speech_start = post_wake > window.first ? post_wake - window.first : 0;
    bool clear;
    int gain = asr_gain((const int16_t *)primary, selected, speech_start < selected ? speech_start : 0,
                        job->noise_rms, &clear);
    bool compact = clear && job->type == JOB_VOICE && job->followup && !job->stop_only &&
                   !job->wake_detected && !job->acoustic_forward && selected > 3 * SAMPLE_RATE;
    ns_handle_t denoiser = short_wake || short_control || clear ? NULL : ns_pro_create(10, 0, SAMPLE_RATE);
    if (denoiser) {
        int16_t input[160], output[160];
        // Apply gain to each internal block while denoising. Avoid a separate
        // read/modify/write pass over the entire recording in external RAM.
        size_t i = 0;
        for (; i + sizeof(input) <= selected * sizeof(int16_t) && current(job->id); i += sizeof(input)) {
            memcpy(input, primary + i, sizeof(input));
            apply_asr_gain(input, sizeof(input) / sizeof(input[0]), gain);
            ns_process(denoiser, input, output);
            memcpy(primary + i, output, sizeof(output));
        }
        ns_destroy(denoiser);
        if (i < selected * sizeof(int16_t) && current(job->id))
            apply_asr_gain((int16_t *)(primary + i), selected - i / sizeof(int16_t), gain);
    } else {
        apply_asr_gain((int16_t *)primary, selected, gain);
    }
    atomic_store(&asr_preprocess_ms, elapsed_ms(clean_started));

    bool has_text_field;
    ESP_LOGI(TAG, "ASR input %u/%u ms, leading trim %u ms",
             (unsigned)(selected / (SAMPLE_RATE / 1000)), (unsigned)(samples / (SAMPLE_RATE / 1000)),
             (unsigned)(window.first / (SAMPLE_RATE / 1000)));
    int http = request_transcript(job, primary, selected * sizeof(int16_t), text, size, true, compact, &has_text_field);
    bool only_wake = *text && wake_trim &&
        intent_from_heard_wake(text, audio_selected_wake()).type == INTENT_REPEAT_WAKE;
    if (http == 200 && wake_trim && (!*text || only_wake) && current(job->id)) {
        // A joined command can be hidden by a much louder wake. Retry the
        // same recording with the wake trimmed, retaining the consonant lead.
        uint8_t *data = job->data;
        char alternate[243] = {0};
        bool alternate_has_text;
        int alternate_http = request_transcript(job, data + wake_trim, job->bytes - wake_trim,
                                                alternate, sizeof(alternate), false, false, &alternate_has_text);
        ESP_LOGI(TAG, "ASR fallback, skipped %u ms, returned HTTP %d, %s",
                 (unsigned)(wake_trim * 1000 / (SAMPLE_RATE * sizeof(int16_t))),
                 alternate_http, *alternate ? "text" : "no text");
        if (*alternate && (!only_wake ||
            intent_from_heard_wake(alternate, audio_selected_wake()).type != INTENT_REPEAT_WAKE)) {
            text_copy(text, size, alternate);
            http = alternate_http;
            has_text_field = alternate_has_text;
        }
    }
    if (!text[0] && current(job->id)) {
        ESP_LOGW(TAG, "ASR returned no text (HTTP %d, %u bytes, internal heap %u)",
                 http, (unsigned)job->bytes, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        const char *result = http != 200 ? "asr_error" : has_text_field ? "asr_empty" : "asr_response";
        status(result, http, "", "");
    }
    return text[0] != 0;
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
    int64_t deadline = esp_timer_get_time() + PLAY_DRAIN_US;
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

// A live stream can take as long as needed once playback has begun.
static int64_t tts_idle_limit(size_t text_bytes)
{
    return text_bytes <= TTS_SEGMENT_CHARS * 3 ? TTS_SHORT_IDLE_US : TTS_AUDIO_IDLE_US;
}

// A trickle of PCM can keep resetting the idle timer without ever filling
// the short-answer buffer. Share a single startup budget across WS and HTTP.
static int64_t tts_start_deadline(size_t length)
{
    return length <= TTS_SEGMENT_CHARS * 3 ? esp_timer_get_time() + TTS_SHORT_START_US : 0;
}

static int64_t tts_read_deadline(int64_t idle_us, int64_t start_by, size_t pcm_bytes)
{
    int64_t idle_by = esp_timer_get_time() + idle_us;
    // 24 kHz S16 input produces one 16 kHz output sample per three bytes.
    if (start_by && pcm_bytes / 3 < CLOUD_HOLD_SAMPLES && idle_by > start_by) return start_by;
    return idle_by;
}

typedef struct {
    uint8_t input[1536];
    int16_t output[(1536 + 2) / 3];
    pcm_resampler_t resampler;
} tts_scratch_t;

typedef struct {
    uint8_t *data;
    size_t bytes;
    const pcm_resampler_t *state;
} tts_prefix_t;

static bool queue_tts_bytes(uint32_t id, tts_scratch_t *buf, const uint8_t *data, size_t bytes)
{
    while (bytes) {
        size_t n = bytes < sizeof(buf->input) ? bytes : sizeof(buf->input);
        size_t samples = pcm_resample_24_to_16(&buf->resampler, data, n, buf->output,
                                               sizeof(buf->output) / sizeof(buf->output[0]));
        if (!enqueue_pcm(id, buf->output, samples)) return false;
        bytes -= n;
        data += n;
    }
    return true;
}

// HTTP synthesis may choose different prosody. Only skip byte-identical
// PCM already accepted by the player. A time offset alone can cut words.
static bool queue_http_chunk(uint32_t id, const char *reply, tts_scratch_t *buf, size_t offset, size_t bytes,
                             tts_prefix_t *prefix)
{
    size_t skip = 0;
    if (prefix && offset < prefix->bytes) {
        skip = prefix->bytes - offset;
        if (skip > bytes) skip = bytes;
        if (memcmp(prefix->data + offset, buf->input, skip)) {
            if (atomic_load(&playback_failed) == id || !begin_tts_retry(id, reply) ||
                !audio_begin_cloud_play(id, false, strlen(reply) <= 3 * TTS_SEGMENT_CHARS)) return false;
            // All preceding HTTP chunks matched. Feed those bytes from the
            // detached socket buffer and then the entire differing chunk.
            if (!queue_tts_bytes(id, buf, prefix->data, offset)) return false;
            prefix->bytes = skip = 0;
        } else if (offset + skip == prefix->bytes) {
            buf->resampler = *prefix->state;
        }
    }
    return queue_tts_bytes(id, buf, buf->input + skip, bytes - skip);
}

static bool speak_http_once(const char *reply, uint32_t id, int64_t start_by, bool *retryable, bool *stalled,
                            tts_prefix_t *prefix)
{
    *retryable = *stalled = false;
    if (start_by && esp_timer_get_time() >= start_by) {
        *retryable = *stalled = true;
        return false;
    }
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
        *retryable = current(id) && (post.http_status <= 0 || post.http_status == 408 ||
                                   post.http_status == 429 || post.http_status >= 500);
        if (current(id)) status("tts_error", post.http_status, NULL, NULL);
        return false;
    }
    // Keep HTTP retry buffers off the same stack as Flash, TLS and JSON.
    tts_scratch_t *buf = heap_caps_malloc(sizeof(*buf), MALLOC_CAP_SPIRAM);
    if (!buf) {
        esp_http_client_cleanup(post.client);
        memory_error("tts_scratch");
        *retryable = *stalled = current(id);
        return false;
    }
    buf->resampler = (pcm_resampler_t){0};
    if (!prefix) {
        atomic_store(&playback_done, 0);
        atomic_store(&playback_failed, 0);
    }
    bool ok = prefix ? current(id) && atomic_load(&playback_failed) != id :
                       audio_begin_cloud_play(id, false, strlen(reply) <= 3 * TTS_SEGMENT_CHARS);
    size_t total = 0;
    int read_result = 0;
    bool complete = false;
    bool oversized = false;
    const char *failure = "open playback";
    const char *failure_phase = "tts_playback_error";
    if (ok) {
        status("speaking", 200, NULL, NULL);
        failure = "receive or queue PCM";
        const int64_t idle_us = tts_idle_limit(strlen(reply));
        int64_t deadline = tts_read_deadline(idle_us, start_by, 0);
        while (ok && current(id) && atomic_load(&playback_failed) != id && esp_timer_get_time() < deadline) {
            int bytes = esp_http_client_read(post.client, (char *)buf->input, sizeof(buf->input));
            read_result = bytes;
            if (bytes == -ESP_ERR_HTTP_EAGAIN) continue;
            if (bytes <= 0) break;
            if (total + (size_t)bytes > TTS_MAX_BYTES) {
                oversized = true;
                break;
            }
            if (!total) atomic_store(&tts_first_ms, elapsed_ms(tts_at));
            ok = queue_http_chunk(id, reply, buf, total, bytes, prefix);
            total += bytes;
            deadline = tts_read_deadline(idle_us, start_by, total);
        }
        complete = esp_http_client_is_complete_data_received(post.client);
        bool audio_complete = !oversized && complete && read_result >= 0 && total >= 6 &&
                              (!prefix || total >= prefix->bytes) && !buf->resampler.has_partial;
        bool can_continue = ok && current(id) && atomic_load(&playback_failed) != id;
        if (can_continue && !audio_complete) {
            trace_tts_failure(TTS_DEEPSEEK_HTTP, total, read_result,
                complete | (oversized << 1) | (buf->resampler.has_partial << 2) | ((read_result > 0) << 3));
            failure_phase = oversized ? "tts_audio_too_long" : "tts_stream_incomplete";
            *retryable = !oversized;
            *stalled = esp_timer_get_time() >= deadline;
        }
        ok = can_continue && audio_complete;
        if (ok) ok = enqueue_pcm(id, buf->output, pcm_resampler_finish_16(&buf->resampler, buf->output));
        // finish_playback seals the validated buffer exactly once.
    }
    free(buf);
    bool played = ok && finish_playback(id);
    esp_http_client_cleanup(post.client);
    if (played) return true;
    if (ok) failure = "drain playback";
    if (current(id)) {
        ESP_LOGW(TAG, "TTS failed at %s: HTTP %d, PCM %u bytes, read %d, complete %d",
                 failure, post.http_status, (unsigned)total, read_result, complete);
        status(failure_phase, post.http_status, NULL, NULL);
    }
    return false;
}

static bool speak_local(const char *reply, uint32_t id);

static bool speak_http_resume(const char *reply, uint32_t id, bool allow_retry, int64_t start_by, tts_prefix_t *prefix)
{
    bool retryable, stalled;
    if (speak_http_once(reply, id, start_by, &retryable, &stalled, prefix)) return true;
    if (allow_retry && retryable && !stalled && begin_tts_retry(id, reply) &&
        speak_http_once(reply, id, start_by, &retryable, &stalled, NULL)) return true;
    // Both cloud transports may lose an otherwise valid reply. Only rescue
    // an interrupted transfer, never an I2S error or a superseded turn.
    if (retryable && begin_tts_retry(id, reply)) return speak_local(reply, id);
    audio_recover_playback(id);
    return false;
}

static bool speak_http_before(const char *reply, uint32_t id, bool allow_retry, int64_t start_by)
{
    return speak_http_resume(reply, id, allow_retry, start_by, NULL);
}

static bool speak_http(const char *reply, uint32_t id, bool allow_retry)
{
    return speak_http_before(reply, id, allow_retry, tts_start_deadline(strlen(reply)));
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
    atomic_bool input_finished;
    atomic_uint pcm_bytes;
    atomic_uint first_pcm_at;
    uint32_t open_at, first_text_at;
    atomic_bool connected, failed, finished;
    unsigned opcode;
    size_t notice_bytes;
    atomic_uint fault;
    char notice[2048];
} tts_stream_t;

// trace_tts flags bits 8..15 retain the first error even when the
// socket subsequently reports a generic disconnect.
enum { WS_IO = 1, WS_CLOSE, WS_DISCONNECT, WS_QUEUE_LIMIT, WS_NO_HEAP,
       WS_NOTICE_LIMIT, WS_BAD_JSON, WS_REJECTED, WS_SETUP, WS_SEND, WS_STALL_TIMEOUT, WS_STARVED };

static void tts_socket_fail(tts_stream_t *stream, unsigned reason)
{
    unsigned empty = 0;
    atomic_compare_exchange_strong(&stream->fault, &empty, reason);
    atomic_store(&stream->failed, true);
}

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
        if (!atomic_load(&stream->finished)) tts_socket_fail(stream, event == WEBSOCKET_EVENT_ERROR ? WS_IO :
            event == WEBSOCKET_EVENT_CLOSED ? WS_CLOSE : WS_DISCONNECT);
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
               atomic_load(&stream->input_finished) && stream->pcm.used + bytes > TTS_QUEUE_TARGET) {
            xSemaphoreGive(stream->pcm_lock);
            vTaskDelay(pdMS_TO_TICKS(15));
            xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        }
        if (!stream->pcm_closed && !atomic_load(&stream->failed) && bytes) {
            size_t offset = atomic_load(&stream->pcm_bytes);
            if (bytes > TTS_MAX_BYTES - offset || bytes > stream->pcm.capacity - stream->pcm.used) {
                tts_socket_fail(stream, WS_QUEUE_LIMIT);
            } else if (!tts_pcm_append(&stream->pcm, (const uint8_t *)data->data_ptr, bytes)) {
                memory_error("tts_audio_queue");
                tts_socket_fail(stream, WS_NO_HEAP);
            } else {
                if (!offset) atomic_store(&stream->first_pcm_at, esp_timer_get_time() / 1000);
                atomic_store(&stream->pcm_bytes, offset + bytes);
            }
        }
        xSemaphoreGive(stream->pcm_lock);
    } else if (stream->opcode == 1) {
        if (bytes >= sizeof(stream->notice) - stream->notice_bytes) {
            tts_socket_fail(stream, WS_NOTICE_LIMIT);
            return;
        }
        if (bytes) memcpy(stream->notice + stream->notice_bytes, data->data_ptr, bytes);
        stream->notice_bytes += bytes;
        if (data->fin && data->payload_offset + data->data_len == data->payload_len) {
            stream->notice[stream->notice_bytes] = 0;
            cJSON *message = cJSON_Parse(stream->notice);
            const char *kind = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "event"));
            const char *code = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "code"));
            if (!message) tts_socket_fail(stream, WS_BAD_JSON);
            else if (kind && !strcmp(kind, "error")) tts_socket_fail(stream, WS_REJECTED);
            else if (kind && !strcmp(kind, "finish")) {
                if (code && !strcmp(code, "success")) atomic_store(&stream->finished, true);
                else {
                    ESP_LOGW(TAG, "TTS WebSocket finish: %s", code ? code : "(missing code)");
                    tts_socket_fail(stream, WS_REJECTED);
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
    if (!stream || !stream->pcm_lock ||
        (!tts_pcm_init(&stream->pcm, TTS_QUEUE_LIMIT) &&
         !tts_pcm_init(&stream->pcm, TTS_QUEUE_TARGET * 2))) {
        if (stream && stream->pcm_lock) vSemaphoreDelete(stream->pcm_lock);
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
        // Keep TLS handshakes off the core servicing both I2S channels.
        .task_core_id_set = true, .task_core_id = 0, .task_prio = 4,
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
        tts_socket_fail(stream, WS_SETUP);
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
    if (!ok) tts_socket_fail(stream, WS_SEND);
    return ok;
}

static bool tts_stream_pump(tts_stream_t *stream, uint32_t id, size_t text_bytes, bool *started,
                            size_t *consumed, pcm_resampler_t *resampler)
{
    if (atomic_load(&stream->failed) || atomic_load(&playback_failed) == id || !current(id)) return false;
    size_t available = atomic_load(&stream->pcm_bytes);
    if (available > 0 && !*started) {
        if (!audio_begin_cloud_play(id, true, text_bytes <= 3 * TTS_SEGMENT_CHARS)) return false;
        *started = true;
        if (stream->first_text_at) {
            atomic_store(&tts_first_ms, (int)(atomic_load(&stream->first_pcm_at) - stream->first_text_at));
        }
        status("speaking", 200, NULL, NULL);
    }
    // This worker is the sole PCM producer for this turn. The renderer can
    // only increase the available room while we drain the current batch.
    enum { CHUNK_BYTES = 1024, CHUNK_SAMPLES = (CHUNK_BYTES + 2) / 3 };
    size_t room = *consumed < available ? audio_play_room(id) : 0;
    while (*consumed < available && room >= CHUNK_SAMPLES && current(id)) {
        const uint8_t *data;
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        size_t bytes = tts_pcm_peek(&stream->pcm, &data);
        xSemaphoreGive(stream->pcm_lock);
        if (!bytes) return false;
        if (bytes > available - *consumed) bytes = available - *consumed;
        if (bytes > CHUNK_BYTES) bytes = CHUNK_BYTES;
        int16_t output[CHUNK_SAMPLES];
        size_t count = pcm_resample_24_to_16(resampler, data, bytes, output, CHUNK_SAMPLES);
        if (count && !audio_push_play(id, output, count * sizeof(int16_t))) return false;
        room -= count;
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        tts_pcm_consume(&stream->pcm, bytes);
        xSemaphoreGive(stream->pcm_lock);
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

// The complete text is known here. A healthy WS supply can play a
// medium answer early without waiting for all six seconds of PCM.
// Keep the full short hold on tiny answers and slow/dribbling streams.
static bool ws_ready_to_release(size_t length, size_t consumed, uint32_t since_pcm_ms)
{
    return length > 36 && length <= TTS_SEGMENT_CHARS * 3 &&
           consumed >= PCM_TTS_INPUT_RATE * 2 * 1600 / 1000 && since_pcm_ms <= 1350;
}

// Cloud worker only. After a broken stream, avoid another parallel
// socket and use the same voice over HTTP until the short cooldown ends.
// Never touch a user's configured voice or persist a network incident.
static int64_t ws_retry_after_us;

static bool ws_starved(size_t length, size_t received, uint32_t age_ms)
{
    // The short-answer path already has its own shared startup budget.
    // Only fail over early when the first few seconds are arriving at
    // less than half real time. Never discard a healthy long story merely
    // because it has played for a long time.
    return length > 3 * TTS_SEGMENT_CHARS && age_ms >= 5000 && received > 0 &&
           received < PCM_TTS_INPUT_RATE * 2 * 4 &&
           received < (uint64_t)age_ms * PCM_TTS_INPUT_RATE / 1000;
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
    bool http_first = !local && start < ws_retry_after_us;
    tts_stream_t *stream = local || http_first ? NULL : tts_stream_open();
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
                // PCM can arrive before Flash has finished the first two
                // sentences. Retire the short-answer hold once we know more.
                if (started && before <= 3 * TTS_SEGMENT_CHARS && length > 3 * TTS_SEGMENT_CHARS)
                    audio_release_short_hold(id);
                if (valid && atomic_load(&stream->connected) && !atomic_load(&stream->failed) &&
                    !flush_stream_text(stream, reply, &sent, length, false)) atomic_store(&stream->failed, true);
                if (!atomic_load(&stream->failed) &&
                    !tts_stream_pump(stream, id, length, &started, &consumed, &resampler)) {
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
    if (http_first && valid) return speak_http(reply, id, true);
    int64_t start_by = tts_start_deadline(length);
    bool spoken = false, stream_complete = false, stalled = false;
    if (stream && valid) {
        // Flash can finish a short reply while the parallel TLS upgrade is still in flight.
        int64_t connect_deadline = esp_timer_get_time() + 750000;
        while (!atomic_load(&stream->connected) && !atomic_load(&stream->failed) &&
               current(id) && esp_timer_get_time() < connect_deadline) vTaskDelay(pdMS_TO_TICKS(15));
        valid = current(id);
    }
    if (stream && valid && flush_stream_text(stream, reply, &sent, length, true)) {
        const int64_t idle_us = tts_idle_limit(length);
        int64_t deadline = tts_read_deadline(idle_us, start_by, consumed);
        while (esp_timer_get_time() < deadline) {
            size_t before = consumed;
            if (!tts_stream_pump(stream, id, length, &started, &consumed, &resampler)) break;
            if (started && !atomic_load(&stream->finished) &&
                ws_starved(length, atomic_load(&stream->pcm_bytes),
                           elapsed_ms(atomic_load(&stream->first_pcm_at)))) {
                tts_socket_fail(stream, WS_STARVED);
                break;
            }
            if (consumed != before) {
                if (start_by && ws_ready_to_release(length, consumed,
                        elapsed_ms(atomic_load(&stream->first_pcm_at)))) {
                    audio_release_short_hold(id);
                    start_by = 0;
                }
                deadline = tts_read_deadline(idle_us, start_by, consumed);
            }
            if (atomic_load(&stream->finished) && consumed == atomic_load(&stream->pcm_bytes)) {
                int16_t tail[PCM_TTS_TAIL_SAMPLES];
                stream_complete = consumed >= 6 && !resampler.has_partial;
                spoken = stream_complete && enqueue_pcm(id, tail, pcm_resampler_finish_16(&resampler, tail));
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(15));
        }
        stalled = !spoken && esp_timer_get_time() >= deadline;
    }
    // Drain complete audio before tearing down TLS and its buffers. On
    // interrupted turns close the producer immediately so it cannot stall.
    bool played = spoken && finish_playback(id);
    bool player_failed = stream_complete || atomic_load(&playback_failed) == id;
    tts_prefix_t prefix = {0};
    if (stream) {
        if (!spoken && valid && current(id)) {
            unsigned fault = atomic_load(&stream->fault);
            if (!fault && stalled) fault = WS_STALL_TIMEOUT;
            if (!player_failed && (fault == WS_IO || fault == WS_CLOSE || fault == WS_DISCONNECT ||
                                   fault == WS_STARVED || fault == WS_STALL_TIMEOUT || fault == WS_SEND))
                ws_retry_after_us = esp_timer_get_time() + 90000000;
#ifdef ROVER_CRASH_TRACE
            trace_tts_failure(TTS_DEEPSEEK_WS, consumed, (int)atomic_load(&stream->pcm_bytes),
                atomic_load(&stream->connected) | (atomic_load(&stream->finished) << 1) |
                (atomic_load(&stream->failed) << 2) | (resampler.has_partial << 3) |
                (atomic_load(&stream->input_finished) << 4) | (fault << 8));
#endif
        }
        // Drop unplayed bytes on cancellation, even if TLS teardown is delayed.
        xSemaphoreTake(stream->pcm_lock, portMAX_DELAY);
        stream->pcm_closed = true;
        // The queue is allocated once and consume only advances its head.
        // Before the first wrap the consumed prefix remains intact. Detach
        // it under the producer lock, before handing the socket to the reaper.
        if (!spoken && valid && started && consumed && !stalled && !player_failed &&
            consumed <= stream->pcm.capacity && atomic_load(&stream->pcm_bytes) <= stream->pcm.capacity) {
            prefix = (tts_prefix_t){stream->pcm.data, consumed, &resampler};
            stream->pcm.data = NULL;
        }
        tts_pcm_clear(&stream->pcm);
        xSemaphoreGive(stream->pcm_lock);
        // Only one allocated WebSocket exists until the reaper relinquishes
        // its slot. No other producer can fill this one-entry queue.
        BaseType_t queued = xQueueSend(retired_tts, &stream, 0);
        assert(queued == pdTRUE);
    }
    if (played) return true;
    if (prefix.data) {
        bool resumed = false;
        if (current(id) && atomic_load(&playback_failed) != id) {
            atomic_store(&tts_retried, true);
            status("tts_retry", 0, NULL, reply);
            resumed = speak_http_resume(reply, id, false, start_by, &prefix);
        }
        free(prefix.data);
        return resumed;
    }
    if (!current(id)) return false;
    if (valid && !player_failed && begin_tts_retry(id, reply)) {
        if (stalled) return speak_local(reply, id);
        ESP_LOGW(TAG, "Streaming TTS did not finish (%u PCM bytes consumed); replaying via HTTP TTS",
                 (unsigned)consumed);
        return speak_http_before(reply, id, false, start_by);
    }
    const char *failure = player_failed ? "tts_playback_error" : "tts_stream_incomplete";
    status(valid ? failure : response_error, valid ? 0 : post.http_status, NULL, reply);
    audio_recover_playback(id);
    return false;
}

static cue_t motion_feedback_cue(motion_feedback_t feedback)
{
    if (feedback == MOTION_FEEDBACK_TURN) return CUE_TURN;
    if (feedback == MOTION_FEEDBACK_DIRECTION) return CUE_DIRECTION;
    return CUE_NONE; // A negated action needs no extra voice.
}

static const char *intent_name(intent_t intent)
{
    if (intent.feedback == MOTION_FEEDBACK_DIRECTION || intent.feedback == MOTION_FEEDBACK_TURN) return "clarify_direction";
    if (intent.feedback == MOTION_FEEDBACK_DECLINED) return "declined";
    switch (intent.type) {
        case INTENT_DRIVE: return action_name(intent.action);
        case INTENT_STOP: return "stop";
        case INTENT_EXPLORE: return "explore";
        case INTENT_GOTO: return "navigate";
        case INTENT_MARK: return "mark";
        case INTENT_REMEMBER: return "remember";
        case INTENT_TRAVEL: return intent.action == LEFT ? "left_until_blocked" : "right_until_blocked";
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

static cue_t drive_refusal(action_t action, bool short_move)
{
    motion_status_t chassis = motion_status();
    if (chassis.output_fault) return CUE_FAULT;
    if (!chassis.armed) return CUE_LOCKED;
    if (action != BACK && chassis.blocked)
        return sonar_can_guard(chassis.sonar) ? CUE_BLOCKED : CUE_FAULT;
    if (short_move && action == FORWARD && chassis.valid && !voice_forward_room_cm(chassis.cm))
        return CUE_BLOCKED;
    return CUE_WAIT;
}

static cue_t change_volume(intent_t intent)
{
    int before = audio_volume(), applied;
    bool relative = intent.type == INTENT_VOLUME_CHANGE;
    if (!network_change_volume(intent.volume, relative, &applied)) return CUE_WAIT;
    if (!applied) return CUE_NONE;
    if (applied == SPEAKER_MAX_VOLUME) return CUE_MAXIMUM;
    if (!before) return CUE_RESTORED;
    if (!relative) return CUE_VOLUME;
    return applied > before ? CUE_LOUD : CUE_SOFT;
}

static const char *perform_local(intent_t intent, uint32_t id, cue_t *cue)
{
    switch (intent.type) {
        case INTENT_END_DIALOG:
            audio_end_dialog(id);
            *cue = CUE_BYE;
            break;
        case INTENT_MOTOR_ENABLE:
            *cue = motion_status().armed ? CUE_READY : CUE_LOCKED;
            break;
        case INTENT_VOICE_PACE:
            atomic_store(&voice_pace, intent.pace);
            *cue = intent.pace == PACE_SLOW ? CUE_SLOW : intent.pace == PACE_FAST ? CUE_FAST : CUE_NORMAL;
            break;
        case INTENT_VOLUME_SET:
        case INTENT_VOLUME_CHANGE:
            *cue = change_volume(intent);
            if (*cue == CUE_NONE) return "已静音";
            break;
        default: return NULL;
    }
    return cue_text(*cue);
}

static const char *perform(intent_t intent, const utterance_t *job, cue_t *cue)
{
    uint32_t turn = job->id;
    if (esp_timer_get_time() - job->captured_at > 12000000) {
        *cue = CUE_REPEAT;
        return cue_text(*cue);
    }
    if (intent.type != INTENT_REMEMBER && intent.type != INTENT_MARK &&
        nav_prepare_voice_motion(turn, false)) {
        int64_t deadline = esp_timer_get_time() + 250000;
        while (current(turn) && esp_timer_get_time() < deadline && motion_status().braking) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    if (!current(turn)) return NULL;
    switch (intent.type) {
        case INTENT_ROAM:
            if (nav_roam_for_turn(voice_pwm(intent.pace), turn)) return "已开始自由探索";
            *cue = drive_refusal(FORWARD, false);
            break;
        case INTENT_EXPLORE:
            if (nav_explore_for_turn(turn)) return "已开始建图";
            *cue = motion_status().armed ? CUE_FAULT : CUE_LOCKED;
            break;
        case INTENT_GOTO:
            if (nav_go_name_for_turn(intent.argument, turn)) return "已开始导航";
            *cue = motion_status().armed ? CUE_NO_ROUTE : CUE_LOCKED;
            break;
        case INTENT_MARK:
            *cue = nav_mark_for_turn(intent.argument, turn) && nav_save() ? CUE_MARK : CUE_WAIT;
            break;
        case INTENT_REMEMBER:
            *cue = harness_remember(intent.argument) ? CUE_REMEMBER : CUE_WAIT;
            break;
        default: return NULL;
    }
    return cue_text(*cue);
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
    return intent.type == INTENT_TRAVEL || intent.type == INTENT_SUSTAIN_FORWARD ||
           intent.type == INTENT_STOP || intent.type == INTENT_MOTOR_LOCK ||
           (intent.type == INTENT_DRIVE && intent.action >= FORWARD && intent.action <= WIGGLE);
}

// Movement itself is the acknowledgement. Only speak a refusal or a lock change.
static void execute_motion(intent_t intent, uint32_t id, const char *text,
                           bool offline_recognized, bool parsed_locally)
{
    if (!audio_turn_is_current(id)) return;
    cue_t cue = CUE_NONE;
    const char *result = "动作已下发";
    if (intent.type == INTENT_STOP || intent.type == INTENT_MOTOR_LOCK) {
        bool lock = intent.type == INTENT_MOTOR_LOCK;
        control_stop(SRC_VOICE, lock);
        audio_stop_result(id, lock ? "lock" : offline_recognized ? "local" : "asr");
        if (lock) cue = motion_status().armed ? CUE_FAULT : CUE_LOCK;
        result = "已停车";
    } else {
        nav_prepare_voice_motion(id, intent.type == INTENT_SUSTAIN_FORWARD);
        bool started;
        if (intent.type == INTENT_SUSTAIN_FORWARD) {
            started = nav_forward_for_turn(voice_pwm(intent.pace), id);
            result = "已持续前进";
        } else if (intent.type == INTENT_TRAVEL) {
            started = nav_travel_for_turn(intent.action, voice_pwm(intent.pace), id);
            result = intent.action == LEFT ? "左转后直走，遇障停" : "右转后直走，遇障停";
        } else {
            started = nav_voice_drive(intent.action, voice_pwm(intent.pace), intent.move, id) != 0;
        }
        if (!started) cue = drive_refusal(intent.action, intent.type == INTENT_DRIVE);
    }
    if (audio_turn_is_current(id)) {
        if (cue) result = cue_text(cue);
        snapshot_hardware();
        report_intent(intent, parsed_locally);
        status(offline_recognized ? "local_command" : "silent_command", offline_recognized ? 0 : 200, text, result);
        if (offline_recognized) ESP_LOGI("voice_cmd", "%s: %s", intent_name(intent), result);
        audio_reply(id, cue);
    }
}

void cloud_local_voice_command(uint32_t id, voice_command_t command, voice_move_t move)
{
    static const struct { action_t action; const char *text; intent_type_t type; } basic[] = {
        [VOICE_CMD_FORWARD] = {FORWARD, "前进", INTENT_DRIVE},
        [VOICE_CMD_BACK] = {BACK, "后退", INTENT_DRIVE},
        [VOICE_CMD_LEFT] = {LEFT, "左转", INTENT_DRIVE},
        [VOICE_CMD_RIGHT] = {RIGHT, "右转", INTENT_DRIVE},
        [VOICE_CMD_STOP] = {STOP, "停车", INTENT_STOP},
        [VOICE_CMD_EMERGENCY] = {STOP, "急停", INTENT_MOTOR_LOCK},
        [VOICE_CMD_SUSTAIN] = {FORWARD, "一直往前走", INTENT_SUSTAIN_FORWARD},
        [VOICE_CMD_TRAVEL_LEFT] = {LEFT, "往左边走", INTENT_TRAVEL},
        [VOICE_CMD_TRAVEL_RIGHT] = {RIGHT, "往右边走", INTENT_TRAVEL},
    };
    if (command < VOICE_CMD_FORWARD || command > VOICE_CMD_MAX_VOLUME) return;
    // This capture may have a RAM buffer for cloud fallback. Release it without
    // handing it to HTTPS, and leave no timing values from the previous turn.
    if (recording.id == id) release_payload(&recording);
    reset_timing(id, esp_timer_get_time() / 1000);
    atomic_store(&asr_failures, 0);
    if (command == VOICE_CMD_NON_MOTION) {
        if (!audio_turn_is_current(id)) return;
        report_intent((intent_t){.type = INTENT_CHAT, .feedback = MOTION_FEEDBACK_DECLINED}, true);
        status("local_command", 0, "否定指令", "未执行行驶动作");
        audio_offer_followup(id);
        return;
    }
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
        audio_reply(id, CUE_WAIT);
        return;
    }
    execute_motion((intent_t){
        .type = basic[command].type,
        .action = basic[command].action, .pace = PACE_CURRENT, .direct = true, .move = move,
    }, id, basic[command].text, true, true);
}

static void finish_motion(intent_t intent, utterance_t *job, const char *text, bool parsed_locally)
{
    if (intent.type == INTENT_STOP || intent.type == INTENT_MOTOR_LOCK || esp_timer_get_time() - job->captured_at <= 12000000) {
        execute_motion(intent, job->id, text, false, parsed_locally);
    } else {
        report_intent(intent, parsed_locally);
        status("silent_command", 200, text, "动作指令已过期");
        audio_reply(job->id, CUE_REPEAT);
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

// A low-level driving probe is never permission to enter chat or start a motor.
static void finish_stop_only(utterance_t *job, intent_t parsed, const char *text)
{
    if (parsed.type == INTENT_STOP || parsed.type == INTENT_MOTOR_LOCK)
        finish_motion(parsed, job, text, true);
    else audio_stop_result(job->id, "asr_rejected");
    audio_end_dialog(job->id);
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
    cue_t cue = CUE_NONE;
    const char *reply = perform_local(intent, job->id, &cue);
    report_intent(intent, true);
    status("local_command", 0, text, reply);
    audio_reply(job->id, cue);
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
        hardware_context_t hardware = snapshot_hardware();
        status("flash", 0, prompt, "");
        if (stream_chat(prompt, id, false, &hardware, reply, ROVER_REPLY_BYTES) && current(id)) {
            status("tts_done", 200, NULL, reply);
        }
        return;
    }
    if (job->type == JOB_TEXT_CHAT) {
        const char *prompt = (const char *)job->data;
        hardware_context_t hardware = snapshot_hardware();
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
        if (parsed.feedback) {
            cue_t cue = motion_feedback_cue(parsed.feedback);
            const char *feedback = cue ? cue_text(cue) : "未执行行驶动作";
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
    // Keep only the command metadata during classification, driving and TTS.
    release_payload(job);
    if (!transcribed) {
        if (job->stop_only) {
            audio_stop_result(id, "asr_failed");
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
        snapshot_hardware();
        status("asr_done", 200, text, "");
        return;
    }
    static uint32_t clarify_turn; // Owned exclusively by the cloud worker.
    static motion_feedback_t clarify_prompt;
    intent_t parsed = parse_command(text, job->wake_detected);
    if (!job->wake_detected &&
        !job->stop_only && parsed.type == INTENT_CHAT && !parsed.feedback && !parsed.conflicting) {
        // Scheduling the question is not evidence the child heard it.
        bool asked = clarify_turn && atomic_load(&playback_done) == clarify_turn;
        intent_t direction = intent_direction_reply(text, asked ? clarify_turn : 0, id, job->followup, clarify_prompt);
        if (direction.direct) parsed = direction;
    }
    clarify_turn = 0;
    clarify_prompt = MOTION_FEEDBACK_NONE;
    if (job->stop_only) {
        finish_stop_only(job, parsed, text);
        return;
    }
    if (parsed.type == INTENT_REPEAT_WAKE) {
        report_intent(parsed, true);
        status("rewake", 200, text, "");
        if (!audio_rewake_for_turn(id)) audio_offer_followup(id);
        return;
    }
    if (parsed.feedback && current(id)) nav_prepare_voice_motion(id, false);
    cue_t cue = motion_feedback_cue(parsed.feedback);
    const char *local = cue ? cue_text(cue) : parsed.feedback ? "未执行行驶动作" : NULL;
    bool conflicting_direction = job->acoustic_forward && (parsed.type == INTENT_TRAVEL ||
        (parsed.type == INTENT_DRIVE && parsed.action != FORWARD));
    if ((parsed.needs_acoustic_forward && !job->acoustic_forward) || conflicting_direction) {
        parsed = (intent_t){.type = INTENT_CHAT};
        cue = CUE_REPEAT;
        local = cue_text(cue);
    }
    if (!local && local_motion(parsed) &&
        (parsed.direct || parsed.type == INTENT_STOP || parsed.type == INTENT_MOTOR_LOCK)) {
        finish_motion(parsed, job, text, true);
        return;
    }
    intent_t intent = parsed;
    if (!local) local = perform_local(parsed, id, &cue);
    if (local || parsed.direct) report_intent(parsed, true);
    if (!local && parsed.direct) local = perform(parsed, job, &cue);
    if (!local && intent_model_candidate(text, parsed)) {
        status("flash", 0, text, "");
        bool classified = chat(text, true, id, NULL, reply, ROVER_REPLY_BYTES, action, sizeof(action), pace, sizeof(pace));
        if (!current(id)) return;
        if (!classified) {
            cue = CUE_REPEAT;
            local = cue_text(cue);
        } else {
            intent = intent_from_model(text, parsed, action, pace);
            report_intent(intent, false);
            if (local_motion(intent)) {
                finish_motion(intent, job, text, false);
                return;
            }
            if (intent.type != INTENT_CHAT) local = perform(intent, job, &cue);
        }
    }
    if (!audio_turn_is_current(id)) return;
    hardware_context_t hardware = snapshot_hardware();
    if (local) {
        status("idle", 200, text, local);
        if (audio_reply(id, cue) && (cue == CUE_DIRECTION || cue == CUE_TURN)) {
            clarify_turn = id;
            clarify_prompt = parsed.feedback;
        }
        close_api_connection();
        return;
    }
    if (!current(id)) return;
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
    trace_cloud_phase(phase);
    static StaticSemaphore_t status_storage, jobs_storage;
    static StaticQueue_t queue_storage;
    static uint8_t job_buffer[sizeof(utterance_t)];
    status_lock = xSemaphoreCreateMutexStatic(&status_storage);
    jobs_lock = xSemaphoreCreateMutexStatic(&jobs_storage);
    jobs = xQueueCreateStatic(1, sizeof(utterance_t), job_buffer, &queue_storage);
    retired_tts = xQueueCreate(1, sizeof(tts_stream_t *));
    if (retired_tts && xTaskCreate(tts_reap, "tts_close", 4096, NULL, 4, NULL) == pdPASS) {
        atomic_store(&tts_reaper_ready, true);
    }
    // The cloud task also writes NVS. Its stack must be available with flash cache disabled.
    if (xTaskCreatePinnedToCore(cloud_task, "deepseek", 16384, NULL, 4, &cloud_worker, 0) == pdPASS) {
        atomic_store(&initialized, true);
    } else {
        memory_error("cloud_worker");
        ESP_LOGE(TAG, "Cloud worker unavailable");
    }
}
