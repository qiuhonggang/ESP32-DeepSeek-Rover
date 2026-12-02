#include "cloud.h"
#include "audio_wire.h"
#include "harness.h"
#include "intent.h"
#include "local_tts.h"
#include "nav.h"
#include "rover_control.h"
#include "robot.h"
#include "tts_text.h"
#include <ctype.h>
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
#include "freertos/semphr.h"
#include "freertos/task.h"

#define ASR_URL "https://api.deepseek.com/v1/tools/asr"
#define FLASH_URL "https://api.deepseek.com/chat/completions"
#define TTS_URL "https://api.deepseek.com/v1/tools/tts"
#define TTS_WS_URL "wss://api.deepseek.com/v1/tools/tts"
#define MAX_RECORD_BYTES (SAMPLE_RATE * 2 * 12)
#define JSON_CAPACITY 8192
#define TTS_MAX_BYTES (PCM_TTS_INPUT_RATE * 2 * 25)
#define HTTP_POST_TIMEOUT_MS 7000
#define ASR_WRITE_TIMEOUT_MS 3000
#define HTTP_BODY_POLL_MS 250
#define HTTP_WRITE_CHUNK 1400
#define HTTP_AUDIO_WRITE_CHUNK 4096
#define FLASH_STREAM_READ_MS 50
#define BOUNDARY "ESP32Rover-a77b2f2d16b64050"
_Static_assert((int)SAMPLE_RATE == (int)PCM_TTS_OUTPUT_RATE, "TTS output must match the I2S sample rate");
static const char *TAG = "cloud";

typedef enum { JOB_VOICE, JOB_ASR_ONLY, JOB_TEXT_CHAT, JOB_TEXT_TTS, JOB_TEXT_STREAM, JOB_TEXT_INTENT } job_type_t;
typedef enum { TTS_NONE, TTS_DEEPSEEK_WS, TTS_DEEPSEEK_HTTP, TTS_LOCAL } tts_path_t;
typedef struct {
    uint32_t id;
    size_t bytes;
    int64_t captured_at;
    uint32_t speech_end_ms;
    uint16_t wake_at_ms;
    direction_t direction;
    job_type_t type;
    bool wake_detected, has_unseparated, used_separation, stop_only, compare_asr, acoustic_forward, followup;
    _Alignas(int16_t) uint8_t data[];
} utterance_t;

typedef struct { const void *data; size_t length; } part_t;
typedef struct { esp_http_client_handle_t client; int http_status; bool upload_failed; } post_t;

static utterance_t *recording;
static QueueHandle_t jobs, retired_tts;
static atomic_bool tts_reaper_ready, tts_ws_busy;
static SemaphoreHandle_t status_lock;
static char phase[32] = "idle", last_text[243], last_reply[301];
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
static atomic_int asr_ms, asr_preprocess_ms, first_play_ms, tts_ws_ms;
static atomic_int prompt_tokens = -1, completion_tokens = -1, cached_tokens = -1;
static atomic_uint timing_id, timing_origin_ms;
static atomic_bool http_reused;
// Owned by the cloud task and reused within the same utterance on api.deepseek.com.
static esp_http_client_handle_t asr_connection;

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
    strlcpy(phase, state, sizeof(phase));
    last_http = http;
    if (text) text_copy(last_text, sizeof(last_text), text);
    if (answer) text_copy(last_reply, sizeof(last_reply), answer);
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

cJSON *cloud_json(void)
{
    cJSON *json = cJSON_CreateObject();
    if (!json) return NULL;
    xSemaphoreTake(status_lock, portMAX_DELAY);
    cJSON_AddStringToObject(json, "phase", phase);
    cJSON_AddNumberToObject(json, "http", last_http);
    cJSON_AddStringToObject(json, "transcript", last_text);
    cJSON_AddStringToObject(json, "reply", last_reply);
    cJSON_AddStringToObject(json, "intent", last_intent);
    cJSON_AddBoolToObject(json, "intent_local", last_intent_local);
    cJSON_AddBoolToObject(json, "ready", network_ready() && atomic_load(&initialized));
    cJSON_AddBoolToObject(json, "debug_busy", atomic_load(&text_debug_busy));
    cJSON_AddNumberToObject(json, "flash_first_ms", atomic_load(&flash_first_ms));
    cJSON_AddNumberToObject(json, "flash_complete_ms", atomic_load(&flash_complete_ms));
    cJSON_AddNumberToObject(json, "tts_first_ms", atomic_load(&tts_first_ms));
    const char *paths[] = {"", "deepseek_ws", "deepseek_http", "local"};
    cJSON_AddStringToObject(json, "tts_path", paths[atomic_load(&tts_path)]);
    cJSON_AddBoolToObject(json, "tts_local", robot_config.tts_local);
    cJSON_AddNumberToObject(json, "asr_ms", atomic_load(&asr_ms));
    cJSON_AddNumberToObject(json, "asr_preprocess_ms", atomic_load(&asr_preprocess_ms));
    cJSON_AddNumberToObject(json, "asr_audio_bytes", atomic_load(&asr_audio_bytes));
    cJSON_AddNumberToObject(json, "asr_audio_hz", atomic_load(&asr_audio_hz));
    cJSON_AddNumberToObject(json, "asr_requests", atomic_load(&asr_requests));
    cJSON_AddNumberToObject(json, "asr_connect_ms", atomic_load(&asr_connect_ms));
    cJSON_AddNumberToObject(json, "asr_upload_ms", atomic_load(&asr_upload_ms));
    cJSON_AddNumberToObject(json, "asr_headers_ms", atomic_load(&asr_headers_ms));
    cJSON_AddNumberToObject(json, "first_play_ms", atomic_load(&first_play_ms));
    cJSON_AddNumberToObject(json, "tts_ws_ms", atomic_load(&tts_ws_ms));
    cJSON_AddBoolToObject(json, "http_reused", atomic_load(&http_reused));
    cJSON_AddNumberToObject(json, "prompt_tokens", atomic_load(&prompt_tokens));
    cJSON_AddNumberToObject(json, "completion_tokens", atomic_load(&completion_tokens));
    cJSON_AddNumberToObject(json, "cached_tokens", atomic_load(&cached_tokens));
    cJSON_AddStringToObject(json, "voice_pace", voice_pace_name(atomic_load(&voice_pace)));
    if (has_hardware) cJSON_AddItemToObject(json, "hardware", harness_hardware_json(&last_hardware));
    xSemaphoreGive(status_lock);
    return json;
}

static void release_job(utterance_t *job)
{
    if (job->type >= JOB_TEXT_CHAT) {
        atomic_store(&text_debug_busy, false);
    }
    free(job);
}

bool cloud_debug_text(const char *text, const char *command)
{
    bool speak_only = !strcmp(command, "debug_tts");
    if (!text || !text[0] || !atomic_load(&initialized) ||
        (!network_ready() && !(speak_only && robot_config.tts_local))) return false;
    size_t bytes = strlen(text);
    if (bytes > (speak_only ? sizeof(last_reply) - 1 : sizeof(last_text) - 1) ||
        atomic_exchange(&text_debug_busy, true)) return false;
    utterance_t *job = malloc(sizeof(*job) + bytes + 1);
    if (!job) {
        atomic_store(&text_debug_busy, false);
        return false;
    }
    *job = (utterance_t){.type = speak_only ? JOB_TEXT_TTS :
        !strcmp(command, "debug_stream") ? JOB_TEXT_STREAM :
        !strcmp(command, "debug_intent") ? JOB_TEXT_INTENT : JOB_TEXT_CHAT};
    memcpy(job->data, text, bytes + 1);
    if (uxQueueSpacesAvailable(jobs)) {
        job->id = audio_begin_debug_turn();
        if (job->id && xQueueSend(jobs, &job, 0) == pdTRUE) return true;
        if (job->id) audio_cancel_turn(job->id);
    }
    release_job(job);
    return false;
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
        free(recording);
        recording = NULL;
        if (!network_ready()) return false;
        size_t capacity = packet->keep_unseparated ? 2 * MAX_RECORD_BYTES : MAX_RECORD_BYTES;
        recording = heap_caps_malloc(sizeof(*recording) + capacity, MALLOC_CAP_SPIRAM);
        if (!recording && capacity > MAX_RECORD_BYTES) {
            capacity = MAX_RECORD_BYTES;
            recording = heap_caps_malloc(sizeof(*recording) + capacity, MALLOC_CAP_SPIRAM);
        }
        if (!recording) return false;
        *recording = (utterance_t){.id = packet->id, .type = packet->asr_only ? JOB_ASR_ONLY : JOB_VOICE,
                                   .compare_asr = packet->asr_only && packet->compare_asr,
                                   .has_unseparated = capacity > MAX_RECORD_BYTES};
        xSemaphoreTake(status_lock, portMAX_DELAY);
        has_hardware = false;
        xSemaphoreGive(status_lock);
        status("listening", 0, "", "");
        return true;
    }
    if (packet->type == UP_INTERRUPT || packet->type == UP_ABORT || packet->type == UP_LOCAL_REWAKE) {
        if (recording && (packet->id == 0 || packet->id == recording->id)) {
            free(recording);
            recording = NULL;
        }
        if (packet->type == UP_LOCAL_REWAKE) {
            atomic_store(&asr_failures, 0);
            status("rewake", 0, "", "");
        }
        else status(packet->type == UP_INTERRUPT ? "interrupted" : "audio_abort", 0, NULL, NULL);
        return true;
    }
    if (!recording || packet->id != recording->id) return false;
    if (packet->type == UP_AUDIO) {
        if (!packet->pcm || !packet->bytes || recording->bytes + packet->bytes > MAX_RECORD_BYTES) return false;
        memcpy(recording->data + recording->bytes, packet->pcm, packet->bytes);
        if (recording->has_unseparated) {
            const int16_t *raw = packet->unseparated_pcm ? packet->unseparated_pcm : packet->pcm;
            memcpy(recording->data + MAX_RECORD_BYTES + recording->bytes, raw, packet->bytes);
            if (!recording->used_separation) {
                recording->used_separation = memcmp(raw, packet->pcm, packet->bytes) != 0;
            }
        }
        recording->bytes += packet->bytes;
        return true;
    }
    if (packet->type == UP_END) {
        utterance_t *new_job = recording;
        recording = NULL;
        new_job->captured_at = esp_timer_get_time();
        new_job->speech_end_ms = packet->at_ms;
        new_job->direction = packet->direction;
        new_job->wake_detected = packet->wake_detected;
        new_job->stop_only = packet->stop_only;
        new_job->acoustic_forward = packet->acoustic_forward;
        new_job->followup = packet->followup;
        new_job->wake_at_ms = packet->wake_at_ms;
        size_t tail = (size_t)packet->tail_ms * (SAMPLE_RATE / 1000) * sizeof(int16_t);
        if (tail < new_job->bytes && new_job->bytes - tail >= 4800) new_job->bytes -= tail;
        if (new_job->bytes < 4800 || !network_ready()) {
            free(new_job);
            status("audio_abort", 0, NULL, NULL);
            return false;
        }
        if (xQueueSend(jobs, &new_job, 0) == pdTRUE) return true;
        utterance_t *stale;
        if (xQueueReceive(jobs, &stale, 0) == pdTRUE) release_job(stale);
        if (xQueueSend(jobs, &new_job, 0) == pdTRUE) return true;
        free(new_job);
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
    esp_http_client_handle_t client = (asr || !strcmp(url, FLASH_URL)) ? asr_connection : NULL;
    bool reused = client != NULL;
    if (reused) asr_connection = NULL;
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
    if (answer && keep_connection && current(id) && esp_http_client_is_persistent_connection(post.client)) {
        asr_connection = post.client;
    } else {
        esp_http_client_cleanup(post.client);
    }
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

static void normalize_asr_pcm(int16_t *pcm, size_t samples, size_t speech_start)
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
        for (size_t i = 0; i < samples; ++i) pcm[i] = (int32_t)pcm[i] * gain / 256;
    }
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
    bool raw_first = short_control && job->used_separation;
    uint8_t *primary = job->data + (raw_first ? MAX_RECORD_BYTES : 0);
    normalize_asr_pcm((int16_t *)primary, samples, wake_trim / sizeof(int16_t));
    ns_handle_t denoiser = short_wake || short_control ? NULL : ns_pro_create(10, 0, SAMPLE_RATE);
    if (denoiser) {
        int16_t input[160], output[160];
        for (size_t i = 0; i + sizeof(input) <= job->bytes && current(job->id); i += sizeof(input)) {
            memcpy(input, primary + i, sizeof(input));
            ns_process(denoiser, input, output);
            memcpy(primary + i, output, sizeof(output));
        }
        ns_destroy(denoiser);
    }
    atomic_store(&asr_preprocess_ms, elapsed_ms(clean_started));

    bool has_text_field;
    int http = request_transcript(job, primary, job->bytes, text, size, true, &has_text_field);
    bool only_wake = *text && wake_trim &&
        intent_from_heard_wake(text, audio_selected_wake()).type == INTENT_REPEAT_WAKE;
    if (!job->compare_asr && http == 200 && (job->used_separation || wake_trim) &&
        (!*text || only_wake) && current(job->id)) {
        // The first request retains the complete utterance. If it only
        // recognized the wake word, emphasize the remaining speech in the
        // retry, keeping the overlap before WakeNet's hit in pcm_wake_trim.
        uint8_t *data = job->data + (job->used_separation && !raw_first ? MAX_RECORD_BYTES : 0);
        if (job->used_separation) normalize_asr_pcm((int16_t *)data, samples, wake_trim / sizeof(int16_t));
        char alternate[243] = {0};
        bool alternate_has_text;
        int alternate_http = request_transcript(job, data + wake_trim, job->bytes - wake_trim,
                                                alternate, sizeof(alternate), false, &alternate_has_text);
        ESP_LOGI(TAG, "ASR fallback %s, skipped %u ms, returned HTTP %d, %s",
                 raw_first ? "separated" : job->used_separation ? "unseparated" : "original channel",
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

static bool chat(const char *text, bool action_only, uint32_t id,
                 const hardware_context_t *hardware, char *reply, size_t reply_size,
                 char *action, size_t action_size, char *pace, size_t pace_size)
{
    uint32_t flash_at = esp_timer_get_time() / 1000;
    char *payload = harness_request(text, action_only, false, false, hardware);
    if (!payload) return false;
    part_t part = {payload, strlen(payload)};
    post_t post = open_post(FLASH_URL, "application/json", &part, 1, id);
    cJSON_free(payload);
    cJSON *body = read_json(post, id, false);
    record_usage(body);
    cJSON *choices = cJSON_GetObjectItemCaseSensitive(body, "choices");
    cJSON *item = cJSON_GetArrayItem(choices, 0);
    cJSON *message = cJSON_GetObjectItemCaseSensitive(item, "message");
    const char *content = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "content"));
    cJSON *result = content ? cJSON_ParseWithOpts(content, NULL, true) : NULL;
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
        text_copy(reply, reply_size, cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(result, "reply")));
        valid = reply[0] != 0;
    }
    cJSON_Delete(result);
    cJSON_Delete(body);
    if (valid) atomic_store(&flash_complete_ms, elapsed_ms(flash_at));
    if (!valid && current(id)) status("flash_error", post.http_status, NULL, NULL);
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

static bool speak_http(const char *reply, uint32_t id)
{
    atomic_store(&tts_path, TTS_DEEPSEEK_HTTP);
    uint32_t tts_at = esp_timer_get_time() / 1000;
    cJSON *payload = cJSON_CreateObject();
    if (!payload) return false;
    cJSON_AddStringToObject(payload, "text", reply);
    cJSON_AddStringToObject(payload, "voice_id", robot_config.voice);
    cJSON_AddStringToObject(payload, "format", "pcm");
    char *encoded = cJSON_PrintUnformatted(payload);
    cJSON_Delete(payload);
    if (!encoded) return false;
    part_t part = {encoded, strlen(encoded)};
    post_t post = open_post(TTS_URL, "application/json", &part, 1, id);
    cJSON_free(encoded);
    if (!post.client) {
        if (current(id)) status("tts_error", post.http_status, NULL, NULL);
        return false;
    }
    atomic_store(&playback_done, 0);
    atomic_store(&playback_failed, 0);
    bool ok = audio_begin_play(id, false);
    size_t total = 0;
    int read_result = 0;
    bool complete = false;
    const char *failure = "open playback";
    if (ok) {
        status("speaking", 200, NULL, NULL);
        uint8_t input[1536];
        int16_t output[(sizeof(input) + 2) / 3];
        pcm_resampler_t resampler = {0};
        failure = "receive or queue PCM";
        int64_t deadline = esp_timer_get_time() + 33000000;
        while (ok && current(id) && esp_timer_get_time() < deadline) {
            int bytes = esp_http_client_read(post.client, (char *)input, sizeof(input));
            read_result = bytes;
            if (bytes == 0) break;
            if (bytes == -ESP_ERR_HTTP_EAGAIN) continue;
            if (bytes < 0 || total + (size_t)bytes > TTS_MAX_BYTES) {
                ok = false;
                break;
            }
            if (!total) atomic_store(&tts_first_ms, elapsed_ms(tts_at));
            total += bytes;
            size_t samples = pcm_resample_24_to_16(&resampler, input, bytes, output,
                                                   sizeof(output) / sizeof(output[0]));
            ok = enqueue_pcm(id, output, samples);
        }
        complete = esp_http_client_is_complete_data_received(post.client);
        ok = ok && current(id) && total >= 6 && !resampler.has_partial && complete;
        if (ok) ok = enqueue_pcm(id, output, pcm_resampler_finish_16(&resampler, output));
    }
    esp_http_client_cleanup(post.client);
    if (ok) {
        failure = "drain playback";
        if (finish_playback(id)) return true;
    }
    if (current(id)) {
        ESP_LOGW(TAG, "TTS failed at %s: HTTP %d, PCM %u bytes, read %d, complete %d",
                 failure, post.http_status, (unsigned)total, read_result, complete);
        status("tts_error", post.http_status, NULL, NULL);
    }
    audio_recover_playback(id);
    return false;
}

static bool begin_local_tts(local_tts_t *stream, uint32_t id, const char *reply)
{
    atomic_store(&tts_path, TTS_LOCAL);
    atomic_store(&playback_done, 0);
    atomic_store(&playback_failed, 0);
    return local_tts_start(stream, id, reply);
}

static void report_local_playback(const local_tts_t *stream)
{
    if (atomic_load(&stream->started) && !atomic_load(&tts_first_ms) &&
        audio_turn_is_current(stream->id)) {
        atomic_store(&tts_first_ms, atomic_load(&stream->first_ms));
        status("speaking", 0, NULL, NULL);
    }
}

static bool drain_local_tts(local_tts_t *stream, size_t length, bool valid)
{
    if (valid) local_tts_publish(stream, length, true);
    else atomic_store(&stream->cancelled, true);
    while (!atomic_load(&stream->done)) {
        report_local_playback(stream);
        vTaskDelay(1);
    }
    report_local_playback(stream);
    return valid && stream->success && finish_playback(stream->id);
}

static bool speak(const char *reply, uint32_t id)
{
    if (!robot_config.tts_local) return speak_http(reply, id);
    local_tts_t stream;
    if (begin_local_tts(&stream, id, reply) && drain_local_tts(&stream, strlen(reply), true)) return true;
    if (audio_turn_is_current(id)) {
        status("tts_error", 0, NULL, NULL);
        audio_recover_playback(id);
    }
    return false;
}

typedef struct {
    esp_websocket_client_handle_t client;
    uint8_t *pcm;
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
        size_t offset = atomic_load(&stream->pcm_bytes);
        if (bytes > TTS_MAX_BYTES - offset) {
            atomic_store(&stream->failed, true);
        } else if (bytes) {
            memcpy(stream->pcm + offset, data->data_ptr, bytes);
            if (!offset) atomic_store(&stream->first_pcm_at, esp_timer_get_time() / 1000);
            atomic_store(&stream->pcm_bytes, offset + bytes);
        }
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
                else atomic_store(&stream->failed, true);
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
    if (!stream) {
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
        .task_stack = 8192, .buffer_size = 2048,
    };
    stream->pcm = heap_caps_malloc(TTS_MAX_BYTES, MALLOC_CAP_SPIRAM);
    if (stream->pcm) stream->client = esp_websocket_client_init(&config);
    memset(headers, 0, sizeof(headers));
    if (!stream->client ||
        esp_websocket_register_events(stream->client, WEBSOCKET_EVENT_ANY, tts_stream_event, stream) != ESP_OK ||
        esp_websocket_client_start(stream->client) != ESP_OK) atomic_store(&stream->failed, true);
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
        free(stream->pcm);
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
    if (!encoded) return false;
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
        if (!audio_begin_stream_play(id)) return false;
        *started = true;
        if (stream->first_text_at) {
            atomic_store(&tts_first_ms, (int)(atomic_load(&stream->first_pcm_at) - stream->first_text_at));
        }
        status("speaking", 200, NULL, NULL);
    }
    enum { CHUNK_BYTES = 1024 };
    while (*consumed < available && current(id)) {
        size_t bytes = available - *consumed;
        if (bytes > CHUNK_BYTES) bytes = CHUNK_BYTES;
        int16_t output[(CHUNK_BYTES + 2) / 3];
        pcm_resampler_t next = *resampler;
        size_t count = pcm_resample_24_to_16(&next, stream->pcm + *consumed, bytes,
                                              output, sizeof(output) / sizeof(output[0]));
        if (count && !audio_push_play(id, output, count * sizeof(int16_t))) break;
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
    return !final || (*sent == length && tts_stream_send(stream, NULL));
}

static bool flash_stream_event(char *line, char *reply, size_t capacity, size_t *length,
                               bool *done, bool *stopped)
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
    if (content && *length < capacity - 1) {
        text_copy(reply + *length, capacity - *length, content);
        *length += strlen(reply + *length);
    }
    if (finish) *stopped = !strcmp(finish, "stop") || !strcmp(finish, "length");
    bool ok = !finish || *stopped;
    cJSON_Delete(body);
    return ok;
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
    if (!request) return false;
    bool local = robot_config.tts_local;
    local_tts_t local_stream = {0};
    bool local_open = false, local_failed = false;
    tts_stream_t *stream = local ? NULL : tts_stream_open();
    if (stream) atomic_store(&tts_path, TTS_DEEPSEEK_WS);
    part_t part = {request, strlen(request)};
    post_t post = open_post(FLASH_URL, "application/json", &part, 1, id);
    cJSON_free(request);

    bool started = false, done = false, stopped = false, valid = post.client != NULL;
    size_t length = 0, sent = 0, consumed = 0;
    pcm_resampler_t resampler = {0};
    if (post.client) {
        // The IDF read waits for its requested size or a timeout. Bound how
        // long partial SSE text and ready WebSocket audio can sit unprocessed.
        esp_http_client_set_timeout_ms(post.client, FLASH_STREAM_READ_MS);
        char line[2048], input[192];
        size_t used = 0;
        int64_t last_preview = 0;
        int64_t deadline = esp_timer_get_time() + 14000000;
        while (valid && !done && current(id) && esp_timer_get_time() < deadline) {
            int bytes = esp_http_client_read(post.client, input, sizeof(input));
            if (bytes == 0 || (bytes < 0 && bytes != -ESP_ERR_HTTP_EAGAIN)) break;
            size_t before = length;
            for (int i = 0; i < bytes && valid && !done; ++i) {
                if (input[i] == '\r') continue;
                if (input[i] == '\n') {
                    line[used] = 0;
                    valid = flash_stream_event(line, reply, capacity, &length, &done, &stopped);
                    used = 0;
                } else if (used < sizeof(line) - 1) {
                    line[used++] = input[i];
                } else {
                    valid = false;
                }
            }
            if (length != before) {
                int64_t now = esp_timer_get_time();
                if (!before) atomic_store(&flash_first_ms, (int)((now - start) / 1000));
                if (!last_preview || now - last_preview >= 100000) {
                    status(started ? "speaking" : "flash", local && started ? 0 : 200, NULL, reply);
                    last_preview = now;
                }
            }
            if (local) {
                if (valid && length != before && !local_failed) {
                    if (!local_open && tts_text_segment(reply, length, false)) {
                        local_open = begin_local_tts(&local_stream, id, reply);
                        local_failed = !local_open;
                    }
                    if (local_open) local_tts_publish(&local_stream, length, false);
                }
                if (local_open) {
                    report_local_playback(&local_stream);
                    started = atomic_load(&local_stream.started);
                    if (atomic_load(&local_stream.done)) local_failed = true;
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
        esp_http_client_cleanup(post.client);
    }
    valid = valid && done && stopped && length && current(id);
    if (valid) atomic_store(&flash_complete_ms, (int)((esp_timer_get_time() - start) / 1000));
    if (local) {
        if (valid && !local_open && !local_failed) local_open = begin_local_tts(&local_stream, id, reply);
        bool played = local_open && drain_local_tts(&local_stream, length, valid && !local_failed);
        if (!played && current(id)) {
            status(valid ? "tts_error" : "flash_error", post.http_status, NULL, NULL);
            audio_recover_playback(id);
        }
        return played;
    }
    bool spoken = false;
    if (stream && valid) {
        // Flash can finish a short reply while the parallel TLS upgrade is still in flight.
        int64_t connect_deadline = esp_timer_get_time() + 750000;
        while (!atomic_load(&stream->connected) && !atomic_load(&stream->failed) &&
               current(id) && esp_timer_get_time() < connect_deadline) vTaskDelay(pdMS_TO_TICKS(15));
        valid = current(id);
    }
    if (stream && valid && flush_stream_text(stream, reply, &sent, length, true)) {
        int64_t deadline = esp_timer_get_time() + 35000000;
        while (esp_timer_get_time() < deadline &&
               tts_stream_pump(stream, id, &started, &consumed, &resampler)) {
            if (atomic_load(&stream->finished) && consumed == atomic_load(&stream->pcm_bytes)) {
                int16_t tail[PCM_TTS_TAIL_SAMPLES];
                spoken = consumed >= 6 && !resampler.has_partial &&
                         enqueue_pcm(id, tail, pcm_resampler_finish_16(&resampler, tail));
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
    if (spoken) audio_end_play(id);
    if (stream) {
        // Only one allocated WebSocket exists until the reaper relinquishes
        // its slot. No other producer can fill this one-entry queue.
        BaseType_t queued = xQueueSend(retired_tts, &stream, 0);
        assert(queued == pdTRUE);
    }
    if (spoken && finish_playback(id)) return true;
    if (!current(id)) return false;
    if (valid && audio_discard_unheard_play(id)) {
        ESP_LOGW(TAG, "Streaming TTS unavailable before playback, using HTTP TTS");
        status("tts", 0, NULL, reply);
        return speak_http(reply, id);
    }
    status(valid ? "tts_error" : "flash_error", post.http_status, NULL, NULL);
    audio_recover_playback(id);
    return false;
}

static const char *intent_name(intent_t intent)
{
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
        case INTENT_VOLUME_CHANGE:
        case INTENT_VOICE_PACE:
        case INTENT_MOTOR_LOCK:
        case INTENT_MOTOR_ENABLE:
        case INTENT_END_DIALOG:
        case INTENT_CHAT: return "none";
    }
    return "none";
}

static int voice_pwm(voice_pace_t pace)
{
    if (pace == PACE_CURRENT) pace = atomic_load(&voice_pace);
    if (pace == PACE_SLOW) return 130;
    if (pace == PACE_FAST) return 185;
    return 160;
}

static const char *drive_block_reason(action_t action)
{
    motion_status_t chassis = motion_status();
    if (chassis.output_fault) return "轮子的驱动出了点问题，请大人帮我看看。";
    if (!chassis.armed) {
        return chassis.blocked ? "前面有东西挡着，轮子还锁着呢。" :
            "我的轮子还锁着呢，请大人在网页上启用。";
    }
    if (action != BACK && chassis.blocked) {
        return "前面有东西挡着，我先停在这儿。";
    }
    return NULL;
}

static const char *try_drive(intent_t intent, uint32_t turn)
{
    const char *blocked = drive_block_reason(intent.action);
    if (blocked) return blocked;
    int duration = intent.action == FORWARD && intent.direct ? 500 : 240;
    uint32_t ticket = nav_voice_motion(intent.action, voice_pwm(intent.pace), duration, turn);
    if (!ticket) {
        blocked = drive_block_reason(intent.action);
        return blocked ? blocked : "我先等等，等准备好了我们再试一次。";
    }
    const int64_t deadline = esp_timer_get_time() + (duration + 360) * 1000;
    while (current(turn) && esp_timer_get_time() < deadline) {
        motion_status_t chassis = motion_status();
        if (chassis.ticket != ticket) break;
        if (chassis.result == MOTION_DONE) {
            switch (intent.action) {
                case FORWARD: return "好，往前一点点。";
                case BACK: return "好，往后退一小步。";
                case LEFT: return "好，朝左边转一点。";
                case RIGHT: return "好，朝右边转一点。";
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
            if (applied == 75 || intent.type == INTENT_VOLUME_SET) *clip = &volume_clip;
            else *clip = intent.volume > 0 ? &loud_clip : &soft_clip;
            break;
        }
        default: return NULL;
    }
    return (*clip)->text;
}

static const char *perform(intent_t intent, const char *text, direction_t direction, uint32_t turn)
{
    bool accepted;
    if (intent.type != INTENT_REMEMBER && intent.type != INTENT_MARK && nav_stop_continuous()) {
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
        case INTENT_APPROACH: {
            const char *blocked = drive_block_reason(FORWARD);
            if (blocked) return blocked;
            direction = intent_approach_direction(text, direction);
            if (direction == DIR_UNKNOWN) {
                return "我还没听清你在哪边。站在车头前说：我在你前面，过来。";
            }
            return nav_approach_for_turn(direction, voice_pwm(PACE_SLOW), turn)
                ? "我朝你这边来。再说几句话，我好继续找你的方向。"
                : "我现在还不能过去，等我停稳再叫我吧。";
        }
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
            if (direction != DIR_LEFT && direction != DIR_RIGHT) return "我还没听出你在哪边。可以再叫我一声吗？";
            accepted = nav_voice_motion(direction == DIR_LEFT ? LEFT : RIGHT, voice_pwm(PACE_CURRENT), 170, turn) != 0;
            return accepted ? "好呀，我试着转过来。" : "我现在还不能转。我们等一等吧。";
        default: return NULL;
    }
}

static void close_asr_connection(void)
{
    if (asr_connection) esp_http_client_cleanup(asr_connection);
    asr_connection = NULL;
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
    atomic_store(&timing_origin_ms, origin_ms);
    atomic_store(&timing_id, id);
    atomic_store(&flash_first_ms, 0);
    atomic_store(&flash_complete_ms, 0);
    atomic_store(&tts_first_ms, 0);
    atomic_store(&tts_path, TTS_NONE);
}

static bool basic_motion(intent_t intent)
{
    return intent.type == INTENT_STOP || (intent.type == INTENT_DRIVE &&
        intent.action >= FORWARD && intent.action <= RIGHT);
}

static void execute_silent_motion(intent_t intent, uint32_t id, const char *text, direction_t direction,
                                  bool offline_recognized, bool parsed_locally)
{
    if (!audio_turn_is_current(id)) return;
    const char *result;
    if (intent.type == INTENT_STOP) {
        control_stop(SRC_VOICE, false);
        result = "已停车";
    } else {
        nav_stop_continuous();
        result = drive_block_reason(intent.action);
        if (!result) {
            int duration = intent.action == FORWARD && intent.direct ? 500 : 240;
            result = nav_voice_motion(intent.action, voice_pwm(intent.pace), duration, id)
                ? "动作已下发" : "车轮未就绪，动作未启动";
        }
    }
    if (audio_turn_is_current(id)) {
        snapshot_hardware(direction);
        report_intent(intent, parsed_locally);
        status(offline_recognized ? "local_command" : "silent_command", offline_recognized ? 0 : 200, text, result);
        if (offline_recognized) ESP_LOGI("voice_cmd", "%s: %s", intent_name(intent), result);
        audio_offer_followup(id);
    }
}

void cloud_local_voice_command(uint32_t id, voice_command_t command, direction_t direction)
{
    static const struct { action_t action; const char *text; } basic[] = {
        [VOICE_CMD_FORWARD] = {FORWARD, "前进"},
        [VOICE_CMD_BACK] = {BACK, "后退"},
        [VOICE_CMD_LEFT] = {LEFT, "左转"},
        [VOICE_CMD_RIGHT] = {RIGHT, "右转"},
        [VOICE_CMD_STOP] = {STOP, "停车"},
    };
    if (command < VOICE_CMD_FORWARD || command > VOICE_CMD_STOP) return;
    // This capture may have a RAM buffer for cloud fallback. Release it without
    // handing it to HTTPS, and leave no timing values from the previous turn.
    if (recording && recording->id == id) {
        free(recording);
        recording = NULL;
    }
    reset_timing(id, esp_timer_get_time() / 1000);
    atomic_store(&asr_failures, 0);
    execute_silent_motion((intent_t){
        .type = command == VOICE_CMD_STOP ? INTENT_STOP : INTENT_DRIVE,
        .action = basic[command].action, .pace = PACE_CURRENT, .direct = true,
    }, id, basic[command].text, direction, true, true);
}

static void finish_silent_motion(intent_t intent, utterance_t *job, const char *text, bool parsed_locally)
{
    if (intent.type == INTENT_STOP || esp_timer_get_time() - job->captured_at <= 12000000) {
        execute_silent_motion(intent, job->id, text, job->direction, false, parsed_locally);
    } else {
        report_intent(intent, parsed_locally);
        status("silent_command", 200, text, "动作指令已过期");
        audio_offer_followup(job->id);
    }
}

static void handle(utterance_t *job)
{
    uint32_t id = job->id;
    bool local_test = job->type == JOB_TEXT_TTS && robot_config.tts_local;
    if (!(local_test ? audio_turn_is_current(id) : current(id))) return;
    char text[243] = {0}, reply[301] = {0}, action[32] = {0}, pace[8] = {0};
    reset_timing(id, job->type <= JOB_ASR_ONLY ? job->speech_end_ms : esp_timer_get_time() / 1000);
    if (job->type == JOB_TEXT_STREAM) {
        const char *prompt = (const char *)job->data;
        hardware_context_t hardware = snapshot_hardware(DIR_UNKNOWN);
        status("flash", 0, prompt, "");
        if (stream_chat(prompt, id, false, &hardware, reply, sizeof(reply)) && current(id)) {
            status("tts_done", 200, NULL, reply);
        }
        return;
    }
    if (job->type == JOB_TEXT_CHAT) {
        const char *prompt = (const char *)job->data;
        hardware_context_t hardware = snapshot_hardware(DIR_UNKNOWN);
        status("flash", 0, prompt, "");
        if (chat(prompt, false, id, &hardware, reply, sizeof(reply), action, sizeof(action), pace, sizeof(pace)) && current(id)) {
            status("flash_done", 200, NULL, reply);
        }
        return;
    }
    if (job->type == JOB_TEXT_INTENT) {
        const char *prompt = (const char *)job->data;
        intent_t parsed = intent_from_transcript(prompt, audio_selected_wake());
        if (parsed.direct || parsed.type == INTENT_REPEAT_WAKE) {
            snprintf(reply, sizeof(reply), "固件直接识别 %s", intent_name(parsed));
            status("intent_done", 200, prompt, reply);
            return;
        }
        status("flash", 0, prompt, "");
        if (chat(prompt, true, id, NULL, reply, sizeof(reply), action, sizeof(action), pace, sizeof(pace)) && current(id)) {
            intent_t checked = intent_from_model(prompt, parsed, action, pace);
            snprintf(reply, sizeof(reply), "Flash 判定 %s · 固件校验 %s", action, intent_name(checked));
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
        int raw_http = 0;
        if (job->used_separation) {
            uint8_t *raw = job->data + MAX_RECORD_BYTES;
            normalize_asr_pcm((int16_t *)raw, job->bytes / sizeof(int16_t), 0);
            bool raw_has_text;
            raw_http = request_transcript(job, raw, job->bytes, reply, sizeof(reply), false, &raw_has_text);
        }
        if (current(id)) {
            atomic_store(&asr_ms, elapsed_ms(asr_at));
            status("asr_compare_done", raw_http, text, reply);
        }
        return;
    }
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
    intent_t parsed = job->wake_detected ? intent_from_heard_wake(text, audio_selected_wake()) :
                                          intent_from_transcript(text, audio_selected_wake());
    if (job->stop_only) {
        if (parsed.type == INTENT_STOP) finish_silent_motion(parsed, job, text, true);
        audio_end_dialog(id);
        return;
    }
    if (parsed.type == INTENT_REPEAT_WAKE) {
        report_intent(parsed, true);
        status("rewake", 200, text, "");
        if (!audio_rewake_for_turn(id)) audio_offer_followup(id);
        return;
    }
    const char *local = NULL;
    if (parsed.needs_acoustic_forward && !job->acoustic_forward) {
        parsed = (intent_t){.type = INTENT_CHAT};
        local = robot_config.require_wake ? "没听清，请唤醒我后说往前走。" : "没听清，请再说一次往前走。";
    } else if (job->acoustic_forward && parsed.type == INTENT_DRIVE && parsed.action != FORWARD) {
        parsed = (intent_t){.type = INTENT_CHAT};
        local = "方向没听清，请再说一次。";
    }
    if (!local && basic_motion(parsed) && (parsed.direct || parsed.type == INTENT_STOP)) {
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
    if (!local && intent_model_candidate(text, parsed)) {
        status("flash", 0, text, "");
        bool classified = chat(text, true, id, NULL, reply, sizeof(reply), action, sizeof(action), pace, sizeof(pace));
        if (!current(id)) return;
        if (!classified) {
            local = "刚才没听明白。你可以再说一次。";
        } else {
            intent = intent_from_model(text, parsed, action, pace);
            report_intent(intent, false);
            if (basic_motion(intent)) {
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
        close_asr_connection();
        if (!audio_volume()) {
            status("idle", 200, text, local);
            audio_offer_followup(id);
        } else if (clip) {
            status("speaking", 0, text, local);
            if (speak_clip(clip, id)) finish_dialog(id);
        } else {
            status("tts", 0, text, local);
            if (speak(local, id)) finish_dialog(id);
            else audio_recover_playback(id);
        }
        return;
    }
    status("flash", 0, text, "");
    if (stream_chat(text, id, true, &hardware, reply, sizeof(reply))) {
        harness_add_turn(text, reply);
        finish_dialog(id);
    } else {
        audio_recover_playback(id);
    }
}

static void cloud_task(void *unused)
{
    (void)unused;
    while (true) {
        utterance_t *job;
        if (xQueueReceive(jobs, &job, portMAX_DELAY) == pdTRUE) {
            handle(job);
            close_asr_connection();
            release_job(job);
        }
    }
}

void cloud_start(void)
{
    status_lock = xSemaphoreCreateMutex();
    jobs = xQueueCreate(1, sizeof(utterance_t *));
    assert(status_lock && jobs);
    retired_tts = xQueueCreate(1, sizeof(tts_stream_t *));
    if (retired_tts && xTaskCreate(tts_reap, "tts_close", 4096, NULL, 4, NULL) == pdPASS) {
        atomic_store(&tts_reaper_ready, true);
    }
    if (xTaskCreate(cloud_task, "deepseek", 11776, NULL, 4, NULL) == pdPASS) {
        atomic_store(&initialized, true);
    } else {
        ESP_LOGE(TAG, "Cloud worker unavailable");
    }
}
