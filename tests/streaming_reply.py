"""Exercise the firmware reply pipeline with controlled Flash and TTS streams."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

repo = Path(__file__).resolve().parents[1]
cloud = (repo / "main/cloud.c").read_text()
limits = "\n".join(line for line in cloud.splitlines() if line.startswith((
    "#define FLASH_TEXT_IDLE_US ", "#define TTS_AUDIO_IDLE_US ", "#define TTS_SHORT_IDLE_US ", "#define TTS_SHORT_START_US ", "#define TTS_MAX_BYTES ",
    "#define HTTP_REUSE_MS ", "#define FLASH_STREAM_READ_MS ",
    "#define HTTP_POST_TIMEOUT_MS ", "#define ASR_WRITE_TIMEOUT_MS ", "#define HTTP_BODY_POLL_MS ",
    "#define HTTP_WRITE_CHUNK ", "#define HTTP_AUDIO_WRITE_CHUNK ",
)))
posts = cloud[cloud.index("static bool write_parts("):cloud.index("static cJSON *read_json(")]
reason = cloud[cloud.index("static const char *flash_finish_failure("):cloud.index("static bool chat(")]
http_tts = cloud[cloud.index("static bool begin_tts_retry("):cloud.index("static local_tts_t *begin_local_tts(")]
body = cloud[cloud.index("static bool flush_stream_text("):cloud.index("static cue_t motion_feedback_cue(")]
source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "crash_trace.h"
#include "tts_text.h"

#define MALLOC_CAP_SPIRAM 0
#define heap_caps_malloc(size, caps) malloc(size)
#define ESP_LOGW(tag, ...) warning(__VA_ARGS__)
#define pdMS_TO_TICKS(value) (value)
#define pdTRUE 1
#define portMAX_DELAY 0
#define FLASH_URL "flash"
#define ASR_URL "asr"
#define TTS_URL "tts"
#define ESP_OK 0
#define HTTP_METHOD_POST 1
#define HTTP_TRANSPORT_OVER_SSL 1
#define esp_crt_bundle_attach 1
#define esp_err_to_name(x) "mock"
#define esp_http_client_get_errno(x) 0
#define ESP_ERR_HTTP_EAGAIN 37
#include "audio_wire.h"
#include "tts_pcm_queue.h"
#define CLOUD_HOLD_SAMPLES (16000 * 6)
typedef int BaseType_t;
typedef int SemaphoreHandle_t;

typedef struct { int unused; } hardware_context_t;
typedef struct { const char *data; size_t length; } part_t;
typedef struct { void *client; int http_status; bool upload_failed; } post_t;
typedef struct {
    atomic_bool failed, connected, finished, input_finished;
    atomic_uint pcm_bytes, first_pcm_at, fault;
    SemaphoreHandle_t pcm_lock;
    bool pcm_closed;
    tts_pcm_queue_t pcm;
} tts_stream_t;
enum { TTS_DEEPSEEK_WS, TTS_DEEPSEEK_HTTP };
static struct { bool tts_local; const char *voice; char api_key[12]; } robot_config = { .voice = "stella" };
static atomic_int flash_first_ms, flash_complete_ms, tts_first_ms, tts_path;
static atomic_bool tts_retried;
static atomic_uint playback_done, playback_failed;
static int retired_tts;

enum scenario {
    SUCCESS, FLASH_SLOW, FLASH_LENGTH, FLASH_FILTER, FLASH_TIMEOUT, FLASH_EOF,
    WS_FAIL_AFTER_AUDIO, WS_FAIL_BEFORE_AUDIO, WS_STALL, WS_PLAYER_FAILED, WS_CANCELLED,
    HTTP_CUT_ONCE, HTTP_CUT_TWICE, HTTP_STALL, HTTP_TRICKLE, WS_TRICKLE, STORY, USAGE_TAIL, WS_IDENTICAL, WS_DIFFERENT, WS_WRAP, WS_SHORT,
};
static enum scenario scenario;
static tts_stream_t socket_state;
enum { WS_IO=1, WS_CLOSE, WS_DISCONNECT, WS_STARVED, WS_STALL_TIMEOUT, WS_SEND };
static void tts_socket_fail(tts_stream_t *stream, unsigned why)
{ atomic_store(&stream->fault, why); atomic_store(&stream->failed, true); }
enum { PREFIX_BYTES = 307088, REPLY_BYTES = 319968 };
static uint8_t wave[REPLY_BYTES];
static int16_t actual[REPLY_BYTES/3 + 64], expected[REPLY_BYTES/3 + 64];
static size_t samples_seen, clears;
static int64_t simulated_us;
static unsigned fallbacks;
static unsigned read_count, http_requests, http_reads, recovered, audio_end;
static bool rendered, cancelled, http_is_complete;
static char http_handle;
static const char *last_phase;
static char submitted[1537];
static unsigned first_submit;
typedef void *esp_http_client_handle_t;
static esp_http_client_handle_t api_connection;
static int64_t api_expires_us;
static bool online, persistent, complete;
static atomic_bool http_reused, asr_reused;
static atomic_int asr_requests, asr_connect_ms, asr_upload_ms, asr_headers_ms;
static unsigned connects, url_changes;
static bool stale, lose_headers;
typedef int esp_err_t;
typedef struct {
    const char *url;
    int method, timeout_ms, transport_type, crt_bundle_attach, disable_auto_redirect, buffer_size, buffer_size_tx;
} esp_http_client_config_t;
static bool network_ready(void) { return online; }
static bool esp_http_client_is_persistent_connection(void *client)
{ assert(client == &socket_state); return persistent; }

static void warning(const char *format, ...) { (void)format; }
static int64_t esp_timer_get_time(void) { return simulated_us; }
static void vTaskDelay(int ms) { simulated_us += ms * 1000; }
static int elapsed_ms(uint32_t start) { return (int)(simulated_us / 1000 - start); }
static bool current(uint32_t id) { return id == 1 && !cancelled; }
static void memory_error(const char *stage) { (void)stage; assert(false); }
static void record_usage(cJSON *body) { (void)body; }
static char *harness_request(const char *text, bool a, bool b, bool c, const hardware_context_t *data)
{ (void)a; (void)b; (void)c; (void)data; return strdup(text); }
static void *begin_local_tts(uint32_t id, size_t capacity, const char **failure)
{ (void)id; (void)capacity; (void)failure; assert(false); return NULL; }
typedef struct { atomic_bool started, done; } local_tts_t;
static bool local_tts_publish(local_tts_t *stream, const char *reply, size_t length, bool final)
{ (void)stream; (void)reply; (void)length; (void)final; assert(false); return false; }
static void report_local_playback(local_tts_t *stream) { (void)stream; assert(false); }
static bool drain_local_tts(local_tts_t *stream, const char *reply, size_t length, bool valid, const char **failure)
{ (void)stream; (void)reply; (void)length; (void)valid; (void)failure; assert(false); return false; }
static tts_stream_t *tts_stream_open(void) { return &socket_state; }
static void *esp_http_client_init(const esp_http_client_config_t *config)
{
    ++connects;
    if (!strcmp(config->url, TTS_URL)) {
        ++http_requests;
        http_reads = 0;
        http_is_complete = false;
        return &http_handle;
    }
    return &socket_state;
}
static int esp_http_client_set_url(void *client, const char *url)
{
    assert(client == &socket_state && (!strcmp(url, ASR_URL) || !strcmp(url, FLASH_URL)));
    ++url_changes;
    return ESP_OK;
}
static int esp_http_client_set_header(void *client, const char *name, const char *value)
{ assert(client && name && *value); return ESP_OK; }
static int esp_http_client_open(void *client, int length)
{ assert(client && length); if (stale) { stale = false; return -1; } return ESP_OK; }
static int esp_http_client_write(void *client, const char *data, int length)
{ assert(client && data && length > 0); return length; }
static int esp_http_client_fetch_headers(void *client) { assert(client); return lose_headers ? -1 : 1; }
static int esp_http_client_get_status_code(void *client) { assert(client); return 200; }
static int esp_http_client_set_timeout_ms(void *client, int timeout) { assert(client && timeout > 0); return ESP_OK; }
static void esp_http_client_cleanup(void *client) { (void)client; }
static int esp_http_client_read(void *client, char *buffer, size_t capacity)
{
    if (client == &http_handle) {
        if (scenario == HTTP_TRICKLE && http_reads < 1000) {
            simulated_us += 1000000;
            memset(buffer, 0, 6);
            http_reads += 6;
            return 6;
        }
        if (scenario == HTTP_STALL) {
            simulated_us += 250000;
            return -ESP_ERR_HTTP_EAGAIN;
        }
        bool cut = (scenario == HTTP_CUT_ONCE && http_requests == 1) || scenario == HTTP_CUT_TWICE;
        unsigned target = cut ? 20097 : scenario == WS_SHORT ? 20000 :
                          scenario >= WS_IDENTICAL ? REPLY_BYTES : 12;
        if (http_reads < target) {
            unsigned bytes = target - http_reads;
            if (bytes > capacity) bytes = capacity;
            if (scenario >= WS_IDENTICAL) memcpy(buffer, wave + http_reads, bytes);
            else memset(buffer, 0, bytes);
            http_reads += bytes;
            return (int)bytes;
        }
        if (cut) return -1;
        http_is_complete = true;
        return 0;
    }
    simulated_us += scenario == FLASH_SLOW ? 6000000 : scenario == FLASH_TIMEOUT ? 1000000 : 50000;
    unsigned step = read_count++;
    const char *packet;
    if (scenario == STORY && step < 20)
        packet = "data: {\"choices\":[{\"delta\":{\"content\":\"小兔子蹦蹦跳跳地往前走。\"}}]}\n";
    else if (scenario == STORY)
        packet = "data: {\"choices\":[{\"delta\":{\"content\":\"终于到家了。\"},\"finish_reason\":\"stop\"}]}\n";
    else if (step == 0) packet = "data: {\"choices\":[{\"delta\":{\"content\":\"第一句。接下来我想\"}}]}\n";
    else if (scenario == USAGE_TAIL && step == 2) {
        // Final usage and [DONE] can span more than a normal SSE read.
        assert(capacity >= 512);
        memset(buffer, ' ', 512);
        return 512;
    }
    else if (scenario == FLASH_TIMEOUT) return -ESP_ERR_HTTP_EAGAIN;
    else if (scenario == FLASH_EOF) return 0;
    else if (scenario == FLASH_LENGTH) packet = "data: {\"choices\":[{\"finish_reason\":\"length\"}]}\n";
    else if (scenario == FLASH_FILTER) packet = "data: {\"choices\":[{\"finish_reason\":\"content_filter\"}]}\n";
    else if (scenario == FLASH_SLOW && step == 1)
        packet = "data: {\"choices\":[{\"delta\":{\"content\":\"继续说。\"}}]}\n";
    else if (step == (scenario == FLASH_SLOW ? 2 : 1))
        packet = "data: {\"choices\":[{\"delta\":{\"content\":\"讲完最后一句。\"},\"finish_reason\":\"stop\"}]}\n";
    else return 0;
    assert(strlen(packet) <= capacity);
    memcpy(buffer, packet, strlen(packet));
    return (int)strlen(packet);
}
static bool esp_http_client_is_complete_data_received(void *client)
{
    if (client == &socket_state) return read_count >= 3 && complete;
    assert(client == &http_handle);
    return http_is_complete;
}
static void status(const char *phase, int code, const char *text, const char *answer)
{ (void)code; (void)text; (void)answer; last_phase = phase; }
static bool tts_stream_send(tts_stream_t *stream, const char *text)
{
    (void)stream;
    if (text) {
        if (!first_submit) first_submit = read_count;
        assert(strlen(submitted) + strlen(text) < sizeof(submitted));
        strcat(submitted, text);
    }
    return true;
}
static unsigned releases;
static void audio_release_short_hold(uint32_t id)
{
    assert(id == 1 && scenario == STORY && rendered && read_count == 3 && !releases);
    ++releases;
}
static bool tts_stream_pump(tts_stream_t *stream, uint32_t id, size_t text_bytes, bool *started, size_t *consumed, pcm_resampler_t *resampler)
{
    assert(text_bytes >= strlen(submitted));
    (void)id; (void)resampler;
    if (submitted[0] && scenario != WS_FAIL_BEFORE_AUDIO) {
        rendered = *started = true;
        if (scenario != WS_TRICKLE) {
            *consumed = 6;
            atomic_store(&stream->pcm_bytes, 6);
        }
    }
    if (atomic_load(&stream->input_finished)) {
        if (scenario == WS_TRICKLE && simulated_us < 30000000) {
            *consumed += 6;
            atomic_store(&stream->pcm_bytes, *consumed);
            return true;
        }
        if (scenario == WS_CANCELLED) {
            cancelled = true;
            return false;
        }
        if (scenario == WS_PLAYER_FAILED) {
            atomic_store(&playback_failed, id);
            return false;
        }
        if (scenario >= WS_IDENTICAL) {
            stream->pcm.capacity = 307200;
            stream->pcm.data = malloc(stream->pcm.capacity);
            assert(stream->pcm.data);
            memcpy(stream->pcm.data, wave, stream->pcm.capacity);
            if (scenario == WS_DIFFERENT) stream->pcm.data[200001] ^= 67;
            *consumed = PREFIX_BYTES;
            samples_seen = pcm_resample_24_to_16(resampler, stream->pcm.data, PREFIX_BYTES,
                                                actual, sizeof(actual)/sizeof(*actual));
            atomic_store(&stream->pcm_bytes, scenario == WS_WRAP ? 307202 : 307200);
            return false;
        }
        if (scenario == WS_FAIL_AFTER_AUDIO || scenario == WS_FAIL_BEFORE_AUDIO) {
            tts_socket_fail(stream, WS_IO);
            return false;
        }
        if (scenario != WS_STALL) atomic_store(&stream->finished, true);
    }
    return true;
}
static bool enqueue_pcm(uint32_t id, const int16_t *buffer, size_t count)
{
    assert(current(id));
    if (scenario >= WS_IDENTICAL) {
        assert(samples_seen + count <= sizeof(actual)/sizeof(*actual));
        memcpy(actual + samples_seen, buffer, count * sizeof(*actual));
        samples_seen += count;
    }
    return true;
}
static void audio_end_play(uint32_t id) { assert(id == 1); ++audio_end; }
static bool finish_playback(uint32_t id) { audio_end_play(id); return id == 1; }
static bool speak_local(const char *reply, uint32_t id)
{ assert(current(id) && *reply); ++fallbacks; return true; }
static bool audio_prepare_playback_retry(uint32_t id) { ++clears; samples_seen = 0; return current(id); }
static bool audio_begin_cloud_play(uint32_t id, bool websocket, bool brief) { (void)brief; (void)websocket; return current(id); }
static void audio_recover_playback(uint32_t id) { assert(id == 1); ++recovered; }
static void xSemaphoreTake(SemaphoreHandle_t mutex, int timeout) { (void)mutex; (void)timeout; }
static void xSemaphoreGive(SemaphoreHandle_t mutex) { (void)mutex; }
void tts_pcm_clear(tts_pcm_queue_t *pcm) { free(pcm->data); *pcm = (tts_pcm_queue_t){0}; }
static int xQueueSend(int queue, void *value, int delay) { (void)queue; (void)value; (void)delay; return pdTRUE; }
'''
checks = r'''
static void reset(enum scenario test)
{
    close_api_connection();
    online = persistent = complete = true;
    connects = url_changes = 0;
    stale = lose_headers = http_reused = asr_reused = false;
    first_submit = 0;
    clears = samples_seen = 0;
    releases = 0;
    ws_retry_after_us = 0;
    scenario = test;
    rendered = cancelled = false;
    simulated_us = fallbacks = read_count = audio_end = http_requests = recovered = 0;
    atomic_store(&tts_retried, false);
    last_phase = "";
    submitted[0] = 0;
    socket_state = (tts_stream_t){.connected = true};
}

static bool run(enum scenario test, char *reply, size_t size)
{
    reset(test);
    reply[0] = 0;
    return stream_chat("test", 1, false, NULL, reply, size);
}

int main(void)
{
    char reply[sizeof(submitted)];
    assert(!ws_ready_to_release(36, 76800, 1000));
    assert(!ws_ready_to_release(72, 76799, 1000));
    assert(!ws_ready_to_release(72, 76800, 1351));
    assert(!ws_ready_to_release(73, 76800, 1000));
    assert(ws_ready_to_release(72, 76800, 1350));
    puts("PASS fast WS release requires final medium text, 1.6s queued and faster than real time");
    reset(STORY);
    assert(stream_chat("讲个故事", 1, true, NULL, reply, sizeof(reply)));
    assert(releases == 1);
    assert(strlen(reply) > 600 && !strcmp(reply, submitted) && strstr(reply, "终于到家了。"));
    assert(first_submit == 1 && read_count == 21 && !api_connection && audio_end && !recovered);
    reset(USAGE_TAIL);
    assert(stream_chat("你好", 1, true, NULL, reply, sizeof(reply)));
    assert(api_connection == &socket_state && api_idle_ms() > 0 && api_idle_ms() <= HTTP_REUSE_MS);
    part_t part = {"test", 4};
    post_t next = open_post(ASR_URL, "audio/wav", &part, 1, 1);
    assert(next.client && !api_connection && asr_reused && http_reused && connects == 1 && url_changes == 1);
    release_api_response(next.client, true);
    stale = true;
    next = open_post(FLASH_URL, "application/json", &part, 1, 1);
    assert(next.client && !api_connection && connects == 2 && url_changes == 2);
    release_api_response(next.client, true);
    lose_headers = true;
    next = open_post(ASR_URL, "audio/wav", &part, 1, 1);
    assert(!next.client && !api_connection && connects == 2 && url_changes == 3);
    release_api_response(&socket_state, true);
    simulated_us += HTTP_REUSE_MS * 1000;
    assert(!api_idle_ms() && !api_connection);
    release_api_response(&socket_state, true);
    online = false;
    assert(!api_idle_ms() && !api_connection);
    reset(SUCCESS);
    complete = false;
    assert(stream_chat("你好", 1, true, NULL, reply, sizeof(reply)) && !api_connection);
    reset(SUCCESS);
    persistent = false;
    assert(stream_chat("你好", 1, true, NULL, reply, sizeof(reply)) && !api_connection);
    puts("PASS story starts on first sentence and plays through ending; short replies reuse only complete, live HTTP responses");
    assert(run(SUCCESS, reply, sizeof(reply)) && !strcmp(reply, submitted) && audio_end && !recovered);
    assert(run(FLASH_SLOW, reply, sizeof(reply)) && simulated_us >= 18000000 && !strcmp(reply, submitted));
    assert(!run(FLASH_LENGTH, reply, sizeof(reply)) && rendered && !strcmp(last_phase, "reply_incomplete") && recovered && !http_requests);
    assert(!run(FLASH_FILTER, reply, sizeof(reply)) && rendered && !strcmp(last_phase, "reply_filtered") && recovered && !http_requests);
    assert(!run(FLASH_TIMEOUT, reply, sizeof(reply)) && rendered && !strcmp(last_phase, "flash_stream_timeout") && recovered && !http_requests);
    assert(!run(FLASH_EOF, reply, sizeof(reply)) && !strcmp(last_phase, "flash_stream_incomplete") && !http_requests);
    assert(run(WS_FAIL_AFTER_AUDIO, reply, sizeof(reply)) && rendered && !strcmp(reply, submitted) &&
           http_requests == 1 && atomic_load(&tts_retried));
    assert(ws_retry_after_us > simulated_us);
    int64_t resume = ws_retry_after_us;
    reset(SUCCESS);
    ws_retry_after_us = resume;
    assert(stream_chat("test", 1, false, NULL, reply, sizeof(reply)));
    assert(http_requests == 1 && !first_submit && !atomic_load(&tts_retried) && !clears);
    reset(SUCCESS);
    ws_retry_after_us = simulated_us = resume;
    assert(stream_chat("test", 1, false, NULL, reply, sizeof(reply)));
    assert(first_submit && !http_requests);
    assert(ws_starved(84, 96000, 5000) && !ws_starved(72, 96000, 5000));
    assert(!ws_starved(84, 96000, 4900) && !ws_starved(84, 121000, 5000));
    assert(!ws_starved(84, 307200, 28000));
    puts("PASS stream I/O failure uses HTTP first for the next turn, restores WS, protects long stories and trickling startup");
    assert(run(WS_FAIL_BEFORE_AUDIO, reply, sizeof(reply)) && !rendered && http_requests == 1);
    assert(run(WS_STALL, reply, sizeof(reply)) && simulated_us >= TTS_SHORT_IDLE_US &&
           simulated_us < TTS_AUDIO_IDLE_US && !http_requests && fallbacks == 1);
    assert(tts_idle_limit(73) == TTS_AUDIO_IDLE_US);
    reset(HTTP_STALL);
    assert(speak_http("固定测试文字。", 1, true) && http_requests == 1 && fallbacks == 1 &&
           simulated_us >= TTS_SHORT_IDLE_US && simulated_us < TTS_AUDIO_IDLE_US);
    reset(HTTP_TRICKLE);
    assert(speak_http("短回答。", 1, true) && fallbacks == 1 && http_requests == 1 && !audio_end);
    assert(simulated_us == TTS_SHORT_START_US && http_reads > 6);
    assert(run(WS_TRICKLE, reply, sizeof(reply)) && fallbacks == 1 && !http_requests && !audio_end);
    assert(simulated_us >= TTS_SHORT_START_US && simulated_us < TTS_SHORT_START_US + 1000000);
    reset(HTTP_TRICKLE);
    const int64_t shared = tts_start_deadline(72);
    simulated_us += 6000000;
    assert(speak_http_before("短回答。", 1, false, shared) && fallbacks == 1 && simulated_us == shared);
    assert(!tts_start_deadline(73));
    assert(tts_read_deadline(TTS_SHORT_IDLE_US, shared, 3 * CLOUD_HOLD_SAMPLES) > shared);
    puts("PASS trickling WS and HTTP share one startup deadline, long and already playable audio are exempt");
    puts("PASS idle short WS and HTTP skip extra network attempts and rescue complete text locally");
    assert(!run(WS_PLAYER_FAILED, reply, sizeof(reply)) && !strcmp(last_phase, "tts_playback_error") && !http_requests);
    assert(!run(WS_CANCELLED, reply, sizeof(reply)) && !http_requests);

    for (size_t i = 0; i < sizeof(wave); ++i) wave[i] = (uint8_t)(i * 137u + i/3);
    pcm_resampler_t state = {0};
    size_t n = pcm_resample_24_to_16(&state, wave, sizeof(wave), expected, sizeof(expected)/sizeof(*expected));
    n += pcm_resampler_finish_16(&state, expected+n);
    assert(n > 100000);
    for (int mode = WS_IDENTICAL; mode <= WS_WRAP; ++mode) {
        assert(run(mode, reply, sizeof(reply)) && http_requests == 1 && !fallbacks && audio_end == 1);
        assert(clears == (mode != WS_IDENTICAL) && samples_seen == n);
        assert(!memcmp(actual, expected, n*sizeof(*actual)));
    }
    assert(run(WS_SHORT, reply, sizeof(reply)) && !audio_end && fallbacks == 1 && clears == 1);
    puts("PASS socket cut at 307200 B, 307088 B consumed: identical prefix resumes sample-exactly; new voice, ring wrap and incomplete retry handled");
    reset(HTTP_CUT_ONCE);
    assert(speak_http("固定测试文字。", 1, true) && http_requests == 2 && atomic_load(&tts_retried));
    reset(HTTP_CUT_TWICE);
    assert(speak_http("固定测试文字。", 1, true) && http_requests == 2 &&
           http_reads == 20097 && fallbacks == 1 && !audio_end);
    puts("PASS 20097-byte short read twice falls back locally without publishing an incomplete reply");
    puts("PASS slow advancing Flash, missing terminator after stop, stalled/aborted Flash");
    puts("PASS one HTTP replay for interrupted WS or HTTP; no replay after cancellation or I2S failure");
}
'''

with tempfile.TemporaryDirectory(prefix="rover-tts-check-") as temporary:
    cjson = repo / "managed_components/espressif__cjson/cJSON"
    binary = Path(temporary) / "check"
    subprocess.run(
        [*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-D_POSIX_C_SOURCE=200809L", "-Wall", "-Wextra", "-Werror",
         *shlex.split(os.getenv("CFLAGS", "")), "-I", repo / "main", "-I", cjson, "-x", "c", "-", cjson / "cJSON.c",
         repo / "main/tts_text.c", repo / "main/audio_wire.c", "-o", binary],
        input=source + "\n" + limits + "\n" + posts + reason + http_tts + body + checks, text=True, check=True,
    )
    subprocess.run([binary], check=True)
