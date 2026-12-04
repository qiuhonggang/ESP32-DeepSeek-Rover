"""Exercise the firmware reply pipeline with controlled Flash and TTS streams."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

repo = Path(__file__).resolve().parents[1]
cloud = (repo / "main/cloud.c").read_text()
limits = "\n".join(line for line in cloud.splitlines() if line.startswith((
    "#define FLASH_TEXT_IDLE_US ", "#define TTS_AUDIO_IDLE_US ", "#define TTS_MAX_BYTES ",
)))
reason = cloud[cloud.index("static const char *flash_finish_failure("):cloud.index("static bool chat(")]
http_tts = cloud[cloud.index("static bool begin_tts_retry("):cloud.index("static local_tts_t *begin_local_tts(")]
body = cloud[cloud.index("static bool flush_stream_text("):cloud.index("static const char *motion_feedback_reply(")]
source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "tts_text.h"

#define MALLOC_CAP_SPIRAM 0
#define heap_caps_malloc(size, caps) malloc(size)
#define ESP_LOGW(tag, ...) warning(__VA_ARGS__)
#define pdMS_TO_TICKS(value) (value)
#define pdTRUE 1
#define portMAX_DELAY 0
#define FLASH_URL "flash"
#define TTS_URL "tts"
#define FLASH_STREAM_READ_MS 50
#define ESP_ERR_HTTP_EAGAIN 37
#define PCM_TTS_TAIL_SAMPLES 8
#define PCM_TTS_INPUT_RATE 24000
typedef int BaseType_t;
typedef int SemaphoreHandle_t;
typedef struct { bool has_partial; } pcm_resampler_t;
typedef struct { int unused; } hardware_context_t;
typedef struct { const char *data; size_t length; } part_t;
typedef struct { void *client; int http_status; } post_t;
typedef struct {
    atomic_bool failed, connected, finished, input_finished;
    atomic_uint pcm_bytes;
    SemaphoreHandle_t pcm_lock;
    bool pcm_closed;
    int pcm;
} tts_stream_t;
enum { TTS_DEEPSEEK_WS, TTS_DEEPSEEK_HTTP };
static struct { bool tts_local; const char *voice; } robot_config = { .voice = "stella" };
static atomic_int flash_first_ms, flash_complete_ms, tts_first_ms, tts_path;
static atomic_bool tts_retried;
static atomic_uint playback_done, playback_failed;
static int retired_tts;

enum scenario {
    SUCCESS, FLASH_SLOW, FLASH_LENGTH, FLASH_FILTER, FLASH_TIMEOUT, FLASH_EOF,
    WS_FAIL_AFTER_AUDIO, WS_FAIL_BEFORE_AUDIO, WS_STALL, WS_PLAYER_FAILED, WS_CANCELLED,
    HTTP_CUT_ONCE, HTTP_CUT_TWICE,
};
static enum scenario scenario;
static tts_stream_t socket_state;
static int64_t simulated_us;
static unsigned read_count, http_requests, http_reads, recovered, audio_end;
static bool rendered, cancelled, http_is_complete;
static char http_handle;
static const char *last_phase;
static char submitted[256];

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
static post_t open_post(const char *url, const char *type, part_t *part, size_t count, uint32_t id)
{
    (void)type;
    assert(count == 1 && part->length && current(id));
    if (!strcmp(url, TTS_URL)) {
        ++http_requests;
        http_reads = 0;
        http_is_complete = false;
        return (post_t){.client = &http_handle, .http_status = 200};
    }
    return (post_t){.client = &socket_state, .http_status = 200};
}
static void esp_http_client_set_timeout_ms(void *client, int timeout) { (void)client; (void)timeout; }
static void esp_http_client_cleanup(void *client) { (void)client; }
static int esp_http_client_read(void *client, char *buffer, size_t capacity)
{
    if (client == &http_handle) {
        if (!http_reads++) {
            assert(capacity >= 12);
            memset(buffer, 0, 12);
            return 12;
        }
        if ((scenario == HTTP_CUT_ONCE && http_requests == 1) || scenario == HTTP_CUT_TWICE) return -1;
        http_is_complete = true;
        return 0;
    }
    simulated_us += scenario == FLASH_SLOW ? 6000000 : scenario == FLASH_TIMEOUT ? 1000000 : 50000;
    unsigned step = read_count++;
    const char *packet;
    if (step == 0) packet = "data: {\"choices\":[{\"delta\":{\"content\":\"第一句。接下来我想\"}}]}\n";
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
{ assert(client == &http_handle); return http_is_complete; }
static void status(const char *phase, int code, const char *text, const char *answer)
{ (void)code; (void)text; (void)answer; last_phase = phase; }
static bool tts_stream_send(tts_stream_t *stream, const char *text)
{
    (void)stream;
    if (text) {
        assert(strlen(submitted) + strlen(text) < sizeof(submitted));
        strcat(submitted, text);
    }
    return true;
}
static bool tts_stream_pump(tts_stream_t *stream, uint32_t id, bool *started, size_t *consumed, pcm_resampler_t *resampler)
{
    (void)id; (void)resampler;
    if (submitted[0] && scenario != WS_FAIL_BEFORE_AUDIO) {
        rendered = *started = true;
        *consumed = 6;
        atomic_store(&stream->pcm_bytes, 6);
    }
    if (atomic_load(&stream->input_finished)) {
        if (scenario == WS_CANCELLED) {
            cancelled = true;
            return false;
        }
        if (scenario == WS_PLAYER_FAILED) {
            atomic_store(&playback_failed, id);
            return false;
        }
        if (scenario == WS_FAIL_AFTER_AUDIO || scenario == WS_FAIL_BEFORE_AUDIO) return false;
        if (scenario != WS_STALL) atomic_store(&stream->finished, true);
    }
    return true;
}
static bool enqueue_pcm(uint32_t id, const int16_t *buffer, size_t count)
{ (void)id; (void)buffer; (void)count; return true; }
static size_t pcm_resample_24_to_16(pcm_resampler_t *state, const uint8_t *pcm, size_t bytes,
                                     int16_t *out, size_t capacity)
{ (void)state; (void)pcm; assert(bytes == 12 && capacity >= 4); memset(out, 0, 8); return 4; }
static size_t pcm_resampler_finish_16(pcm_resampler_t *state, int16_t *tail) { (void)state; (void)tail; return 0; }
static void audio_end_play(uint32_t id) { assert(id == 1); ++audio_end; }
static bool finish_playback(uint32_t id) { return id == 1; }
static bool audio_prepare_playback_retry(uint32_t id) { return current(id); }
static bool audio_begin_cloud_play(uint32_t id, bool websocket) { (void)websocket; return current(id); }
static void audio_recover_playback(uint32_t id) { assert(id == 1); ++recovered; }
static void xSemaphoreTake(SemaphoreHandle_t mutex, int timeout) { (void)mutex; (void)timeout; }
static void xSemaphoreGive(SemaphoreHandle_t mutex) { (void)mutex; }
static void tts_pcm_clear(int *pcm) { (void)pcm; }
static int xQueueSend(int queue, void *value, int delay) { (void)queue; (void)value; (void)delay; return pdTRUE; }
'''
checks = r'''
static void reset(enum scenario test)
{
    scenario = test;
    rendered = cancelled = false;
    simulated_us = read_count = audio_end = http_requests = recovered = 0;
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
    char reply[256];
    assert(run(SUCCESS, reply, sizeof(reply)) && !strcmp(reply, submitted) && audio_end && !recovered);
    assert(run(FLASH_SLOW, reply, sizeof(reply)) && simulated_us >= 18000000 && !strcmp(reply, submitted));
    assert(!run(FLASH_LENGTH, reply, sizeof(reply)) && rendered && !strcmp(last_phase, "reply_incomplete") && recovered && !http_requests);
    assert(!run(FLASH_FILTER, reply, sizeof(reply)) && rendered && !strcmp(last_phase, "reply_filtered") && recovered && !http_requests);
    assert(!run(FLASH_TIMEOUT, reply, sizeof(reply)) && rendered && !strcmp(last_phase, "flash_stream_timeout") && recovered && !http_requests);
    assert(!run(FLASH_EOF, reply, sizeof(reply)) && !strcmp(last_phase, "flash_stream_incomplete") && !http_requests);
    assert(run(WS_FAIL_AFTER_AUDIO, reply, sizeof(reply)) && rendered && !strcmp(reply, submitted) &&
           http_requests == 1 && atomic_load(&tts_retried));
    assert(run(WS_FAIL_BEFORE_AUDIO, reply, sizeof(reply)) && !rendered && http_requests == 1);
    assert(run(WS_STALL, reply, sizeof(reply)) && simulated_us >= TTS_AUDIO_IDLE_US && http_requests == 1);
    assert(!run(WS_PLAYER_FAILED, reply, sizeof(reply)) && !strcmp(last_phase, "tts_playback_error") && !http_requests);
    assert(!run(WS_CANCELLED, reply, sizeof(reply)) && !http_requests);

    reset(HTTP_CUT_ONCE);
    assert(speak_http("固定测试文字。", 1, true) && http_requests == 2 && atomic_load(&tts_retried));
    reset(HTTP_CUT_TWICE);
    assert(!speak_http("固定测试文字。", 1, true) && http_requests == 2 &&
           !strcmp(last_phase, "tts_stream_incomplete") && recovered);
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
         repo / "main/tts_text.c", "-o", binary],
        input=source + "\n" + limits + "\n" + reason + http_tts + body + checks, text=True, check=True,
    )
    subprocess.run([binary], check=True)
