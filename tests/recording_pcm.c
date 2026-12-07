#include "audio_wire.h"
#include "recording_pcm.h"
#include "intent.h"
#include <assert.h>
#include <ctype.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Record live and peak payload bytes; allocation failure can be injected at any call.
static size_t live_bytes, peak_bytes, allocations, fail_at;
void *test_malloc(size_t size)
{
    if (++allocations == fail_at) return NULL;
    size_t *block = malloc(sizeof(*block) + size);
    assert(block);
    *block = size;
    live_bytes += size;
    if (live_bytes > peak_bytes) peak_bytes = live_bytes;
    return block + 1;
}
void *test_calloc(size_t count, size_t size)
{
    void *block = test_malloc(count * size);
    if (block) memset(block, 0, count * size);
    return block;
}
void test_free(void *block)
{
    if (!block) return;
    size_t *base = (size_t *)block - 1;
    assert(live_bytes >= *base);
    live_bytes -= *base;
    free(base);
}
#include "esp_heap_caps.h"
typedef void *esp_http_client_handle_t;
#include "cloud_types.inc"
static utterance_t recording, queued;
static bool queued_valid, online = true, has_hardware;
static bool refuse_queue;
static unsigned visible, errors;
static atomic_bool initialized = true, text_debug_busy;
static atomic_uint timing_id, timing_origin_ms, first_play_ms, playback_done, playback_failed, asr_failures;
static atomic_int asr_audio_hz, asr_audio_bytes, asr_preprocess_ms;
enum { jobs, jobs_lock, status_lock, pdTRUE = 1, portMAX_DELAY = -1 };
static bool locks[3];
static void xSemaphoreTake(int lock, int wait) { (void)wait; assert(!locks[lock]); locks[lock] = true; }
static void xSemaphoreGive(int lock) { assert(locks[lock]); locks[lock] = false; }
static bool xQueuePeek(int q, utterance_t *out, int wait)
{
    (void)wait; assert(q == jobs);
    if (queued_valid) *out = queued;
    return queued_valid;
}
static bool xQueueReceive(int q, utterance_t *out, int wait)
{
    if (!xQueuePeek(q, out, wait)) return false;
    queued_valid = false;
    return true;
}
static bool xQueueSend(int q, utterance_t *in, int wait)
{
    (void)wait; assert(q == jobs);
    if (refuse_queue || queued_valid) return false;
    queued = *in;
    return queued_valid = true;
}
static void status(const char *phase, int http, const char *s, const char *a)
{ (void)phase; (void)http; (void)s; (void)a; }
static void memory_error(const char *s) { assert(!strcmp(s, "recording")); ++errors; }
bool network_ready(void) { return online; }
bool audio_turn_is_current(uint32_t id) { return visible == id; }
void audio_end_dialog(uint32_t id) { (void)id; }
audio_status_t audio_status(bool stacks) { (void)stacks; return (audio_status_t){.noise_rms=32}; }
const wake_option_t *audio_selected_wake(void) { return &wake_options[0]; }
static int64_t esp_timer_get_time(void) { return 0; }
static int elapsed_ms(unsigned start) { (void)start; return 0; }
static bool current(uint32_t id) { return online && visible == id; }
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define vTaskDelay(ms) ((void)(ms))
#define pdMS_TO_TICKS(ms) (ms)
#define ASR_URL "asr"
#define BOUNDARY "test"
typedef int *ns_handle_t;
static int denoise_state;
static bool denoise;
static ns_handle_t ns_pro_create(int block, int mode, int rate)
{ (void)block; (void)mode; (void)rate; return denoise ? &denoise_state : NULL; }
static void ns_destroy(ns_handle_t ns) { assert(ns == &denoise_state); }
static void ns_process(ns_handle_t ns, int16_t *in, int16_t *out)
{
    assert(ns == &denoise_state);
    for (int i = 0; i < 160; ++i) out[i] = -in[i];
}

// Features below reach the normal multipart sender, which checks each uploaded WAV.
typedef char cJSON;
static unsigned requests, expected_count;
static struct request {
    const int16_t *pcm;
    size_t samples;
    unsigned rate;
    int http;
    const char *answer;
} expected[4];
static post_t open_post(const char *url, const char *mime, const part_t *parts, size_t count, uint32_t id)
{
    (void)url; (void)mime;
    assert(current(id) && requests < expected_count && count == 4);
    const struct request *r = &expected[requests++];
    uint8_t header[44];
    pcm_wav_header(header, r->samples * sizeof(int16_t), r->rate);
    assert(parts[1].length == sizeof(header) && !memcmp(header, parts[1].data, sizeof(header)));
    assert(parts[2].length == r->samples * sizeof(int16_t));
    assert(!memcmp(parts[2].data, r->pcm, parts[2].length));
    return (post_t){.client = r->http == 200 ? (void *)1 : NULL,
                    .http_status = r->http, .upload_failed = r->http == 0};
}
static cJSON *read_json(post_t post, uint32_t id, bool keep)
{
    (void)post; (void)id; (void)keep;
    return (cJSON *)expected[requests-1].answer;
}
#define cJSON_GetStringValue(body) (body)
#define cJSON_GetObjectItemCaseSensitive(body, key) (body)
#define cJSON_Delete(body) ((void)(body))
#include "cloud_capture.inc"

enum { MAX_SAMPLES = RECORDING_MAX_BYTES / sizeof(int16_t), N = 18000 };
static int16_t processed[MAX_SAMPLES], original[MAX_SAMPLES], wanted[MAX_SAMPLES], alternate[MAX_SAMPLES], resend[MAX_SAMPLES / 2];
static bool wake(bool dual)
{
    ++visible;
    return cloud_uplink(&(uplink_t){.type = UP_WAKE, .id = visible, .keep_unseparated = dual});
}
static bool event(uplink_type_t type, uint32_t id)
{ return cloud_uplink(&(uplink_t){.type = type, .id = id}); }
static void feed(size_t n, bool separate)
{
    for (size_t i = 0; i < n;) {
        size_t count = n - i > 257 ? 257 : n - i; // Deliberately cross page and RMS-window boundaries.
        assert(cloud_uplink(&(uplink_t){.type = UP_AUDIO, .id = visible, .bytes = count * sizeof(int16_t),
              .pcm = processed + i, .unseparated_pcm = separate ? original + i : processed + i}));
        i += count;
    }
}
static void reset(void)
{
    assert(!live_bytes && !recording.data && !recording.raw.pages && !queued_valid);
    assert(requests == expected_count);
    online = true;
    refuse_queue = denoise = false;
    allocations = peak_bytes = fail_at = errors = requests = expected_count = 0;
}
static void expect(const int16_t *pcm, size_t n, unsigned rate, int http, const char *answer)
{
    assert(expected_count < 4);
    expected[expected_count++] = (struct request){pcm, n, rate, http, answer};
}
static void fill(size_t n)
{
    for (size_t i = 0; i < n; ++i) processed[i] = (int)(i % 127) - 63;
    memcpy(original, processed, n * sizeof(int16_t));
}
static void diverge(size_t n)
{
    for (size_t i = 2107; i < n; ++i) {
        if ((i / 701) % 3) original[i] = 87 - (int)(i % 161);
    }
}
static void expect_gain(int16_t *out, const int16_t *source, size_t count, size_t start)
{
    memcpy(out, source, count * sizeof(int16_t));
    normalize_asr_pcm(out, count, start);
}
static void test_capacity(void)
{
    fill(MAX_SAMPLES);
    assert(wake(true));
    feed(MAX_SAMPLES, true);
    assert(live_bytes == RECORDING_MAX_BYTES && allocations == 1 && !recording.raw.pages);
    assert(!cloud_uplink(&(uplink_t){.type=UP_AUDIO, .id=visible, .bytes=2, .pcm=processed}));
    assert(event(UP_END, visible) && xQueueReceive(jobs, &queued, 0));
    utterance_t worker = queued;
    assert(wake(true));
    feed(MAX_SAMPLES, false);
    assert(peak_bytes == 2 * RECORDING_MAX_BYTES);
    assert(event(UP_ABORT, visible));
    release_job(&worker);
    reset();

    fill(MAX_SAMPLES);
    original[MAX_SAMPLES - 37] ^= 255;
    assert(wake(true));
    feed(MAX_SAMPLES, true);
    assert(live_bytes - RECORDING_MAX_BYTES < 4096 && allocations == 3);
    printf("PASS single late divergent page: %zu B at 12 seconds (host pointer size %zu)\n",
           live_bytes, sizeof(void *));
    assert(event(UP_ABORT, visible));
    reset();

    fill(MAX_SAMPLES);
    for (size_t i = 0; i < MAX_SAMPLES; ++i) original[i] ^= 255;
    assert(wake(true));
    feed(MAX_SAMPLES, true);
    size_t two_tracks = live_bytes;
    assert(two_tracks > 2 * RECORDING_MAX_BYTES && two_tracks - 2 * RECORDING_MAX_BYTES < 2048);
    recording_raw_swap(&recording.raw, recording.data, RECORDING_MAX_BYTES);
    assert(!memcmp(recording.data, original, RECORDING_MAX_BYTES));
    recording_raw_restore(&recording.raw, recording.data, RECORDING_MAX_BYTES);
    assert(!memcmp(recording.data, processed, RECORDING_MAX_BYTES));
    assert(live_bytes == RECORDING_MAX_BYTES && peak_bytes == two_tracks);
    assert(event(UP_ABORT, visible));
    reset();
    puts("PASS 12s equal single and overlapping turns, dense raw exact restore with two tracks plus page index");
}

static void test_window(void)
{
    enum { SAMPLES = 60000 };
    memset(processed, 0, sizeof(processed));
    memset(original, 0, sizeof(original));
    for (size_t i = 24000; i < 33000; ++i) processed[i] = original[i] = 3000;
    for (size_t i = 14400; i < 15000; ++i) original[i] = 200;
    assert(wake(true));
    feed(SAMPLES, true);
    asr_window_t expected_window = pcm_asr_window(processed, original, SAMPLES, 32);
    assert(expected_window.clear_voice && expected_window.first && expected_window.end < SAMPLES);
    asr_window_t sparse = recording_window(&recording.raw, recording.data, SAMPLES, 32);
    assert(sparse.first == expected_window.first && sparse.end == expected_window.end && sparse.clear_voice);
    recording_raw_swap(&recording.raw, recording.data, 2 * SAMPLES);
    expected_window = pcm_asr_window(original, processed, SAMPLES - 23, 32);
    sparse = recording_window(&recording.raw, recording.data, SAMPLES - 23, 32);
    assert(sparse.first == expected_window.first && sparse.end == expected_window.end && sparse.clear_voice);
    assert(event(UP_ABORT, visible));
    reset();
    puts("PASS primary and alternate temporal windows equal to the contiguous two-channel algorithm");
}

static void test_uploads(void)
{
    char text[64];
    fill(N);
    diverge(N);
    assert(wake(true)); feed(N, true);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true}));
    utterance_t job;
    assert(xQueueReceive(jobs, &job, 0));
    expect_gain(wanted, original, N, 0);
    size_t downsampled = pcm_decimate_by_two(wanted, N, resend);
    expect_gain(alternate, processed, N, 0);
    expect(wanted, N, SAMPLE_RATE, 0, "");
    expect(resend, downsampled, SAMPLE_RATE/2, 200, "");
    expect(alternate, N, SAMPLE_RATE, 200, "ok");
    assert(transcribe(&job, text, sizeof(text)) && !strcmp(text, "ok"));
    assert(!job.raw.pages);
    release_job(&job);
    reset();

    for (int explicit_wake = 0; explicit_wake <= 1; ++explicit_wake) {
        ++visible;
        assert(cloud_uplink(&(uplink_t){.type=UP_WAKE, .id=visible, .hands_free=true}));
        feed(N, false);
        assert(!requests && !queued_valid);
        assert(cloud_uplink(&(uplink_t){.type=UP_END, .id=visible, .wake_detected=explicit_wake}));
        assert(xQueueReceive(jobs, &job, 0) && job.hands_free == !explicit_wake);
        assert(job.bytes == N * sizeof(int16_t) && !memcmp(job.data, processed, job.bytes));
        release_job(&job);
        reset();
    }
    puts("PASS hands-free recording queues the full captured prefix and lifts restrictions only after WakeNet");

    for (int confirmed = 0; confirmed <= 1; ++confirmed) {
        ++visible;
        assert(cloud_uplink(&(uplink_t){.type=UP_WAKE, .id=visible, .named_capture=true}));
        feed(N, false);
        assert(!requests && !queued_valid);
        assert(cloud_uplink(&(uplink_t){.type=UP_END, .id=visible, .name_confirmed=confirmed}) == !!confirmed);
        if (confirmed) {
            assert(xQueueReceive(jobs, &job, 0) && job.named_capture && job.hands_free);
            assert(job.bytes == N * sizeof(int16_t) && !memcmp(job.data, processed, job.bytes));
            release_job(&job);
        } else {
            assert(!queued_valid && !live_bytes);
        }
        reset();
    }
    puts("PASS tentative named audio only queues after address confirmation and keeps cloud movement restricted");

    assert(wake(true)); feed(N, true);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.wake_detected=true,.wake_at_ms=440}));
    assert(xQueueReceive(jobs, &job, 0));
    size_t skip = pcm_wake_trim(2*N, 440, SAMPLE_RATE) / sizeof(int16_t);
    assert(skip > 0);
    expect_gain(wanted, processed, N, skip);
    expect_gain(alternate, original, N, skip);
    expect(wanted, N, SAMPLE_RATE, 200, "");
    expect(alternate + skip, N - skip, SAMPLE_RATE, 200, "ok");
    assert(transcribe(&job, text, sizeof(text)));
    release_job(&job);
    reset();

    assert(wake(true)); feed(N, true);
    assert(event(UP_END, visible) && xQueueReceive(jobs, &job, 0));
    job.type = JOB_ASR_ONLY; job.compare_asr = true;
    denoise = true;
    expect_gain(wanted, processed, N, 0);
    for (size_t i = 0; i < N / 160 * 160; ++i) wanted[i] = -wanted[i];
    expect_gain(alternate, original, N, 0);
    expect(wanted, N, SAMPLE_RATE, 200, "one");
    expect(alternate, N, SAMPLE_RATE, 200, "two");
    assert(transcribe(&job, text, sizeof(text)) && !strcmp(text, "one"));
    assert(compare_original(&job, text, sizeof(text)) == 200 && !strcmp(text, "two"));
    release_job(&job);
    reset();

    assert(wake(true)); feed(N, false);
    assert(event(UP_END, visible) && xQueueReceive(jobs, &job, 0));
    job.compare_asr = true;
    expect_gain(wanted, processed, N, 0);
    expect(wanted, N, SAMPLE_RATE, 200, "same");
    assert(transcribe(&job,text,sizeof(text)) && compare_original(&job,text,sizeof(text)) == 0);
    release_job(&job);
    reset();
    fill(N);
    original[N - 1598] ^= 255; // Same page as the last retained sample, but after the cut.
    assert(wake(true)); feed(N, true);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.tail_ms=100}));
    assert(xQueueReceive(jobs, &job, 0) && job.bytes == (N - 1600) * 2 && !job.raw.pages);
    job.compare_asr = true;
    expect_gain(wanted, processed, N - 1600, 0);
    expect(wanted, N - 1600, SAMPLE_RATE, 200, "trimmed");
    assert(transcribe(&job,text,sizeof(text)) && compare_original(&job,text,sizeof(text)) == 0);
    release_job(&job);
    reset();
    puts("PASS actual ASR WAVs: raw first, 8k upload retry, alternate; joined-wake trim; debug A/B and denoising; identical skips duplicate");
}
static void test_failures(void)
{
    fail_at = 1;
    assert(!wake(true) && errors == 1);
    reset();
    fill(N); diverge(N);
    for (size_t failed = 2; failed < 5; ++failed) {
        assert(wake(true)); fail_at = failed; feed(N, true);
        assert(!recording.raw.enabled && !recording.raw.pages && live_bytes == RECORDING_MAX_BYTES);
        assert(!memcmp(recording.data, processed, 2 * N));
        assert(event(UP_ABORT, visible)); reset();
    }
    assert(wake(true)); feed(N, true);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true}));
    utterance_t job;
    assert(xQueueReceive(jobs,&job,0));
    fail_at = allocations + 2; // Fail after protecting one shared page in raw-first order.
    expect_gain(wanted, processed, N, 0);
    expect(wanted, N, SAMPLE_RATE, 200, "fallback");
    char text[64];
    assert(transcribe(&job,text,sizeof(text)) && !strcmp(text,"fallback") && !job.raw.pages);
    release_job(&job); reset();
    assert(wake(true)); feed(N,true); assert(event(UP_END,visible));
    assert(wake(true) && live_bytes == RECORDING_MAX_BYTES && !queued_valid);
    feed(N,true); refuse_queue = true; assert(!event(UP_END,visible) && !live_bytes); reset();
    assert(wake(true)); feed(N,true); online=false; assert(!event(UP_END,visible) && !live_bytes); reset();
    assert(wake(true)); feed(100,true); assert(!event(UP_END,visible)); reset();
    assert(wake(true)); feed(N,true); assert(event(UP_LOCAL_REWAKE,visible)); reset();
    puts("PASS allocation failures at primary, index, raw page, worker copy-on-write; stale/short/lost network/abort/rewake/queue failure release");
}
int main(void)
{
    test_capacity();
    test_window();
    test_uploads();
    test_failures();
    uint8_t primary[] = {0, 0}, alternate[] = {1, 2};
    recording_raw_t raw = {.enabled = true};
    recording_raw_append(&raw, primary, 0, alternate, sizeof(alternate));
    assert(raw.pages && !recording_raw_protect(&raw, primary, sizeof(primary), 0, 3));
    recording_raw_append(&raw, primary, SIZE_MAX, alternate, sizeof(alternate));
    assert(!raw.enabled && !raw.pages && !live_bytes);
    puts("PASS recording buffer bounds and oversized write cleanup");
}
