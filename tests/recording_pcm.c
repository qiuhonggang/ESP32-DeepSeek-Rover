#include "audio_wire.h"
#include "intent.h"
#include <assert.h>
#include <ctype.h>
#include <math.h>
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
static atomic_uint timing_id, timing_origin_ms, playback_done, playback_failed, asr_failures;
static uint8_t *reserved_pcm;
static atomic_uint pcm_fallbacks;
static atomic_bool reserved_busy;
static atomic_int first_play_ms;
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
static uint32_t ended, rejected;
static intent_type_t executed;
void audio_end_dialog(uint32_t id) { ended = id; }
void audio_stop_result(uint32_t id, const char *result)
{
    assert(!strcmp(result, "asr_rejected"));
    rejected = id;
}
motion_status_t motion_status(void) { return (motion_status_t){.action=FORWARD,.moving=true}; }
static void finish_motion(intent_t command, utterance_t *job, const char *text, bool local)
{
    assert(local && job->stop_only && job->id == visible && *text);
    assert(command.type == INTENT_STOP || command.type == INTENT_MOTOR_LOCK);
    executed = command.type;
}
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
    assert(current(id) && requests < expected_count);
    const struct request *r = &expected[requests++];
    static const char pre[] = "--" BOUNDARY "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"speech.wav\"\r\n"
                              "Content-Type: audio/wav\r\n\r\n";
    static const char end[] = "\r\n--" BOUNDARY "--\r\n";
    uint8_t header[44];
    pcm_wav_header(header, r->samples * sizeof(int16_t), r->rate);
    const uint8_t *start = parts[0].data;
    size_t prefix = sizeof(pre) - 1 + sizeof(header), bytes = r->samples * sizeof(int16_t);
    assert(count == (r->rate == SAMPLE_RATE ? 3 : 1));
    assert(parts[0].length == (count == 1 ? prefix + bytes + sizeof(end) - 1 : prefix));
    assert(!memcmp(start, pre, sizeof(pre)-1) && !memcmp(start + sizeof(pre)-1, header, sizeof(header)));
    if (count == 3) assert(parts[1].length == bytes && parts[2].length == sizeof(end)-1);
    assert(!memcmp(count == 1 ? start + prefix : parts[1].data, r->pcm, bytes));
    assert(!memcmp(count == 1 ? start + prefix + bytes : parts[2].data, end, sizeof(end)-1));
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
static int16_t processed[MAX_SAMPLES], wanted[MAX_SAMPLES], resend[MAX_SAMPLES / 2];
static bool wake(void)
{
    ++visible;
    return cloud_uplink(&(uplink_t){.type = UP_WAKE, .id = visible});
}
static bool event(uplink_type_t type, uint32_t id)
{ return cloud_uplink(&(uplink_t){.type = type, .id = id}); }
static void feed(size_t n)
{
    for (size_t i = 0; i < n;) {
        size_t count = n - i > 257 ? 257 : n - i; // Deliberately cross page and RMS-window boundaries.
        assert(cloud_uplink(&(uplink_t){.type = UP_AUDIO, .id = visible, .bytes = count * sizeof(int16_t),
              .pcm = processed + i}));
        i += count;
    }
}
static void reset(void)
{
    assert(!live_bytes && !recording.data && !queued_valid);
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
}
static void expect_gain(int16_t *out, const int16_t *source, size_t count, size_t start)
{
    memcpy(out, source, count * sizeof(int16_t));
    bool clear;
    apply_asr_gain(out, count, asr_gain(out, count, start, 32, &clear));
}
static void test_capacity(void)
{
    fill(MAX_SAMPLES);
    assert(wake());
    feed(MAX_SAMPLES);
    assert(live_bytes == RECORDING_MAX_BYTES && allocations == 1);
    assert(!cloud_uplink(&(uplink_t){.type=UP_AUDIO, .id=visible, .bytes=2, .pcm=processed}));
    assert(event(UP_END, visible) && xQueueReceive(jobs, &queued, 0));
    utterance_t worker = queued;
    assert(wake());
    feed(MAX_SAMPLES);
    assert(peak_bytes == 2 * RECORDING_MAX_BYTES);
    assert(event(UP_ABORT, visible));
    release_job(&worker);
    reset();

    puts("PASS full 12s captures, queue ownership and cancellation");
}
static void test_window(void)
{
    enum { SAMPLES = 60000 };
    memset(processed, 0, sizeof(processed));
    for (size_t i = 24000; i < 33000; ++i) processed[i] = 3000;
    assert(wake());
    feed(SAMPLES);
    asr_window_t expected_window = pcm_asr_window(processed, SAMPLES, 32);
    assert(expected_window.clear_voice && expected_window.first && expected_window.end < SAMPLES);
    recording.noise_rms = 32;
    asr_window_t measured = capture_window(&recording, SAMPLES);
    assert(measured.first == expected_window.first && measured.end == expected_window.end);
    recording.wake_detected = true;
    recording.wake_at_ms = 1050;
    assert(capture_window(&recording, SAMPLES).first <= SAMPLE_RATE / 20);
    assert(event(UP_ABORT, visible));
    reset();
    puts("PASS ASR window preserves joined wake pre-roll");
}

static void test_parking_transcripts(void)
{
    static const struct { const char *text; intent_type_t expected; } cases[] = {
        {"停车", INTENT_STOP}, {"停下来。", INTENT_STOP}, {"急停", INTENT_MOTOR_LOCK},
        {"不要停车", INTENT_CHAT}, {"停车场在哪儿", INTENT_CHAT}, {"前进", INTENT_CHAT},
        {"一直往前走", INTENT_CHAT}, {"往左边走", INTENT_CHAT}, {"自由探索", INTENT_CHAT},
    };
    for (size_t i=0; i<sizeof(cases)/sizeof(cases[0]); ++i) {
        fill(N);
        assert(wake());
        feed(N);
        assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.stop_only=true}));
        utterance_t job;
        assert(xQueueReceive(jobs, &job, 0) && job.stop_only && !job.wake_detected);
        expect_gain(wanted, processed, N, 0);
        expect(wanted, N, SAMPLE_RATE, 200, cases[i].text);
        char text[96];
        assert(transcribe(&job, text, sizeof(text)));
        executed = INTENT_CHAT;
        ended = rejected = 0;
        finish_stop_only(&job, parse_command(text, job.wake_detected), text);
        assert(executed == cases[i].expected && ended == visible);
        assert((rejected == visible) == (executed == INTENT_CHAT));
        release_job(&job);
        reset();
    }
    puts("PASS stop-only ASR allows stop/lock and discards negation, conversation, drive, travel and roam");
}

static void test_uploads(void)
{
    char text[64];
    fill(N);
    assert(wake()); feed(N);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true}));
    utterance_t job;
    assert(xQueueReceive(jobs, &job, 0));
    expect_gain(wanted, processed, N, 0);
    size_t downsampled = pcm_decimate_by_two(wanted, N, resend);
    expect(wanted, N, SAMPLE_RATE, 0, "");
    expect(resend, downsampled, SAMPLE_RATE/2, 200, "ok");
    assert(transcribe(&job, text, sizeof(text)) && !strcmp(text, "ok"));
    release_job(&job);
    reset();

    ++visible;
    assert(cloud_uplink(&(uplink_t){.type=UP_WAKE, .id=visible}));
    feed(N);
    assert(!requests && !queued_valid);
    assert(cloud_uplink(&(uplink_t){.type=UP_END, .id=visible, .followup=true}));
    assert(xQueueReceive(jobs, &job, 0) && job.followup && !job.wake_detected);
    assert(job.bytes == N * sizeof(int16_t) && !memcmp(job.data, processed, job.bytes));
    release_job(&job);
    reset();
    puts("PASS follow-up records the full start of the question without another keyword");

    assert(wake()); feed(N);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.wake_detected=true,.wake_at_ms=440}));
    assert(xQueueReceive(jobs, &job, 0));
    size_t skip = pcm_wake_trim(2*N, 440, SAMPLE_RATE) / sizeof(int16_t);
    assert(skip > 0);
    expect_gain(wanted, processed, N, skip);
    expect(wanted, N, SAMPLE_RATE, 200, "");
    expect(wanted + skip, N - skip, SAMPLE_RATE, 200, "ok");
    assert(transcribe(&job, text, sizeof(text)));
    release_job(&job);
    reset();

    assert(wake()); feed(N);
    assert(event(UP_END, visible) && xQueueReceive(jobs, &job, 0));
    job.type = JOB_ASR_ONLY;
    denoise = true;
    expect_gain(wanted, processed, N, 0);
    for (size_t i = 0; i < N / 160 * 160; ++i) wanted[i] = -wanted[i];
    expect(wanted, N, SAMPLE_RATE, 200, "one");
    assert(transcribe(&job, text, sizeof(text)) && !strcmp(text, "one"));
    release_job(&job);
    reset();

    fill(N);
    assert(wake()); feed(N);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.tail_ms=100}));
    assert(xQueueReceive(jobs, &job, 0) && job.bytes == (N - 1600) * 2);
    expect_gain(wanted, processed, N - 1600, 0);
    expect(wanted, N - 1600, SAMPLE_RATE, 200, "trimmed");
    assert(transcribe(&job,text,sizeof(text)));
    release_job(&job);
    reset();
    puts("PASS ASR WAV upload, 8 kHz retry, joined wake, denoising and trimming");
}
static void test_asr_lowpass(void)
{
    enum { LEN = 32000 };
    for (int hz = 1000; hz <= 6000; hz += 5000) {
        for (int i = 0; i < LEN; ++i)
            processed[i] = (int16_t)(12000 * sin(6.283185307179586 * hz * i / SAMPLE_RATE));
        assert(pcm_decimate_by_two(processed,LEN,resend) == LEN / 2);
        int level = pcm_rms(resend + 16, LEN / 2 - 32);
        if (hz == 1000) assert(level > 8300 && level < 8650);
        else assert(level < 20);
    }
    for (int i = 0; i < LEN; ++i) processed[i] = INT16_MIN;
    assert(pcm_decimate_by_two(processed,LEN,resend) == LEN / 2);
    for (int i = 0; i < LEN / 2; ++i) assert(resend[i] == INT16_MIN);
    puts("PASS 8 kHz ASR filter preserves speech band, rejects 6 kHz alias and handles full scale");
}

static void test_long_followup(void)
{
    enum { LEN = SAMPLE_RATE * 6 + 1 };
    // A faint prefix and a pause before the main phrase must survive the fallback unchanged.
    for (int i = 0; i < LEN; ++i) {
        int rms = i < SAMPLE_RATE / 8 ? 85 : i < SAMPLE_RATE ? 16 : 800;
        processed[i] = i % 16 < 8 ? rms : -rms;
    }
    expect_gain(wanted, processed, LEN, 0);
    size_t half = pcm_decimate_by_two(wanted, LEN, resend);
    char text[64];
    const char *first[] = {"彩虹有几种颜色", "", "往左走", "左边", "急停", "后退", ""};
    for (unsigned i = 0; i < sizeof(first) / sizeof(*first); ++i) {
        denoise = true;  // A clear phrase should not pay for another whole-recording NS pass.
        assert(wake()); feed(LEN);
        assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true}));
        utterance_t job;
        assert(xQueueReceive(jobs,&job,0));
        expect(resend,half,SAMPLE_RATE / 2,i == 6 ? 400 : 200,first[i]);
        bool retry = i != 0 && i != 4;
        if (retry) expect(wanted,LEN,SAMPLE_RATE,i == 5 ? 503 : 200,i == 5 ? "" : "别往左走");
        assert(transcribe(&job,text,sizeof(text)) == (i != 5));
        assert(!strcmp(text, i == 5 ? "" : retry ? "别往左走" : first[i]));
        assert(asr_audio_hz == (retry ? SAMPLE_RATE : SAMPLE_RATE / 2));
        assert(allocations == 1 && peak_bytes == RECORDING_MAX_BYTES);
        release_job(&job); reset();
    }
    // The same signal still goes at full rate for driving, explicit wake and high noise.
    for (int i = 0; i < 4; ++i) {
        assert(wake()); feed(LEN);
        assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true,
                                          .wake_detected=i==0,.stop_only=i==1,.acoustic_forward=i==2}));
        utterance_t job;
        assert(xQueueReceive(jobs,&job,0));
        if (i==3) job.noise_rms = 180;
        expect(wanted,LEN,SAMPLE_RATE,200,"ok");
        assert(transcribe(&job,text,sizeof(text)));
        release_job(&job); reset();
    }
    for (int i = 0; i < MAX_SAMPLES; ++i) processed[i] = i % 16 < 8 ? 800 : -800;
    expect_gain(wanted, processed, MAX_SAMPLES, 0);
    assert(wake()); feed(MAX_SAMPLES);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true}));
    utterance_t job;
    assert(xQueueReceive(jobs,&job,0));
    expect(resend,pcm_decimate_by_two(wanted, MAX_SAMPLES, resend),SAMPLE_RATE/2,200,"彩虹");
    assert(transcribe(&job,text,sizeof(text)) && allocations==2);
    release_job(&job); reset();
    assert(wake()); feed(MAX_SAMPLES);
    assert(cloud_uplink(&(uplink_t){.type=UP_END,.id=visible,.followup=true}));
    assert(xQueueReceive(jobs,&job,0));
    fail_at=2;  // Insufficient space for an extra 8 kHz buffer on a full 12 s recording.
    expect(wanted,MAX_SAMPLES,SAMPLE_RATE,200,"ok");
    assert(transcribe(&job,text,sizeof(text)) && allocations==2);
    release_job(&job); reset();
    puts("PASS long clear follow-up halves upload; confirm directions, keep stops, restore 16 kHz on failure");
}
static void test_failures(void)
{
    fail_at = 1;
    assert(!wake() && errors == 1);
    fill(N);
    reset();
    assert(wake()); feed(N); assert(event(UP_END,visible));
    assert(wake() && live_bytes == RECORDING_MAX_BYTES && !queued_valid);
    feed(N); refuse_queue = true; assert(!event(UP_END,visible) && !live_bytes); reset();
    assert(wake()); feed(N); online=false; assert(!event(UP_END,visible) && !live_bytes); reset();
    assert(wake()); feed(100); assert(!event(UP_END,visible)); reset();
    assert(wake()); feed(N); assert(event(UP_LOCAL_REWAKE,visible)); reset();
    puts("PASS failures release all recordings");
}
static void test_reserved(void)
{
    fail_at = 1;
    cloud_prepare_capture();
    assert(!reserved_pcm && wake());
    assert(event(UP_ABORT, visible) && !live_bytes);
    reset();

    cloud_prepare_capture();
    assert(reserved_pcm && allocations == 1);
    atomic_store(&pcm_fallbacks, 0);
    for (int i = 0; i < 200; ++i) {
        assert(wake() && recording.data == reserved_pcm);
        feed(N);
        assert(event(i % 2 ? UP_LOCAL_REWAKE : UP_ABORT, visible));
        assert(!atomic_load(&reserved_busy));
    }
    assert(allocations == 1 && !atomic_load(&pcm_fallbacks));
    utterance_t worker;
    assert(wake()); feed(N);
    assert(event(UP_END, visible) && xQueueReceive(jobs, &worker, 0));
    assert(worker.data == reserved_pcm);
    fail_at = 2;
    assert(!wake() && errors == 1 && atomic_load(&reserved_busy));
    assert(wake() && recording.data != worker.data);
    memset(recording.data, 0, RECORDING_MAX_BYTES);
    assert(!memcmp(worker.data, processed, N * sizeof(int16_t)));
    release_job(&worker);
    assert(!atomic_load(&reserved_busy));
    assert(event(UP_ABORT, visible) && live_bytes == RECORDING_MAX_BYTES);
    assert(wake() && recording.data == reserved_pcm);
    feed(N); refuse_queue = true;
    assert(!event(UP_END, visible) && !atomic_load(&reserved_busy));
    assert(atomic_load(&pcm_fallbacks) == 2);
    free(reserved_pcm);
    reserved_pcm = NULL;
    reset();
    puts("PASS 200 wake/abort cycles without allocations, overlapping ASR, OOM and queue rejection");
}
int main(void)
{
    atomic_store(&timing_id, 23);
    atomic_store(&timing_origin_ms, 6000);
    assert(cloud_uplink(&(uplink_t){.type=UP_PLAY_BEGIN, .id=22, .at_ms=6100}));
    assert(!atomic_load(&first_play_ms));
    assert(cloud_uplink(&(uplink_t){.type=UP_PLAY_BEGIN, .id=23, .at_ms=7200}));
    assert(cloud_uplink(&(uplink_t){.type=UP_PLAY_BEGIN, .id=23, .at_ms=15800}));
    assert(atomic_load(&first_play_ms) == 1200);
    puts("PASS a playback retry preserves the first I2S submission time");
    test_capacity();
    test_window();
    test_uploads();
    test_parking_transcripts();
    test_asr_lowpass();
    test_long_followup();
    test_failures();
    test_reserved();
    assert(!live_bytes);
}
