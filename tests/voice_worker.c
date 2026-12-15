#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "voice_commands.h"

typedef int model_iface_data_t;
typedef int esp_mn_state_t;
enum { ESP_OK, ESP_MN_STATE_DETECTING, ESP_MN_STATE_DETECTED };
typedef struct { int num, command_id[3]; float prob[3]; char string[64], raw_string[64]; } esp_mn_results_t;
typedef struct {
    model_iface_data_t *(*create)(const char *, int);
    int (*get_samp_chunksize)(model_iface_data_t *), (*get_samp_rate)(model_iface_data_t *);
    void (*clean)(model_iface_data_t *), (*destroy)(model_iface_data_t *);
    esp_mn_state_t (*detect)(model_iface_data_t *, int16_t *);
    esp_mn_results_t *(*get_results)(model_iface_data_t *);
} esp_mn_iface_t;

#define ESP_MN_PREFIX "mn"
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGD(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
enum { pdPASS = 1, pdTRUE = 1, portMAX_DELAY = 999, MALLOC_CAP_SPIRAM = 1, MALLOC_CAP_8BIT = 2 };
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define taskENTER_CRITICAL(m) assert(!(*(m))++)
#define taskEXIT_CRITICAL(m) assert((*(m))-- == 1)
typedef struct { size_t size; unsigned capacity, read, count; unsigned char *slots; } *QueueHandle_t;
typedef void *TaskHandle_t;
static unsigned cleans, decoded[512], detections, owner;
static bool cancel_during_detect, fail_task;
static int fake_model;
static esp_mn_results_t recognized;

static QueueHandle_t xQueueCreateWithCaps(unsigned n, size_t size, int caps)
{
    assert(caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    QueueHandle_t q = calloc(1, sizeof(*q));
    q->size = size;
    q->capacity = n;
    q->slots = calloc(n, size);
    return q;
}
static int xQueueSend(QueueHandle_t q, const void *p, unsigned wait)
{
    assert(!wait && !owner);
    if (q->count == q->capacity) return 0;
    memcpy(q->slots + ((q->read + q->count++) % q->capacity) * q->size, p, q->size);
    return 1;
}
static int xQueueReceive(QueueHandle_t q, void *p, unsigned wait)
{
    assert(wait == portMAX_DELAY && q->count);
    memcpy(p, q->slots + q->read * q->size, q->size);
    q->read = (q->read + 1) % q->capacity;
    --q->count;
    return 1;
}
static unsigned uxQueueMessagesWaiting(QueueHandle_t q) { return q->count; }
static void xQueueReset(QueueHandle_t q) { q->read = q->count = 0; }
static void vQueueDeleteWithCaps(QueueHandle_t q) { free(q->slots); free(q); }
static int xTaskCreatePinnedToCoreWithCaps(void (*task)(void *), const char *name, unsigned stack,
                                           void *arg, int priority, TaskHandle_t *handle, int core, int caps)
{
    assert(task && name && stack >= 8192 && !arg && priority == 5 && core == 0 && caps);
    if (fail_task) return 0;
    *handle = &fake_model;
    return pdPASS;
}
static void vTaskDelay(unsigned ticks) { assert(ticks == 1); }
static void vTaskDeleteWithCaps(TaskHandle_t task) { assert(task == &fake_model); }
static model_iface_data_t *create(const char *name, int timeout)
{ assert(name && timeout == 3600); return &fake_model; }
static int chunk_size(model_iface_data_t *m) { assert(m); return 256; }
static int sample_rate(model_iface_data_t *m) { assert(m); return SAMPLE_RATE; }
static void clean(model_iface_data_t *m) { assert(m && owner); ++cleans; }
static void destroy(model_iface_data_t *m) { assert(m); }
static const char *stop_raw;
static float stop_confidence, competitor;
static esp_mn_state_t detect(model_iface_data_t *m, int16_t *pcm)
{
    assert(m && owner && detections < sizeof(decoded) / sizeof(*decoded));
    decoded[detections++] = (unsigned)pcm[0];
    if (cancel_during_detect) {
        cancel_during_detect = false;
        voice_commands_reset(); // simulate capture preempting one in-flight inference
    }
    static const struct { voice_command_t command; const char *phrase; } script[] = {
        {VOICE_CMD_STOP, "ting che"}, {VOICE_CMD_FORWARD, "qian jin"},
        {VOICE_CMD_TRAVEL_LEFT, "wang zuo bian zou"}, {VOICE_CMD_NON_MOTION, "bie guo lai"},
        {VOICE_CMD_NON_MOTION, "ni bie guo lai"}, {VOICE_CMD_NON_MOTION, "ni bu yao guo lai"},
        {VOICE_CMD_TRAVEL_LEFT, "wang zuo bian zou"}, {VOICE_CMD_NON_MOTION, "bu yao guo lai"},
        {VOICE_CMD_TRAVEL_LEFT, "wang zuo bian zou"}, {VOICE_CMD_NON_MOTION, "bie wang zuo bian zou"},
        {VOICE_CMD_FORWARD, "qian jin"}, {VOICE_CMD_LEFT, "zuo zhuan yi dian"},
        {VOICE_CMD_FORWARD, "wang qian zou yi dian"}, {VOICE_CMD_BACK, "hou tui yi dian"},
        {VOICE_CMD_RIGHT, "you zhuan yi dian"},
        {VOICE_CMD_FORWARD, "qian jin"}, {VOICE_CMD_NON_MOTION, "qian jing"},
        {VOICE_CMD_FORWARD, "qian jin"}, {VOICE_CMD_NON_MOTION, "bie qian jin"},
        {VOICE_CMD_LEFT, "zuo zhuan"}, {VOICE_CMD_RIGHT, "you zhuan"},
        {VOICE_CMD_BACK, "hou tui"}, {VOICE_CMD_FORWARD, "wang qian zou"},
        {VOICE_CMD_NON_MOTION, "bie hou tui"}, {VOICE_CMD_NON_MOTION, "bie zuo zhuan"},
        {VOICE_CMD_NON_MOTION, "bie you zhuan"}, {VOICE_CMD_LEFT, "zuo zhuan"},
        {VOICE_CMD_EMERGENCY, "ji ting"}, {VOICE_CMD_SUSTAIN, "yi zhi wang qian zou"},
        {VOICE_CMD_TRAVEL_RIGHT, "wang you bian zou"}, {VOICE_CMD_FORWARD, "qian jin"},
        {VOICE_CMD_STOP, "kuai ting xia lai"}, {VOICE_CMD_STOP, "ting ting ting"},
        {VOICE_CMD_STOP, "ting che ting che"}, {VOICE_CMD_STOP, "bie zou la"},
        {VOICE_CMD_NON_MOTION, "qian jin ma"}, {VOICE_CMD_NON_MOTION, "wang qian zou ma"},
        {VOICE_CMD_NON_MOTION, "hou tui ma"}, {VOICE_CMD_NON_MOTION, "dao che ma"},
        {VOICE_CMD_NON_MOTION, "zuo zhuan ma"}, {VOICE_CMD_NON_MOTION, "you zhuan ma"},
    };
    int index = pcm[0] - 30;
    if (index < 0 || index >= (int)(sizeof(script) / sizeof(*script))) return ESP_MN_STATE_DETECTING;
    recognized = (esp_mn_results_t){.num = 1, .command_id = {script[index].command}, .prob = {0.9f}};
    strcpy(recognized.string, script[index].phrase);
    if (pcm[0] == 30 && stop_raw) {
        strcpy(recognized.raw_string, stop_raw);
        recognized.prob[0] = stop_confidence;
        if (competitor) {
            recognized.num = 2;
            recognized.command_id[1] = VOICE_CMD_NON_MOTION;
            recognized.prob[1] = competitor;
        }
    }
    if (pcm[0] == 36) strcpy(recognized.raw_string, "ni bu yao guo lai");
    if (pcm[0] == 47) strcpy(recognized.raw_string, "qian jing");
    if (pcm[0] == 59 || pcm[0] == 60) strcpy(recognized.raw_string, recognized.string);
    if (pcm[0] == 38 || pcm[0] == 45 || pcm[0] == 56 || pcm[0] == 57) {
        recognized.num = 2;
        recognized.command_id[1] = pcm[0] == 56 ? VOICE_CMD_RIGHT : VOICE_CMD_NON_MOTION;
        recognized.prob[1] = 0.84f;
    }
    return ESP_MN_STATE_DETECTED;
}
static esp_mn_results_t *get_results(model_iface_data_t *m) { assert(m && owner); return &recognized; }
static const esp_mn_iface_t iface = {create, chunk_size, sample_rate, clean, destroy, detect, get_results};
static char *esp_srmodel_filter(srmodel_list_t *m, const char *prefix, const char *name)
{ assert(m && prefix && name); return "mn"; }
static const esp_mn_iface_t *esp_mn_handle_from_name(const char *name) { assert(name); return &iface; }
static int esp_mn_commands_alloc(const esp_mn_iface_t *m, model_iface_data_t *d)
{ assert(m && d); return ESP_OK; }
static int esp_mn_commands_add(int c, const char *p) { assert(c && p && !strstr(p, "xiao zhi")); return ESP_OK; }
static void esp_mn_commands_free(void) {}
static int esp_mn_commands_update(void) { return 0; }
void pcm_raise_quiet(int16_t *p, size_t n, int f, int g) { assert(p && n && f && g && owner); }

#include "voice_commands.c"

static unsigned decoder_generation;
static void push(unsigned value, bool voiced)
{
    int16_t pcm[MAX_FRAME];
    for (int i = 0; i < frame_samples; ++i) pcm[i] = (int16_t)value;
    voice_commands_feed(pcm, false, voiced, false);
}
static void work_one(void)
{
    command_frame_t packet;
    xQueueReceive(frames, &packet, portMAX_DELAY);
    owner = 1;
    process_frame(&packet, &decoder_generation);
    owner = 0;
}

static void spoken(unsigned value, unsigned frames_count)
{
    for (unsigned i = 1; i < frames_count; ++i) { push(1, true); work_one(); }
    push(value, true);
    work_one();
}

static void travel_dialog(void)
{
    voice_commands_reset();
    spoken(32, 8);
    assert(voice_commands_snapshot().command == VOICE_CMD_TRAVEL_LEFT);
    for (int i = 33; i < 40; ++i) {
        voice_commands_reset();
        spoken(i, 8);
        voice_command_t cmd = voice_commands_snapshot().command;
        assert(cmd == ((i == 36 || i == 38) ? VOICE_CMD_NONE : VOICE_CMD_NON_MOTION));
    }
    puts("PASS no short-name grammar, negative speech and ambiguous directions never drive");
}

static voice_match_t read_phrase(int token)
{
    voice_commands_reset();
    spoken(token, 3);
    return voice_commands_snapshot();
}

static void check_local_routing(void)
{
    static const struct { const char *raw; float score, other; bool variant; } cases[] = {
        {"ting ge", .90f, 0, true}, {"  ting   ce ", .88f, 0, true},
        {"ting ge", .84f, 0, false}, {"ting ge", .91f, .82f, false},
        {"ting che chang", .99f, 0, false}, {"bu yao ting che", .99f, 0, false},
        {"bie ting", .97f, 0, false}, {"qian jin", .90f, 0, false},
        {"ting", .96f, 0, false}, {"ting ", .9f, 0, false},
    };
    for (size_t i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        stop_raw = cases[i].raw;
        stop_confidence = cases[i].score;
        competitor = cases[i].other;
        voice_match_t m = read_phrase(30);
        assert(m.done && m.graph_command == VOICE_CMD_STOP && m.command == VOICE_CMD_NONE);
        assert(m.stop_variant == cases[i].variant);
        assert(!voice_commands_local(m, 384, true));
    }
    stop_raw = NULL;
    puts("PASS high-confidence stop variant is a separate hint; negation, longer phrases and competitors rejected");
    const int basic[] = {40, 41, 42, 43, 44, 49, 50, 51, 52, 60};
    for (unsigned i = 0; i < sizeof(basic) / sizeof(*basic); ++i) {
        voice_match_t match = read_phrase(basic[i]);
        assert(voice_commands_local(match, 480, true));
        assert(voice_commands_local(match, 480, false));
        match.voiced_after_match_ms = 128;
        assert(!voice_commands_local(match, 480, true));
    }
    const int refuse[] = {45, 46, 47, 48, 53, 54, 55, 56};
    for (unsigned i = 0; i < sizeof(refuse) / sizeof(*refuse); ++i) {
        voice_match_t match = read_phrase(refuse[i]);
        assert(!voice_commands_local(match, 480, true));
        assert(!voice_commands_local(match, 480, false));
    }
    for (int i = 61; i <= 70; ++i) {
        voice_match_t match = read_phrase(i);
        assert(match.command == (i <= 64 ? VOICE_CMD_STOP : VOICE_CMD_NON_MOTION));
        assert(voice_commands_local(match, 800, true) == (i <= 64));
        assert(voice_commands_local(match, 800, false) == (i <= 64));
    }
    assert(read_phrase(48).refused_action == FORWARD);
    assert(read_phrase(53).refused_action == BACK);
    assert(read_phrase(54).refused_action == LEFT);
    assert(read_phrase(55).refused_action == RIGHT);
    assert(voice_commands_local(read_phrase(30), 180, true));
    assert(voice_commands_local(read_phrase(57), 180, false));
    for (int i = 58; i <= 59; ++i) {
        voice_match_t match = read_phrase(i);
        assert(!voice_commands_local(match, 800, true));
        assert(voice_commands_local(match, 800, false));
    }
    puts("PASS local basic motion online/offline, reject tails, near-ties, homophones and negation, preserve stops and route review");
}

int main(void)
{
    for (frame_samples = 256; frame_samples <= 512; frame_samples *= 2) {
        unsigned normal = 0, stationary = 0;
        for (unsigned i = 1; i <= SAMPLE_RATE * 3 / (unsigned)frame_samples; ++i) {
            command_frame_t pkt = {.sequence = i};
            normal += decoder_yield_due(&pkt, 0);
            pkt.background = true;
            stationary += decoder_yield_due(&pkt, 0);
            assert(decoder_yield_due(&pkt, SAMPLE_RATE / frame_samples) == (i % 8 == 0));
            if (i * frame_samples < SAMPLE_RATE / 3) assert(normal == stationary);
        }
        assert(stationary > normal && stationary >= 60 && stationary < 70);
    }
    puts("PASS stationary online decoding yields more frequently without slowing driving and offline probes");
    fail_task = true;
    assert(!voice_commands_init((srmodel_list_t *)&fake_model, 256, 60));
    assert(!worker && !frames && !data);
    fail_task = false;
    assert(voice_commands_init((srmodel_list_t *)&fake_model, 256, 60));
    voice_commands_reset();
    // A stalled worker never runs inference on the capture stack. History and
    // live PCM share one ordered timeline even after the sender reuses its PCM.
    push(1, false);
    push(2, false);
    push(3, true);
    push(30, true);
    assert(!cleans && !detections);
    unsigned end = 0;
    assert(!voice_commands_settled(voice_commands_snapshot(), &end) && end == 4);
    push(4, true); // a voiced frame arriving after the match counts in the tail
    work_one(); work_one(); work_one();
    assert(!voice_commands_settled(voice_commands_snapshot(), &end));
    work_one();
    voice_match_t stop = voice_commands_snapshot();
    assert(stop.command == VOICE_CMD_STOP && stop.voiced_after_match_ms == 16);
    assert(voice_commands_settled(stop, &end) && stop.processed == 4 && end == 4);
    assert(decoded[0] == 1 && decoded[1] == 2 && decoded[2] == 3 && decoded[3] == 30);

    voice_commands_reset(); // drops the queued old-generation tail
    push(40, true);
    cancel_during_detect = true;
    work_one();
    assert(voice_commands_snapshot().command == VOICE_CMD_NONE); // stale FORWARD cannot publish
    push(30, true);
    work_one();
    assert(voice_commands_snapshot().command == VOICE_CMD_STOP);

    voice_commands_reset();
    unsigned before = detections;
    for (unsigned i = 0; i < 60; ++i) push(100 + i, false); // all 960 ms of retained speech
    push(200, true);
    assert(detections == before && frames->count == 61);
    for (unsigned i = 0; i < 61; ++i) work_one();
    for (unsigned i = 0; i < 60; ++i) assert(decoded[before + i] == 100 + i);
    assert(decoded[before + 60] == 200);

    voice_commands_reset();
    // The 1.76 s queue used to overflow here during background speech.
    for (unsigned i = 0; i < 120; ++i) push(1, false);
    assert(frames->count == 120 && voice_commands_overruns() == 0);
    for (unsigned i = 0; i < 120; ++i) work_one();
    assert(voice_commands_snapshot().processed == 120);
    voice_commands_reset();
    unsigned capacity = frames->capacity;
    for (unsigned i = 0; i <= capacity; ++i) push(i == 0 ? 40 : 1, false);
    assert(frames->count == 0 && voice_commands_overruns() == 1);
    push(40, true);
    assert(voice_commands_snapshot().done && voice_commands_snapshot().command == VOICE_CMD_NONE);
    voice_commands_reset(); // next offline parking probe recovers immediately
    push(30, true);
    work_one();
    assert(voice_commands_snapshot().command == VOICE_CMD_STOP);

    voice_commands_reset();
    push(1, false); push(2, false);
    end = 0;
    assert(!voice_commands_settled(voice_commands_snapshot(), &end));
    push(3, false);
    work_one(); work_one();
    assert(voice_commands_settled(voice_commands_snapshot(), &end) && frames->count == 1);
    travel_dialog();
    const voice_command_t moves[] = {VOICE_CMD_LEFT, VOICE_CMD_FORWARD, VOICE_CMD_BACK, VOICE_CMD_RIGHT};
    for (unsigned i = 0; i < sizeof(moves) / sizeof(*moves); ++i) {
        voice_commands_reset();
        spoken(41 + i, 3);
        voice_match_t match = voice_commands_snapshot();
        assert(match.command == moves[i] && match.move == VOICE_MOVE_FINE);
    }
    voice_commands_reset();
    spoken(40, 3);
    assert(voice_commands_snapshot().move == VOICE_MOVE_AUTO);
    puts("PASS offline small movements are distinct from normal commands");
    check_local_routing();
    voice_commands_deinit();
    assert(!frames && !worker && !data);
    puts("PASS ordered history/live frames, final-frame stop, in-flight cancellation and overflow recovery");
}
