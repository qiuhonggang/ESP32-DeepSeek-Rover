#include "voice_commands.h"
#include "dialog_window.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "esp_log.h"
#include <string.h>
#include <stddef.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const struct {
    voice_command_t command;
    const char *pinyin;
    action_t refused;
} phrases[] = {
    {VOICE_CMD_FORWARD, "qian jin", STOP},
    {VOICE_CMD_FORWARD, "wang qian zou", STOP},
    {VOICE_CMD_FORWARD, "xiang qian zou", STOP},
    {VOICE_CMD_FORWARD, "wang qian kai", STOP},
    {VOICE_CMD_FORWARD, "wang qian yi dian", STOP},
    {VOICE_CMD_FORWARD, "wang qian zou yi dian", STOP},
    {VOICE_CMD_FORWARD, "wang qian nuo yi dian", STOP},
    {VOICE_CMD_BACK, "hou tui", STOP},
    {VOICE_CMD_BACK, "wang hou tui", STOP},
    {VOICE_CMD_BACK, "xiang hou tui", STOP},
    {VOICE_CMD_BACK, "wang hou zou", STOP},
    {VOICE_CMD_BACK, "dao che", STOP},
    {VOICE_CMD_BACK, "hou tui yi dian", STOP},
    {VOICE_CMD_BACK, "wang hou tui yi dian", STOP},
    {VOICE_CMD_LEFT, "zuo zhuan", STOP},
    {VOICE_CMD_LEFT, "wang zuo zhuan", STOP},
    {VOICE_CMD_LEFT, "xiang zuo zhuan", STOP},
    {VOICE_CMD_LEFT, "chao zuo zhuan", STOP},
    {VOICE_CMD_LEFT, "zuo zhuan yi dian", STOP},
    {VOICE_CMD_LEFT, "wang zuo zhuan yi dian", STOP},
    {VOICE_CMD_RIGHT, "you zhuan", STOP},
    {VOICE_CMD_RIGHT, "wang you zhuan", STOP},
    {VOICE_CMD_RIGHT, "xiang you zhuan", STOP},
    {VOICE_CMD_RIGHT, "chao you zhuan", STOP},
    {VOICE_CMD_RIGHT, "you zhuan yi dian", STOP},
    {VOICE_CMD_RIGHT, "wang you zhuan yi dian", STOP},
    {VOICE_CMD_STOP, "ting che", STOP},
    {VOICE_CMD_STOP, "ting zhi", STOP},
    {VOICE_CMD_STOP, "ting xia", STOP},
    {VOICE_CMD_STOP, "ting xia lai", STOP},
    {VOICE_CMD_STOP, "ting yi xia", STOP},
    {VOICE_CMD_STOP, "ting zhu", STOP},
    {VOICE_CMD_STOP, "kuai ting", STOP},
    {VOICE_CMD_STOP, "kuai ting xia", STOP},
    {VOICE_CMD_STOP, "kuai ting xia lai", STOP},
    {VOICE_CMD_STOP, "kuai ting xia ya", STOP},
    {VOICE_CMD_STOP, "ting yi xia ba", STOP},
    {VOICE_CMD_STOP, "ting che ya", STOP},
    {VOICE_CMD_STOP, "ting ting ting", STOP},
    {VOICE_CMD_STOP, "ting che ting che", STOP},
    {VOICE_CMD_STOP, "bie zou la", STOP},
    {VOICE_CMD_STOP, "bie dong", STOP},
    {VOICE_CMD_STOP, "bu yao dong", STOP},
    {VOICE_CMD_STOP, "ting zhi tan suo", STOP},
    {VOICE_CMD_STOP, "jie shu tan suo", STOP},
    {VOICE_CMD_STOP, "bie zou le", STOP},
    {VOICE_CMD_STOP, "bie zai kai le", STOP},
    {VOICE_CMD_STOP, "bu yao zai wang qian zou", STOP},
    {VOICE_CMD_EMERGENCY, "ji ting", STOP},
    {VOICE_CMD_EMERGENCY, "jin ji ting che", STOP},
    {VOICE_CMD_SUSTAIN, "yi zhi wang qian zou", STOP},
    {VOICE_CMD_SUSTAIN, "yi zhi wang qian", STOP},
    {VOICE_CMD_SUSTAIN, "yi zhi qian jin", STOP},
    {VOICE_CMD_SUSTAIN, "chi xu qian jin", STOP},
    {VOICE_CMD_SUSTAIN, "yi zhi zou", STOP},
    {VOICE_CMD_TRAVEL_LEFT, "wang zuo bian zou", STOP},
    {VOICE_CMD_TRAVEL_LEFT, "xiang zuo bian zou", STOP},
    {VOICE_CMD_TRAVEL_RIGHT, "wang you bian zou", STOP},
    {VOICE_CMD_TRAVEL_RIGHT, "xiang you bian zou", STOP},
    {VOICE_CMD_LOUDER, "da sheng yi dian", STOP},
    {VOICE_CMD_LOUDER, "tiao da yin liang", STOP},
    {VOICE_CMD_SOFTER, "xiao sheng yi dian", STOP},
    {VOICE_CMD_SOFTER, "tiao xiao yin liang", STOP},
    {VOICE_CMD_MUTE, "jing yin", STOP},
    {VOICE_CMD_RESTORE_VOLUME, "hui fu sheng yin", STOP},
    {VOICE_CMD_RESTORE_VOLUME, "qu xiao jing yin", STOP},
    {VOICE_CMD_MAX_VOLUME, "yin liang tiao dao zui da", STOP},
    {VOICE_CMD_MAX_VOLUME, "yin liang zui da", STOP},
    // Let common questions and negations compete with short motor phrases.
    // These hits go through ordinary speech recognition, without moving.
    {VOICE_CMD_NON_MOTION, "bu yao ting che", STOP},
    {VOICE_CMD_NON_MOTION, "bie ting che", STOP},
    {VOICE_CMD_NON_MOTION, "bie ting", STOP},
    {VOICE_CMD_NON_MOTION, "bu yao ting", STOP},
    {VOICE_CMD_NON_MOTION, "ting che chang", STOP},
    {VOICE_CMD_NON_MOTION, "qian jing", STOP},
    {VOICE_CMD_NON_MOTION, "qian jin ma", STOP},
    {VOICE_CMD_NON_MOTION, "wang qian zou ma", STOP},
    {VOICE_CMD_NON_MOTION, "hou tui ma", STOP},
    {VOICE_CMD_NON_MOTION, "dao che ma", STOP},
    {VOICE_CMD_NON_MOTION, "zuo zhuan ma", STOP},
    {VOICE_CMD_NON_MOTION, "you zhuan ma", STOP},
    {VOICE_CMD_NON_MOTION, "zuo bian", STOP},
    {VOICE_CMD_NON_MOTION, "you bian", STOP},
    {VOICE_CMD_NON_MOTION, "qian mian you duo yuan", STOP},
    {VOICE_CMD_NON_MOTION, "qian fang you duo yuan", STOP},
    {VOICE_CMD_NON_MOTION, "qian mian you shen me", STOP},
    {VOICE_CMD_NON_MOTION, "qian mian you dong xi ma", STOP},
    {VOICE_CMD_NON_MOTION, "wo zai na ge fang xiang", STOP},
    {VOICE_CMD_NON_MOTION, "wo zai na bian", STOP},
    {VOICE_CMD_NON_MOTION, "bu yao qian jin", FORWARD},
    {VOICE_CMD_NON_MOTION, "bie qian jin", FORWARD},
    {VOICE_CMD_NON_MOTION, "bu neng qian jin", FORWARD},
    {VOICE_CMD_NON_MOTION, "bie hou tui", BACK},
    {VOICE_CMD_NON_MOTION, "bie dao che", BACK},
    {VOICE_CMD_NON_MOTION, "bie zuo zhuan", LEFT},
    {VOICE_CMD_NON_MOTION, "bie you zhuan", RIGHT},
    {VOICE_CMD_NON_MOTION, "bu yao wang zuo zhuan", LEFT},
    {VOICE_CMD_NON_MOTION, "bu yao wang you zhuan", RIGHT},
    {VOICE_CMD_NON_MOTION, "bu yao wang qian zou", FORWARD},
    {VOICE_CMD_NON_MOTION, "bie wang qian zou", FORWARD},
    {VOICE_CMD_NON_MOTION, "bu yao hou tui", BACK},
    {VOICE_CMD_NON_MOTION, "bu yao zuo zhuan", LEFT},
    {VOICE_CMD_NON_MOTION, "bu yao you zhuan", RIGHT},
    {VOICE_CMD_NON_MOTION, "bie wang zuo bian zou", LEFT},
    {VOICE_CMD_NON_MOTION, "bie wang you bian zou", RIGHT},
    {VOICE_CMD_NON_MOTION, "bu yao wang zuo bian zou", LEFT},
    {VOICE_CMD_NON_MOTION, "bu yao wang you bian zou", RIGHT},
    {VOICE_CMD_NON_MOTION, "bu yao guo lai", STOP},
    {VOICE_CMD_NON_MOTION, "bie wang wo zhe bian zou", STOP},
    {VOICE_CMD_NON_MOTION, "bie guo lai", STOP},
    {VOICE_CMD_NON_MOTION, "ni bie guo lai", STOP},
    {VOICE_CMD_NON_MOTION, "ni bu yao guo lai", STOP},
};

static const esp_mn_iface_t *model;
static model_iface_data_t *data;
static int chunk, used;
static int16_t input[1024] __attribute__((aligned(16)));
typedef struct {
    unsigned generation, sequence, voiced_ms;
    bool quiet_focus, background;
    int16_t pcm[MAX_FRAME];
} command_frame_t;

static QueueHandle_t frames;
static TaskHandle_t worker;
static portMUX_TYPE result_lock = portMUX_INITIALIZER_UNLOCKED;
static voice_match_t decoding, published;
static unsigned generation = 1;
static uint32_t overruns;
static int frame_samples;
// Only the microphone task changes the submitted counters.
static unsigned submitted, submitted_voiced_ms;
static void command_worker(void *unused);

bool voice_commands_init(srmodel_list_t *models, int samples, unsigned history_frames)
{
    if (samples <= 0 || samples > MAX_FRAME || !history_frames) return false;
    char *name = models ? esp_srmodel_filter(models, ESP_MN_PREFIX, "mn7_cn") : NULL;
    model = name ? esp_mn_handle_from_name(name) : NULL;
    if (!model) return false;
    data = model->create(name, 3600);
    if (!data) return false;
    chunk = model->get_samp_chunksize(data);
    if (chunk <= 0 || (size_t)chunk > sizeof(input) / sizeof(input[0]) ||
        model->get_samp_rate(data) != SAMPLE_RATE || esp_mn_commands_alloc(model, data) != ESP_OK) {
        goto fail;
    }
    for (size_t i = 0; i < sizeof(phrases) / sizeof(phrases[0]); ++i) {
        if (esp_mn_commands_add(phrases[i].command, phrases[i].pinyin) != ESP_OK) goto fail_commands;
    }
    if (esp_mn_commands_update()) goto fail_commands;
    frame_samples = samples;
    // Keep history plus 2 s of headroom for worst-case model stalls. The queue
    // copies each frame, so the microphone can immediately reuse its buffers.
    unsigned live_frames = (SAMPLE_RATE * 2 + samples - 1) / samples;
    frames = xQueueCreateWithCaps(history_frames + live_frames,
                                  offsetof(command_frame_t, pcm) + samples * sizeof(int16_t),
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!frames) goto fail_commands;
    // During speech, CPU1 is busy with live I2S, WakeNet and VAD. The
    // queued decoder can run on CPU0 before the ASR upload, below Wi-Fi.
    if (xTaskCreatePinnedToCoreWithCaps(command_worker, "voice_cmd", 12288, NULL, 5, &worker,
                                        0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        vQueueDeleteWithCaps(frames);
        frames = NULL;
        goto fail_commands;
    }
    ESP_LOGI("voice_cmd", "MultiNet ready: %s, %d samples per frame", name, chunk);
    return true;

fail_commands:
    esp_mn_commands_free();
fail:
    model->destroy(data);
    data = NULL;
    return false;
}

void voice_commands_deinit(void)
{
    if (worker) vTaskDeleteWithCaps(worker);
    if (frames) vQueueDeleteWithCaps(frames);
    worker = NULL;
    frames = NULL;
    if (!data) return;
    esp_mn_commands_free();
    model->destroy(data);
    data = NULL;
    model = NULL;
}

static bool phrase_matches(const char *recognized, const char *pinyin)
{
    while (*recognized == ' ') ++recognized;
    while (*pinyin) {
        if (*recognized++ != *pinyin) return false;
        if (*pinyin++ == ' ') while (*recognized == ' ') ++recognized;
    }
    while (*recognized == ' ') ++recognized;
    return *recognized == 0;
}

// A strong graph hit for 停车 with just the final syllable obscured.
// Never accept a prefix, a longer sentence, negation, or a close rival.
// The capture owner may use this hint only while driving, never for starts.
static bool stop_variant(const esp_mn_results_t *match)
{
    if (match->command_id[0] != VOICE_CMD_STOP || !(match->prob[0] >= 0.85f && match->prob[0] <= 1.0f) ||
        !phrase_matches(match->string, "ting che")) return false;
    const char *raw = match->raw_string;
    while (*raw == ' ') ++raw;
    if (strncmp(raw, "ting ", 5)) return false;
    raw += 5;
    while (*raw == ' ') ++raw;
    size_t n = strspn(raw, "abcdefghijklmnopqrstuvwxyz");
    if (n < 2 || n > 6 || phrase_matches(raw, "che")) return false;
    raw += n;
    while (*raw == ' ') ++raw;
    if (*raw) return false;
    for (int i = 1; i < match->num && (size_t)i < sizeof(match->command_id) / sizeof(*match->command_id); ++i) {
        if (match->command_id[i] != VOICE_CMD_STOP && match->prob[i] >= match->prob[0] - 0.12f) return false;
    }
    return true;
}

static void decode_frame(const command_frame_t *packet)
{
    const int16_t *pcm = packet->pcm;
    int samples = frame_samples;
    while (!decoding.done && samples > 0) {
        int count = chunk - used;
        if (count > samples) count = samples;
        memcpy(input + used, pcm, count * sizeof(*pcm));
        used += count;
        pcm += count;
        samples -= count;
        if (used != chunk) continue;
        used = 0;
        // Raise weak syllables from the established speaker. The idle stop
        // probe keeps its normal floor and gain to avoid boosting room noise.
        pcm_raise_quiet(input, chunk, packet->quiet_focus ? 64 : 280,
                       packet->quiet_focus ? 4 * 256 : PCM_GAIN_DEFAULT_Q8);
        esp_mn_state_t state = model->detect(data, input);
        if (state == ESP_MN_STATE_DETECTING) continue;
        decoding.done = true;
        if (state != ESP_MN_STATE_DETECTED) continue;
        const esp_mn_results_t *match = model->get_results(data);
        if (!match || !match->num) continue;
        int id = match->command_id[0];
        float confidence = match->prob[0];
        if (id >= VOICE_CMD_FORWARD && id <= VOICE_CMD_MAX_VOLUME) {
            decoding.graph_command = (voice_command_t)id;
            decoding.graph_score = confidence > 0.0f && confidence <= 1.0f ? (int)(confidence * 100.0f + 0.5f) : 0;
        }
        bool movement = (id >= VOICE_CMD_FORWARD && id <= VOICE_CMD_RIGHT) ||
            id == VOICE_CMD_TRAVEL_LEFT || id == VOICE_CMD_TRAVEL_RIGHT || id == VOICE_CMD_SUSTAIN;
        if (movement) {
            // A competing negation, homophone, stop or different direction
            // must not take the fast path. Stop itself is never suppressed.
            bool ambiguous = false;
            for (int i = 1; i < match->num && (size_t)i < sizeof(match->command_id) / sizeof(*match->command_id); ++i) {
                if (match->command_id[i] != id && match->prob[i] >= confidence - 0.12f) ambiguous = true;
            }
            if (ambiguous) continue;
        }
        // MultiNet 7 reports the graph phrase immediately. Its unconstrained
        // string can be empty on a command hit.
        for (size_t i = 0; i < sizeof(phrases) / sizeof(phrases[0]); ++i) {
            if (match->command_id[0] == (int)phrases[i].command &&
                phrase_matches(match->string, phrases[i].pinyin) &&
                (!match->raw_string[0] || phrase_matches(match->raw_string, phrases[i].pinyin))) {
                decoding.raw_match = match->raw_string[0] != 0;
                decoding.refused_action = phrases[i].refused;
                decoding.score = decoding.graph_score;
                decoding.syllables = 1;
                for (const char *token = phrases[i].pinyin; *token; ++token) {
                    if (*token == ' ') ++decoding.syllables;
                }
                decoding.command = phrases[i].command;
                if (id >= VOICE_CMD_FORWARD && id <= VOICE_CMD_RIGHT && strstr(phrases[i].pinyin, " yi dian")) {
                    decoding.move = VOICE_MOVE_FINE;
                }
                decoding.voiced_at_match_ms = packet->voiced_ms;
                break;
            }
        }
        if (!decoding.command && id == VOICE_CMD_STOP) decoding.stop_variant = stop_variant(match);
        ESP_LOGD("voice_cmd", "Result command=%d confidence=%.2f matched=%d",
                 id, confidence, decoding.command != VOICE_CMD_NONE);
    }
}


static void process_frame(const command_frame_t *packet, unsigned *decoder_generation)
{
    taskENTER_CRITICAL(&result_lock);
    bool current = packet->generation == generation;
    taskEXIT_CRITICAL(&result_lock);
    if (!current) return;
    if (*decoder_generation != packet->generation) {
        model->clean(data);
        used = 0;
        decoding = (voice_match_t){0};
        *decoder_generation = packet->generation;
    }
    decode_frame(packet);
    decoding.processed = packet->sequence;
    taskENTER_CRITICAL(&result_lock);
    if (generation == packet->generation) published = decoding;
    taskEXIT_CRITICAL(&result_lock);
}

// Only an online, stationary conversation can spend an extra scheduler
// tick on other work. Stop probes, driving and offline recognition keep
// their normal cadence. Frame sequence is local to this utterance.
static bool decoder_yield_due(const command_frame_t *packet, unsigned pending)
{
    unsigned ms = packet->sequence * frame_samples * 1000u / SAMPLE_RATE;
    // Never add idle time while catching up with an accumulated lead-in.
    if (!packet->background || ms < 384 || pending * frame_samples >= SAMPLE_RATE * 160 / 1000)
        return packet->sequence % 8 == 0;
    unsigned span = ms < 1600 ? 64 : 32;
    unsigned frames_per_tick = (SAMPLE_RATE * span / 1000 + frame_samples - 1) / frame_samples;
    return packet->sequence % frames_per_tick == 0;
}

static void command_worker(void *unused)
{
    (void)unused;
    unsigned decoder_generation = 0;
    command_frame_t packet;
    for (;;) {
        if (xQueueReceive(frames, &packet, portMAX_DELAY) == pdTRUE) {
            process_frame(&packet, &decoder_generation);
            // A backlog can keep xQueueReceive ready for seconds. Give the
            // idle task a tick without dropping or reordering any PCM.
            if (decoder_yield_due(&packet, uxQueueMessagesWaiting(frames))) vTaskDelay(1);
        }
    }
}

void voice_commands_reset(void)
{
    if (!frames) return;
    // A worker may already own the old frame. It may finish its inference,
    // but cannot publish into this generation. Only this producer can enqueue.
    taskENTER_CRITICAL(&result_lock);
    if (!++generation) ++generation;
    published = (voice_match_t){0};
    taskEXIT_CRITICAL(&result_lock);
    xQueueReset(frames);
    submitted = submitted_voiced_ms = 0;
}

void voice_commands_feed(const int16_t *pcm, bool quiet_focus, bool voiced, bool background)
{
    if (!frames) return;
    if (voiced) submitted_voiced_ms += frame_samples * 1000 / SAMPLE_RATE;
    taskENTER_CRITICAL(&result_lock);
    bool done = published.done;
    taskEXIT_CRITICAL(&result_lock);
    if (done) return;

    command_frame_t packet;
    packet.generation = generation;
    packet.sequence = submitted + 1;
    packet.voiced_ms = submitted_voiced_ms;
    packet.quiet_focus = quiet_focus;
    packet.background = background;
    memcpy(packet.pcm, pcm, frame_samples * sizeof(*pcm));
    if (xQueueSend(frames, &packet, 0) == pdTRUE) {
        ++submitted;
        return;
    }
    // Never act on a broken phrase. ASR still owns its separate recording.
    // New probes/turns start with an empty queue, including offline stops.
    voice_commands_reset();
    taskENTER_CRITICAL(&result_lock);
    published.done = true;
    uint32_t count = ++overruns;
    taskEXIT_CRITICAL(&result_lock);
    if (count == 1 || count % 8 == 0) ESP_LOGW("voice_cmd", "PCM queue overruns: %lu", (unsigned long)count);
}

voice_match_t voice_commands_snapshot(void)
{
    taskENTER_CRITICAL(&result_lock);
    voice_match_t match = published;
    taskEXIT_CRITICAL(&result_lock);
    match.submitted = submitted;
    if (match.command != VOICE_CMD_NONE) {
        match.voiced_after_match_ms = submitted_voiced_ms - match.voiced_at_match_ms;
    }
    return match;
}

uint32_t voice_commands_overruns(void)
{
    taskENTER_CRITICAL(&result_lock);
    uint32_t count = overruns;
    taskEXIT_CRITICAL(&result_lock);
    return count;
}

bool voice_commands_local(voice_match_t match, int body_ms, bool online)
{
    voice_command_t cmd = match.command;
    if (voice_command_stops(cmd)) return true;
    if (cmd == VOICE_CMD_NONE || cmd == VOICE_CMD_NON_MOTION) return false;
    if (cmd >= VOICE_CMD_FORWARD && cmd <= VOICE_CMD_RIGHT) {
        return dialog_local_move(match.score, body_ms, match.syllables, match.voiced_after_match_ms,
                                 match.raw_match, cmd == VOICE_CMD_FORWARD && match.syllables == 2);
    }
    if (!dialog_motion_confirmed(match.score, body_ms, match.syllables)) return false;
    // Keep whole-sentence verification for open-ended movement when online.
    if (cmd == VOICE_CMD_SUSTAIN) return !online && match.score >= 65;
    if (cmd == VOICE_CMD_TRAVEL_LEFT || cmd == VOICE_CMD_TRAVEL_RIGHT)
        return !online && match.score >= 70 && match.raw_match;
    return true;
}

bool voice_commands_settled(voice_match_t match, unsigned *checkpoint)
{
    if (!*checkpoint) *checkpoint = match.submitted;
    return match.done || match.processed >= *checkpoint;
}
