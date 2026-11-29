#include "voice_commands.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "esp_log.h"
#include <string.h>

static const struct {
    voice_command_t command;
    const char *pinyin;
} phrases[] = {
    {VOICE_CMD_FORWARD, "qian jin"},
    {VOICE_CMD_FORWARD, "wang qian zou"},
    {VOICE_CMD_FORWARD, "xiang qian zou"},
    {VOICE_CMD_FORWARD, "wang qian kai"},
    {VOICE_CMD_BACK, "hou tui"},
    {VOICE_CMD_BACK, "wang hou tui"},
    {VOICE_CMD_BACK, "xiang hou tui"},
    {VOICE_CMD_BACK, "wang hou zou"},
    {VOICE_CMD_BACK, "dao che"},
    {VOICE_CMD_LEFT, "zuo zhuan"},
    {VOICE_CMD_LEFT, "wang zuo zhuan"},
    {VOICE_CMD_LEFT, "xiang zuo zhuan"},
    {VOICE_CMD_LEFT, "chao zuo zhuan"},
    {VOICE_CMD_RIGHT, "you zhuan"},
    {VOICE_CMD_RIGHT, "wang you zhuan"},
    {VOICE_CMD_RIGHT, "xiang you zhuan"},
    {VOICE_CMD_RIGHT, "chao you zhuan"},
    {VOICE_CMD_STOP, "ting che"},
    {VOICE_CMD_STOP, "ting zhi"},
    {VOICE_CMD_STOP, "ting xia"},
    {VOICE_CMD_STOP, "ting xia lai"},
    {VOICE_CMD_STOP, "ting zhi tan suo"},
    {VOICE_CMD_STOP, "jie shu tan suo"},
    {VOICE_CMD_STOP, "bie zou le"},
    // Let common questions and negations compete with short motor phrases.
    // These hits go through ordinary speech recognition, without moving.
    {VOICE_CMD_NON_MOTION, "qian jing"},
    {VOICE_CMD_NON_MOTION, "zuo bian"},
    {VOICE_CMD_NON_MOTION, "you bian"},
    {VOICE_CMD_NON_MOTION, "qian mian you duo yuan"},
    {VOICE_CMD_NON_MOTION, "qian fang you duo yuan"},
    {VOICE_CMD_NON_MOTION, "qian mian you shen me"},
    {VOICE_CMD_NON_MOTION, "qian mian you dong xi ma"},
    {VOICE_CMD_NON_MOTION, "wo zai na ge fang xiang"},
    {VOICE_CMD_NON_MOTION, "wo zai na bian"},
    {VOICE_CMD_NON_MOTION, "bu yao qian jin"},
    {VOICE_CMD_NON_MOTION, "bie wang qian zou"},
    {VOICE_CMD_NON_MOTION, "bu yao hou tui"},
    {VOICE_CMD_NON_MOTION, "bu yao zuo zhuan"},
    {VOICE_CMD_NON_MOTION, "bu yao you zhuan"},
};

static const esp_mn_iface_t *model;
static model_iface_data_t *data;
static int chunk, used;
static int16_t input[1024] __attribute__((aligned(16)));
static voice_command_t result;
static int score, syllables;
static voice_command_t graph_result;
static int graph_score;
static bool done;

bool voice_commands_init(srmodel_list_t *models)
{
    char *name = models ? esp_srmodel_filter(models, ESP_MN_PREFIX, "mn7_cn") : NULL;
    model = name ? esp_mn_handle_from_name(name) : NULL;
    if (!model) return false;
    data = model->create(name, 3600);
    if (!data) return false;
    chunk = model->get_samp_chunksize(data);
    if (chunk <= 0 || chunk > sizeof(input) / sizeof(input[0]) ||
        model->get_samp_rate(data) != SAMPLE_RATE || esp_mn_commands_alloc(model, data) != ESP_OK) {
        goto fail;
    }
    for (size_t i = 0; i < sizeof(phrases) / sizeof(phrases[0]); ++i) {
        if (esp_mn_commands_add(phrases[i].command, phrases[i].pinyin) != ESP_OK) goto fail_commands;
    }
    if (esp_mn_commands_update()) goto fail_commands;
    ESP_LOGI("voice_cmd", "MultiNet ready: %s, %d samples per frame", name, chunk);
    return true;

fail_commands:
    esp_mn_commands_free();
fail:
    model->destroy(data);
    data = NULL;
    return false;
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

void voice_commands_reset(void)
{
    if (data) model->clean(data);
    used = 0;
    result = VOICE_CMD_NONE;
    graph_result = VOICE_CMD_NONE;
    graph_score = 0;
    score = syllables = 0;
    done = false;
}

void voice_commands_feed(const int16_t *pcm, int samples, bool quiet_focus)
{
    if (!data) return;
    while (!done && samples > 0) {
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
        pcm_raise_quiet(input, chunk, quiet_focus ? 120 : 280,
                       quiet_focus ? 640 : PCM_GAIN_DEFAULT_Q8);
        esp_mn_state_t state = model->detect(data, input);
        if (state == ESP_MN_STATE_DETECTING) continue;
        done = true;
        if (state != ESP_MN_STATE_DETECTED) continue;
        const esp_mn_results_t *match = model->get_results(data);
        if (!match || !match->num) continue;
        int id = match->command_id[0];
        float confidence = match->prob[0];
        if (id >= VOICE_CMD_FORWARD && id <= VOICE_CMD_NON_MOTION) {
            graph_result = (voice_command_t)id;
            graph_score = confidence > 0.0f && confidence <= 1.0f ? (int)(confidence * 100.0f + 0.5f) : 0;
        }
        // MultiNet 7 reports the graph phrase immediately. Its unconstrained
        // string can be empty on a command hit.
        for (size_t i = 0; i < sizeof(phrases) / sizeof(phrases[0]); ++i) {
            if (match->command_id[0] == phrases[i].command &&
                phrase_matches(match->string, phrases[i].pinyin) &&
                (!match->raw_string[0] || phrase_matches(match->raw_string, phrases[i].pinyin))) {
                score = graph_score;
                syllables = 1;
                for (const char *token = phrases[i].pinyin; *token; ++token) {
                    if (*token == ' ') ++syllables;
                }
                result = phrases[i].command;
                break;
            }
        }
        ESP_LOGD("voice_cmd", "Result command=%d confidence=%.2f matched=%d",
                 match->command_id[0], match->prob[0], result != VOICE_CMD_NONE);
    }
}

voice_command_t voice_commands_result(void)
{
    return result;
}

int voice_commands_score(void)
{
    return score;
}

voice_command_t voice_commands_graph_result(int *confidence)
{
    *confidence = graph_score;
    return graph_result;
}

int voice_commands_syllables(void)
{
    return syllables;
}
