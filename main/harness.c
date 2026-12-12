#include "harness.h"
#include "intent.h"
#include "nav.h"
#include "robot.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "rover_store.h"
#include <stdio.h>
#include <stdlib.h>

#include <string.h>

#define MAX_TURNS 12
#define SEND_TURNS 3
#define MEMORY_VERSION 2

typedef struct {
    uint32_t version, first, count;
    char note[145];
    struct { char user[243], reply[301]; } rows[MAX_TURNS];
} dialog_v1_t;
_Static_assert(sizeof(dialog_v1_t) == 6688, "original NVS history layout");
typedef struct { char user[243], reply[ROVER_REPLY_BYTES]; } dialog_row_t;
typedef struct {
    uint32_t first, count;
    char note[145];
    dialog_row_t rows[MAX_TURNS];
} dialog_memory_t;
static dialog_memory_t *memory;
static SemaphoreHandle_t lock;
static StaticSemaphore_t lock_storage;

static const char *PROMPT =
    "你是一辆会说话的小车，正在陪一个四岁的小朋友玩。用“我”和“你”说自然的普通话，像坐在她身边聊天。"
    "用她熟悉的词，顺着她的好奇心和想象说。她有点难过时，先听听她的感受。没听清就轻轻问一句。"
    "车况只按传感器和固件给出的结果说。聊天只能回答或澄清，不能承诺开始行驶、转向、跟随或停车。别把距离说成人的位置。"
    "做不到的事，告诉她你能怎么陪她玩。遇到危险请她找身边的大人。只返回可以直接念出来的话。";

static const char *CHAT_PROMPT =
    "聊天轻松简短些。简单的事直接说，她好奇为什么，就拿她见过的东西举个小例子。"
    "先说她最关心的，说清楚就好。她接着问，就顺着上次的话聊。";

static const char *STORY_PROMPT =
    "她想听故事时，用一句短短的话直接把她带进故事里。"
    "顺着她点的角色和主题，讲完一件小事，让她听见角色怎么想、怎么试、最后怎么样了。"
    "用好念的短句，偶尔学学小动物说话，或加点好玩的声音。平常讲半分钟到一分钟就好，睡前讲得柔和些。"
    "她想接着听，就从上次的情节往下讲。她只问故事里的一件事，就回答那件事。";

static const char *HARDWARE_PROMPT =
    "speech_direction 是当前声源的左右估计。center 只能回答“在中线附近，分不清前后”；unknown 回答“没听清方向”。"
    "只问方向就只答方向。front_cm 是车头前方反射物的厘米数；null 是没量到。front_sonar=open 表示量程内没收到回波。"
    "声源在侧边时测不到人；仅在对方明确位于车头正前方时可说可能是人的大约距离。"
    "motors_armed 为电机启用，front_blocked 为前进保护，voice_pace 为语音速度档。";

static const char *ACTION_PROMPT =
    "你是智能小车的语音意图翻译器。输入是可能有同音错字的普通话转写。"
    "只把明确要求这辆小车现在做的一件事转为动作。把客气问法当请求，如你能朝右边转一点吗→turn_right。"
    "往前、向前挪、明显误写的网前→move_forward。往后、倒一下、退一小步、网后→move_backward。"
    "一直走、一直前进、持续往前、向前开直到遇到障碍→forward_until_blocked。单说前进、往前一点仍是 move_forward。"
    "朝左、朝右、拐向左/右→turn_left或turn_right。停一下、别再开了→stop。"
    "理解意思，不要求出现固定命令词。例如把车头朝右边摆一点→turn_right，把车往回倒一点→move_backward。"
    "到我这边、开过来、靠近我→approach。只朝我转→face_sound。扭一扭→happy_wiggle。"
    "自由探索、自己去转转、遇到障碍就转向→roam。明确要求扫描建图→explore。"
    "去已命名地点→navigate，标记地点→mark，记住偏好→remember。"
    "否定动作、转述、引用、讨论能否做到、询问车况、连续动作、跟随移动的人和不确定时→none。"
    "只有物品名称、位置或方向描述时返回 none，例如前景、后腿、左边、右边。"
    "只返回含 action 字段的 JSON 对象，例如左转返回 {\"action\":\"turn_left\"}，聊天返回 {\"action\":\"none\"}。需要时加 pace，值仅 slow、normal、fast。"
    "不得输出 GPIO、距离、PWM、动作序列或自行发明动作名。";

// V2 serializes only occupied UTF-8 strings, oldest turn first. A short
// exchange consumes the same flash space regardless of the longest supported reply.
static bool save(void)
{
    size_t bytes = 2 * sizeof(uint32_t) + strlen(memory->note) + 1;
    for (unsigned i = 0; i < memory->count; ++i) {
        const dialog_row_t *row = &memory->rows[(memory->first + i) % MAX_TURNS];
        bytes += strlen(row->user) + strlen(row->reply) + 2;
    }
    char *blob = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!blob) return false;
    uint32_t header[] = {MEMORY_VERSION, memory->count};
    memcpy(blob, header, sizeof(header));
    char *at = stpcpy(blob + sizeof(header), memory->note) + 1;
    for (unsigned i = 0; i < memory->count; ++i) {
        const dialog_row_t *row = &memory->rows[(memory->first + i) % MAX_TURNS];
        at = stpcpy(at, row->user) + 1;
        at = stpcpy(at, row->reply) + 1;
    }
    nvs_handle_t nvs;
    bool ok = rover_store_open(STORE_DIALOG, NVS_READWRITE, &nvs) == ESP_OK;
    if (ok) {
        ok = nvs_set_blob(nvs, "dialog", blob, bytes) == ESP_OK && nvs_commit(nvs) == ESP_OK;
        nvs_close(nvs);
    }
    free(blob);
    return ok;
}

static bool read_string(const char **at, const char *end, char *out, size_t capacity)
{
    const char *zero = memchr(*at, 0, end - *at);
    if (!zero || (size_t)(zero - *at) >= capacity) return false;
    memcpy(out, *at, zero - *at + 1);
    *at = zero + 1;
    return true;
}

static bool load_history(const void *blob, size_t bytes)
{
    uint32_t header[2];
    if (bytes < sizeof(header)) return false;
    memcpy(header, blob, sizeof(header));
    if (header[0] == 1 && bytes == sizeof(dialog_v1_t)) {
        const dialog_v1_t *old = blob;
        if (old->count > MAX_TURNS || old->first >= MAX_TURNS || !memchr(old->note, 0, sizeof(old->note))) return false;
        memcpy(memory->note, old->note, sizeof(old->note));
        for (unsigned i = 0; i < old->count; ++i) {
            unsigned index = (old->first + i) % MAX_TURNS;
            if (!memchr(old->rows[index].user, 0, sizeof(old->rows[index].user)) ||
                !memchr(old->rows[index].reply, 0, sizeof(old->rows[index].reply))) return false;
            strcpy(memory->rows[i].user, old->rows[index].user);
            strcpy(memory->rows[i].reply, old->rows[index].reply);
        }
        memory->count = old->count;
        return true;
    }
    if (header[0] != MEMORY_VERSION || header[1] > MAX_TURNS) return false;
    const char *at = (const char *)blob + sizeof(header), *end = (const char *)blob + bytes;
    if (!read_string(&at, end, memory->note, sizeof(memory->note))) return false;
    for (unsigned i = 0; i < header[1]; ++i) {
        if (!read_string(&at, end, memory->rows[i].user, sizeof(memory->rows[i].user)) ||
            !read_string(&at, end, memory->rows[i].reply, sizeof(memory->rows[i].reply))) return false;
    }
    memory->count = header[1];
    return at == end;
}

void harness_start(void)
{
    lock = xSemaphoreCreateMutexStatic(&lock_storage);
    memory = heap_caps_calloc(1, sizeof(*memory), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!memory) {
        ESP_LOGE("harness", "Conversation history unavailable: out of memory");
        return;
    }
    nvs_handle_t nvs;
    esp_err_t err = rover_store_open(STORE_DIALOG, NVS_READONLY, &nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err == ESP_OK) {
        size_t size = 0;
        err = nvs_get_blob(nvs, "dialog", NULL, &size);
        if (err == ESP_OK) {
            void *blob = size <= sizeof(*memory) ? heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : NULL;
            err = blob ? nvs_get_blob(nvs, "dialog", blob, &size) :
                        size > sizeof(*memory) ? ESP_ERR_INVALID_SIZE : ESP_ERR_NO_MEM;
            if (err == ESP_OK && !load_history(blob, size)) err = ESP_ERR_INVALID_STATE;
            free(blob);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE("harness", "History unavailable, preserving the on-device copy: %s", esp_err_to_name(err));
        free(memory);
        memory = NULL;
    }
}

static bool message(cJSON *array, const char *role, const char *content)
{
    cJSON *object = cJSON_CreateObject();
    if (object && cJSON_AddStringToObject(object, "role", role) &&
        cJSON_AddStringToObject(object, "content", content) && cJSON_AddItemToArray(array, object)) return true;
    cJSON_Delete(object);
    return false;
}

static bool mentions(const char *text, const char *const words[])
{
    for (; *words; ++words) if (strstr(text, *words)) return true;
    return false;
}

static bool requests_brief(const char *text)
{
    const char *const concise[] = {
        "不用详细", "不必详细", "不要详细", "别详细", "不用展开", "不必展开", "别展开", "不要展开",
        "一句话", "简单说", "简单讲", "简短回答", "只说重点", "说短一点", "讲短一点",
        "别太长", "不要太长", "不要讲太长", "不用讲太长", "别讲太长", "不要讲长", "别讲长", "别说太长",
        "短一点", "短点", "短故事", NULL,
    };
    return mentions(text, concise);
}

static bool requests_detail(const char *text)
{
    const char *const detailed[] = {
        "详细讲", "详细说", "详细回答", "详细解释", "详细介绍", "详细一点", "详细点", "详细些", "仔细讲",
        "展开讲", "展开说", "展开解释", "展开一点", "讲长一点", "说长一点", "讲长点", "说长点",
        "多讲一点", "多说一点", "多讲点", "多说点", "多讲几句", "多说几句", "讲完整", "完整地讲",
        "长故事", "长一点的故事", NULL,
    };
    return mentions(text, detailed);
}

static bool hardware_question(const char *text)
{
    const char *const words[] = {"哪边", "哪一边", "哪侧", "方向", "我在哪", "听见我", "左边", "右边", "前面", "后面",
        "前方", "后方", "离你", "离我", "多远", "多近", "距离", "厘米", "障碍", "电机", "轮子",
        "音量", "声音多大", "速度", "档位", "能动", "走得", NULL};
    return mentions(text, words);
}

static bool wants_story(const char *text, bool following)
{
    static const char *const decline[] = {
        "不想听故事", "不要讲故事", "别讲故事", "不讲故事", "不要再讲", "别再讲", "不听了",
        "不要继续讲", "别继续讲", "不想听了", "不讲了", "别讲了", "不要讲刚才", NULL,
    };
    return (intent_story_topic(text) || (following && intent_story_followup(text))) && !mentions(text, decline);
}

static bool add_context(cJSON *messages, const char *text, bool *with_hardware, bool *story)
{
    const char *const place_words[] = {"地图", "地点", "导航", "起点", "哪里", "在哪", "位置", "标记", NULL};
    const char *const followup_words[] = {"那", "现在", "呢", "这次", "刚才", "还", "再", NULL};
    bool ok = true;
    bool refers_back = strlen(text) <= 48 && mentions(text, followup_words);
    if (!*story && mentions(text, place_words)) {
        char map[350];
        nav_prompt_context(map, sizeof(map));
        if (!message(messages, "system", map)) return false;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    if (memory && memory->note[0]) ok = message(messages, "system", memory->note);
    if (ok && robot_config.profile[0]) ok = message(messages, "system", robot_config.profile);
    if (memory && robot_config.history) {
        uint32_t offset = memory->count > SEND_TURNS ? memory->count - SEND_TURNS : 0;
        bool last_story = false;
        for (uint32_t i = offset; ok && i < memory->count; ++i) {
            uint32_t index = (memory->first + i) % MAX_TURNS;
            const dialog_row_t *row = &memory->rows[index];
            ok = message(messages, "user", row->user) && message(messages, "assistant", row->reply);
            last_story = wants_story(row->user, last_story);
            if (refers_back) *with_hardware |= hardware_question(row->user);
        }
        if (last_story) *story = wants_story(text, true);
    }
    xSemaphoreGive(lock);
    return ok;
}

const char *voice_pace_name(voice_pace_t pace)
{
    switch (pace) {
        case PACE_SLOW: return "slow";
        case PACE_FAST: return "fast";
        case PACE_NORMAL:
        case PACE_CURRENT: return "normal";
    }
    return "normal";
}

cJSON *harness_hardware_json(const hardware_context_t *hardware)
{
    cJSON *json = cJSON_CreateObject();
    if (!json) return NULL;
    bool ok = hardware->chassis.valid && hardware->chassis.cm > 0 ?
        cJSON_AddNumberToObject(json, "front_cm", hardware->chassis.cm) != NULL :
        cJSON_AddNullToObject(json, "front_cm") != NULL;
    ok = ok && cJSON_AddStringToObject(json, "speech_direction", direction_name(hardware->speech_direction)) &&
        cJSON_AddBoolToObject(json, "front_blocked", hardware->chassis.blocked) &&
        cJSON_AddStringToObject(json, "front_sonar", sonar_state_name(hardware->chassis.sonar)) &&
        cJSON_AddBoolToObject(json, "motors_armed", hardware->chassis.armed) &&
        cJSON_AddBoolToObject(json, "moving", hardware->chassis.moving) &&
        cJSON_AddNumberToObject(json, "volume_percent", hardware->volume) &&
        cJSON_AddNumberToObject(json, "max_motor_pwm", hardware->max_pwm) &&
        cJSON_AddStringToObject(json, "voice_pace", voice_pace_name(hardware->pace));
    if (!ok) {
        cJSON_Delete(json);
        return NULL;
    }
    return json;
}

char *harness_request(const char *text, bool action_only, bool include_context, bool streamed,
                      const hardware_context_t *hardware)
{
    cJSON *body = cJSON_CreateObject();
    if (!body) return NULL;
    cJSON *messages = cJSON_AddArrayToObject(body, "messages");
    bool ok = messages && cJSON_AddStringToObject(body, "model", "deepseek-flash") &&
        cJSON_AddBoolToObject(body, "stream", streamed) &&
        cJSON_AddStringToObject(cJSON_AddObjectToObject(body, "thinking"), "type", "disabled");
    if (ok && streamed) ok = cJSON_AddTrueToObject(cJSON_AddObjectToObject(body, "stream_options"), "include_usage") != NULL;
    if (ok && !streamed) ok = cJSON_AddStringToObject(cJSON_AddObjectToObject(body, "response_format"), "type", "json_object") != NULL;
    if (ok) ok = message(messages, "system", action_only ? ACTION_PROMPT : PROMPT);
    if (ok && !action_only) {
        if (!streamed) ok = message(messages, "system", "用 JSON 返回 {\"reply\":\"要念的话\"}。");
        bool story = wants_story(text, false);
        bool with_hardware = hardware_question(text);
        if (ok && include_context) ok = add_context(messages, text, &with_hardware, &story);
        if (ok && with_hardware && hardware && !story) {
            cJSON *snapshot = harness_hardware_json(hardware);
            char *reading = snapshot ? cJSON_PrintUnformatted(snapshot) : NULL;
            ok = reading && message(messages, "system", HARDWARE_PROMPT) && message(messages, "system", reading);
            cJSON_free(reading);
            cJSON_Delete(snapshot);
        }
        if (ok) ok = message(messages, "system", story ? STORY_PROMPT : CHAT_PROMPT);
        if (ok && requests_brief(text)) {
            ok = message(messages, "system", "这次她想听短一点的，挑最有意思的部分，说完就好。");
        } else if (ok && requests_detail(text)) {
            ok = message(messages, "system", "这次她想多听一点，可以多讲些有趣的细节，记得把话讲完。");
        }
    }
    char *rendered = ok && message(messages, "user", text) ? cJSON_PrintUnformatted(body) : NULL;
    cJSON_Delete(body);
    return rendered;
}

bool harness_add_turn(const char *user, const char *reply)
{
    if (!robot_config.history) return true;
    if (!memory || !user || !*user || !reply || !*reply ||
        strlen(user) >= sizeof(memory->rows[0].user) || strlen(reply) >= ROVER_REPLY_BYTES) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    unsigned first = memory->first, count = memory->count;
    unsigned index = (first + count) % MAX_TURNS;
    dialog_row_t *previous = NULL;
    if (count == MAX_TURNS) {
        previous = heap_caps_malloc_prefer(sizeof(*previous), 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
        if (!previous) { xSemaphoreGive(lock); return false; }
        *previous = memory->rows[index];
        memory->first = (first + 1) % MAX_TURNS;
    } else ++memory->count;
    strcpy(memory->rows[index].user, user);
    strcpy(memory->rows[index].reply, reply);
    bool ok = save();
    if (!ok) {
        if (previous) memory->rows[index] = *previous;
        memory->first = first;
        memory->count = count;
    }
    free(previous);
    xSemaphoreGive(lock);
    return ok;
}

bool harness_remember(const char *note)
{
    if (!memory) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    char previous[sizeof(memory->note)];
    memcpy(previous, memory->note, sizeof(previous));
    text_copy(memory->note, sizeof(memory->note), note);
    bool ok = save();
    if (!ok) memcpy(memory->note, previous, sizeof(previous));
    xSemaphoreGive(lock);
    return ok;
}

bool harness_clear(bool include_note)
{
    if (!memory) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    uint32_t first = memory->first, count = memory->count;
    char saved = memory->note[0];
    memory->first = memory->count = 0;
    if (include_note) memory->note[0] = 0;
    bool ok = save();
    if (!ok) {
        memory->first = first;
        memory->count = count;
        memory->note[0] = saved;
    } else {
        memset(memory->rows, 0, sizeof(memory->rows));
        if (include_note) memset(memory->note, 0, sizeof(memory->note));
    }
    xSemaphoreGive(lock);
    return ok;
}

cJSON *harness_json(void)
{
    cJSON *json = cJSON_CreateObject();
    if (!json) return NULL;
    cJSON *turns = cJSON_AddArrayToObject(json, "turns");
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = turns && cJSON_AddStringToObject(json, "note", memory ? memory->note : "") &&
              cJSON_AddBoolToObject(json, "available", memory != NULL);
    for (uint32_t i = 0; ok && memory && i < memory->count; ++i) {
        uint32_t index = (memory->first + i) % MAX_TURNS;
        cJSON *turn = cJSON_CreateObject();
        ok = turn && cJSON_AddStringToObject(turn, "user", memory->rows[index].user) &&
             cJSON_AddStringToObject(turn, "reply", memory->rows[index].reply) && cJSON_AddItemToArray(turns, turn);
        if (!ok) cJSON_Delete(turn);
    }
    xSemaphoreGive(lock);
    if (!ok) {
        cJSON_Delete(json);
        return NULL;
    }
    return json;
}
