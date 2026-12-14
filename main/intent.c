#include "intent.h"
#include <ctype.h>
#include <string.h>

void text_copy(char *target, size_t length, const char *source)
{
    if (length == 0) return;
    if (!source) source = "";
    size_t count = strnlen(source, length);
    if (count == length) {
        count = length - 1;
        while (count && ((unsigned char)source[count] & 0xc0) == 0x80) --count;
    }
    memcpy(target, source, count);
    target[count] = 0;
}

static size_t punctuation(const char *text)
{
    const char *symbols[] = {"。", "，", "、", "！", "？", "；", "：", "　"};
    for (size_t i = 0; i < sizeof(symbols) / sizeof(symbols[0]); ++i) {
        if (!strncmp(text, symbols[i], 3)) return 3;
    }
    unsigned char c = (unsigned char)*text;
    return c < 128 && (isspace(c) || ispunct(c)) ? 1 : 0;
}

static bool in(const char *value, const char *const *choices)
{
    for (int i = 0; choices[i]; ++i) {
        if (!strcmp(value, choices[i])) return true;
    }
    return false;
}

static const char *consume(const char *text, const char *prefix)
{
    size_t length = strlen(prefix);
    return strncmp(text, prefix, length) == 0 ? text + length : NULL;
}

static size_t pause_separator(const char *text)
{
    if (*text == ',') return 1;
    return !strncmp(text, "，", 3) || !strncmp(text, "、", 3) ? 3 : 0;
}

static const char *match_phrase(const char *text, const char *phrase)
{
    if (!phrase || !*phrase) return NULL;
    bool started = false;
    size_t pause;
    while (*phrase) {
        while ((pause = pause_separator(phrase)) != 0) phrase += pause;
        if (!*phrase) break;
        if (started) while ((pause = pause_separator(text)) != 0) text += pause;
        unsigned char p = (unsigned char)*phrase++;
        unsigned char t = (unsigned char)*text;
        if (!t || (t < 128 ? tolower(t) : t) != (p < 128 ? tolower(p) : p)) return NULL;
        ++text;
        started = true;
    }
    return started ? text : NULL;
}

static const char *drop_wake_prefix(const char *text, const wake_option_t *option)
{
    if (!option) return text;
    const char *after = NULL;
    // Some ASR spellings extend the display name (e.g. 星宝儿), so try aliases first.
    for (size_t i = 0; i < sizeof(option->aliases) / sizeof(option->aliases[0]); ++i) {
        after = match_phrase(text, option->aliases[i]);
        if (after) break;
    }
    if (!after) after = match_phrase(text, option->phrase);
    if (!after) return text;
    size_t skip;
    while ((skip = pause_separator(after)) != 0) after += skip;
    if (!strncmp(after, "。", 3) || !strncmp(after, "！", 3)) after += 3;
    else if (*after == '.' || *after == '!') ++after;
    while ((skip = pause_separator(after)) != 0) after += skip;
    return after;
}

static bool short_suffix(const char *suffix)
{
    const char *const allowed[] = {"", "吧", "一下", "一点", "一点点", "一步", "一点吧", "一下吧", NULL};
    return in(suffix, allowed);
}

static bool drive_suffix(const char *suffix, bool amount_required)
{
    static const char *const amounts[] = {
        "一小步", "一点儿", "一点点", "一下子", "一点", "一下", "一步", NULL,
    };
    static const char *const endings[] = {"", "吧", "呀", "哦", "好吗", "好不好", "可以吗", "行吗", "吗", NULL};
    for (size_t i = 0; amounts[i]; ++i) {
        const char *after = consume(suffix, amounts[i]);
        if (after) return in(after, endings);
    }
    return !amount_required && in(suffix, endings);
}

static const struct { const char *phrase; voice_pace_t pace; } pace_words[] = {
    {"慢一点", PACE_SLOW}, {"慢一些", PACE_SLOW}, {"慢点", PACE_SLOW}, {"慢慢地", PACE_SLOW}, {"慢慢", PACE_SLOW},
    {"慢速", PACE_SLOW}, {"快一点", PACE_FAST}, {"快一些", PACE_FAST}, {"快点", PACE_FAST},
    {"快速", PACE_FAST}, {"正常速度", PACE_NORMAL}, {"恢复正常速度", PACE_NORMAL},
    {"减速", PACE_SLOW}, {"降速", PACE_SLOW}, {"加速", PACE_FAST}, {"提速", PACE_FAST},
};

static voice_pace_t pace_word(const char *text, const char **rest)
{
    for (size_t i = 0; i < sizeof(pace_words) / sizeof(pace_words[0]); ++i) {
        const char *end = consume(text, pace_words[i].phrase);
        if (end) {
            *rest = end;
            return pace_words[i].pace;
        }
    }
    *rest = text;
    return PACE_CURRENT;
}

static bool unspecified_travel(const char *text)
{
    static const char *const requests[] = {
        "过来", "往这边走", "往那边走", "开过来", "走过来", "靠过来", "靠近我", "往我这边走", "向我这边走",
        "朝我这边走", "往我这边开", "向我这边开", "朝我这边开", "往我这边来",
        "向我这边来", "朝我这边来", "到我这边来", "来我这边", "来我这里", "来我这儿",
        "到我这里", "到我这儿", "到我这边", "开到我这边来", "开到我这边",
        "走到我这边来", "走到我这边", "到我身边来", "走到我身边", "朝我走", "向我走", NULL,
    };
    for (size_t i = 0; requests[i]; ++i) {
        const char *rest = consume(text, requests[i]);
        if (rest && drive_suffix(rest, false)) return true;
    }
    return false;
}

static bool obstacle_limit(const char *text)
{
    static const char *const limits[] = {"直到遇到障碍", "直到遇到障碍物", "直到有障碍", "直到碰到障碍",
        "遇到障碍就停", "遇到障碍再停", "遇到障碍物再停", "遇到东西再停", "有东西挡住再停",
        "遇到障碍物停下来", "遇到障碍就停下来", "遇到障碍物就停下来",
        "遇到障碍停下来", "遇到障碍为止", "直到遇到障碍物为止", "遇到障碍停车为止", "遇到障碍物停车为止", "遇到障碍停车", "遇到障碍物就停车",
        "遇到障碍物就停", "遇到东西就停", "遇到障碍就停车", "碰到障碍就停", "有障碍就停", NULL};
    return in(text, limits);
}

static bool sustain_request(const char *text)
{
    static const char *const explicit[] = {"直走别停", "一直走", "一直走吧", "一直直走", "直走", "向前直走", "往前直走", "直行", NULL};
    static const char *const durations[] = {"一直", "持续", "不停地", "继续", NULL};
    static const char *const forward[] = {"往前走", "向前走", "朝前走", "向前开", "往前开", "朝前开",
        "往前", "向前", "前进", "直走", "直行", NULL};
    if (in(text, explicit)) return true;
    const char *head = text;
    for (size_t i = 0; durations[i]; ++i) {
        const char *after = consume(text, durations[i]);
        if (after) { head = after; break; }
    }
    for (size_t i = 0; forward[i]; ++i) {
        const char *tail = consume(head, forward[i]);
        if (!tail) continue;
        if (head != text && (!*tail || !strcmp(tail, "吧"))) return true;
        size_t separator = pause_separator(tail);
        if (obstacle_limit(tail + separator)) return true;
    }
    return false;
}

// Only a complete direction + travel verb can start continuous travel.
// Consume optional ordering and speed words without searching inside a story.
static const char *take_word(const char *text, const char *const *words)
{
    for (size_t i = 0; words[i]; ++i) {
        const char *end = consume(text, words[i]);
        if (end) return end;
    }
    return text;
}

static bool side_travel(const char *text, voice_pace_t pace, intent_t *out)
{
    static const char *const durations[] = {"一直", "持续", "继续", NULL};
    static const char *const towards[] = {"向", "往", "朝", NULL};
    static const char *const pivots[] = {"转弯", "转", "拐", NULL};
    static const char *const next[] = {"然后再", "然后", "接着", "再", NULL};
    static const char *const verbs[] = {"往前走", "向前走", "往前开", "向前开", "直走", "前进",
        "直行", "前行", "行驶", "走过去", "开过去", "走", "开", "挪", NULL};
    text = take_word(text, durations);
    const char *side = take_word(text, towards);
    const char *rest = consume(side, "左");
    action_t action = rest ? LEFT : RIGHT;
    if (!rest) rest = consume(side, "右");
    if (!rest) return false;
    const char *edge = consume(rest, "手边");
    if (!edge) edge = consume(rest, "边");
    if (edge) rest = edge;
    const char *p = take_word(rest, pivots);
    bool pivot = p != rest;
    if (!pivot && text == side && !edge) return false;
    if (pivot) {
        static const char *const angle[] = {"九十度", "90度", "90°", NULL};
        p = take_word(p, angle);
        p += pause_separator(p);
        p = take_word(p, next);
    }
    p = take_word(p, durations);
    voice_pace_t inner = pace_word(p, &p);
    if (pace && inner) return false;
    p = take_word(p, durations);
    const char *tail = take_word(p, verbs);
    if (tail == p) return false;
    voice_pace_t after = pace_word(tail, &tail);
    if (after && (inner || pace)) return false;
    bool fine = drive_suffix(tail, true);
    if (fine && pivot) return false;
    if (!fine && (!strncmp(p, "挪", 3) || (!drive_suffix(tail, false) &&
        !obstacle_limit(tail + pause_separator(tail))))) return false;
    *out = (intent_t){.type = fine ? INTENT_DRIVE : INTENT_TRAVEL, .action = action,
        .move = fine ? VOICE_MOVE_FINE : 0, .direct = true,
        .pace = pace ? pace : inner ? inner : after};
    return true;
}

// A bare direction is actionable only in the immediately following dialogue turn.
intent_t intent_direction_reply(const char *text, uint32_t asked, uint32_t turn, bool followup,
                                motion_feedback_t prompt)
{
    static const struct { const char *word; action_t side; } options[] = {
        {"左边", LEFT}, {"右边", RIGHT}, {"前面", FORWARD}, {"前边", FORWARD},
        {"左", LEFT}, {"右", RIGHT}, {"前方", FORWARD},
    };
    if (!followup || !asked || !turn || turn != asked + 1 || !text ||
        (prompt != MOTION_FEEDBACK_DIRECTION && prompt != MOTION_FEEDBACK_TURN)) return (intent_t){0};
    for (size_t i = 0; i < sizeof(options) / sizeof(options[0]); i++) {
        const char *p = consume(text, options[i].word);
        if (!p) continue;
        if (consume(p, "吧") || consume(p, "呀") || consume(p, "啊") || consume(p, "啦")) p += 3;
        static const char *const endings[] = {"", "。", "！", "!", ".", "，", ",", NULL};
        if (!in(p, endings)) continue;
        if (prompt == MOTION_FEEDBACK_TURN) {
            if (options[i].side == FORWARD) return (intent_t){0};
            return (intent_t){.type = INTENT_DRIVE, .action = options[i].side, .direct = true};
        }
        return (intent_t){.type = options[i].side == FORWARD ? INTENT_SUSTAIN_FORWARD : INTENT_TRAVEL,
                          .action = options[i].side, .direct = true};
    }
    return (intent_t){0};
}

static void drive_intent(const char *text, intent_t *intent)
{
    static const char *const lead_ins[] = {
        "能不能", "可不可以", "可以", "能", "麻烦你", "帮我", "给我", "请", "再", "先", NULL,
    };
    for (int i = 0; i < 3; ++i) {
        const char *after = NULL;
        for (size_t j = 0; lead_ins[j] && !after; ++j) after = consume(text, lead_ins[j]);
        if (!after) break;
        text = after;
        size_t skip;
        while ((skip = pause_separator(text)) != 0) text += skip;
    }
    const char *drive;
    voice_pace_t prefix_pace = pace_word(text, &drive);
    if (sustain_request(drive)) {
        *intent = (intent_t){.type = INTENT_SUSTAIN_FORWARD, .action = FORWARD, .direct = true, .pace = prefix_pace};
        return;
    }
    if (side_travel(drive, prefix_pace, intent)) return;
    // Location alone is descriptive. Require a complete invitation as well.
    static const struct { const char *prefix; action_t side; } locations[] = {
        {"我在你左边", LEFT}, {"我在你的左边", LEFT}, {"我在你左手边", LEFT},
        {"我在你右边", RIGHT}, {"我在你的右边", RIGHT}, {"我在你右手边", RIGHT},
        {"我在你前面", FORWARD}, {"我在你正前方", FORWARD}, {"我在车头前面", FORWARD},
    };
    for (size_t i = 0; i < sizeof(locations) / sizeof(locations[0]); ++i) {
        const char *request = consume(drive, locations[i].prefix);
        if (!request) continue;
        request += pause_separator(request);
        const char *you = consume(request, "你");
        static const char *const invitations[] = {"过来", "过来吧", "开过来", "走过来", "往我这边走", NULL};
        if (in(you ? you : request, invitations)) {
            action_t side = locations[i].side;
            *intent = (intent_t){.type = side == FORWARD ? INTENT_SUSTAIN_FORWARD : INTENT_TRAVEL,
                .action = side, .direct = true, .pace = prefix_pace};
        }
        return;
    }
    if (unspecified_travel(drive)) {
        *intent = (intent_t){.feedback = MOTION_FEEDBACK_DIRECTION, .direct = true};
        return;
    }
    const char *heading = consume(drive, "沿着车头");
    if (!heading) heading = consume(drive, "顺着车头");
    if (heading) {
        const char *direction = consume(heading, "的方向");
        if (!direction) direction = consume(heading, "那边");
        const char *const verbs[] = {"走", "开", "挪", "移", "过", NULL};
        for (size_t i = 0; verbs[i]; ++i) {
            const char *amount = consume(direction ? direction : heading, verbs[i]);
            if (amount && drive_suffix(amount, true)) {
                *intent = (intent_t){.type = INTENT_DRIVE, .action = FORWARD, .pace = prefix_pace,
                                     .move = VOICE_MOVE_FINE, .direct = true};
                return;
            }
        }
    }
    static const struct { const char *phrase; action_t action; } moves[] = {
        {"前进", FORWARD}, {"往前", FORWARD}, {"向前", FORWARD}, {"朝前", FORWARD},
        {"往前走", FORWARD}, {"向前走", FORWARD}, {"往前开", FORWARD}, {"向前开", FORWARD},
        {"往前挪", FORWARD}, {"向前挪", FORWARD}, {"朝前走", FORWARD}, {"朝前开", FORWARD},
        {"后退", BACK}, {"退后", BACK}, {"往后", BACK}, {"向后", BACK}, {"朝后", BACK}, {"倒车", BACK},
        {"往后走", BACK}, {"向后走", BACK}, {"往后退", BACK}, {"向后退", BACK},
        {"往后倒", BACK}, {"往后挪", BACK}, {"退", BACK},
        {"左转", LEFT}, {"向左转", LEFT}, {"往左转", LEFT}, {"左拐", LEFT},
        {"朝左转", LEFT}, {"朝左边转", LEFT}, {"往左边转", LEFT},
        {"向左", LEFT}, {"往左", LEFT}, {"朝左", LEFT},
        {"右转", RIGHT}, {"向右转", RIGHT}, {"往右转", RIGHT}, {"右拐", RIGHT},
        {"朝右转", RIGHT}, {"朝右边转", RIGHT}, {"往右边转", RIGHT},
        {"向右", RIGHT}, {"往右", RIGHT}, {"朝右", RIGHT},
        {"扭一扭", WIGGLE}, {"扭一下", WIGGLE}, {"摆一摆", WIGGLE},
    };
    for (size_t i = 0; i < sizeof(moves) / sizeof(moves[0]); ++i) {
        const char *rest = consume(drive, moves[i].phrase);
        if (!rest) continue;
        const char *suffix;
        voice_pace_t suffix_pace = pace_word(rest, &suffix);
        if ((!prefix_pace || !suffix_pace) && drive_suffix(suffix, false)) {
            intent->type = INTENT_DRIVE;
            intent->action = moves[i].action;
            intent->pace = prefix_pace ? prefix_pace : suffix_pace;
            // Test the distance suffix only after consuming pace words like 快一点.
            if (drive_suffix(suffix, true) || strstr(moves[i].phrase, "挪")) intent->move = VOICE_MOVE_FINE;
            intent->direct = true;
            return;
        }
    }
}

static intent_t direct_drive(const char *text)
{
    static const char *const forward[] = {"前进", "前进吧", "前，进", "前,进", "钱进", "往前", "向前", "向前进", "网前", NULL};
    static const char *const backward[] = {"后退", "往后", "向后", "网后", NULL};
    if (sustain_request(text)) return (intent_t){.type = INTENT_SUSTAIN_FORWARD, .action = FORWARD, .direct = true};
    if (in(text, forward)) return (intent_t){.type = INTENT_DRIVE, .action = FORWARD, .direct = true,
                                           .needs_acoustic_forward = true};
    if (in(text, backward)) return (intent_t){.type = INTENT_DRIVE, .action = BACK, .direct = true};
    if (!strcmp(text, "左转")) return (intent_t){.type = INTENT_DRIVE, .action = LEFT, .direct = true};
    if (!strcmp(text, "右转")) return (intent_t){.type = INTENT_DRIVE, .action = RIGHT, .direct = true};
    return (intent_t){.type = INTENT_CHAT};
}

static motion_feedback_t incomplete_or_negated_drive(const char *text, bool question, action_t *refused)
{
    // Match complete short utterances only. An incomplete direction needs clarification.
    static const char *const fragments[] = {
        "走", "这边来", "那边来", "往我这边", "向我这边", "朝我这边",
        "这边走", "那边走", "我这边走", "往这边走", "向这边走", "朝这边走",
        "这边开", "那边开", "往这边开", "朝这边开", "往那边走", "向那边走", "朝那边走", NULL,
    };
    for (size_t i = 0; fragments[i]; ++i) {
        const char *suffix = consume(text, fragments[i]);
        if (suffix && short_suffix(suffix)) return MOTION_FEEDBACK_DIRECTION;
    }

    // “不能往前走吗？” asks about the vehicle. Let the dialogue answer it.
    size_t length = strlen(text);
    if (question || (length >= 3 && (!strcmp(text + length - 3, "吗") ||
                                    !strcmp(text + length - 3, "么")))) return MOTION_FEEDBACK_NONE;
    static const char *const prefixes[] = {
        "我不想让你", "千万别", "千万不要", "我没有让你", "我没让你", "不许你", "先不要", "先别", "不要",
        "不用", "不许", "不准", "不必", "不能", "请勿", "别", NULL,
    };
    for (size_t i = 0; prefixes[i]; ++i) {
        const char *rest = consume(text, prefixes[i]);
        if (!rest) continue;
        intent_t motion = direct_drive(rest);
        if (!motion.direct) drive_intent(rest, &motion);
        if (motion.direct) {
            if (motion.type == INTENT_DRIVE || motion.type == INTENT_SUSTAIN_FORWARD || motion.type == INTENT_TRAVEL) *refused = motion.action;
            return MOTION_FEEDBACK_DECLINED;
        }
        break;
    }
    return MOTION_FEEDBACK_NONE;
}

static intent_t repeated_wake_drive(const char *text, const wake_option_t *wake)
{
    char first[40];
    for (size_t i = 0; text[i] && i < sizeof(first) - 1; ++i) {
        const char *p = text + i;
        size_t sep = (*p == '.' || *p == '!' || *p == '?') ? 1 :
            (!strncmp(p, "。", 3) || !strncmp(p, "！", 3) || !strncmp(p, "？", 3)) ? 3 : 0;
        if (!sep) continue;
        const char *second = drop_wake_prefix(p + sep, wake);
        if (second == p + sep) continue;
        memcpy(first, text, i);
        first[i] = 0;
        intent_t a = direct_drive(first);
        intent_t b = direct_drive(second);
        if (a.direct && b.direct) {
            if (a.type == b.type && a.action == b.action) return a;
            return (intent_t){.type = INTENT_CHAT, .conflicting = true};
        }
    }
    return (intent_t){.type = INTENT_CHAT};
}

static int chinese_digit(const char **text)
{
    static const char *const digits[] = {"零", "一", "二", "三", "四", "五", "六", "七", "八", "九"};
    for (int i = 0; i < 10; ++i) {
        const char *after = consume(*text, digits[i]);
        if (after) {
            *text = after;
            return i;
        }
    }
    return -1;
}

static int volume_number(const char *text)
{
    const char *prefix = consume(text, "百分之");
    if (prefix) text = prefix;
    int value = -1;
    if (*text >= '0' && *text <= '9') {
        value = 0;
        while (*text >= '0' && *text <= '9' && value <= 100) value = value * 10 + *text++ - '0';
    } else if (consume(text, "一百")) {
        value = 100;
        text += strlen("一百");
    } else {
        value = chinese_digit(&text);
        const char *tens = consume(text, "十");
        if (tens) {
            text = tens;
            int units = chinese_digit(&text);
            value = (value < 0 ? 10 : value * 10) + (units < 0 ? 0 : units);
        }
    }
    const char *percent = consume(text, "%");
    if (!percent) percent = consume(text, "％");
    if (percent) text = percent;
    return value >= 0 && value <= 100 && (!*text || !strcmp(text, "吧")) ? value : -1;
}

static void volume_intent(const char *text, intent_t *intent)
{
    const char *const lead_ins[] = {"等一下", "等等", "我说", "帮我", "给我"};
    for (size_t i = 0; i < sizeof(lead_ins) / sizeof(lead_ins[0]); ++i) {
        const char *after = consume(text, lead_ins[i]);
        if (after) {
            text = after;
            size_t skip;
            while ((skip = pause_separator(text)) != 0) text += skip;
        }
    }
    const char *bare = consume(text, "把");
    if (bare) text = bare;
    const char *const louder[] = {"大声一点", "大声点", "声音大一点", "声音大点", "声音调大一点",
        "音量大一点", "音量调大", "音量调大一点", "调大音量", "提高音量", "加大音量", NULL};
    const char *const softer[] = {"小声一点", "小声点", "声音小一点", "声音小点", "声音调小一点",
        "音量小一点", "音量调小", "音量调小一点", "调小音量", "降低音量", NULL};
    if (in(text, louder) || in(text, softer)) {
        intent->type = INTENT_VOLUME_CHANGE;
        intent->volume = in(text, louder) ? 8 : -8;
        return;
    }
    if (!strcmp(text, "静音") || !strcmp(text, "声音关掉") || !strcmp(text, "关闭声音")) {
        intent->type = INTENT_VOLUME_SET;
        intent->volume = 0;
        return;
    }
    if (!strcmp(text, "取消静音") || !strcmp(text, "恢复声音")) {
        intent->type = INTENT_VOLUME_SET;
        intent->volume = SPEAKER_DEFAULT_VOLUME;
        return;
    }
    const char *const maximum[] = {"音量最大", "音量调到最大", "音量调最大", "声音开到最大", "声音调到最大", "最大音量", NULL};
    if (in(text, maximum)) {
        intent->type = INTENT_VOLUME_SET;
        intent->volume = SPEAKER_MAX_VOLUME;
        return;
    }
    const char *target = consume(text, "音量调到");
    if (!target) target = consume(text, "音量设为");
    if (!target) target = consume(text, "音量设置为");
    if (!target) target = consume(text, "声音调到");
    if (!target) target = consume(text, "音量开到");
    if (!target) target = consume(text, "声音开到");
    if (!target) return;
    int number = volume_number(target);
    if (number >= 0) {
        intent->type = INTENT_VOLUME_SET;
        intent->volume = number;
    }
}

// Accept only a complete initial stop clause. A trailing voice in the room
// must not cancel a stop, and a noun such as 停车场 is not a stop command.
static intent_type_t parking_command(const char *text)
{
    static const char *const lock[] = {"急停", "紧急停车", "马上急停", "锁定电机", "关闭电机",
        "关掉电机", "停止电机", "关闭马达", NULL};
    static const char *const stop[] = {"停", "停车", "停下", "停住", "快停", "快停下", "快停下来",
        "停一停", "停一下", "停下来", "先停下", "先停一下", "停止", "停止巡游", "停止导航",
        "停止探索", "结束探索", "停止自由探索", "别动", "不要动", "别走", "别走了",
        "不要走了", "别再开了", "不要再开了", "别再走了", "不要再走了", "别往前走了",
        "别再往前走", "不要再往前走", "别再往前走了", "不要再往前走了", "别再前进了", "不要再前进了", NULL};
    if (!strcmp(text, "等一下")) return INTENT_STOP; // Also a lead-in for volume requests.
    for (int group = 0; group < 2; ++group) {
        const char *const *words = group ? stop : lock;
        for (int i = 0; words[i]; ++i) {
            const char *p = consume(text, words[i]);
            if (!p) continue;
            const char *next;
            while ((next = consume(p, words[i]))) p = next;
            if (consume(p, "吧") || consume(p, "呀") || consume(p, "啦") || consume(p, "啊")) p += 3;
            if (!*p || pause_separator(p) || consume(p, "。") || consume(p, "！") || *p == '.' || *p == '!')
                return group ? INTENT_STOP : INTENT_MOTOR_LOCK;
        }
    }
    return INTENT_CHAT;
}

static bool motion_question(const char *text, bool question_mark)
{
    size_t n = strlen(text);
    if (!question_mark && !strstr(text, "吗") && (n < 3 ||
        (strcmp(text + n - 3, "么") && strcmp(text + n - 3, "呢")))) return false;
    // Retain explicit requests such as 可以再往前挪一点儿吗. Bare questions
    // must not fall through to either short movement or model classification.
    return !strstr(text, "能不能") && !strstr(text, "可以") && !strstr(text, "好吗") &&
           !strstr(text, "行吗") && !strstr(text, "能把");
}

intent_t intent_from_transcript(const char *transcript, const wake_option_t *wake_word)
{
    intent_t result = {.type = INTENT_CHAT, .action = STOP};
    if (!transcript) return result;

    // Preserve punctuation boundaries inside a sentence. Composite commands and
    // quoted/descriptive sentences stay chat unless the whole phrase is supported.
    char normalized[304];
    size_t count = 0;
    while (*transcript && count < sizeof(normalized) - 1) {
        unsigned char c = (unsigned char)*transcript++;
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        normalized[count++] = c < 128 ? (char)tolower(c) : (char)c;
    }
    if (*transcript) return result;
    normalized[count] = 0;
    bool question = strchr(normalized, '?') || strstr(normalized, "？");
    while (count && normalized[count - 1] != '%' && punctuation(normalized + count - 1) == 1) {
        normalized[--count] = 0;
    }
    while (count >= 3 && punctuation(normalized + count - 3) == 3) {
        count -= 3;
        normalized[count] = 0;
    }

    const char *text = drop_wake_prefix(normalized, wake_word);
    if (text != normalized && !*text) return (intent_t){.type = INTENT_REPEAT_WAKE};
    if (text != normalized && !question) {
        intent_t repeated = repeated_wake_drive(text, wake_word);
        if (repeated.direct || repeated.conflicting) return repeated;
    }
    for (int i = 0; i < 4; ++i) {
        const char *next = consume(text, "请");
        if (!next) next = consume(text, "小车");
        if (!next) next = consume(text, "你");
        if (!next) break;
        text = next;
        size_t skip;
        while ((skip = pause_separator(text)) != 0) text += skip;
    }

    const char *const end_dialog[] = {"不聊了", "先不聊了", "退出对话", "结束对话", NULL};
    if (in(text, end_dialog)) { result.type = INTENT_END_DIALOG; return result; }
    result.type = parking_command(text);
    if (result.type != INTENT_CHAT) return result;
    if (motion_question(text, question)) return (intent_t){.conflicting = true};
    const char *const enable[] = {"启动电机", "开启电机", "打开电机", "启用电机", "解锁电机", "打开马达", NULL};
    if (in(text, enable)) { result.type = INTENT_MOTOR_ENABLE; return result; }
    volume_intent(text, &result);
    if (result.type != INTENT_CHAT) return result;

    const char *const roam[] = {"自由探索", "开始自由探索", "自动避障", "自由巡游", "自己走走", "自己去转转", NULL};
    if (in(text, roam)) return (intent_t){.type = INTENT_ROAM, .direct = true};

    const char *const explore[] = {"开始巡游", "自动巡游", "开始建图", "开始探索", "建图", NULL};
    if (in(text, explore)) return (intent_t){.type = INTENT_EXPLORE, .direct = true};

    const char *const home[] = {"返回起点", "回起点", "回到起点", NULL};
    if (in(text, home)) {
        result.type = INTENT_GOTO;
        result.direct = true;
        text_copy(result.argument, sizeof(result.argument), "起点");
        return result;
    }

    const char *const face[] = {"朝我转", "朝我转一下", "转向我", "面向我", "听声转向", NULL};
    if (in(text, face)) return (intent_t){.feedback = MOTION_FEEDBACK_TURN, .direct = true};

    const char *pace_text = consume(text, "开");
    if (!pace_text) pace_text = consume(text, "走");
    if (!pace_text) pace_text = consume(text, "速度调");
    if (!pace_text) pace_text = consume(text, "把速度调");
    if (!pace_text) pace_text = consume(text, "速度");
    if (!pace_text) pace_text = consume(text, "电机");
    const char *pace_rest;
    voice_pace_t chosen = pace_word(pace_text ? pace_text : text, &pace_rest);
    if (chosen && short_suffix(pace_rest)) {
        result.type = INTENT_VOICE_PACE;
        result.pace = chosen;
        return result;
    }
    intent_t direct = direct_drive(text);
    if (direct.direct) return direct;
    drive_intent(text, &result);
    if (result.type != INTENT_CHAT || result.feedback) return result;

    result.feedback = incomplete_or_negated_drive(text, question, &result.action);
    if (result.feedback) return result;

    const char *name = consume(text, "把这里记为");
    if (!name) name = consume(text, "标记这里为");
    if (name && *name && strlen(name) <= 36) result.type = INTENT_MARK;
    else {
        name = consume(text, "导航到");
        if (!name) name = consume(text, "开到");
        if (!name) name = consume(text, "去");
        if (name && *name && strlen(name) <= 36) result.type = INTENT_GOTO;
    }
    if (result.type != INTENT_CHAT) {
        text_copy(result.argument, sizeof(result.argument), name);
        return result;
    }
    name = consume(text, "记住");
    if (name && *name) {
        result.type = INTENT_REMEMBER;
        text_copy(result.argument, sizeof(result.argument), name);
    }
    return result;
}

static bool contains_any(const char *text, const char *const *words)
{
    for (size_t i = 0; words[i]; ++i) {
        if (strstr(text, words[i])) return true;
    }
    return false;
}

// Skip pauses only. Discarding quotation marks here would turn quoted
// commands into actual moves after a clipped wake word.
static const char *skip_wake_pause(const char *p)
{
    while (*p) {
        size_t n = pause_separator(p);
        if (n) p += n;
        else if (consume(p, "。") || consume(p, "！")) p += 3;
        else if (*p == '.' || *p == '!' || isspace((unsigned char)*p)) ++p;
        else break;
    }
    return p;
}

static bool is_parking(intent_t command)
{
    return command.type == INTENT_STOP || command.type == INTENT_MOTOR_LOCK;
}

intent_t intent_from_heard_wake(const char *transcript, const wake_option_t *wake_word)
{
    intent_t result = intent_from_transcript(transcript, wake_word);
    if (result.type != INTENT_CHAT || result.conflicting || result.feedback || !transcript) return result;
    bool xiaozhi = wake_word && wake_word->id == WAKE_ID_XIAOZHI;
    const char *after_wake = drop_wake_prefix(transcript, wake_word);
    if (after_wake != transcript) {
        const char *repeated = drop_wake_prefix(after_wake, wake_word);
        if (xiaozhi) {
            const char *short_name = match_phrase(repeated, "小智");
            if (!short_name) short_name = match_phrase(repeated, "小志");
            if (short_name) repeated = short_name;
        }
        bool second_wake = repeated != after_wake;
        repeated = skip_wake_pause(repeated);
        if (!*repeated) return (intent_t){.type = INTENT_REPEAT_WAKE};
        if (second_wake) {
            intent_t command = intent_from_transcript(repeated, NULL);
            if (command.direct || is_parking(command) || command.feedback) return command;
        }
    }
    if (!xiaozhi) return result;
    // WakeNet already confirmed 小智 in the audio. Handle the observed
    // correction only for an exact local command after a brief greeting.
    static const char *const names[] = {
        "好，小智", "好，小志", "好，小姐", "你好，小姐", "你好，小纸", "您好，小智",
        "小智", "小志", "小子", "晓智", "角质", NULL,
    };
    for (size_t i = 0; names[i]; ++i) {
        const char *after = match_phrase(transcript, names[i]);
        if (!after) continue;
        after = skip_wake_pause(after);
        if (!*after) return (intent_t){.type = INTENT_REPEAT_WAKE};
        intent_t command = intent_from_transcript(after, NULL);
        if (command.direct || is_parking(command) || command.feedback) return command;
    }
    // A trailing wake or stop syllable can survive in the ASR text. Accept
    // only a complete stop command after that fragment.
    const char *clipped_stop = consume(transcript, "智");
    if (!clipped_stop) {
        const char *tail = consume(transcript, "止");
        if (tail && punctuation(tail)) clipped_stop = tail;
    }
    if (clipped_stop) {
        intent_t command = intent_from_transcript(skip_wake_pause(clipped_stop), NULL);
        if (is_parking(command)) return command;
    }
    return result;
}

static const char *const roam_words[] = {"自由探索", "自己走", "自己去转", "自己转", "自己逛", "到处转", "到处逛",
                                        "自由巡游", "自动避障", "遇到障碍就转向", "碰到障碍就绕", "兜一圈", "溜达", "溜一圈", "逛一圈", "散散步", NULL};

static bool definitely_not_action(const char *text)
{
    static const char *const reported_or_composite[] = {
        "刚才让", "如果", "假如", "能说", "学我说", "你说", "说过", "说了", "刚才说", "他说", "她说", "我没说", "说一遍", "命令是", "比如", "例如",
        "然后", "接着再", "之后再", "同时", "还是", "先前进再", "先往前再", "先右转再", "先左转再",
        "怎么", "为什么", "什么", "是不是", "会不会", "多远", "多近", "多快", "有没有",
        "“", "”", "‘", "’", "\"", NULL,
    };
    return contains_any(text, reported_or_composite);
}

static bool negates_action(const char *transcript)
{
    static const char *const negative[] = {
        "不可以", "不要", "别", "不用", "不许", "没让", "并非", "不准", "不想", NULL,
    };
    if (contains_any(transcript, negative)) return true;
    const char *unable = transcript;
    while ((unable = strstr(unable, "不能")) != NULL) {
        if (unable - transcript < 3 || memcmp(unable - 3, "能", 3)) return true;
        unable += strlen("不能");
    }
    return false;
}

bool intent_story_topic(const char *text)
{
    static const char *const words[] = {"故事", "童话", "讲个寓言", "讲一个寓言", NULL};
    return contains_any(text, words);
}

bool intent_story_followup(const char *text)
{
    static const char *const words[] = {
        "接着讲", "接着说", "继续讲", "继续说", "讲下去", "往下讲", "往下说", "再讲一个",
        "再讲个", "再讲一遍", "再讲一次", "再讲一段", "讲长点", "讲长一点", "讲短点", "讲短一点",
        "后来呢", "然后呢", "再后来", "接下来呢", "接着呢", NULL,
    };
    static const char *const another[] = {"再来一个", "再来一个。", "换一个", "换一个。", NULL};
    return contains_any(text, words) || in(text, another);
}

bool intent_model_candidate(const char *transcript, intent_t parsed)
{
    if (!transcript || !*transcript || parsed.conflicting || parsed.feedback ||
        (strstr(transcript, "左") && strstr(transcript, "右")) ||
        definitely_not_action(transcript) || negates_action(transcript) ||
        motion_question(transcript, strchr(transcript, '?') || strstr(transcript, "？"))) return false;
    // A character moving in a story is not a command to the chassis.
    if (parsed.type == INTENT_CHAT && (intent_story_topic(transcript) || intent_story_followup(transcript))) return false;
    // Free conversation can start streaming immediately. Only pay for a
    // separate classifier if the request might actually operate the rover.
    static const char *const actions[] = {
        "前进", "网前", "网后", "退", "前", "后", "左", "右", "车头", "车尾", "挪", "蹭", "摆",
        "扭", "偏", "拐", "转", "行驶", "走", "倒", "刹", "停", "原地", "滑", "开过", "开到",
        "面向", "对着", "看向", "避障", "地图", "建图", "巡游", "导航", "记住", "标记", NULL,
    };
    return parsed.type != INTENT_CHAT || contains_any(transcript, actions) ||
           contains_any(transcript, roam_words);
}

static bool supports_model_motion(const char *text, action_t action)
{
    static const char *const motion[] = {
        "挪", "移动", "走", "行驶", "开一", "开过", "开到", "蹭", "滑", "缩", "倒车", "倒一", "退一", NULL,
    };
    static const char *const turn[] = {"拐", "偏", "摆", "扭", "掉头", "调头", "挪", NULL};
    static const char *const turn_context[] = {"车头", "转一点", "转一下", "转向", "转到", "边转", NULL};
    static const char *const front[] = {"车头", "前面", "前方", "直走", "直行", "向前", "往前", "朝前", NULL};
    static const char *const back[] = {
        "车尾", "车后", "向后", "往后", "后退", "倒车", "往回", "退回", "退一", "倒一", NULL,
    };
    static const char *const direct_front[] = {"前进", "向前", "往前", "朝前", "网前", NULL};
    static const char *const direct_back[] = {"后退", "向后", "往后", "朝后", "网后", "倒一下", NULL};
    static const char *const direct_left[] = {"左转", "朝左", "向左", "往左", NULL};
    static const char *const direct_right[] = {"右转", "朝右", "向右", "往右", NULL};
    static const char *const wiggle[] = {"扭", "摇", "晃", NULL};

    bool moving = contains_any(text, motion);
    bool turning = contains_any(text, turn) || (strstr(text, "转") && contains_any(text, turn_context));
    bool left = strstr(text, "左") != NULL;
    bool right = strstr(text, "右") != NULL;
    switch (action) {
        case FORWARD:
            if (left || right || contains_any(text, back)) return false;
            // A bare command word only counts if the parser recognized the
            // utterance or the whole transcript is a command. A substring
            // after an unrecognized wake or other speech can be an ASR error.
            return in(text, direct_front) || (moving &&
                (contains_any(text, front) || (strstr(text, "往") && strstr(text, "那头"))));
        case BACK:
            return !left && !right && (in(text, direct_back) ||
                (moving && contains_any(text, back)));
        case LEFT:
            return left && !right && (turning || in(text, direct_left));
        case RIGHT:
            return right && !left && (turning || in(text, direct_right));
        case WIGGLE:
            return contains_any(text, wiggle);
        default:
            return false;
    }
}

intent_t intent_from_model(const char *transcript, intent_t parsed, const char *action, const char *pace)
{
    const intent_t no_action = {.type = INTENT_CHAT, .action = STOP};
    if (!action || !intent_model_candidate(transcript, parsed)) return no_action;
    if (!strcmp(action, "stop")) {
        static const char *const stopping[] = {"停", "刹", "原地待", "原地等", NULL};
        return parsed.type == INTENT_STOP || contains_any(transcript, stopping) ?
            (intent_t){.type = INTENT_STOP} : no_action;
    }

    voice_pace_t speed = parsed.pace;
    if (!speed && pace) {
        if (!strcmp(pace, "slow")) speed = PACE_SLOW;
        if (!strcmp(pace, "fast")) speed = PACE_FAST;
        if (!strcmp(pace, "normal")) speed = PACE_NORMAL;
    }
    bool continuous = parsed.type == INTENT_SUSTAIN_FORWARD ||
                      intent_from_transcript(transcript, NULL).type == INTENT_SUSTAIN_FORWARD;
    if (continuous && (!strcmp(action, "forward_until_blocked") || !strcmp(action, "move_forward")) &&
        (parsed.type == INTENT_CHAT || parsed.type == INTENT_SUSTAIN_FORWARD)) {
        // An explicit continuous request must never be reduced to a dot by the model.
        return (intent_t){.type = INTENT_SUSTAIN_FORWARD, .action = FORWARD, .pace = speed};
    }
    if (!strcmp(action, "roam") && (parsed.type == INTENT_CHAT || parsed.type == INTENT_ROAM) &&
        contains_any(transcript, roam_words)) return (intent_t){.type = INTENT_ROAM, .pace = speed};

    static const struct { const char *name; action_t motion; } motions[] = {
        {"move_forward", FORWARD}, {"move_backward", BACK}, {"turn_left", LEFT},
        {"turn_right", RIGHT}, {"happy_wiggle", WIGGLE},
    };
    for (size_t i = 0; i < sizeof(motions) / sizeof(motions[0]); ++i) {
        if (strcmp(action, motions[i].name)) continue;
        action_t motion = motions[i].motion;
        bool recognized = parsed.type == INTENT_DRIVE && parsed.action == motion;
        if (!recognized && (parsed.type != INTENT_CHAT || !supports_model_motion(transcript, motion))) return no_action;
        voice_move_t move = parsed.move;
        if (!recognized) {
            static const char *const small[] = {"一小步", "一下", "稍微", "微调", "挪", "蹭", NULL};
            if (contains_any(transcript, small) || (strstr(transcript, "一点") &&
                !strstr(transcript, "快一点") && !strstr(transcript, "慢一点"))) move = VOICE_MOVE_FINE;
        }
        return (intent_t){.type = INTENT_DRIVE, .action = motion, .pace = speed, .move = move};
    }
    if ((!strcmp(action, "explore") && parsed.type == INTENT_EXPLORE) ||
        (!strcmp(action, "navigate") && parsed.type == INTENT_GOTO) ||
        (!strcmp(action, "mark") && parsed.type == INTENT_MARK) ||
        (!strcmp(action, "remember") && parsed.type == INTENT_REMEMBER)) return parsed;
    return no_action;
}
