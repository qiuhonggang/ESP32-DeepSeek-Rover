#include "audio_wire.h"
#include "barge_in.h"
#include "dialog_window.h"
#include "grid.h"
#include "intent.h"
#include "tts_text.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_grid(void)
{
    grid_t grid = {0};
    cell_pos_t home = {GRID_CENTER, GRID_CENTER};
    cell_pos_t east = grid_offset(home, EAST);
    cell_pos_t goal = grid_offset(east, EAST);
    cell_pos_t next, target;
    grid_set(&grid, home, CELL_FREE);
    grid_observe(&grid, home, EAST, 101, 25, 25);
    assert(grid_get(&grid, east) == CELL_FREE && grid_get(&grid, goal) == CELL_FREE);
    assert(grid_get(&grid, grid_offset(grid_offset(goal, EAST), EAST)) == CELL_BLOCKED);
    assert(grid_get(&grid, grid_offset(home, NORTH)) == CELL_UNKNOWN);
    assert(grid_next_step(&grid, home, &goal, &next, &target));
    assert(grid_equal(next, east) && grid_equal(target, goal));
    grid_observe(&grid, home, EAST, -1, 25, 25);
    assert(grid_get(&grid, east) == CELL_FREE);

    grid_set(&grid, east, CELL_BLOCKED);
    assert(!grid_next_step(&grid, home, &goal, &next, NULL));
    cell_pos_t south = grid_offset(home, SOUTH);
    grid_set(&grid, south, CELL_FREE);
    grid_set(&grid, grid_offset(south, EAST), CELL_FREE);
    grid_set(&grid, grid_offset(goal, SOUTH), CELL_FREE);
    assert(grid_next_step(&grid, home, &goal, &next, NULL) && grid_equal(next, south));
    for (heading_t heading = NORTH; heading <= WEST; ++heading) grid_mark_scanned(&grid, home, heading);
    assert(grid_next_step(&grid, home, NULL, &next, &target));
    assert(grid_equal(next, south) && grid_equal(target, south));
    puts("PASS grid ray, unknown space, obstacle replanning and frontier search");
}

static void test_intent(void)
{
    intent_t left = intent_from_transcript("嗨，乐鑫，请向左转一点。", &wake_options[3]);
    intent_t left_no_pause = intent_from_transcript("嗨乐鑫，请向左转一点。", &wake_options[3]);
    assert(left.type == INTENT_DRIVE && left.action == LEFT);
    assert(left_no_pause.type == INTENT_DRIVE && left_no_pause.action == LEFT);
    assert(intent_from_transcript("别动。", NULL).type == INTENT_STOP);
    assert(intent_from_transcript("嗨小象，向左转一下。", &wake_options[0]).action == LEFT);
    assert(intent_from_transcript("嗨，喵喵，停下。", &wake_options[1]).type == INTENT_STOP);
    assert(intent_from_transcript("Hi, 喵喵，请前进。", &wake_options[1]).action == FORWARD);
    assert(intent_from_transcript("你好，小智，右转。", &wake_options[2]).action == RIGHT);
    assert(intent_from_transcript("小嘉小嘉，前进", &wake_options[8]).action == FORWARD);
    assert(intent_from_transcript("你好星宝儿，停下", &wake_options[11]).type == INTENT_STOP);
    assert(intent_from_transcript("Deep Seek，左转", &wake_options[19]).action == LEFT);
    assert(wake_option_count == 20);
    for (unsigned i = 0; i < wake_option_count; ++i) {
        char speech[100];
        snprintf(speech, sizeof(speech), "%s，右转。", wake_options[i].phrase);
        intent_t motion = intent_from_transcript(speech, &wake_options[i]);
        assert(motion.type == INTENT_DRIVE && motion.action == RIGHT);
    }
    assert(intent_from_transcript("小鸭小鸭，前进", &wake_options[0]).type == INTENT_CHAT);
    assert(intent_from_transcript("不要前进", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("他说左转", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("左转，然后前进", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("\"左转\"", NULL).type == INTENT_CHAT);
    const struct { const char *text; action_t action; voice_pace_t pace; } requests[] = {
        {"往前", FORWARD, PACE_CURRENT}, {"往后！", BACK, PACE_CURRENT},
        {"你好小智，可以再往前挪一点儿吗？", FORWARD, PACE_CURRENT},
        {"小车，帮我往后退一小步吧。", BACK, PACE_CURRENT},
        {"你能不能朝左边转一下？", LEFT, PACE_CURRENT},
        {"麻烦你慢慢往后倒。", BACK, PACE_SLOW},
        {"请朝右边转快一点。", RIGHT, PACE_FAST},
    };
    for (size_t i = 0; i < sizeof(requests) / sizeof(requests[0]); ++i) {
        intent_t move = intent_from_transcript(requests[i].text, &wake_options[2]);
        assert(move.type == INTENT_DRIVE && move.action == requests[i].action && move.pace == requests[i].pace);
    }
    const char *const conversational[] = {
        "往前还是往后？", "不要往后退一点", "往前走会撞到我吗？", "可以告诉我怎么往前走吗？",
        "他说可以往前走吗？", "再往前，然后停下", "往前走十米", "你能往前走多远？",
    };
    for (size_t i = 0; i < sizeof(conversational) / sizeof(conversational[0]); ++i) {
        assert(intent_from_transcript(conversational[i], NULL).type == INTENT_CHAT);
    }
    const intent_t unparsed = {.type = INTENT_CHAT};
    assert(intent_model_candidate("网前", unparsed));
    assert(intent_model_candidate("从这儿往屏幕那头蹭一点", unparsed));
    assert(intent_from_model("从这儿往屏幕那头蹭一点", unparsed, "move_forward", "slow").action == FORWARD);
    assert(!intent_model_candidate("前面有多远", unparsed));
    assert(intent_from_model("在这里溜达一圈", unparsed, "roam", NULL).type == INTENT_ROAM);
    assert(intent_from_model("在附近自己溜一圈吧", unparsed, "roam", NULL).type == INTENT_ROAM);
    assert(intent_from_model("我不想往前", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("沿着身后那边挪一下", unparsed, "move_backward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("你往后退一点，到我身后", unparsed, "move_backward", NULL).action == BACK);
    assert(intent_from_model("你好，小智。前景。", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("好小学前进。", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("听到前进两个字", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("好小学后退。", unparsed, "move_backward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("好小学左转。", unparsed, "turn_left", NULL).type == INTENT_CHAT);
    assert(intent_from_model("好小学右转。", unparsed, "turn_right", NULL).type == INTENT_CHAT);
    assert(intent_from_model("你好小智，前进。", intent_from_heard_wake("你好小智，前进。", &wake_options[2]),
                             "move_forward", NULL).action == FORWARD);
    assert(intent_from_heard_wake("你好小智，前进。", &wake_options[2]).needs_acoustic_forward);
    assert(!intent_from_heard_wake("你好小智，往前走。", &wake_options[2]).needs_acoustic_forward);
    assert(!intent_from_heard_wake("你好小智，后退。", &wake_options[2]).needs_acoustic_forward);
    assert(intent_from_transcript("你好小智，朝左。", &wake_options[2]).action == LEFT);
    assert(intent_from_transcript("你好小智，向右。", &wake_options[2]).action == RIGHT);
    assert(intent_from_transcript("你好小智，朝后。", &wake_options[2]).action == BACK);
    assert(intent_from_model("你好，小智。左边。", unparsed, "turn_left", NULL).type == INTENT_CHAT);
    assert(intent_from_model("你好，小智。右边。", unparsed, "turn_right", NULL).type == INTENT_CHAT);
    assert(intent_from_model("小兔子的后腿", unparsed, "move_backward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("车头前面的东西倒了", unparsed, "move_backward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("左边的门开了", unparsed, "turn_left", NULL).type == INTENT_CHAT);
    assert(intent_from_model("刚才我说了右转", unparsed, "turn_right", NULL).type == INTENT_CHAT);
    assert(intent_from_model("走向正前方一点", unparsed, "move_forward", NULL).action == FORWARD);
    assert(intent_from_model("车头往回缩一点点", unparsed, "move_backward", NULL).action == BACK);
    assert(intent_from_model("能把你的车头偏到我的左手那边吗", unparsed, "turn_left", NULL).action == LEFT);
    assert(intent_from_model("把车头朝右边摆一点", unparsed, "turn_right", NULL).action == RIGHT);
    assert(intent_from_model("把车头朝右边摆一点", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("小兔子", unparsed, "stop", NULL).type == INTENT_CHAT);

    assert(intent_from_model("网前", unparsed, "move_forward", NULL).action == FORWARD);
    assert(intent_from_model("能不能再往后挪挪", unparsed, "move_backward", "slow").pace == PACE_SLOW);
    assert(intent_from_model("现在把车停住", unparsed, "stop", NULL).type == INTENT_STOP);
    assert(intent_from_model("你开过来呀", unparsed, "approach", NULL).type == INTENT_APPROACH);
    assert(intent_from_model("开到我这边", intent_from_transcript("开到我这边", NULL),
                            "approach", NULL).type == INTENT_APPROACH);
    assert(intent_from_model("后退", intent_from_transcript("后退", NULL), "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("他说过来", unparsed, "approach", NULL).type == INTENT_CHAT);
    assert(intent_from_model("你不要往前再问能不能", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("先往前，然后右转", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("往前会不会撞到桌子", unparsed, "move_forward", NULL).type == INTENT_CHAT);
    assert(intent_from_model("前面有什么", unparsed, "approach", NULL).type == INTENT_CHAT);
    assert(intent_from_model("去客厅", unparsed, "navigate", NULL).type == INTENT_CHAT);
    assert(intent_from_model("往后", unparsed, "gpio_write", NULL).type == INTENT_CHAT);
    intent_t forward = intent_from_transcript("前进。", &wake_options[2]);
    assert(forward.type == INTENT_DRIVE && forward.action == FORWARD && forward.direct);
    assert(intent_from_transcript("你好，小智，网前！", &wake_options[2]).direct);
    intent_t continuous = intent_from_transcript("你好小智，一直前进。", &wake_options[2]);
    assert(continuous.type == INTENT_SUSTAIN_FORWARD && continuous.direct);
    assert(intent_from_transcript("你好，小智！", &wake_options[2]).type == INTENT_REPEAT_WAKE);
    assert(intent_from_transcript("你好，小智，前进。", &wake_options[2]).type == INTENT_DRIVE);
    assert(intent_from_transcript("你好，小子，前进。", &wake_options[2]).direct);
    intent_t repeated = intent_from_transcript("你好，小子，前进。你好，小子！前进。", &wake_options[2]);
    assert(repeated.direct && repeated.type == INTENT_DRIVE && repeated.action == FORWARD);
    assert(intent_from_heard_wake("好，小姐前进。", &wake_options[2]).action == FORWARD);
    assert(intent_from_heard_wake("好，小智。", &wake_options[2]).type == INTENT_REPEAT_WAKE);
    assert(intent_from_heard_wake("你好，小智。小智。", &wake_options[2]).type == INTENT_REPEAT_WAKE);
    assert(intent_from_heard_wake("你好，小智。你好小智。", &wake_options[2]).type == INTENT_REPEAT_WAKE);
    assert(intent_from_heard_wake("你好，小智。小智在哪儿？", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("你好，小智。小智，停止。", &wake_options[2]).type == INTENT_STOP);
    assert(intent_from_heard_wake("小智，左转。", &wake_options[2]).action == LEFT);
    assert(intent_from_heard_wake("止，停止。", &wake_options[2]).type == INTENT_STOP);
    assert(intent_from_heard_wake("止，前进。", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("智停车。", &wake_options[2]).type == INTENT_STOP);
    assert(intent_from_heard_wake("智前进。", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("智不要停车。", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("智停车场在哪儿？", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("小智，停止。哎。", &wake_options[2]).type == INTENT_STOP);
    assert(intent_from_heard_wake("你好小智，停车。哎。", &wake_options[2]).type == INTENT_STOP);
    assert(intent_from_heard_wake("小智，前进。哎。", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("小智，不要停止。哎。", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("好，小姐不要前进。", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_heard_wake("好，小姐前进。", &wake_options[0]).type == INTENT_CHAT);
    intent_t relative_move = intent_from_transcript("你好，小智，沿着车头那边过一点儿。", &wake_options[2]);
    assert(relative_move.direct && relative_move.type == INTENT_DRIVE && relative_move.action == FORWARD);
    relative_move = intent_from_transcript("顺着车头的方向挪一小步。", NULL);
    assert(relative_move.direct && relative_move.action == FORWARD);
    assert(intent_from_transcript("不要沿着车头那边过一点儿。", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("沿着车头那边过一点儿再右转。", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("沿着车头那边过吗？", NULL).type == INTENT_CHAT);
    intent_t mixed = intent_from_transcript("你好小智，前进。你好小智，后退。", &wake_options[2]);
    assert(mixed.conflicting && !intent_model_candidate("前进。后退。", mixed));
    assert(intent_from_transcript("他说你好小智", &wake_options[2]).type == INTENT_CHAT);
    assert(intent_from_model("请向前开直到遇到障碍", unparsed, "forward_until_blocked", NULL).type ==
           INTENT_SUSTAIN_FORWARD);
    assert(intent_from_model("前进", forward, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_model("不要一直往前", unparsed, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_model("一直前进然后右转", unparsed, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("前，进。", &wake_options[2]).type == INTENT_DRIVE);
    assert(intent_from_transcript("钱进", &wake_options[2]).direct);
    assert(intent_from_transcript("请一直走", &wake_options[2]).type == INTENT_SUSTAIN_FORWARD);
    assert(intent_from_model("请向前开直到遇到障碍", unparsed, "move_forward", NULL).type ==
           INTENT_SUSTAIN_FORWARD);
    assert(intent_from_transcript("开始自由探索", &wake_options[2]).type == INTENT_ROAM);
    assert(intent_from_model("你自己到处转转吧", unparsed, "roam", NULL).type == INTENT_ROAM);
    assert(intent_from_model("自由探索然后右转", unparsed, "roam", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("停止自由探索", &wake_options[2]).type == INTENT_STOP);
    assert(intent_approach_direction("过来", DIR_CENTER) == DIR_UNKNOWN);
    assert(intent_approach_direction("我在车头前面，过来", DIR_CENTER) == DIR_CENTER);
    assert(intent_approach_direction("我在车头前面，过来", DIR_UNKNOWN) == DIR_CENTER);
    assert(intent_approach_direction("你好，小智，我在你前面开过来。", DIR_UNKNOWN) == DIR_CENTER);
    assert(intent_approach_direction("过来", DIR_UNKNOWN) == DIR_UNKNOWN);
    assert(intent_approach_direction("我在你前面，过来", DIR_LEFT) == DIR_LEFT);
    assert(intent_approach_direction("过来", DIR_LEFT) == DIR_LEFT);
    intent_t quieter = intent_from_transcript("你好小智，小声一点。", &wake_options[2]);
    assert(quieter.type == INTENT_VOLUME_CHANGE && quieter.volume == -8);
    intent_t volume = intent_from_transcript("把音量调到百分之三十五。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 35);
    volume = intent_from_transcript("音量调到30%！", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 30);
    volume = intent_from_transcript("音量调到十％", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 10);
    volume = intent_from_transcript("我说，音量调到2%。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 2);
    volume = intent_from_transcript("你好小智，我说，帮我把音量调到百分之二。", &wake_options[2]);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 2);
    volume = intent_from_transcript("等一下，把音量调到2%。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 2);
    assert(intent_from_transcript("我说，音量调到2%会怎么样？", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("静音", NULL).volume == 0);
    assert(intent_from_transcript("你能告诉我怎么调大音量吗", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("音量调到101%", NULL).type == INTENT_CHAT);
    intent_t slow = intent_from_transcript("走慢一点", NULL);
    assert(slow.type == INTENT_VOICE_PACE && slow.pace == PACE_SLOW);
    intent_t slow_forward = intent_from_transcript("慢一点往前走", NULL);
    assert(slow_forward.type == INTENT_DRIVE && slow_forward.action == FORWARD && slow_forward.pace == PACE_SLOW);
    intent_t fast_back = intent_from_transcript("后退快一点", NULL);
    assert(fast_back.type == INTENT_DRIVE && fast_back.action == BACK && fast_back.pace == PACE_FAST);
    assert(intent_from_transcript("加速右转", NULL).action == RIGHT);
    assert(intent_from_transcript("慢慢左转，然后前进", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("不要快一点后退", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("急停", NULL).type == INTENT_MOTOR_LOCK);
    assert(intent_from_transcript("开启电机", NULL).type == INTENT_MOTOR_ENABLE);
    assert(intent_from_transcript("我在你哪个方向？", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("我离你多远？", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("开始建图！", NULL).type == INTENT_EXPLORE);
    intent_t marker = intent_from_transcript("标记这里为客厅。", NULL);
    assert(marker.type == INTENT_MARK && !strcmp(marker.argument, "客厅"));
    intent_t route = intent_from_transcript("导航到客厅", NULL);
    assert(route.type == INTENT_GOTO && !strcmp(route.argument, "客厅"));
    char small[5];
    text_copy(small, sizeof(small), "你好");
    assert(!strcmp(small, "你"));
    puts("PASS wake prefix, allowlisted motion, named navigation and UTF-8 output");
}

static void test_speech_direction(void)
{
    assert(speech_direction((unsigned[]){0, 2, 0, 0}) == DIR_UNKNOWN);
    assert(speech_direction((unsigned[]){30, 7, 2, 1}) == DIR_LEFT);
    assert(speech_direction((unsigned[]){0, 1, 1, 6}) == DIR_RIGHT);
    assert(speech_direction((unsigned[]){0, 1, 6, 2}) == DIR_CENTER);
    assert(speech_direction((unsigned[]){0, 4, 1, 4}) == DIR_UNKNOWN);
    puts("PASS direction voting rejects sparse or conflicting positions");
}

static void test_microphone_filter(void)
{
    pcm_highpass_t filter = {0};
    int16_t signal[160];
    for (int i = 0; i < 200; ++i) pcm_highpass(&filter, 3000);
    assert(pcm_highpass(&filter, 3000) == 0);
    for (size_t i = 0; i < sizeof(signal) / sizeof(signal[0]); ++i) {
        signal[i] = pcm_highpass(&filter, (i % 16 < 8) ? 4000 : 2000);
    }
    int rms = pcm_rms(signal, sizeof(signal) / sizeof(signal[0]));
    assert(rms >= 930 && rms <= 1060);
    int16_t quiet[] = {500, -500, 500, -500};
    pcm_raise_quiet(quiet, sizeof(quiet) / sizeof(quiet[0]), 280, PCM_GAIN_DEFAULT_Q8);
    assert(quiet[0] == 812 && quiet[1] == -812);
    int16_t background[] = {100, -100, 100, -100};
    pcm_raise_quiet(background, sizeof(background) / sizeof(background[0]), 120, 640);
    assert(background[0] == 100 && background[1] == -100);
    int16_t weak_phrase[] = {150, -150, 150, -150};
    pcm_raise_quiet(weak_phrase, sizeof(weak_phrase) / sizeof(weak_phrase[0]), 120, 640);
    assert(weak_phrase[0] == 375 && weak_phrase[1] == -375);
    assert(voice_wake_gain_floor(&(voice_noise_t){0}) == 280);
    assert(voice_wake_gain_floor(&(voice_noise_t){.count = 16, .rms = 64}) == 160);
    assert(voice_wake_gain_floor(&(voice_noise_t){.count = 16, .rms = 450}) == 280);
    puts("PASS microphone high-pass and bounded weak signal gain");
}

static void test_speech_focus(void)
{
    const speech_observation_t heard[] = {
        {1600, 2}, {1650, 2}, {1400, 3}, {1550, 2}, {1380, 1}, {860, -3},
        {620, -2}, {700, SPEECH_LAG_UNKNOWN}, {0, SPEECH_LAG_UNKNOWN},
    };
    speech_focus_t focus = speech_focus_select(heard, sizeof(heard) / sizeof(heard[0]));
    assert(focus.located && focus.lag == 2 && focus.rms > 1300);
    assert(speech_focus_rejects(focus, (speech_observation_t){1750, -2}, true));
    assert(speech_focus_rejects(focus, (speech_observation_t){1750, -2}, false));
    assert(!speech_focus_rejects(focus, (speech_observation_t){950, 1}, true));
    assert(speech_focus_rejects(focus, (speech_observation_t){330, SPEECH_LAG_UNKNOWN}, true));
    assert(!speech_focus_rejects(focus, (speech_observation_t){330, SPEECH_LAG_UNKNOWN}, false));
    assert(!speech_focus_quiet_tail(focus, (speech_observation_t){330, SPEECH_LAG_UNKNOWN}, 96));
    assert(speech_focus_quiet_tail(focus, (speech_observation_t){330, SPEECH_LAG_UNKNOWN}, 128));
    assert(!speech_focus_quiet_tail(focus, (speech_observation_t){400, 1}, 128));
    assert(!speech_focus_quiet_tail(focus, (speech_observation_t){850, SPEECH_LAG_UNKNOWN}, 128));
    assert(!speech_focus_quiet_tail((speech_focus_t){0}, (speech_observation_t){330, 1}, 256));
    assert(!speech_focus_select(heard + 5, 3).located);
    assert(!speech_focus_rejects((speech_focus_t){0}, (speech_observation_t){1750, -2}, true));
    puts("PASS focus tolerates adjacent microphone lags and rejects voices from another direction");
}

static void test_audio(void)
{
    uint8_t wav[44];
    pcm_wav_header(wav, 32000, 16000);
    assert(!memcmp(wav, "RIFF", 4) && !memcmp(wav + 8, "WAVEfmt ", 8));
    assert(wav[22] == 1 && wav[24] == 0x80 && wav[25] == 0x3e && wav[34] == 16);
    assert(!memcmp(wav + 36, "data", 4) && wav[40] == 0 && wav[41] == 0x7d);
    int16_t half[3];
    const int16_t alternating[] = {1000, -1000, 1000, -1000, 1000, -1000};
    assert(pcm_decimate_by_two(alternating, 6, half) == 3);
    assert(half[0] == 250 && half[1] == 0 && half[2] == -250);
    pcm_wav_header(wav, sizeof(half), 8000);
    assert(wav[24] == 0x40 && wav[25] == 0x1f && wav[40] == sizeof(half));

    const uint8_t pcm[] = {0, 0, 0xb8, 0x0b, 0x70, 0x17, 0x20, 0xd1, 0, 0, 0, 0};
    int16_t continuous[8] = {0}, fragmented[8] = {0};
    pcm_resampler_t all = {0}, stream = {0};
    assert(pcm_resample_24_to_16(&all, pcm, sizeof(pcm), continuous, 8) == 4);
    assert(continuous[0] == 1000 && continuous[1] == 5000 && continuous[2] == -8000);
    size_t count = 0;
    count += pcm_resample_24_to_16(&stream, pcm, 1, fragmented + count, 8 - count);
    count += pcm_resample_24_to_16(&stream, pcm + 1, 5, fragmented + count, 8 - count);
    count += pcm_resample_24_to_16(&stream, pcm + 6, 6, fragmented + count, 8 - count);
    assert(count == 4 && !memcmp(continuous, fragmented, count * 2));
    assert(pcm_resampler_finish(&stream, fragmented) == 0);
    assert(pcm_wake_trim(64000, 768, 16000) == 512u * 32);
    assert(pcm_wake_trim(24000, 768, 16000) == 0);
    assert(pcm_wake_trim(64000, 0, 16000) == 0);
    puts("PASS mono WAV layout and 24 to 16 kHz resampling across odd network reads");

    all = (pcm_resampler_t){0};
    stream = (pcm_resampler_t){0};
    size_t slow_count = pcm_resample_24_to_18(&all, pcm, sizeof(pcm), continuous, 8);
    assert(slow_count == 3);
    assert(continuous[0] == 750 && continuous[1] == 4500 && continuous[2] == -7500);
    slow_count += pcm_resampler_finish_18(&all, continuous + slow_count);
    count = 0;
    for (size_t offset = 0; offset < sizeof(pcm); ++offset) {
        count += pcm_resample_24_to_18(&stream, pcm + offset, 1, fragmented + count, 8 - count);
    }
    count += pcm_resampler_finish_18(&stream, fragmented + count);
    assert(count == 4 && count == slow_count && !memcmp(continuous, fragmented, count * 2));
    uint8_t second[48000] = {0};
    int16_t slowed[18000];
    assert(pcm_resample_24_to_18(&all, second, sizeof(second), slowed, 18000) == 18000);
    puts("PASS slower playback sample count, odd WebSocket boundaries and final samples");
}

static void test_wifi_profiles(void)
{
    wifi_profiles_t saved = {0}, edited = {0};
    assert(wifi_profiles_add(&saved, NULL, "Home", "test-home"));
    assert(wifi_profiles_add(&saved, NULL, "Phone", "test-phone"));
    assert(wifi_profiles_add(&edited, &saved, "Phone", NULL));
    assert(wifi_profiles_add(&edited, &saved, "Home", NULL));
    assert(strcmp(edited.entries[0].password, "test-phone") == 0);
    assert(strcmp(edited.entries[1].password, "test-home") == 0);
    assert(!wifi_profiles_add(&edited, &saved, "Other", NULL));
    assert(!wifi_profiles_add(&edited, NULL, "Phone", "another-pass"));
    assert(!wifi_profiles_add(&edited, NULL, "Other", "short"));
    assert(!wifi_profiles_add(&edited, NULL, "123456789012345678901234567890123", ""));
    assert(wifi_profiles_add(&edited, &saved, "Open", ""));
    assert(wifi_profiles_add(&edited, NULL, "12345678901234567890123456789012", ""));
    assert(wifi_profiles_add(&edited, NULL, "Fifth", "test-fifth"));
    assert(!wifi_profiles_add(&edited, NULL, "Sixth", "test-sixth"));
    puts("PASS Wi-Fi priority edits, credential retention, validation and capacity");
}

static void test_wifi_rotation(void)
{
    wifi_order_t order = {0};
    assert(wifi_order_step(&order, 0, 0, false, false, false) == WIFI_ORDER_WAIT && order.fallback_ap);

    order = (wifi_order_t){0};
    assert(wifi_order_step(&order, 3, 0, false, false, false) == WIFI_ORDER_CONNECT && order.next == 1);
    assert(wifi_order_step(&order, 3, 200, false, false, true) == WIFI_ORDER_CONNECT && order.next == 2);
    assert(wifi_order_step(&order, 3, 800, true, true, false) == WIFI_ORDER_WAIT && !order.fallback_ap);
    assert(wifi_order_step(&order, 3, 900, false, false, true) == WIFI_ORDER_CONNECT && order.next == 1);
    assert(wifi_order_step(&order, 3, 12899, false, false, false) == WIFI_ORDER_WAIT);
    assert(wifi_order_step(&order, 3, 12900, false, false, false) == WIFI_ORDER_RESET_STA);
    assert(wifi_order_step(&order, 3, 12950, false, false, false) == WIFI_ORDER_CONNECT && order.next == 2);
    assert(wifi_order_step(&order, 3, 13500, false, false, true) == WIFI_ORDER_CONNECT && order.next == 3);
    assert(!order.fallback_ap);
    assert(wifi_order_step(&order, 3, 14000, false, false, true) == WIFI_ORDER_WAIT && order.fallback_ap);
    assert(wifi_order_step(&order, 3, 28999, false, false, false) == WIFI_ORDER_WAIT);
    assert(wifi_order_step(&order, 3, 29000, false, false, false) == WIFI_ORDER_CONNECT && order.next == 1);
    assert(wifi_order_step(&order, 3, 29600, true, true, false) == WIFI_ORDER_WAIT && order.fallback_ap);
    assert(wifi_order_step(&order, 3, 35599, true, false, false) == WIFI_ORDER_WAIT && order.fallback_ap);
    assert(wifi_order_step(&order, 3, 35600, true, false, false) == WIFI_ORDER_WAIT && !order.fallback_ap);
    assert(wifi_order_step(&order, 3, 37200, false, true, true) == WIFI_ORDER_CONNECT && order.next == 1);
    puts("PASS ordered Wi-Fi startup, disconnect, timeout, fallback AP and recovery");
}

static void test_dialog_window(void)
{
    for (int round = 0; round < 3; ++round) {
        int64_t opens = (int64_t)round * 20000000 + 250000;
        dialog_window_t window = {.opens_us = opens, .expires_us = opens + DIALOG_WAIT_MS * 1000};
        assert(!dialog_wait_step(&window, opens - 32 * 1000, true, true, 32));
        assert(!dialog_wait_step(&window, opens, false, true, 32));
        assert(!dialog_wait_step(&window, opens + 32000, true, false, 32));
        assert(!dialog_wait_step(&window, opens + 64000, true, true, 32));
        assert(!dialog_wait_step(&window, opens + 96000, true, false, 32));
        assert(!dialog_wait_step(&window, opens + 128000, true, true, 32));
        assert(dialog_wait_step(&window, opens + 160000, true, true, 32));
        assert(!dialog_wait_step(&window, opens + 192000, true, true, 32));
    }
    dialog_window_t quiet = {.opens_us = 250000, .expires_us = 8250000};
    assert(!dialog_wait_step(&quiet, 8249999, true, false, 32) && quiet.expires_us);
    assert(!dialog_wait_step(&quiet, 8250000, true, true, 32) && !quiet.expires_us);
    dialog_voice_t short_voice = {0};
    assert(!dialog_voice_step(&short_voice, true, true, 32, DIALOG_TRIGGER_MS));
    for (int i = 0; i < 3; ++i) assert(!dialog_voice_step(&short_voice, true, false, 32, DIALOG_TRIGGER_MS));
    assert(!dialog_voice_step(&short_voice, true, true, 32, DIALOG_TRIGGER_MS));
    assert(!dialog_voice_step(&short_voice, false, true, 32, DIALOG_TRIGGER_MS));
    assert(!dialog_voice_step(&short_voice, true, true, 32, DIALOG_TRIGGER_MS));
    assert(dialog_voice_step(&short_voice, true, true, 32, DIALOG_TRIGGER_MS));
    dialog_voice_t pending = {0};
    for (int i = 0; i < 3; ++i) assert(!dialog_voice_step(&pending, true, true, 32, 128));
    assert(dialog_voice_step(&pending, true, true, 32, 128));
    voice_noise_t noise = {0};
    assert(voice_noise_gate(&noise, 295) == 295);
    for (int i = 0; i < 48; ++i) voice_noise_sample(&noise, i % 4 ? 765 : 11000);
    assert(noise.rms == 752 && voice_noise_gate(&noise, 295) == 1253);
    assert(voice_capture_gate(&noise, 295, 224) == 902);
    for (int i = 0; i < 48; ++i) voice_noise_sample(&noise, 90);
    assert(noise.rms == 80 && voice_noise_gate(&noise, 295) == 295);
    assert(voice_capture_gate(&noise, 295, 0) == 295);
    assert(voice_capture_gate(&noise, 295, 224) == 168);
    for (int i = 0; i < 48; ++i) voice_noise_sample(&noise, 20);
    assert(noise.rms == 16 && voice_noise_gate(&noise, 295) == 295);
    assert(voice_capture_gate(&noise, 295, 0) == 295);
    assert(voice_capture_gate(&noise, 295, 80) == 64);
    assert(!dialog_rewake_only(false, 0, false));
    assert(dialog_rewake_only(true, 0, false));
    assert(dialog_rewake_only(true, 128, false));
    assert(!dialog_rewake_only(true, 96, true));
    assert(!dialog_rewake_only(true, 416, false)); // Preserve a quiet command appended to the wake word.
    assert(intent_from_transcript("不聊了。", NULL).type == INTENT_END_DIALOG);
    assert(intent_from_transcript("不要结束对话。", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("停下。", NULL).type == INTENT_STOP);
    assert(dialog_capture_silence_ms(true, 192, false) > 800);
    assert(dialog_capture_silence_ms(true, 192, true) == 520);
    assert(dialog_capture_silence_ms(true, 448, false) == 520);
    assert(dialog_capture_silence_ms(false, 192, false) == 520);
    assert(dialog_motion_confirmed(45, 580, 2));
    assert(dialog_motion_confirmed(35, 990, 3));
    assert(!dialog_motion_confirmed(21, 500, 2));
    assert(!dialog_motion_confirmed(24, 480, 2));
    assert(dialog_motion_confirmed(35, 480, 2));
    assert(!dialog_motion_confirmed(17, 500, 2));
    assert(!dialog_motion_confirmed(21, 290, 2));
    assert(!dialog_motion_confirmed(21, 745, 2));
    assert(!dialog_motion_confirmed(21, 500, 3));
    assert(!dialog_motion_confirmed(80, 1136, 2));
    assert(!dialog_motion_confirmed(99, 0, 2));
    assert(dialog_forward_corroboration(75, 1024, 0));
    assert(dialog_forward_corroboration(63, 672, 32));
    assert(!dialog_forward_corroboration(53, 1056, 0));
    assert(dialog_forward_corroboration(93, 1600, 32));
    assert(!dialog_forward_corroboration(93, 1600, 128));
    assert(!dialog_forward_corroboration(93, 0, 0));
    puts("PASS follow-up windows, short utterance, repeated wake and appended command");
}

static void test_barge_in(void)
{
    barge_in_t barge = {0};
    for (int i = 0; i < 24; ++i) {
        barge_in_reference(&barge, i % 2 ? 0 : 1400, 32);
        assert(!barge_in_step(&barge, i < 4 ? 600 : 2500, true, 530, 32));
        assert(!barge.silence_ms);
    }
    // Near-end speech can still start a confirmation over audible playback.
    for (int elapsed = 0; elapsed < BARGE_VOICE_START_MS; elapsed += 32) {
        assert(!barge.silence_ms);
        barge_in_reference(&barge, 1400, 32);
        assert(!barge_in_step(&barge, 4600, true, 530, 32));
    }
    assert(barge.silence_ms);
    barge = (barge_in_t){0};
    for (int i = 0; i < 24; ++i) {
        assert(!barge_in_step(&barge, 460, true, 530, 32));
        assert(!barge.silence_ms);
    }
    // Brief residual echo must not pause playback.
    for (int i = 0; i < 2; ++i) {
        assert(!barge_in_step(&barge, 1300, true, 530, 32) && !barge.silence_ms);
    }
    for (int elapsed = 0; elapsed <= BARGE_VOICE_GAPS_MS; elapsed += 32) {
        assert(!barge_in_step(&barge, 460, true, 530, 32) && !barge.silence_ms);
    }
    assert(!barge.candidate_ms);

    // A sustained candidate can pause for confirmation. Echo and a single
    // tap cannot cancel queued PCM, and a quiet mic resumes it early.
    for (int elapsed = 0; elapsed < BARGE_VOICE_START_MS; elapsed += 32) {
        assert(!barge_in_step(&barge, 1300, true, 530, 32));
    }
    assert(barge.silence_ms);
    for (int i = 0; i < 4; ++i) {
        barge_in_reference(&barge, 600, 32);
        assert(!barge_in_near_mic(&barge));
        assert(!barge_in_step(&barge, 1200, true, 530, 32));
    }
    while (!barge_in_near_mic(&barge)) {
        barge_in_reference(&barge, 0, 32);
        assert(!barge_in_step(&barge, 1200, true, 530, 32));
    }
    assert(!barge_in_step(&barge, 950, true, 530, 32));
    assert(!barge_in_step(&barge, 70, false, 530, 32) && barge.silence_ms);
    assert(!barge_in_step(&barge, 70, false, 530, 32) && !barge.silence_ms);
    assert(barge.retry_ms > 0);

    // A weak syllable between louder ones does not reset the onset. Once the
    // echo has drained, speech below the onset level can confirm recording.
    for (int i = 0; i < 24; ++i) assert(!barge_in_step(&barge, 480, true, 530, 32));
    assert(!barge_in_step(&barge, 1400, true, 530, 32));
    assert(!barge_in_step(&barge, 450, false, 530, 32));
    for (int elapsed = 32; elapsed < BARGE_VOICE_START_MS; elapsed += 32) {
        assert(!barge_in_step(&barge, 1400, true, 530, 32));
    }
    assert(barge.silence_ms);
    while (!barge_in_near_mic(&barge)) {
        barge_in_reference(&barge, 0, 32);
        assert(!barge_in_step(&barge, 1100, false, 530, 32));
    }
    assert(!barge_in_step(&barge, 450, true, 530, 32));
    assert(!barge_in_step(&barge, 420, true, 530, 32));
    assert(barge_in_step(&barge, 400, true, 530, 32));
    puts("PASS speech interruption, echo-only recovery, syllable gaps and quieter confirmation");
}

static void test_tts_segments(void)
{
    const char *story = "你好呀。今天我们去看星星";
    size_t first = strlen("你好呀。");
    assert(tts_text_segment(story, first - 1, false) == 0);
    assert(tts_text_segment(story, first, false) == first);
    assert(tts_text_segment(story, strlen(story), false) == first);
    assert(tts_text_segment(story + first, strlen(story + first), false) == 0);
    assert(tts_text_segment(story + first, strlen(story + first), true) == strlen(story + first));

    const char *pause = "我们今天去看海，";
    assert(tts_text_segment(pause, strlen(pause), false) == strlen(pause));
    assert(tts_text_segment("好呀，", strlen("好呀，"), false) == 0);
    const char *distance = "前面还有12.5厘米。";
    assert(tts_text_segment(distance, strlen("前面还有12."), false) == 0);
    assert(tts_text_segment(distance, strlen(distance), false) == strlen(distance));

    const char *long_line = "一二三四五六七八九十一二三四五六七八九十一二三四五";
    size_t hard = strlen(long_line) - strlen("五");
    assert(tts_text_segment(long_line, hard - 1, false) == 0);
    assert(tts_text_segment(long_line, strlen(long_line), false) == hard);
    puts("PASS TTS incremental sentences, pauses, UTF-8 boundaries, decimals and final tail");
}

static void test_sonar_clearance(void)
{
    assert(sonar_classify(false, 0, false) == SONAR_OPEN);
    assert(sonar_classify(false, 38000, false) == SONAR_OPEN);
    assert(sonar_classify(false, 1160, false) == SONAR_DISTANCE);
    assert(sonar_classify(false, 45, false) == SONAR_FAULT);
    assert(sonar_classify(true, 0, false) == SONAR_FAULT);
    assert(sonar_classify(false, 0, true) == SONAR_FAULT);
    assert(!sonar_obstacle(SONAR_OPEN, -1, 10));
    assert(!sonar_obstacle(SONAR_DISTANCE, 10, 10));
    assert(sonar_obstacle(SONAR_DISTANCE, 9, 10));
    assert(sonar_obstacle(SONAR_DISTANCE, 20, 25));
    assert(!sonar_obstacle(SONAR_PENDING, -1, 10));
    assert(!sonar_obstacle(SONAR_FAULT, -1, 10));
    assert(!sonar_obstacle(SONAR_STALE, 5, 10));
    assert(sonar_approach_clearance(10) == 25);
    assert(sonar_approach_clearance(40) == 48);
    puts("PASS only a fresh distance below the configured threshold flags an obstacle");
}

int main(void)
{
    test_grid();
    test_intent();
    test_speech_direction();
    test_microphone_filter();
    test_speech_focus();
    test_sonar_clearance();
    test_wifi_profiles();
    test_wifi_rotation();
    test_dialog_window();
    test_barge_in();
    test_audio();
    test_tts_segments();
    return 0;
}
