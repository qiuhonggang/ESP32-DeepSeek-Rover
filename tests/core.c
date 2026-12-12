#include "audio_wire.h"
#include "barge_in.h"
#include "dialog_window.h"
#include "gamepad_input.h"
#include "grid.h"
#include "intent.h"
#include "tts_text.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void test_grid(void)
{
    grid_t grid = {0};
    cell_pos_t home = {GRID_CENTER, GRID_CENTER};
    cell_pos_t east = grid_offset(home, EAST);
    cell_pos_t goal = grid_offset(east, EAST);
    static grid_route_workspace_t workspace;
    grid_route_t route;
    grid_travel_time_t travel = {690, 520, 520};
    grid_set(&grid, home, CELL_FREE);
    grid_observe(&grid, home, EAST, 101, 25, 25, false);
    assert(grid_get(&grid, east) == CELL_FREE && grid_get(&grid, goal) == CELL_FREE);
    assert(grid_get(&grid, grid_offset(grid_offset(goal, EAST), EAST)) == CELL_BLOCKED);
    assert(grid_get(&grid, grid_offset(home, NORTH)) == CELL_UNKNOWN);
    assert(grid_find_route(&grid, home, NORTH, &goal, NULL, travel, &workspace, &route));
    assert(grid_equal(route.step, east) && grid_equal(route.target, goal));
    grid_observe(&grid, home, EAST, -1, 25, 25, false);
    assert(grid_get(&grid, east) == CELL_FREE);

    grid_set(&grid, east, CELL_BLOCKED);
    assert(!grid_find_route(&grid, home, NORTH, &goal, NULL, travel, &workspace, &route));
    cell_pos_t south = grid_offset(home, SOUTH);
    grid_set(&grid, south, CELL_FREE);
    grid_set(&grid, grid_offset(south, EAST), CELL_FREE);
    grid_set(&grid, grid_offset(goal, SOUTH), CELL_FREE);
    assert(grid_find_route(&grid, home, NORTH, &goal, NULL, travel, &workspace, &route) && grid_equal(route.step, south));
    for (heading_t heading = NORTH; heading <= WEST; ++heading) grid_mark_scanned(&grid, home, heading);
    assert(grid_find_route(&grid, home, NORTH, NULL, NULL, travel, &workspace, &route));
    assert(grid_equal(route.step, south) && grid_equal(route.target, south));
    grid_t partial = {0};
    cell_pos_t north = grid_offset(home, NORTH);
    grid_set(&partial, home, CELL_FREE);
    grid_set(&partial, north, CELL_FREE);
    grid_set(&partial, east, CELL_FREE);
    grid_set(&partial, south, CELL_BLOCKED);
    grid_set(&partial, grid_offset(home, WEST), CELL_BLOCKED);
    assert(grid_pending_scans(&partial, home, 0) == 0);
    uint8_t skipped[GRID_COUNT] = {0};
    assert(grid_find_route(&partial, home, EAST, NULL, skipped, travel, &workspace, &route));
    assert(grid_equal(route.step, east) && grid_equal(route.target, east));
    skipped[home.y * GRID_SIDE + home.x] = 1u << EAST;
    assert(grid_find_route(&partial, home, EAST, NULL, skipped, travel, &workspace, &route));
    assert(grid_equal(route.step, north) && grid_equal(route.target, north));
    assert(!grid_find_route(&partial, home, EAST, &east, skipped, travel, &workspace, &route));
    grid_set(&partial, east, CELL_BLOCKED);
    grid_observe(&partial, home, EAST, 120, 25, 16, true);
    assert(grid_get(&partial, east) == CELL_BLOCKED && grid_get(&partial, goal) == CELL_UNKNOWN);
    // The eight-step route starts east. Taking ten steps south first costs less with slow turns.
    static const char *const routes[] = {"...##..", "...#...", "....###", "..#....",
                                           ".#.#..#", ".......", ".#.#..."};
    grid_t maze = {0};
    for (int y = 0; y < 7; ++y)
        for (int x = 0; x < 7; ++x)
            if (routes[y][x] == '.') grid_set(&maze, (cell_pos_t){x, y}, CELL_FREE);
    cell_pos_t start = {1, 1}, finish = {5, 5};
    assert(grid_find_route(&maze, start, EAST, &finish, NULL, (grid_travel_time_t){150, 1, 1}, &workspace, &route));
    assert(grid_equal(route.step, grid_offset(start, EAST)));
    assert(grid_find_route(&maze, start, EAST, &finish, NULL, (grid_travel_time_t){150, 600, 600}, &workspace, &route));
    assert(grid_equal(route.step, grid_offset(start, SOUTH)));
    uint8_t visits[GRID_COUNT];
    memset(visits, 1, sizeof(visits));
    memset(skipped, 0, sizeof(skipped));
    visits[finish.y * GRID_SIDE + finish.x] = 0;
    grid_set(&maze, finish, CELL_UNKNOWN);
    assert(grid_find_unvisited(&maze, start, EAST, visits, skipped, (grid_travel_time_t){150, 600, 600}, &workspace, &route));
    assert(grid_equal(route.step, grid_offset(start, SOUTH)) && grid_equal(route.target, finish));
    skipped[start.y * GRID_SIDE + start.x] = 1u << SOUTH;
    assert(grid_find_unvisited(&maze, start, EAST, visits, skipped, travel, &workspace, &route));
    assert(grid_equal(route.step, grid_offset(start, EAST)));
    grid_set(&maze, finish, CELL_BLOCKED);
    assert(!grid_find_unvisited(&maze, start, EAST, visits, skipped, travel, &workspace, &route));
    puts("PASS grid rays, map obstacles, skipped bearings and routing by drive and turn time");
}

static void test_intent(void)
{
    const wake_option_t *xiaozhi = &wake_options[wake_option_index(WAKE_ID_XIAOZHI)];
    const wake_option_t *lexin = &wake_options[wake_option_index(3)];
    intent_t left = intent_from_transcript("嗨，乐鑫，请向左转一点。", lexin);
    intent_t left_no_pause = intent_from_transcript("嗨乐鑫，请向左转一点。", lexin);
    assert(left.type == INTENT_DRIVE && left.action == LEFT);
    assert(left_no_pause.type == INTENT_DRIVE && left_no_pause.action == LEFT);
    assert(intent_from_transcript("别动。", NULL).type == INTENT_STOP);
    assert(intent_from_transcript("Hi, 乐鑫，请前进。", lexin).action == FORWARD);
    assert(intent_from_transcript("你好，小智，右转。", xiaozhi).action == RIGHT);
    assert(intent_from_transcript("小路小路，前进", &wake_options[wake_option_index(5)]).action == FORWARD);
    assert(intent_from_transcript("苗苗同学，停下", &wake_options[wake_option_index(14)]).type == INTENT_STOP);
    assert(intent_from_transcript("嗨小象，前进", xiaozhi).type == INTENT_CHAT);
    const uint32_t kept_ids[] = {2, 3, 4, 5, 14};
    assert(wake_option_count == sizeof(kept_ids) / sizeof(kept_ids[0]));
    for (unsigned id = 0; id < 20; ++id) {
        unsigned expected = 0;
        for (unsigned i = 0; i < wake_option_count; ++i) {
            assert(wake_options[i].id == kept_ids[i]);
            if (kept_ids[i] == id) expected = i;
        }
        assert(wake_option_index(id) == expected);
    }
    assert(wake_option_index(UINT32_MAX) == 0);
    for (unsigned i = 0; i < wake_option_count; ++i) {
        char speech[100];
        snprintf(speech, sizeof(speech), "%s，右转。", wake_options[i].phrase);
        intent_t motion = intent_from_transcript(speech, &wake_options[i]);
        assert(motion.type == INTENT_DRIVE && motion.action == RIGHT);
    }
    assert(intent_from_transcript("小鸭小鸭，前进", xiaozhi).type == INTENT_CHAT);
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
        intent_t move = intent_from_transcript(requests[i].text, xiaozhi);
        assert(move.direct && move.type == INTENT_DRIVE && move.action == requests[i].action && move.pace == requests[i].pace);
    }
    const char *const conversational[] = {
        "往前还是往后？", "不要往后退一点", "往前走会撞到我吗？", "可以告诉我怎么往前走吗？",
        "他说可以往前走吗？", "再往前，然后停下", "往前走十米", "你能往前走多远？",
    };
    for (size_t i = 0; i < sizeof(conversational) / sizeof(conversational[0]); ++i) {
        assert(intent_from_transcript(conversational[i], NULL).type == INTENT_CHAT);
    }
    const intent_t unparsed = {.type = INTENT_CHAT};
    assert(intent_from_transcript("前进", NULL).move == VOICE_MOVE_AUTO);
    assert(intent_from_transcript("往后退一点", NULL).move == VOICE_MOVE_FINE);
    assert(intent_from_transcript("往前走一点", NULL).move == VOICE_MOVE_FINE);
    assert(intent_from_transcript("慢一点左转", NULL).move == VOICE_MOVE_AUTO);
    assert(intent_from_transcript("右转快一点", NULL).move == VOICE_MOVE_AUTO);
    assert(intent_from_transcript("往左转一点", NULL).move == VOICE_MOVE_FINE);
    assert(intent_from_model("把车头往右摆一点", unparsed, "turn_right", "").move == VOICE_MOVE_FINE);
    assert(intent_from_model("别向右转一点", unparsed, "turn_right", "").type == INTENT_CHAT);
    const char *const come_here[] = {
        "往我这边走", "小车，往我这边走吧！", "你好小智，请往我这边走。",
        "你能不能向我这边走一下？", "来我这里", "开到我这边来", "到我身边来", "过来",
        "我在你前面，过来", "我在车头前面，开过来",
    };
    for (size_t i = 0; i < sizeof(come_here) / sizeof(come_here[0]); ++i) {
        intent_t motion = intent_from_heard_wake(come_here[i], xiaozhi);
        assert(motion.direct && motion.type == INTENT_APPROACH);
    }
    const char *const no_approach[] = {
        "不要往我这边走", "他说往我这边走", "过来还是后退", "往我这边走然后右转",
        "往我这边走会不会撞到我", "我没让你过来", "我在你前面", "你能解释为什么过来吗",
    };
    for (size_t i = 0; i < sizeof(no_approach) / sizeof(no_approach[0]); ++i) {
        intent_t parsed = intent_from_transcript(no_approach[i], NULL);
        assert(parsed.type == INTENT_CHAT);
        assert(intent_from_model(no_approach[i], parsed, "approach", NULL).type == INTENT_CHAT);
    }
    const struct { const char *text; motion_feedback_t feedback; } local_feedback[] = {
        {"不要往我这边走", MOTION_FEEDBACK_DECLINED},
        {"你好小智，请不要往前走。", MOTION_FEEDBACK_DECLINED},
        {"我没让你过来", MOTION_FEEDBACK_DECLINED},
        {"你先别再往后退一下。", MOTION_FEEDBACK_DECLINED},
        {"这边走。", MOTION_FEEDBACK_DIRECTION},
        {"你好小智，往这边开吧。", MOTION_FEEDBACK_DIRECTION},
        {"我这边走", MOTION_FEEDBACK_DIRECTION},
        {"往我这边", MOTION_FEEDBACK_DIRECTION},
    };
    for (size_t i = 0; i < sizeof(local_feedback) / sizeof(local_feedback[0]); ++i) {
        const char *text = local_feedback[i].text;
        intent_t parsed = intent_from_heard_wake(text, xiaozhi);
        assert(parsed.type == INTENT_CHAT && !parsed.direct && parsed.feedback == local_feedback[i].feedback);
        assert(!intent_model_candidate(text, parsed));
        assert(intent_from_model(text, parsed, "approach", NULL).type == INTENT_CHAT);
    }
    const char *const no_feedback[] = {
        "为什么不要往我这边走？", "不能往前走吗？", "不能往前走？", "这边走有什么风景？", "不要讲刚才那个故事",
        "这边走还是那边走？", "先往我这边走，然后右转", "别动", "一直走", NULL,
    };
    for (size_t i = 0; no_feedback[i]; ++i)
        assert(intent_from_heard_wake(no_feedback[i], xiaozhi).feedback == MOTION_FEEDBACK_NONE);
    assert(!intent_model_candidate("你不要往前再问能不能", unparsed));
    assert(!intent_model_candidate("不能往前走", unparsed));
    assert(intent_model_candidate("你能不能把车头朝右边摆一点", unparsed));
    assert(!intent_model_candidate("给我讲个小兔子的故事", unparsed));
    const char *story = "小智，讲个小车往前走的故事";
    intent_t in_story = intent_from_heard_wake(story, xiaozhi);
    assert(in_story.type == INTENT_CHAT && !in_story.direct && !intent_model_candidate(story, in_story));
    assert(!intent_model_candidate("接着讲小车往左转的那段", unparsed));
    assert(!intent_model_candidate("后来呢？", unparsed));
    assert(intent_model_candidate("换一个方向往前走", unparsed));
    assert(!intent_model_candidate("今天天气好吗", unparsed));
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
    assert(intent_from_model("你好小智，前进。", intent_from_heard_wake("你好小智，前进。", xiaozhi),
                             "move_forward", NULL).action == FORWARD);
    assert(intent_from_heard_wake("你好小智，前进。", xiaozhi).needs_acoustic_forward);
    assert(!intent_from_heard_wake("你好小智，往前走。", xiaozhi).needs_acoustic_forward);
    assert(!intent_from_heard_wake("你好小智，后退。", xiaozhi).needs_acoustic_forward);
    assert(intent_from_transcript("你好小智，朝左。", xiaozhi).action == LEFT);
    assert(intent_from_transcript("你好小智，向右。", xiaozhi).action == RIGHT);
    assert(intent_from_transcript("你好小智，朝后。", xiaozhi).action == BACK);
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
    intent_t forward = intent_from_transcript("前进。", xiaozhi);
    assert(forward.type == INTENT_DRIVE && forward.action == FORWARD && forward.direct);
    assert(intent_from_transcript("你好，小智，网前！", xiaozhi).direct);
    intent_t continuous = intent_from_transcript("你好小智，一直前进。", xiaozhi);
    assert(continuous.type == INTENT_SUSTAIN_FORWARD && continuous.direct);
    assert(intent_from_transcript("你好，小智！", xiaozhi).type == INTENT_REPEAT_WAKE);
    assert(intent_from_transcript("你好，小智，前进。", xiaozhi).type == INTENT_DRIVE);
    assert(intent_from_transcript("你好，小子，前进。", xiaozhi).direct);
    intent_t repeated = intent_from_transcript("你好，小子，前进。你好，小子！前进。", xiaozhi);
    assert(repeated.direct && repeated.type == INTENT_DRIVE && repeated.action == FORWARD);
    assert(intent_from_heard_wake("好，小姐前进。", xiaozhi).action == FORWARD);
    assert(intent_from_heard_wake("好，小智。", xiaozhi).type == INTENT_REPEAT_WAKE);
    assert(intent_from_heard_wake("你好，小智。小智。", xiaozhi).type == INTENT_REPEAT_WAKE);
    assert(intent_from_heard_wake("你好，小智。你好小智。", xiaozhi).type == INTENT_REPEAT_WAKE);
    assert(intent_from_heard_wake("你好，小智。小智在哪儿？", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("你好，小智。小智，停止。", xiaozhi).type == INTENT_STOP);
    assert(intent_from_heard_wake("小智，左转。", xiaozhi).action == LEFT);
    assert(intent_from_heard_wake("止，停止。", xiaozhi).type == INTENT_STOP);
    assert(intent_from_heard_wake("止，前进。", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("智停车。", xiaozhi).type == INTENT_STOP);
    assert(intent_from_heard_wake("智前进。", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("智不要停车。", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("智停车场在哪儿？", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("小智，停止。哎。", xiaozhi).type == INTENT_STOP);
    assert(intent_from_heard_wake("你好小智，停车。哎。", xiaozhi).type == INTENT_STOP);
    assert(intent_from_heard_wake("小智，前进。哎。", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("小智，不要停止。哎。", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("好，小姐不要前进。", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_heard_wake("好，小姐前进。", lexin).type == INTENT_CHAT);
    intent_t relative_move = intent_from_transcript("你好，小智，沿着车头那边过一点儿。", xiaozhi);
    assert(relative_move.direct && relative_move.type == INTENT_DRIVE && relative_move.action == FORWARD);
    relative_move = intent_from_transcript("顺着车头的方向挪一小步。", NULL);
    assert(relative_move.direct && relative_move.action == FORWARD);
    assert(intent_from_transcript("不要沿着车头那边过一点儿。", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("沿着车头那边过一点儿再右转。", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("沿着车头那边过吗？", NULL).type == INTENT_CHAT);
    intent_t mixed = intent_from_transcript("你好小智，前进。你好小智，后退。", xiaozhi);
    assert(mixed.conflicting && !intent_model_candidate("前进。后退。", mixed));
    assert(intent_from_transcript("他说你好小智", xiaozhi).type == INTENT_CHAT);
    assert(intent_from_model("请向前开直到遇到障碍", unparsed, "forward_until_blocked", NULL).type ==
           INTENT_SUSTAIN_FORWARD);
    assert(intent_from_model("前进", forward, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_model("不要一直往前", unparsed, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_model("一直前进然后右转", unparsed, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("前，进。", xiaozhi).type == INTENT_DRIVE);
    assert(intent_from_transcript("钱进", xiaozhi).direct);
    const char *short_move = "我一直在等你，往前挪一点";
    intent_t checked = intent_from_model(short_move, intent_from_transcript(short_move, NULL), "move_forward", NULL);
    assert(checked.type == INTENT_DRIVE && checked.action == FORWARD);
    assert(intent_from_model(short_move, unparsed, "forward_until_blocked", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("别再开了", NULL).type == INTENT_STOP);
    assert(intent_from_transcript("不要再往前走", NULL).type == INTENT_STOP);
    assert(intent_from_transcript("急停", NULL).type == INTENT_MOTOR_LOCK);
    assert(intent_from_transcript("急停，急停", NULL).type == INTENT_MOTOR_LOCK);
    assert(dialog_forward_needs_asr(2, 300, false, true));
    assert(dialog_forward_needs_asr(3, 470, true, false));
    assert(!dialog_forward_needs_asr(3, 470, false, false));
    assert(!dialog_forward_needs_asr(3, 470, true, true));
    assert(dialog_forward_needs_asr(3, 790, true, true));
    assert(intent_from_transcript("别往前走", NULL).action == FORWARD);
    assert(intent_from_transcript("请一直走", xiaozhi).type == INTENT_SUSTAIN_FORWARD);
    assert(intent_from_model("请向前开直到遇到障碍", unparsed, "move_forward", NULL).type ==
           INTENT_SUSTAIN_FORWARD);
    assert(intent_from_transcript("开始自由探索", xiaozhi).type == INTENT_ROAM);
    assert(intent_from_model("你自己到处转转吧", unparsed, "roam", NULL).type == INTENT_ROAM);
    assert(intent_from_model("自由探索然后右转", unparsed, "roam", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("停止自由探索", xiaozhi).type == INTENT_STOP);
    assert(intent_approach_direction("过来", DIR_CENTER) == DIR_CENTER);
    assert(intent_approach_direction("我在车头前面，过来", DIR_CENTER) == DIR_CENTER);
    assert(intent_approach_direction("我在车头前面，过来", DIR_UNKNOWN) == DIR_CENTER);
    assert(intent_approach_direction("你好，小智，我在你前面开过来。", DIR_UNKNOWN) == DIR_CENTER);
    assert(intent_approach_direction("过来", DIR_UNKNOWN) == DIR_UNKNOWN);
    assert(intent_approach_direction("我在你前面，过来", DIR_LEFT) == DIR_LEFT);
    assert(intent_approach_direction("过来", DIR_LEFT) == DIR_LEFT);
    intent_t quieter = intent_from_transcript("你好小智，小声一点。", xiaozhi);
    assert(quieter.type == INTENT_VOLUME_CHANGE && quieter.volume == -8);
    intent_t volume = intent_from_transcript("把音量调到百分之三十五。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 35);
    volume = intent_from_transcript("音量调到30%！", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 30);
    volume = intent_from_transcript("音量调到十％", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 10);
    volume = intent_from_transcript("我说，音量调到2%。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 2);
    volume = intent_from_transcript("你好小智，我说，帮我把音量调到百分之二。", xiaozhi);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 2);
    volume = intent_from_transcript("等一下，把音量调到2%。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 2);
    assert(intent_from_transcript("我说，音量调到2%会怎么样？", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("静音", NULL).volume == 0);
    volume = intent_from_transcript("把音量调到最大。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 100);
    volume = intent_from_transcript("声音开到100%。", NULL);
    assert(volume.type == INTENT_VOLUME_SET && volume.volume == 100);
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
    assert(intent_from_transcript("急停，急停", NULL).type == INTENT_MOTOR_LOCK);
    assert(dialog_forward_needs_asr(2, 300, false, true));
    assert(dialog_forward_needs_asr(3, 470, true, false));
    assert(!dialog_forward_needs_asr(3, 470, false, false));
    assert(!dialog_forward_needs_asr(3, 470, true, true));
    assert(dialog_forward_needs_asr(3, 790, true, true));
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
    speech_bearing_t b = {0};
    int lags[] = {-1, 0, 1, -1, 0, 1};
    for (unsigned i = 0; i < 6; ++i) speech_bearing_add(&b, 42, 1000000 + i * 32000, lags[i]);
    assert(speech_bearing_lag(&b, 42, 1300000, SPEECH_LAG_UNKNOWN) == 0);
    assert(speech_bearing_lag(&b, 43, 1300000, 0) == SPEECH_LAG_UNKNOWN);
    assert(speech_bearing_lag(&b, 42, 1900000, 0) == SPEECH_LAG_UNKNOWN);
    for (unsigned i = 0; i < 6; ++i) speech_bearing_add(&b, 43, 2000000 + i * 32000, i % 2 ? 3 : -3);
    assert(speech_bearing_lag(&b, 43, 2200000, 0) == SPEECH_LAG_UNKNOWN);
    speech_bearing_add(&b, 43, 2700000, 0);
    speech_bearing_add(&b, 43, 2732000, 0);
    assert(speech_bearing_lag(&b, 43, 2800000, SPEECH_LAG_UNKNOWN) == SPEECH_LAG_UNKNOWN);
    assert(speech_bearing_lag(&b, 43, 2800000, 0) == 0);
    speech_bearing_t side = {0};
    speech_bearing_add(&side, 55, 3000000, -2);
    speech_bearing_add(&side, 55, 3032000, -1);
    assert(speech_approach_lag(&side, 55, 3032000) == SPEECH_LAG_UNKNOWN);
    speech_bearing_add(&side, 55, 3064000, -2);
    assert(speech_bearing_lag(&side, 55, 3064000, SPEECH_LAG_UNKNOWN) == SPEECH_LAG_UNKNOWN);
    assert(speech_approach_lag(&side, 55, 3064000) == -1);
    assert(speech_approach_offset(&side, -1) == -5.0f / 3);
    assert(speech_approach_offset(&side, 0) == 0);
    assert(speech_approach_lag(&side, 55, 4000000) == SPEECH_LAG_UNKNOWN);
    assert(speech_approach_lag(&side, 56, 3064000) == SPEECH_LAG_UNKNOWN);
    side.lag[0] = 2;
    assert(speech_approach_lag(&side, 55, 3064000) == SPEECH_LAG_UNKNOWN);
    assert(speech_approach_offset(&side, -1) == -1.5f);
    puts("PASS direction voting accepts three consistent approach frames and rejects sparse, conflicting or stale positions");
}

static void test_microphone_filter(void)
{
    for (int ms = 16; ms <= 32; ms *= 2) {
        int hold = 0;
        assert(!array_speech_needed(&hold, ms, false, false));
        assert(array_speech_needed(&hold, ms, false, true));
        for (int t = ms; t < ARRAY_SPEECH_HOLD_MS; t += ms) {
            assert(array_speech_needed(&hold, ms, false, false));
        }
        assert(!array_speech_needed(&hold, ms, false, false));
        for (int t = 0; t < 2 * ARRAY_SPEECH_HOLD_MS; t += ms) {
            assert(array_speech_needed(&hold, ms, true, false));
        }
    }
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
    voice_noise_t room = {.count = 16, .rms = 64};
    int wake_floor = voice_wake_gain_floor(&room);
    assert(wake_floor == 104 && voice_noise_gate(&room, 295) == 295);
    voice_noise_t quiet_room = {.count = 16, .rms = 16};
    assert(voice_wake_gain_floor(&quiet_room) == 64);
    assert(!voice_wake_signal_present(&quiet_room, 32) && voice_wake_signal_present(&quiet_room, 52));
    assert(!voice_wake_signal_present(&(voice_noise_t){.count = 16, .rms = 450}, 470));
    voice_noise_t baseline = {0};
    int raised_ms = 0;
    for (int i = 0; i < 16; ++i) voice_noise_sample(&baseline, 16);
    int before_speech = baseline.rms;
    for (int i = 0; i < 48; ++i) {
        if (voice_sample_background(&raised_ms, voice_wake_signal_present(&baseline, 120), 32))
            voice_noise_sample(&baseline, 120);
    }
    assert(baseline.rms == before_speech && baseline.count == 16);
    for (int i = 0; i < 64; ++i) {
        if (voice_sample_background(&raised_ms, voice_wake_signal_present(&baseline, 120), 32))
            voice_noise_sample(&baseline, 120);
    }
    assert(baseline.rms > before_speech);
    assert(voice_sample_background(&raised_ms, false, 32) && !raised_ms);
    int16_t faint_wake[] = {52, -52, 52, -52};
    pcm_raise_wake(faint_wake, sizeof(faint_wake) / sizeof(faint_wake[0]), voice_wake_gain_floor(&quiet_room));
    assert(faint_wake[0] == 71 && faint_wake[1] == -71);
    assert(voice_wake_gain_floor(&(voice_noise_t){.count = 16, .rms = 450}) == 562);
    int16_t distant[] = {120, -120, 120, -120};
    pcm_raise_quiet(distant, sizeof(distant) / sizeof(distant[0]), wake_floor, PCM_GAIN_DEFAULT_Q8);
    assert(distant[0] == 195 && distant[1] == -195);
    int16_t wake_voice[] = {120, -120, 120, -120};
    pcm_raise_wake(wake_voice, sizeof(wake_voice) / sizeof(wake_voice[0]), wake_floor);
    assert(wake_voice[0] > 300 && wake_voice[1] == -wake_voice[0]);
    int16_t below_gate[] = {90, -90, 90, -90};
    pcm_raise_wake(below_gate, sizeof(below_gate) / sizeof(below_gate[0]), wake_floor);
    assert(below_gate[0] > 90 && below_gate[0] < 225);
    int16_t room_only[] = {64, -64, 64, -64};
    pcm_raise_wake(room_only, sizeof(room_only) / sizeof(room_only[0]), wake_floor);
    assert(room_only[0] == 64 && room_only[1] == -64);
    int16_t peak[1024] = {30000};
    pcm_raise_wake(peak, sizeof(peak) / sizeof(peak[0]), wake_floor);
    assert(peak[0] >= 32000);
    for (int ms = 16; ms <= 32; ms *= 2) {
        wake_mic_t mic = {0};
        assert(wake_mic_select(&mic, 112, 120, 116, wake_floor, wake_floor, ms) == WAKE_MIC_MIX);
        assert(wake_mic_select(&mic, 250, 200, 25, wake_floor, wake_floor, ms) == WAKE_MIC_LEFT);
        for (int elapsed = 0; elapsed < 2 * WAKE_MIC_HOLD_MS; elapsed += ms) {
            assert(wake_mic_select(&mic, 200, 250, 25, wake_floor, wake_floor, ms) == WAKE_MIC_LEFT);
        }
        for (int remaining = WAKE_MIC_HOLD_MS; remaining > ms; remaining -= ms) {
            assert(wake_mic_select(&mic, 16, 20, 16, wake_floor, wake_floor, ms) == WAKE_MIC_LEFT);
        }
        assert(wake_mic_select(&mic, 16, 20, 16, wake_floor, wake_floor, ms) == WAKE_MIC_MIX);
        assert(wake_mic_select(&mic, 60, 220, 140, wake_floor, wake_floor, ms) == WAKE_MIC_RIGHT);
        mic = (wake_mic_t){0};
        int loud_room_floor = voice_wake_gain_floor(&(voice_noise_t){.count = 16, .rms = 450});
        assert(wake_mic_select(&mic, 445, 465, 60, loud_room_floor, loud_room_floor, ms) == WAKE_MIC_MIX);
        assert(wake_mic_select(&mic, 120, 460, 239, wake_floor, loud_room_floor, ms) == WAKE_MIC_LEFT);
        for (int remaining = WAKE_MIC_HOLD_MS; remaining > ms; remaining -= ms) {
            assert(wake_mic_select(&mic, 460, 120, 239, loud_room_floor, wake_floor, ms) == WAKE_MIC_LEFT);
        }
        assert(wake_mic_select(&mic, 460, 120, 239, loud_room_floor, wake_floor, ms) == WAKE_MIC_RIGHT);
    }
    puts("PASS microphone high-pass and bounded weak signal gain");
}

static void test_wake_mic_alignment(void)
{
    enum { BLOCK = 256, LAG = 3, PREFIX = WAKE_MIX_MAX_LAG };
    static const int16_t waveform[] = {0, 470, 760, 760, 470, 0, -470, -760, -760, -470};
    int16_t signal[3 * BLOCK + PREFIX];
    uint32_t noise = 1;
    for (size_t i = 0; i < sizeof(signal) / sizeof(signal[0]); ++i) {
        noise = 1664525u * noise + 1013904223u;
        signal[i] = waveform[i % (sizeof(waveform) / sizeof(waveform[0]))] + (int)(noise >> 26) - 32;
    }
    const int16_t *front = signal + PREFIX;
    assert(estimate_wake_mix_lag(front, front, BLOCK, 65) == 0);
    int16_t silence[BLOCK] = {0};
    assert(estimate_wake_mix_lag(silence, silence, BLOCK, 65) == 0);
    assert(estimate_wake_mix_lag(front, silence, BLOCK, 65) == 0);
    int16_t distant[BLOCK + 5];
    for (int i = 0; i < BLOCK + 5; ++i) {
        noise = 1664525u * noise + 1013904223u;
        distant[i] = (int)(noise >> 24) - 128;
    }
    int measured = 0;
    assert(estimate_speech_lag(distant + 5, distant, BLOCK, 100, &measured) && measured == 5);
    assert(estimate_speech_lag(distant, distant + 5, BLOCK, 100, &measured) && measured == -5);
    assert(estimate_wake_mix_lag(distant + 5, distant, BLOCK, 100) == 5);
    assert(estimate_wake_mix_lag(distant, distant + 5, BLOCK, 100) == -5);
    assert(estimate_wake_mix_lag(distant, distant + 5, BLOCK, 65) == 0);
    for (int direction = -1; direction <= 1; direction += 2) {
        const int16_t *left = front - (direction < 0 ? LAG : 0);
        const int16_t *right = front - (direction > 0 ? LAG : 0);
        int16_t output[BLOCK], mixed[BLOCK];
        wake_mix_t mix = {0};
        assert(!pcm_align_wake_mix(&mix, left, right, BLOCK, 0, output));
        int lag = estimate_wake_mix_lag(left + BLOCK, right + BLOCK, BLOCK, 65);
        assert(lag == direction * LAG);
        assert(pcm_align_wake_mix(&mix, left + BLOCK, right + BLOCK, BLOCK, lag, output));
        for (size_t i = 16; i < BLOCK; ++i) assert(output[i] == front[BLOCK + i - LAG]);

        assert(pcm_align_wake_mix(&mix, left + 2 * BLOCK, right + 2 * BLOCK, BLOCK, lag, output));
        for (size_t i = 0; i < BLOCK; ++i) {
            assert(output[i] == front[2 * BLOCK + i - LAG]); // Includes samples delayed across the frame boundary.
            mixed[i] = (left[2 * BLOCK + i] + right[2 * BLOCK + i]) / 2;
        }
        int direct_rms = pcm_rms(mixed, BLOCK), aligned_rms = pcm_rms(output, BLOCK);
        assert(2 * direct_rms > aligned_rms && 5 * direct_rms < 4 * aligned_rms);
        printf("PASS wake mix alignment at lag %+d: direct RMS %d, aligned RMS %d\n", lag, direct_rms, aligned_rms);

        assert(pcm_align_wake_mix(&mix, left, right, BLOCK, 0, output));
        for (size_t i = 16; i < BLOCK; ++i) assert(output[i] == (left[i] + right[i]) / 2);
        assert(!pcm_align_wake_mix(&mix, left, right, BLOCK, 0, output));
    }
    for (size_t i = 0; i < sizeof(signal) / sizeof(signal[0]); ++i) signal[i] /= 10;
    int16_t quiet_mix[BLOCK], aligned[BLOCK];
    for (int i = 0; i < BLOCK; ++i) quiet_mix[i] = (front[i] + front[i - LAG]) / 2;
    voice_noise_t quiet_room = {.count = 16, .rms = 16};
    int left_rms = pcm_rms(front, BLOCK), right_rms = pcm_rms(front - LAG, BLOCK);
    assert(left_rms < 64 && right_rms < 64);
    assert(voice_wake_signal_present(&quiet_room, left_rms) && voice_wake_signal_present(&quiet_room, right_rms));
    int lag = estimate_wake_mix_lag(front, front - LAG, BLOCK, 65);
    assert(lag == LAG);
    wake_mix_t mix = {0};
    assert(pcm_align_wake_mix(&mix, front, front - LAG, BLOCK, lag, aligned));
    pcm_raise_wake(aligned, BLOCK, voice_wake_gain_floor(&quiet_room));
    assert(pcm_rms(aligned, BLOCK) >= 2 * pcm_rms(quiet_mix, BLOCK));
    printf("PASS faint delayed fixture: direct RMS %d, aligned and amplified RMS %d\n",
           pcm_rms(quiet_mix, BLOCK), pcm_rms(aligned, BLOCK));
}

static void test_asr_window(void)
{
    enum { MS = SAMPLE_RATE / 1000, N = 4700 * MS };
    static int16_t pcm[N], original[N];
    for (size_t i = 0; i < N; ++i) {
        bool word = (i >= 1800 * MS && i < 2080 * MS) || (i >= 2700 * MS && i < 3500 * MS);
        pcm[i] = (i % 2 ? 1 : -1) * (word ? 455 : 24);
        original[i] = (i % 2 ? 1 : -1) * (word ? 440 : 48);
    }
    asr_window_t w = pcm_asr_window(pcm, original, N, 32);
    assert(w.clear_voice && w.first == 1300 * MS && w.end == 3900 * MS);
    // A faint syllable such as “不” before a pause survives even if only the
    // original microphone mix contains it. No samples are cut from the middle.
    for (size_t i = 820 * MS; i < 880 * MS; ++i) original[i] = i % 2 ? 86 : -86;
    w = pcm_asr_window(pcm, original, N, 32);
    assert(w.clear_voice && w.first == 320 * MS && w.end == 3900 * MS);
    w = pcm_asr_window(pcm, original, N, 112);
    assert(!w.clear_voice && !w.first && w.end == N);
    w = pcm_asr_window(pcm, original, N, 0);
    assert(!w.clear_voice && !w.first && w.end == N);
    for (size_t i = 0; i < N; ++i) pcm[i] = i % 2 ? 120 : -120;
    w = pcm_asr_window(pcm, NULL, N, 16);
    assert(!w.clear_voice && !w.first && w.end == N);
    memset(pcm, 0, sizeof(pcm));
    for (size_t i = 1000 * MS; i < 1040 * MS; ++i) pcm[i] = 5000;
    w = pcm_asr_window(pcm, NULL, N, 16);
    assert(!w.clear_voice && !w.first && w.end == N);
    puts("PASS ASR exterior silence, dual-channel weak prefix, interior pause and noise fallback");
}

static void test_speaker_output(void)
{
    enum { FRAMES = SPEAKER_FADE_SAMPLES * 3, SHORT_GAP = SPEAKER_FADE_SAMPLES / 4 };
    speaker_output_t speaker = {0};
    int16_t pcm[FRAMES];
    int32_t stereo[2 * FRAMES];
    for (int i = 0; i < FRAMES; ++i) pcm[i] = i % 8 < 4 ? 18000 : -18000;

    memset(stereo, 0xff, sizeof(stereo));
    pcm_speaker_render(&speaker, NULL, 0, FRAMES, false, false, 28, stereo);
    for (int i = 0; i < 2 * FRAMES; ++i) assert(stereo[i] == 0);

    pcm_speaker_render(&speaker, pcm, FRAMES, FRAMES, true, false, 28, stereo);
    assert(stereo[0] == 0 && abs(stereo[2]) < abs(stereo[2 * SPEAKER_FADE_SAMPLES]));
    for (int i = 0; i < FRAMES; ++i) assert(stereo[2 * i] == stereo[2 * i + 1]);
    int32_t last = stereo[2 * FRAMES - 1];
    assert(last);

    pcm_speaker_render(&speaker, NULL, 0, SHORT_GAP, false, false, 28, stereo);
    assert(stereo[0] && abs(stereo[0]) < abs(last));
    last = stereo[2 * SHORT_GAP - 1];
    pcm_speaker_render(&speaker, pcm, FRAMES, FRAMES, false, false, 28, stereo);
    assert((stereo[0] < 0) == (last < 0) && abs(stereo[0]) < abs(last));
    pcm_speaker_render(&speaker, NULL, 0, FRAMES, false, false, 28, stereo);
    for (int i = 1; i < FRAMES; ++i) assert(abs(stereo[2 * i]) <= abs(stereo[2 * (i - 1)]));
    for (int i = 2 * (SPEAKER_FADE_SAMPLES - 1); i < 2 * FRAMES; ++i) assert(stereo[i] == 0);

    pcm_speaker_render(&speaker, pcm, FRAMES, FRAMES, true, true, 75, stereo);
    assert(stereo[0] == 0 && stereo[2 * FRAMES - 1] == 0);
    pcm_speaker_render(&speaker, pcm, FRAMES - 8, FRAMES, true, true, 75, stereo);
    for (int i = 2 * (FRAMES - 9); i < 2 * FRAMES; ++i) assert(stereo[i] == 0);
    pcm_speaker_render(&speaker, NULL, 0, FRAMES, false, false, 0, stereo);
    pcm_speaker_render(&speaker, pcm, FRAMES, FRAMES, true, false, 0, stereo);
    for (int i = 0; i < 2 * FRAMES; ++i) assert(stereo[i] == 0);

    // A full-scale polarity change briefly reaches nearly 2x full-scale after high-pass.
    for (int i = 0; i < FRAMES; ++i) pcm[i] = INT16_MAX;
    pcm_speaker_render(&speaker, pcm, FRAMES, FRAMES, true, false, 25, stereo);
    pcm[0] = INT16_MIN;
    pcm_speaker_render(&speaker, pcm, 1, 1, false, false, 25, stereo);
    assert(stereo[0] / 65536 < -16370 && stereo[0] / 65536 >= -16384);
    pcm_speaker_render(&speaker, pcm + 1, FRAMES - 1, FRAMES - 1, false, false, 100, stereo);
    pcm_speaker_render(&speaker, pcm, 1, 1, false, false, 100, stereo);
    assert(stereo[0] > INT32_MIN && stereo[0] / 65536 < -30000 && stereo[1] == stereo[0]);
    puts("PASS speaker startup silence, fades, zero volume and transient headroom");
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

    assert(pcm_wake_trim(64000, 768, 16000) == 512u * 32);
    assert(pcm_wake_trim(24000, 768, 16000) == 0);
    assert(pcm_wake_trim(64000, 0, 16000) == 0);
    puts("PASS mono WAV, anti-aliasing downsample and wake trim");

}

static void test_tts_resampler_stream(void)
{
    uint8_t pcm[160];
    int16_t continuous[80], fragmented[80];
    for (size_t i = 0; i < sizeof(pcm); ++i) pcm[i] = (uint8_t)(i * 71 + 43);
    for (size_t samples = 0; samples <= sizeof(pcm) / 2; ++samples) {
        pcm_resampler_t all = {0}, stream = {0};
        size_t bytes = samples * 2;
        size_t total = pcm_resample_24_to_16(&all, pcm, bytes, continuous, 80);
        total += pcm_resampler_finish_16(&all, continuous + total);
        size_t count = 0;
        for (size_t offset = 0; offset < bytes; ++offset) {
            count += pcm_resample_24_to_16(&stream, pcm + offset, 1, fragmented + count, 80 - count);
        }
        count += pcm_resampler_finish_16(&stream, fragmented + count);
        assert(!all.input_samples && !stream.input_samples);
        assert(total == samples - samples / 3 && total == count);
        assert(!memcmp(continuous, fragmented, count * sizeof(*continuous)));
    }
    pcm_resampler_t retry = {0};
    assert(pcm_resample_24_to_16(&retry, pcm, sizeof(pcm), continuous, 1) == 0);
    assert(!retry.input_samples && !retry.has_partial);
    size_t count = pcm_resample_24_to_16(&retry, pcm, sizeof(pcm) - 1, continuous, 80);
    assert(retry.has_partial && pcm_resampler_finish_16(&retry, continuous + count) == 0);
    count += pcm_resample_24_to_16(&retry, pcm + sizeof(pcm) - 1, 1, continuous + count, 80 - count);
    count += pcm_resampler_finish_16(&retry, continuous + count);
    assert(count == 54 && !memcmp(continuous, fragmented, count * sizeof(*continuous)));
    puts("PASS TTS resampler short streams, fragmented PCM, truncated tails and queue retry");
}

static double tone_amplitude(const int16_t *pcm, size_t count, int frequency)
{
    double real = 0, imag = 0;
    double step = 6.283185307179586 * frequency / PCM_TTS_OUTPUT_RATE;
    for (size_t i = 0; i < count; ++i) {
        real += pcm[i] * cos(step * i);
        imag += pcm[i] * sin(step * i);
    }
    return 2 * hypot(real, imag) / count;
}

static void test_tts_resampler_quality(void)
{
    enum { AMPLITUDE = 12000, EDGE_SAMPLES = 160 };
    uint8_t input[PCM_TTS_INPUT_RATE * 2];
    int16_t output[PCM_TTS_OUTPUT_RATE + PCM_TTS_TAIL_SAMPLES];
    const int frequencies[] = {1000, 6000, 9000};
    for (size_t f = 0; f < sizeof(frequencies) / sizeof(frequencies[0]); ++f) {
        int frequency = frequencies[f];
        double step = 6.283185307179586 * frequency / PCM_TTS_INPUT_RATE;
        for (size_t i = 0; i < PCM_TTS_INPUT_RATE; ++i) {
            uint16_t sample = (uint16_t)(int16_t)lround(AMPLITUDE * sin(step * i));
            input[2 * i] = sample & 255;
            input[2 * i + 1] = sample >> 8;
        }
        pcm_resampler_t state = {0};
        size_t count = pcm_resample_24_to_16(&state, input, sizeof(input), output, PCM_TTS_OUTPUT_RATE);
        assert(count == PCM_TTS_OUTPUT_RATE - PCM_TTS_TAIL_SAMPLES);
        count += pcm_resampler_finish_16(&state, output + count);
        assert(count == PCM_TTS_OUTPUT_RATE);
        if (frequency <= 6000) {
            double measured = tone_amplitude(output + EDGE_SAMPLES, count - 2 * EDGE_SAMPLES, frequency);
            assert(fabs(measured - AMPLITUDE) < AMPLITUDE * 0.02);
        } else {
            // Without the low-pass, a 9 kHz input folds into the audible band at 7 kHz.
            for (size_t i = EDGE_SAMPLES; i < count - EDGE_SAMPLES; ++i) assert(abs(output[i]) < AMPLITUDE / 1000);
        }
    }
    puts("PASS TTS exact duration, correct pitch through 6 kHz and at least 60 dB alias suppression at 9 kHz");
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

static void test_hands_free(void)
{
    voice_noise_t quiet = {.count = 32, .rms = 48};
    voice_noise_t fan = {.count = 32, .rms = 340};
    for (int ms = 16; ms <= 32; ms *= 2) {
        dialog_voice_t near = {0};
        for (int elapsed = ms; elapsed <= DIALOG_NEAR_SPEECH_MS; elapsed += ms) {
            assert(dialog_near_step(&near, true, true, 1, 450, 390, &quiet, &quiet, ms) ==
                   (elapsed == DIALOG_NEAR_SPEECH_MS));
        }
        assert(!dialog_near_step(&near, false, true, 0, 500, 500, &quiet, &quiet, ms));
        for (int i = 0; i < 20; ++i) {
            assert(!dialog_near_step(&near, true, true, 3, 700, 590, &quiet, &quiet, ms));
            assert(!dialog_near_step(&near, true, true, 0, 130, 120, &quiet, &quiet, ms));
            assert(!dialog_near_step(&near, true, true, 0, 440, 400, &fan, &fan, ms));
            assert(!dialog_near_step(&near, true, true, SPEECH_LAG_UNKNOWN, 700, 590, &quiet, &quiet, ms));
            assert(!dialog_near_step(&near, false, true, 0, 700, 590, &quiet, &quiet, ms));
        }
    }
    assert(intent_hands_free_allows(intent_from_transcript("车前面有什么？", NULL).type));
    assert(intent_hands_free_allows(INTENT_STOP) && intent_hands_free_allows(INTENT_MOTOR_LOCK));
    const intent_type_t blocked[] = {INTENT_DRIVE, INTENT_APPROACH, INTENT_FACE_SOUND, INTENT_GOTO,
        INTENT_EXPLORE, INTENT_ROAM, INTENT_SUSTAIN_FORWARD, INTENT_MOTOR_ENABLE, INTENT_REPEAT_WAKE};
    for (unsigned i = 0; i < sizeof(blocked) / sizeof(*blocked); ++i) {
        assert(!intent_hands_free_allows(blocked[i]));
    }
    puts("PASS hands-free onset at 192 ms, side/noise/playback inhibition and no motor start authorization");
}

static void test_name_direction(void)
{
    speech_focus_t location = {.rms = 1500, .lag = 2, .located = true};
    assert(dialog_name_direction(location, (speech_observation_t){.rms = 120, .lag = 1}));
    assert(dialog_name_direction(location, (speech_observation_t){.rms = 230, .lag = 3}));
    assert(!dialog_name_direction(location, (speech_observation_t){.rms = 2000, .lag = -2}));
    assert(!dialog_name_direction(location, (speech_observation_t){.rms = 550, .lag = SPEECH_LAG_UNKNOWN}));
    assert(dialog_name_direction((speech_focus_t){0}, (speech_observation_t){.rms = 180, .lag = 0}));
    assert(!dialog_name_direction((speech_focus_t){0}, (speech_observation_t){.rms = 800, .lag = 2}));
    int64_t opens = 250000;
    for (int turn = 0; turn < 2; ++turn) {
        dialog_window_t window = {.opens_us = opens, .expires_us = opens + DIALOG_WAIT_MS * 1000};
        speech_observation_t outsider = {.rms = 1200, .lag = -2};
        speech_observation_t caller = {.rms = 150, .lag = 2};
        assert(speech_focus_rejects(location, caller, true));
        assert(dialog_soft_speech(location, caller, true, false, false, true));
        assert(!dialog_soft_speech(location, caller, false, false, false, true));
        assert(!dialog_soft_speech(location, caller, true, true, false, true));
        assert(!dialog_soft_speech(location, caller, true, false, false, false));
        assert(!dialog_soft_speech((speech_focus_t){0}, caller, true, false, false, true));
        for (int i = 0; i < 5; ++i)
            assert(!dialog_wait_step(&window, opens + i * 32000, true,
                                     dialog_soft_speech(location, outsider, true, false, true, true), 32));
        for (int i = 0; i < 3; ++i)
            assert(dialog_wait_step(&window, opens + (i + 5) * 32000, true,
                                    dialog_soft_speech(location, caller, true, false, true, true), 32) == (i == 2));
        opens += 1800000;
    }
    puts("PASS directed name follow-up tolerates softer speech from the caller and rejects other directions");
}

static void test_dialog_window(void)
{
    assert(DIALOG_WAIT_MS == 20000);
    assert(mic_bearing_degrees(3, 100) == 40 && mic_bearing_degrees(-3, 100) == -40);
    assert(mic_bearing_degrees(5, 100) == 90 && mic_bearing_degrees(0, 100) == 0);
    for (int round = 0; round < 3; ++round) {
        int64_t opens = (int64_t)round * 20000000 + 250000;
        dialog_window_t window = {.opens_us = opens, .expires_us = opens + DIALOG_WAIT_MS * 1000};
        assert(!dialog_wait_step(&window, opens - 32 * 1000, true, true, 32));
        assert(!dialog_wait_step(&window, opens, false, true, 32));
        assert(!dialog_wait_step(&window, opens + 32000, true, false, 32));
        assert(!dialog_wait_step(&window, opens + 64000, true, true, 32));
        assert(!dialog_wait_step(&window, opens + 96000, true, false, 32));
        int64_t question = opens + (round == 0 ? 128000 : round == 1 ? 12000000 : 19000000);
        assert(!dialog_wait_step(&window, question, true, true, 32));
        assert(dialog_wait_step(&window, question + 32000, true, true, 32));
        assert(!dialog_wait_step(&window, question + 64000, true, true, 32));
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
    for (int block_ms = 16; block_ms <= 32; block_ms *= 2) {
        int quiet = dialog_trailing_quiet_ms(448, false, true, block_ms);
        for (int after = block_ms; after < DIALOG_WAKE_ACK_QUIET_MS; after += block_ms) {
            quiet = dialog_trailing_quiet_ms(quiet, false, false, block_ms);
            assert(quiet == after && quiet < DIALOG_WAKE_ACK_QUIET_MS);
        }
        assert(dialog_trailing_quiet_ms(quiet, true, false, block_ms) == 0);
        assert(dialog_trailing_quiet_ms(quiet, false, false, block_ms) == DIALOG_WAKE_ACK_QUIET_MS);

        int wake_quiet = dialog_wake_quiet_ms(700, false, false, false, true, block_ms);
        for (int elapsed = block_ms; elapsed <= DIALOG_WAKE_ACK_QUIET_MS; elapsed += block_ms) {
            wake_quiet = dialog_wake_quiet_ms(wake_quiet, false, false, false, false, block_ms);
            assert(wake_quiet == elapsed && dialog_rewake_only(true, elapsed - wake_quiet, false));
        }
        wake_quiet = 0;
        for (int elapsed = block_ms; elapsed <= 224; elapsed += block_ms) {
            wake_quiet = dialog_wake_quiet_ms(wake_quiet, false, true, true, false, block_ms);
            assert(wake_quiet == 0); // Under ordinary VAD gate, but sustained after the wake.
        }
        assert(!dialog_rewake_only(true, 224 - wake_quiet, false));
        assert(dialog_wake_quiet_ms(64, false, false, true, false, block_ms) == 64 + block_ms);
        assert(dialog_wake_quiet_ms(64, false, true, false, false, block_ms) == 64 + block_ms);
    }
    assert(!dialog_rewake_only(false, 0, false));
    assert(dialog_rewake_only(true, 0, false));
    assert(dialog_rewake_only(true, 128, false));
    assert(!dialog_rewake_only(true, 96, true));
    assert(!dialog_rewake_only(true, 416, false)); // Preserve a quiet command appended to the wake word.
    int quiet_ms = 0;
    for (int elapsed = 32; elapsed <= DIALOG_OFFLINE_ACK_QUIET_MS; elapsed += 32) {
        quiet_ms = dialog_wake_quiet_ms(quiet_ms, false, false, false, false, 32);
        assert(quiet_ms == elapsed && dialog_rewake_only(true, elapsed - quiet_ms, false));
    }
    assert(quiet_ms == 320 && DIALOG_OFFLINE_ACK_DRAIN_US == 320000);
    assert(dialog_wake_quiet_ms(quiet_ms, false, true, true, false, 32) == 0);
    assert(intent_from_transcript("不聊了。", NULL).type == INTENT_END_DIALOG);
    assert(intent_from_transcript("不要结束对话。", NULL).type == INTENT_CHAT);
    assert(intent_from_transcript("停下。", NULL).type == INTENT_STOP);
    assert(dialog_capture_silence_ms(true, 192, false) > 800);
    assert(dialog_capture_silence_ms(true, 192, true) == 520);
    assert(dialog_capture_silence_ms(true, 448, false) == 520);
    assert(dialog_capture_silence_ms(false, 192, false) == 520);
    assert(dialog_motion_confirmed(45, 580, 2));
    assert(dialog_motion_confirmed(35, 990, 3));
    assert(dialog_motion_confirmed(65, 1300, 5));
    assert(!dialog_motion_confirmed(65, 1800, 5));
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
    // The same quiet near-end voice can probe an explicitly solicited reply.
    // Echo-only and stale DMA samples cannot open a command capture.
    for (int person = 0; person <= 1; ++person) {
        barge_in_t prompt = {.wake_reply = true};
        bool accepted = false;
        for (int elapsed = 0; elapsed < 512 && !accepted; elapsed += 32) {
            bool rendered = elapsed < 160;
            bool echo = elapsed < 256;
            barge_in_reference(&prompt, rendered ? 4800 : 0, 32);
            bool near = barge_in_near_mic(&prompt);
            bool speech = person || echo;
            accepted = barge_in_step(&prompt, speech ? 450 : 30, speech, 295, 32);
            if (elapsed == 32) assert(prompt.silence_ms);
            if (accepted) {
                assert(near && !rendered && !echo);
                assert(prompt.silence_ms + prompt.candidate_ms + 64 >= elapsed);
            }
        }
        assert(accepted == (bool)person);
    }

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
    while (barge.retry_ms > 0) assert(!barge_in_step(&barge, 480, true, 530, 32));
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

    const char *split_number = "一二三四五六七八九十一二三四五六七八九十121.5厘米。";
    size_t number_start = (size_t)(strstr(split_number, "121.5") - split_number);
    assert(tts_text_segment(split_number, number_start + 3, false) == 0);
    assert(tts_text_segment(split_number, number_start + 4, false) == number_start);
    assert(tts_text_segment(split_number, strlen(split_number), false) == number_start);

    const char *long_line = "一二三四五六七八九十一二三四五六七八九十一二三四五";
    size_t hard = strlen(long_line) - strlen("五");
    assert(tts_text_segment(long_line, hard - 1, false) == 0);
    assert(tts_text_segment(long_line, strlen(long_line), false) == hard);
    puts("PASS TTS incremental sentences, pauses, UTF-8 boundaries, decimals and final tail");

    static int16_t pinyin[2 * (0x9fa5 - 0x4e00)];
    char safe[TTS_SEGMENT_BYTES + 1];
    // Mimic an absent and an out-of-range dictionary entry in the deployed voice.
    pinyin[2 * (0x9fa3 - 0x4e00)] = -1;
    pinyin[2 * (0x9fa4 - 0x4e00)] = 10;
    static const struct { const char *input, *expected; } samples[] = {
        {"往哪个方向走？", "往哪个方向走。"},
        {"好，不做这个动作。", "好，不做这个动作。"},
        {"ESP32 温度-12.5度!", "ESP32，温度负12.5度。"},
        {"@你[好]！😀龣龤龥", "你好。"},
        {"[]@\xff\xf0\x9f", ""},
    };
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i) {
        tts_text_for_voice(samples[i].input, strlen(samples[i].input), pinyin,
                           sizeof(pinyin) / sizeof(*pinyin) / 2, 10, safe, sizeof(safe));
        assert(!strcmp(safe, samples[i].expected));
    }
    puts("PASS TTS template punctuation, numbers, missing syllables and unsupported input");
}

static void test_sonar_clearance(void)
{
    assert(sonar_classify(0, false, 0) == SONAR_OPEN);
    assert(sonar_classify(38000, false, 0) == SONAR_OPEN);
    assert(sonar_classify(0, true, 49000) == SONAR_OPEN);
    assert(sonar_classify(0, true, SONAR_STUCK_HIGH_US - 1) == SONAR_OPEN);
    assert(sonar_classify(0, true, SONAR_STUCK_HIGH_US) == SONAR_HELD);
    assert(sonar_classify(1160, false, 0) == SONAR_DISTANCE);
    assert(sonar_classify(45, false, 0) == SONAR_FAULT);
    assert(sonar_classify(0, true, 0) == SONAR_FAULT);
    assert(!sonar_obstacle(SONAR_OPEN, -1, 10));
    assert(!sonar_obstacle(SONAR_DISTANCE, 10, 10));
    assert(sonar_obstacle(SONAR_DISTANCE, 9, 10));
    assert(sonar_obstacle(SONAR_DISTANCE, 20, 25));
    assert(!sonar_obstacle(SONAR_PENDING, -1, 10));
    assert(!sonar_obstacle(SONAR_FAULT, -1, 10));
    assert(sonar_roam_clearance(10) == 25 && sonar_roam_clearance(38) == 38);
    assert(!sonar_roam_can_turn(SONAR_DISTANCE, 5));
    assert(sonar_roam_can_turn(SONAR_DISTANCE, 6));
    assert(sonar_roam_can_turn(SONAR_OPEN, -1));
    assert(!sonar_obstacle(SONAR_STALE, 5, 10));
    assert(sonar_approach_clearance(10) == 25);
    assert(sonar_approach_clearance(40) == 48);
    puts("PASS only a fresh distance below the configured threshold flags an obstacle");
}

static void test_continuous_drive(void)
{
    drive_target_t target = drive_limit((drive_target_t){255, 255}, 255, DRIVE_REVERSE_MAX);
    assert(target.left == 255 && target.right == 255);
    target = drive_limit((drive_target_t){-255, -85}, 255, DRIVE_REVERSE_MAX);
    assert(target.left == -115 && target.right == -38);
    target = drive_limit((drive_target_t){-180, 180}, 145, DRIVE_REVERSE_MAX);
    assert(target.left == -145 && target.right == 145);
    target = drive_limit((drive_target_t){-200, 197}, 200, DRIVE_REVERSE_MAX);
    assert(target.left == -200 && target.right == 197);
    assert(!drive_front_blocked(SONAR_DISTANCE, 11, 10));
    assert(!drive_front_blocked(SONAR_DISTANCE, 10, 10));
    assert(drive_front_blocked(SONAR_DISTANCE, 9, 10));
    assert(!drive_front_blocked(SONAR_OPEN, -1, 10));
    assert(drive_front_blocked(SONAR_PENDING, -1, 10));
    assert(drive_front_blocked(SONAR_FAULT, -1, 10));
    assert(drive_front_blocked(SONAR_HELD, -1, 10));
    assert(drive_front_blocked(SONAR_STALE, -1, 10));
    assert(drive_input_fresh(DRIVE_WEB_LEASE_US - 1, DRIVE_WEB_LEASE_US));
    assert(!drive_input_fresh(DRIVE_WEB_LEASE_US, DRIVE_WEB_LEASE_US));

    drive_wheel_t left = {0}, right = {0};
    assert(drive_wheel_output(&left, 120, 1000).pwm == 120);
    assert(drive_wheel_output(&right, 120, 1000).pwm == 120);
    assert(drive_wheel_output(&left, 145, 10000).pwm == 145);
    drive_output_t reversing = drive_wheel_output(&right, -30, 10000);
    assert(reversing.brake && !reversing.pwm);
    assert(drive_wheel_output(&right, -70, 109999).brake);
    assert(drive_wheel_output(&right, -70, 110000).pwm == -70);
    assert(!drive_wheel_output(&right, 0, 120000).pwm);
    assert(drive_wheel_output(&right, 80, 150000).brake);
    assert(drive_wheel_output(&right, 80, 220000).pwm == 80);
    puts("PASS continuous drive PWM, per-side reversal, sonar interlock and lease deadline");
}

static void test_gamepad_control(void)
{
    gamepad_gate_t gate = {0};
    drive_target_t output;
    gamepad_input_t neutral = {0}, forward = {.y = -512, .enable = true};
    assert(gamepad_input_update(&gate, forward, 1000, 180, &output) == PAD_STOP);
    assert(!drive_has_input(output));
    assert(gamepad_input_update(&gate, neutral, 2000, 180, &output) == PAD_STOP && gate.ready);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.arm = true}, 3000, 180, &output) == PAD_ARM);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.arm = true}, 4000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, forward, 5000, 180, &output) == PAD_DRIVE);
    assert(output.left == 180 && output.right == 180);
    assert(gamepad_input_update(&gate, forward, 10000, DRIVE_PAD_MAX_PWM, &output) == PAD_DRIVE);
    assert(output.left == 255 && output.right == 255);
    // Halfway from the dead zone to full travel in either direction.
    gamepad_input_t halfway = {.y = -284, .enable = true};
    assert(gamepad_input_update(&gate, halfway, 11000, DRIVE_PAD_MAX_PWM, &output) == PAD_DRIVE);
    assert(output.left == 127 && output.right == 127);
    halfway.y = 284;
    assert(gamepad_input_update(&gate, halfway, 12000, DRIVE_PAD_MAX_PWM, &output) == PAD_DRIVE);
    assert(output.left == -127 && output.right == -127);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.x = 300, .y = -500, .enable = true},
                                15000, 180, &output) == PAD_DRIVE);
    assert(output.left == 180 && output.right > 0 && output.right < output.left);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.x = 56, .y = -56, .enable = true},
                                25000, 180, &output) == PAD_STOP);
    assert(!drive_has_input(output));
    assert(gamepad_input_update(&gate, forward, 25000 + DRIVE_PAD_LEASE_US, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, forward, 235000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, neutral, 245000, 180, &output) == PAD_STOP && gate.ready);
    assert(gamepad_input_update(&gate, forward, 255000, 180, &output) == PAD_DRIVE);
    gamepad_input_t emergency = {.y = -512, .enable = true, .emergency = true, .arm = true};
    assert(gamepad_input_update(&gate, emergency, 265000, 180, &output) == PAD_EMERGENCY);
    assert(gamepad_input_update(&gate, emergency, 275000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, forward, 285000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.y = -512}, 295000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, forward, 305000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, neutral, 315000, 180, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, forward, 325000, 180, &output) == PAD_DRIVE);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.emergency = true}, 335000, 180, &output) == PAD_EMERGENCY);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.arm = true}, 345000, 180, &output) == PAD_ARM);
    gate = (gamepad_gate_t){0};
    assert(gamepad_input_update(&gate, (gamepad_input_t){.arm = true}, 355000, 180, &output) == PAD_STOP);
    const gamepad_input_t directions[] = {
        {.y=-512}, {.y=511}, {.x=-512}, {.x=511},
        {.up=true}, {.down=true}, {.left=true}, {.right=true},
    };
    const drive_target_t targets[] = {{255,255}, {-255,-255}, {-255,255}, {255,-255}};
    for (unsigned i = 0; i < sizeof(directions) / sizeof(directions[0]); ++i) {
        gate = (gamepad_gate_t){0};
        gamepad_input_t direction = directions[i];
        direction.enable = true;
        assert(gamepad_input_update(&gate, neutral, 1000, DRIVE_PAD_MAX_PWM, &output) == PAD_STOP);
        assert(gamepad_input_update(&gate, direction, 8000, DRIVE_PAD_MAX_PWM, &output) == PAD_DRIVE);
        assert(output.left == targets[i % 4].left && output.right == targets[i % 4].right);
        assert(gamepad_input_update(&gate, neutral, 16000, DRIVE_PAD_MAX_PWM, &output) == PAD_STOP);
    }
    gamepad_input_t conflict = {.up=true, .down=true, .enable=true};
    assert(gamepad_input_update(&gate, conflict, 24000, 200, &output) == PAD_STOP);
    gate.blocked_forward = true; // Chassis rejected the last forward command.
    assert(gamepad_input_update(&gate, forward, 32000, 200, &output) == PAD_STOP);
    gamepad_input_t backward = {.enable=true, .down=true};
    assert(gamepad_input_update(&gate, backward, 40000, 200, &output) == PAD_DRIVE);
    assert(output.left == -200 && output.right == -200);
    assert(gamepad_input_update(&gate, forward, 48000, 200, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.enable=true}, 56000, 200, &output) == PAD_STOP);
    assert(gamepad_input_update(&gate, forward, 64000, 200, &output) == PAD_DRIVE);
    puts("PASS all four stick and D-pad directions, deadman, emergency precedence and neutral after reconnect");
}

int main(void)
{
    test_grid();
    test_intent();
    test_speech_direction();
    test_microphone_filter();
    test_wake_mic_alignment();
    test_speaker_output();
    test_asr_window();
    test_speech_focus();
    test_sonar_clearance();
    test_continuous_drive();
    test_gamepad_control();
    test_wifi_profiles();
    test_wifi_rotation();
    test_dialog_window();
    test_hands_free();
    test_name_direction();
    test_barge_in();
    test_audio();
    test_tts_resampler_stream();
    test_tts_resampler_quality();
    test_tts_segments();
    return 0;
}
