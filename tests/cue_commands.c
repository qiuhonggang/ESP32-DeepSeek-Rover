// Exercise the actual command handlers without network, TTS or a motor.
#include "cues.h"
#include "voice_commands.h"
#include "intent.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t id;
    int64_t captured_at;
    voice_command_t command;
    bool wake_detected, stop_only, followup, acoustic_forward;
} utterance_t;
robot_config_t robot_config = {.cell_cm = 25, .step_ms = 500, .stop_cm = 10};
static motion_status_t chassis = {.armed = true, .sonar = SONAR_OPEN};
static atomic_int voice_pace = PACE_NORMAL;
static bool saved = true, ended, mock_started = true;
static int volume = 28, reports;
static cue_t spoken;
static uint32_t live_turn = 9;
static atomic_uint playback_done;
static action_t issued;
static bool continuous;
static bool drive(action_t action, bool sustained)
{
    issued = action;
    continuous = sustained;
    return mock_started;
}
#define ESP_LOGI(...) ((void)0)
#define vTaskDelay(...) assert(false)
typedef int hardware_context_t;
static hardware_context_t snapshot_hardware(void) { return 0; }
#define audio_selected_wake() wake_options
#define audio_rewake_for_turn(id) true
#define audio_offer_followup(id) ((void)0)
#define close_api_connection() ((void)0)
#define chat(...) false
#define report_intent(intent, local) ((void)(local))
#define status(phase, code, text, answer) do { (void)(phase); (void)(text); (void)(answer); } while (0)
#define current(turn) audio_turn_is_current(turn)
#define nav_prepare_voice_motion(turn, keep) ((void)(turn), (void)(keep), false)
#define nav_voice_drive(action, ...) drive(action, false)
#define nav_forward_for_turn(...) drive(FORWARD, true)
#define nav_travel_for_turn(action, ...) drive(action, true)
#define nav_roam_for_turn(speed, turn) ((void)(speed), mock_started)
#define nav_explore_for_turn(...) mock_started
#define nav_go_name_for_turn(...) mock_started
#define nav_mark_for_turn(...) true
#define nav_save() saved
#define harness_remember(...) saved
static int64_t esp_timer_get_time(void) { return 1000000; }
int audio_volume(void) { return volume; }
motion_status_t motion_status(void) { return chassis; }
bool audio_turn_is_current(uint32_t id) { return id == live_turn; }
void audio_end_dialog(uint32_t id) { assert(id == live_turn); ended = true; }
static const char *stop_result;
void audio_stop_result(uint32_t id, const char *result)
{
    assert(id == live_turn);
    stop_result = result;
}
static void control_stop(motion_source_t src, bool lock)
{
    assert(src == SRC_VOICE);
    chassis.moving = false;
    if (lock) chassis.armed = false;
}
bool network_change_volume(int amount, bool relative, int *applied)
{
    if (!saved) return false;
    volume = relative ? volume + amount : amount;
    *applied = volume;
    return true;
}
bool audio_reply(uint32_t turn, cue_t cue)
{
    assert(turn == live_turn);
    ++reports;
    spoken = cue;
    return cue != CUE_NONE;
}
#include "cue_commands.inc"

enum capture { WAKE, FOLLOWUP, STOP_ONLY };
static void transcript(const char *text, enum capture mode)
{
    uint32_t id = ++live_turn;
    utterance_t capture = {.id = id, .captured_at = esp_timer_get_time(), .wake_detected = mode == WAKE,
        .followup = mode == FOLLOWUP, .stop_only = mode == STOP_ONLY};
    utterance_t *job = &capture;
    char action[32] = {0}, pace[8] = {0};
    issued = STOP;
    stop_result = "";
    continuous = ended = false;
    spoken = CUE_NONE;
#include "cue_transcript.inc"
    (void)hardware;
}

static void check_transcripts(void)
{
    mock_started = true;
    chassis = (motion_status_t){.armed = true, .sonar = SONAR_OPEN};
    transcript("朝我转", WAKE);
    assert(spoken == CUE_TURN && issued == STOP);
    atomic_store(&playback_done, live_turn);
    transcript("右边呀！", FOLLOWUP);
    assert(issued == RIGHT && !continuous);
    transcript("你过来", WAKE);
    assert(spoken == CUE_DIRECTION && issued == STOP);
    atomic_store(&playback_done, live_turn);
    transcript("左边，", FOLLOWUP);
    assert(issued == LEFT && continuous);
    transcript("左边", FOLLOWUP);
    assert(issued == STOP); // Consumed once.
    transcript("朝我转", WAKE);
    transcript("右边", FOLLOWUP);
    assert(issued == STOP); // Interrupted before playback completed.
    transcript("过来", WAKE);
    atomic_store(&playback_done, live_turn);
    ++live_turn; // An intervening locally handled command.
    transcript("左边", FOLLOWUP);
    assert(issued == STOP);

    const char *const questions[] = {"前进吗？", "后退吗？", "倒车吗？", "左转吗？", "右转吗？", "往前走吗？", NULL};
    for (int i = 0; questions[i]; ++i) {
        transcript(questions[i], WAKE);
        assert(issued == STOP && spoken == CUE_NONE);
    }
    const char *const stops[] = {"停车", "停下来", "快停下来", "停停停", "停车，停车", "停一下吧", "别走啦", "停车。等我一下。", NULL};
    for (int i = 0; stops[i]; ++i) {
        chassis.moving = true;
        transcript(stops[i], STOP_ONLY);
        assert(ended && !chassis.moving && chassis.armed && spoken == CUE_NONE);
        assert(!strcmp(stop_result, "asr"));
    }
    chassis.moving = true;
    transcript("不要停车", STOP_ONLY);
    assert(ended && chassis.moving && !strcmp(stop_result, "asr_rejected"));
    transcript("左转", STOP_ONLY);
    assert(ended && chassis.moving && issued == STOP);
    transcript("急停。等我一下。", STOP_ONLY);
    assert(!strcmp(stop_result, "lock"));
    assert(ended && !chassis.moving && !chassis.armed && spoken == CUE_LOCK);
    puts("PASS transcript dispatch, turn versus travel, interrupted prompts, questions and stop-only capture");
}

int main(void)
{
    utterance_t job = {.id = 9};
    cue_t expected[] = {CUE_LOUD, CUE_SOFT, CUE_NONE, CUE_RESTORED, CUE_MAXIMUM};
    for (int cmd = VOICE_CMD_LOUDER; cmd <= VOICE_CMD_MAX_VOLUME; ++cmd) {
        job.command = cmd;
        handle_volume_command(&job);
        assert(spoken == expected[cmd - VOICE_CMD_LOUDER]);
    }
    assert(reports == 5 && volume == 100);
    cue_t cue = CUE_NONE;
    perform_local((intent_t){.type=INTENT_VOLUME_SET, .volume=35}, 9, &cue);
    assert(volume == 35 && cue == CUE_VOLUME);
    saved = false;
    handle_volume_command(&job);
    assert(spoken == CUE_WAIT && volume == 35);
    perform((intent_t){.type=INTENT_MARK}, &job, &cue);
    assert(cue == CUE_WAIT);
    perform((intent_t){.type=INTENT_REMEMBER}, &job, &cue);
    assert(cue == CUE_WAIT);
    saved = true;
    perform((intent_t){.type=INTENT_MARK}, &job, &cue);
    assert(cue == CUE_MARK);
    perform((intent_t){.type=INTENT_REMEMBER}, &job, &cue);
    assert(cue == CUE_REMEMBER);
    perform_local((intent_t){.type=INTENT_VOICE_PACE, .pace=PACE_SLOW}, 9, &cue);
    assert(cue == CUE_SLOW && atomic_load(&voice_pace) == PACE_SLOW);
    perform_local((intent_t){.type=INTENT_END_DIALOG}, 9, &cue);
    assert(ended && cue == CUE_BYE);
    assert(motion_feedback_cue(MOTION_FEEDBACK_DECLINED) == CUE_NONE);
    assert(motion_feedback_cue(MOTION_FEEDBACK_DIRECTION) == CUE_DIRECTION);
    for (action_t action = STOP; action <= WIGGLE; ++action) {
        intent_t i = {.type = action == STOP ? INTENT_STOP : INTENT_DRIVE, .action = action};
        assert(local_motion(i));
        execute_motion(i, 9, "test", true, true);
        if (action == STOP) assert(!strcmp(stop_result, "local"));
        assert(spoken == CUE_NONE);
    }
    mock_started = false;
    chassis.blocked = true;
    chassis.sonar = SONAR_DISTANCE;
    execute_motion((intent_t){.type=INTENT_DRIVE, .action=FORWARD}, 9, "前进", false, true);
    assert(spoken == CUE_BLOCKED);
    execute_motion((intent_t){.type=INTENT_MOTOR_LOCK}, 9, "急停", true, true);
    assert(!chassis.armed && spoken == CUE_LOCK);
    execute_motion((intent_t){.type=INTENT_DRIVE, .action=FORWARD}, 9, "前进", true, true);
    assert(spoken == CUE_LOCKED);
    int count = reports;
    job.id = 8;
    handle_volume_command(&job);
    assert(count == reports && volume == 35);
    puts("PASS offline volume, muted and failed changes, persistence, stale turns, silent moves and lock");
    check_transcripts();
}
