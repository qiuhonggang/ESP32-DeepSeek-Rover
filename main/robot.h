#pragma once
#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include "wifi_order.h"
#include "drive.h"

enum {
    PIN_BOOT = 0,
    // H2: sonar on pins 4–5, shared I2S on pins 6–9.
    PIN_TRIG = 1, PIN_ECHO = 2,
    PIN_BCLK = 42, PIN_WS = 41, PIN_MIC = 40, PIN_SPEAKER = 39,
    // H1: front on pins 8–11, rear on pins 16–19, shared enable on pin 20.
    PIN_LF_A = 15, PIN_LF_B = 16, PIN_RF_A = 17, PIN_RF_B = 18,
    PIN_LR_A = 10, PIN_LR_B = 11, PIN_RR_A = 12, PIN_RR_B = 13,
    PIN_SLEEP = 14,
    SAMPLE_RATE = 16000, MAX_FRAME = 512, MAX_WIRE_BYTES = 2048,
};

typedef enum {
    SRC_NAV = 1, SRC_VOICE, SRC_WEB, SRC_APPROACH, SRC_CONTINUOUS, SRC_ROAM, SRC_REMOTE, SRC_GAMEPAD,
    SRC_ROAM_BACKTRACK
} motion_source_t;
typedef enum { STOP, FORWARD, BACK, LEFT, RIGHT, WIGGLE } action_t;
typedef enum { VOICE_MOVE_AUTO, VOICE_MOVE_FINE, VOICE_MOVE_FACE } voice_move_t;
typedef enum { DIR_UNKNOWN, DIR_LEFT, DIR_CENTER, DIR_RIGHT } direction_t;
typedef enum { MOTION_IDLE, MOTION_RUNNING, MOTION_DONE, MOTION_ABORTED } motion_result_t;
enum { APPROACH_MAX_PWM = 145, MOTOR_MAX_PWM = 255 };
enum { MOTION_MIN_MS = 80, VOICE_NORMAL_PWM = 200, VOICE_FORWARD_MAX_MS = 3000, VOICE_BACK_MAX_MS = 720 };
enum { ROAM_BACKOFF_MS = 180, ROAM_BACKOFF_PWM = 115 };
typedef enum {
    PLAYBACK_NONE, PLAYBACK_COMPLETE, PLAYBACK_WAKE_WORD, PLAYBACK_MANUAL,
    PLAYBACK_I2S_ERROR, PLAYBACK_TIMEOUT, PLAYBACK_NETWORK_LOST, PLAYBACK_CLOUD_ERROR, PLAYBACK_VOICE,
} playback_result_t;

enum { VOICE_WAKE_FOLLOWUP, VOICE_WAKE_EVERY_TURN, VOICE_WAKE_NEARBY, VOICE_WAKE_NAME };

typedef struct {
    char legacy_ssid[33], legacy_password[65];  // Keep the layout of NVS v1–v3.
    char api_key[161], console_key[25], voice[10], profile[301];
    int stop_cm, speed, nav_speed, step_ms, turn_left_ms, turn_right_ms, cell_cm;
    int polarity[4];
    int vad_rms, barge_rms, mic_spacing_mm, volume, ref_delay;
    bool history, barge;
    uint32_t wake_choice;  // Persistent wake word ID, independent of menu order.
    char ap_password[64];
    wifi_profiles_t wifi_profiles;
    uint32_t tts_local;  // Appended to preserve the NVS v4 prefix.
    uint32_t swap_rear;  // Appended after the NVS v5 prefix.
    uint32_t quiet_pwm;  // Appended after the NVS v6 prefix.
    uint32_t wake_mode;  // The NVS v8 field used values 0 and 1.
} robot_config_t;

typedef struct {
    int cm;
    bool valid, blocked, drive_blocked, armed, moving, braking, output_fault;
    sonar_state_t sonar;
    uint32_t measurement, ticket;
    int echo_us, sample_age_ms, wheel, pwm, duration_ms, elapsed_ms;
    int last_wheel_pwm[4];
    const char *stop_reason;
    motion_result_t result;
    action_t action, last_action;
} motion_status_t;

typedef struct {
    int left_rms, right_rms, speech_rms, focus_rms, speaker_pcm_peak;
    uint32_t i2s_rx_errors, i2s_tx_errors, i2s_tx_queue_overruns, i2s_rx_queue_overruns;
    uint32_t command_queue_overruns;
    uint32_t capture_stack_free, array_stack_free;
    uint32_t playback_underruns, barge_checks, wake_cue, focus_rejected;
    uint32_t array_frames, array_eligible_frames, quiet_tail_frames, unseparated_wakes, separated_wakes;
    uint32_t capture_id, hands_free_captures, name_captures;
    int followup_ms, wake_ack_ms, wake_cue_submit_ms, play_buffer_ms;
    int capture_ms, voiced_ms, capture_peak_rms, noise_rms, voice_gate_rms;
    const char *capture_result;
    int command_candidate, command_score, command_body_ms, command_tail_ms, command_span_ms;
    int command_graph_candidate, command_graph_score;
    direction_t direction, focus_direction;
    playback_result_t playback_result;
    bool listening, speaking, aec, wake_ready, local_commands_ready;
} audio_status_t;

typedef enum {
    UP_WAKE, UP_AUDIO, UP_END, UP_ABORT, UP_INTERRUPT, UP_LOCAL_REWAKE,
    UP_PLAY_BEGIN, UP_PLAY_DONE, UP_PLAY_ABORT,
} uplink_type_t;
typedef struct {
    uplink_type_t type;
    uint32_t id;
    uint32_t at_ms;
    uint16_t bytes;
    uint16_t tail_ms, wake_at_ms;
    direction_t direction;
    bool asr_only, compare_asr, wake_detected, keep_unseparated, stop_only, acoustic_forward;
    bool followup, hands_free, named_capture, name_confirmed;
    // UP_AUDIO is consumed synchronously by the recording owner.
    const int16_t *pcm, *unseparated_pcm;
} uplink_t;

extern robot_config_t robot_config;

static inline int voice_forward_room_cm(int cm)
{
    int room = cm - sonar_voice_clearance(robot_config.stop_cm);
    // Do not round a near-wall move up to the motor's minimum pulse.
    if (room * robot_config.step_ms < MOTION_MIN_MS * robot_config.cell_cm) return 0;
    return room;
}

// The chassis has no encoders. Scale its measured time per cell by the
// ratio between calibration and actual drive PWM.
static inline int voice_travel_ms(int cm, int pwm)
{
    int calibrated = robot_config.nav_speed;
    if (calibrated > robot_config.speed) calibrated = robot_config.speed;
    if (robot_config.cell_cm <= 0 || pwm <= 0) return 0;
    return robot_config.step_ms * cm * calibrated / (robot_config.cell_cm * pwm);
}

void motion_start(void);
uint32_t motion_submit(action_t action, int speed, int duration_ms, motion_source_t source, int wheel);
bool motion_renew(uint32_t ticket, int steering);
uint32_t motion_drive(uint32_t ticket, drive_target_t target, int64_t deadline, motion_source_t source);
bool motion_drive_keep(uint32_t ticket, int64_t deadline);
bool motion_arm(bool startup);
void motion_stop(bool disarm);
motion_status_t motion_status(void);
void motion_read_wheel_pwm(int pwm[4]);
action_t action_from_name(const char *name);
const char *action_name(action_t action);

enum { WAKE_ID_XIAOZHI = 2 };
typedef struct {
    uint32_t id;
    const char *model;
    const char *phrase;
    const char *aliases[3];
} wake_option_t;
extern const wake_option_t wake_options[];
extern const unsigned wake_option_count;
unsigned wake_option_index(uint32_t saved_id);
const wake_option_t *audio_selected_wake(void);
void audio_prepare_pins(void);
bool audio_start(void);
bool audio_local_commands_ready(void);
audio_status_t audio_status(bool stack_usage);
void audio_set_volume(int volume);
int audio_volume(void);
bool audio_begin_play(uint32_t id, bool isolated);
bool audio_begin_cloud_play(uint32_t id, bool websocket);
bool audio_begin_local_play(uint32_t id, const atomic_bool *cancelled);
bool audio_push_play(uint32_t id, const void *data, size_t size);
bool audio_push_local_play(uint32_t id, const void *data, size_t size, const atomic_bool *cancelled);
void audio_end_play(uint32_t id);
void audio_interrupt(void);
void audio_network_lost(void);
void audio_cancel_turn(uint32_t id);
bool audio_turn_is_current(uint32_t id);
int audio_turn_bearing(uint32_t id);
int mic_bearing_degrees(float lag, int spacing_mm);
bool audio_prepare_playback_retry(uint32_t id);
void audio_offer_followup(uint32_t id);
void audio_recover_playback(uint32_t id);
void audio_end_dialog(uint32_t id);
bool audio_test_tone(void);
bool audio_wake_feedback(void);
void audio_gamepad_paired(void);
bool audio_rewake_for_turn(uint32_t id);
bool audio_approach_prompt(uint32_t id);
bool audio_listen_once(bool asr_only, bool compare_asr);
uint32_t audio_begin_debug_turn(void);
const char *direction_name(direction_t direction);
const char *playback_result_name(playback_result_t result);
typedef struct { int32_t previous, filtered_q8; } pcm_highpass_t;
int16_t pcm_highpass(pcm_highpass_t *filter, int16_t input);
enum { SPEAKER_FADE_SAMPLES = SAMPLE_RATE / 200 };
enum { SPEAKER_MAX_VOLUME = 100, SPEAKER_DEFAULT_VOLUME = 28 };
typedef struct {
    pcm_highpass_t filter;
    int gain_q8, last, tail;
    unsigned attack, release;
} speaker_output_t;
void pcm_speaker_render(speaker_output_t *state, const int16_t *pcm, size_t samples,
                        size_t frames, bool starts, bool ends, int volume, int32_t *stereo);
int pcm_rms(const int16_t *pcm, size_t count);
typedef struct {
    size_t first, end;  // Original 16 kHz sample indices; end is exclusive.
    bool clear_voice;
} asr_window_t;
typedef int (*pcm_rms_reader_t)(const void *context, size_t first, size_t count);
asr_window_t pcm_asr_window_read(const int16_t *pcm, pcm_rms_reader_t other_rms, const void *other,
                                 size_t samples, int room_rms);
asr_window_t pcm_asr_window(const int16_t *pcm, const int16_t *other, size_t samples, int room_rms);

enum { PCM_GAIN_DEFAULT_Q8 = 416 };
void pcm_raise_quiet(int16_t *pcm, size_t count, int floor_rms, int max_gain_q8);
void pcm_raise_wake(int16_t *pcm, size_t count, int floor_rms);
bool estimate_speech_lag(const int16_t *left, const int16_t *right, int count, int spacing_mm, int *lag);
enum { WAKE_MIX_MAX_LAG = 12 };
typedef struct {
    int lag;
    int16_t left_tail[WAKE_MIX_MAX_LAG], right_tail[WAKE_MIX_MAX_LAG];
} wake_mix_t;
int estimate_wake_mix_lag(const int16_t *left, const int16_t *right, int count, int spacing_mm);
bool pcm_align_wake_mix(wake_mix_t *state, const int16_t *left, const int16_t *right,
                        size_t count, int lag, int16_t *output);
direction_t estimate_direction(const int16_t *left, const int16_t *right, int count, int spacing_mm);
direction_t speech_direction(const unsigned votes[DIR_RIGHT + 1]);

void network_load_config(void);
void network_start(void);
bool network_ready(void);
bool network_wifi_up(void);
bool network_change_volume(int amount, bool relative, int *applied);

void cloud_start(void);
bool cloud_uplink(const uplink_t *packet);
