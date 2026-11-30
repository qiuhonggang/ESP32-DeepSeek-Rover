#pragma once
#include "cJSON.h"
#include "grid.h"
#include "robot.h"

void nav_start(void);
void nav_stop(bool disarm);
void nav_on_voice_capture(void);
bool nav_following_sound(void);
void nav_observe_sound(direction_t direction, int64_t now);
bool nav_continuous_active(void);
bool nav_stop_continuous(void);
bool nav_set_origin(bool clear, heading_t heading);
bool nav_explore(void);
bool nav_explore_for_turn(uint32_t turn);
// DIR_CENTER is accepted only when the caller has confirmed the speaker is in front.
bool nav_approach_for_turn(direction_t direction, int speed, uint32_t turn);
bool nav_forward_for_turn(int speed, uint32_t turn);
bool nav_roam_for_turn(int speed, uint32_t turn);
bool nav_remote_start(action_t action, int speed, int session);
bool nav_remote_update(action_t action, int speed, int session);
bool nav_remote_keep(int session);
void nav_remote_stop(int session);
uint32_t nav_gamepad_drive(uint32_t ticket, drive_target_t target, int64_t received_at);
void nav_gamepad_release(uint32_t ticket);
bool nav_gamepad_arm(void);
void nav_wifi_lost(void);
bool nav_go(cell_pos_t goal);
bool nav_go_name(const char *name);
bool nav_go_name_for_turn(const char *name, uint32_t turn);
bool nav_mark(const char *name);
bool nav_mark_for_turn(const char *name, uint32_t turn);
bool nav_save(void);
bool nav_calibrate(action_t action);
uint32_t nav_manual(action_t action, int speed, int duration_ms, motion_source_t source, int wheel);
uint32_t nav_voice_motion(action_t action, int speed, int duration_ms, uint32_t turn);
cJSON *nav_json(void);
void nav_prompt_context(char *buffer, size_t length);
