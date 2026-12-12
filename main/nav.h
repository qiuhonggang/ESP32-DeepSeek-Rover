#pragma once
#include "cJSON.h"
#include "grid.h"
#include "robot.h"

void nav_start(void);
uint32_t nav_sound_turn(void);
void nav_approach_prompt_done(uint32_t turn, int64_t listen_from_us);
// Positive angles are on the chassis' left.
void nav_observe_sound(uint32_t turn, int bearing_deg, bool near, int64_t now);
bool nav_continuous_active(void);
bool nav_stop_continuous(void);
bool nav_stop_other_continuous(void);
bool nav_set_origin(bool clear, heading_t heading);
bool nav_explore(void);
bool nav_explore_for_turn(uint32_t turn);
// An unknown bearing starts listening at rest. Each advance requires fresh speech.
bool nav_approach_for_turn(direction_t direction, int speed, uint32_t turn);
bool nav_forward_for_turn(int speed, uint32_t turn);
bool nav_roam_for_turn(int speed, uint32_t turn);
bool nav_go(cell_pos_t goal);
bool nav_web_command(const char *cmd, action_t action, int speed, int duration_ms, int wheel,
                     cell_pos_t goal, const char *place, int epoch, int64_t issued_ms);
bool nav_go_name(const char *name);
bool nav_go_name_for_turn(const char *name, uint32_t turn);
bool nav_mark(const char *name);
bool nav_mark_for_turn(const char *name, uint32_t turn);
bool nav_save(void);
bool nav_calibrate(action_t action);
uint32_t nav_manual(action_t action, int speed, int duration_ms, motion_source_t source, int wheel);
uint32_t nav_voice_drive(action_t action, int speed, voice_move_t move, uint32_t turn);
cJSON *nav_drive_json(void);
cJSON *nav_json(const char *known_map);
void nav_prompt_context(char *buffer, size_t length);

// Vehicle control calls these while holding the shared control lock.
bool nav_idle_locked(void);
bool nav_planner_idle_locked(void);
bool nav_roam_active_locked(void);
void nav_note_remote_locked(const char *message);
void nav_stop_locked(bool disarm);
