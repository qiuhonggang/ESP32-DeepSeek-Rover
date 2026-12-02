#pragma once
#include "robot.h"

void control_start(void);
bool control_arm(motion_source_t source, int64_t received_at);
void control_stop(motion_source_t source, bool disarm);
void control_voice_capture(void);
void control_wifi_lost(void);

bool control_enter_provisioning(void);
bool control_provisioning(void);
bool control_restarting(void);
bool control_begin_restart(void);
bool control_schedule_restart(void);
void control_cancel_restart(void);

bool control_web_start(action_t action, int speed, int session, int epoch);
bool control_web_update(action_t action, int speed, int session, int epoch);
bool control_web_keep(int session, int epoch);
void control_web_release(int session, int epoch);
uint32_t control_gamepad_drive(uint32_t ticket, drive_target_t target, int64_t received_at);
void control_gamepad_release(uint32_t ticket);

// Navigation shares this lock so authorization and planner transitions are atomic.
void control_lock(void);
bool control_try_lock(void);
void control_unlock(void);
bool control_motion_available_locked(void);
motion_source_t control_remote_source_locked(void);
int control_remote_epoch_locked(void);
void control_tick_locked(void);
