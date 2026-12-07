#pragma once
#include "robot.h"

void control_start(void);
bool control_arm(motion_source_t source, int64_t received_at);
void control_stop(motion_source_t source, bool disarm);
void control_voice_capture(void);
bool control_hands_free_idle(void);
void control_wifi_lost(void);

bool control_enter_provisioning(void);
bool control_provisioning(void);
bool control_restarting(void);
bool control_begin_restart(void);
bool control_schedule_restart(void);
void control_cancel_restart(void);

bool control_web_start(action_t action, int speed, int session, int epoch, int64_t issued_ms);
bool control_web_update(action_t action, int speed, int session, int epoch, int64_t issued_ms);
bool control_web_keep(int session, int epoch, int64_t issued_ms);
void control_web_release(int session, int epoch);
uint32_t control_gamepad_drive(uint32_t ticket, drive_target_t target, int64_t received_at);
void control_gamepad_release(uint32_t ticket);
unsigned control_gamepad_generation(void);
void control_invalidate_gamepad_input(void);
uint32_t control_gamepad_drive_report(uint32_t ticket, drive_target_t target, int64_t received_at,
                                      unsigned generation);
bool control_gamepad_arm_report(int64_t received_at, unsigned generation);

// Navigation shares this lock so authorization and planner transitions are atomic.
void control_lock(void);
bool control_try_lock(void);
void control_unlock(void);
bool control_motion_available_locked(void);
bool control_web_arm_locked(void);
bool control_web_command_fresh_locked(int epoch, int64_t issued_ms);
motion_source_t control_remote_source_locked(void);
int control_stop_epoch(void);
void control_tick_locked(void);
