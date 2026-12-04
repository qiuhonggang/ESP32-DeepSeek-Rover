#include "nav.h"
#include "gamepad_input.h"
#include "rover_control.h"
#include "control_sdk.h"
#include <setjmp.h>
#include "rover_store.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int64_t now = 1000, lease;
static motion_status_t chassis;
static bool wifi, local_commands, fail_timer, prompt_available, fail_planner;
static bool trusted_config = true;
static bool planner_error;
static bool mutexes[2];
static unsigned mutex_count, interruptions, network_interruptions, restarts;
static esp_timer_create_args_t restart_task;
static int64_t restart_at;
static void (*planner)(void *);
static jmp_buf planner_yield;
static const drive_target_t forward = {100, 100};
robot_config_t robot_config = {
    .cell_cm = 25, .stop_cm = 10, .step_ms = 690, .nav_speed = 140, .turn_left_ms = 330, .turn_right_ms = 360,
};

void control_test_log_error(const char *tag, const char *message)
{
    assert(fail_planner && !strcmp(tag, "nav") && !strcmp(message, "Navigation task unavailable"));
    planner_error = true;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    assert(mutex_count < sizeof(mutexes) / sizeof(*mutexes));
    return &mutexes[mutex_count++];
}

int xSemaphoreTake(SemaphoreHandle_t lock, unsigned ticks)
{
    if (*lock && !ticks) return 0;
    assert(!*lock);
    *lock = true;
    return pdTRUE;
}

void xSemaphoreGive(SemaphoreHandle_t lock)
{
    assert(*lock);
    *lock = false;
}

int xTaskCreateWithCaps(void (*task)(void *), const char *name, unsigned stack_bytes, void *data,
                        unsigned priority, void *handle, unsigned caps)
{
    assert(task && !strcmp(name, "planner") && stack_bytes == 5632 && priority && !data && !handle);
    assert(caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (fail_planner) return 0;
    planner = task;
    return pdPASS;
}

void vTaskDelay(unsigned ticks) { assert(ticks && !mutexes[0]); longjmp(planner_yield, 1); }
int64_t esp_timer_get_time(void) { return now; }
uint32_t esp_random(void) { return 12345; }
void esp_restart(void) { ++restarts; }

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer)
{
    restart_task = *args;
    *timer = &restart_task;
    return ESP_OK;
}

esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t delay)
{
    assert(timer == &restart_task && !restart_at);
    if (fail_timer) return ESP_ERR_NO_MEM;
    restart_at = now + (int64_t)delay;
    return ESP_OK;
}

esp_err_t rover_store_open(rover_data_t name, int mode, nvs_handle_t *handle)
{
    (void)name; (void)mode; (void)handle;
    return ESP_ERR_NO_MEM;
}

esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *data, size_t *length)
{
    (void)handle; (void)key; (void)data; (void)length;
    assert(false);
    return ESP_ERR_NO_MEM;
}

esp_err_t nvs_set_blob(nvs_handle_t handle, const char *key, const void *data, size_t length)
{
    (void)handle; (void)key; (void)data; (void)length;
    assert(false);
    return ESP_ERR_NO_MEM;
}

esp_err_t nvs_commit(nvs_handle_t handle) { (void)handle; assert(false); return ESP_ERR_NO_MEM; }
void nvs_close(nvs_handle_t handle) { (void)handle; assert(false); }

#ifndef __APPLE__
size_t test_strlcpy(char *dst, const char *src, size_t size)
{
    size_t length = strlen(src);
    if (size) {
        size_t bytes = length < size - 1 ? length : size - 1;
        memcpy(dst, src, bytes);
        dst[bytes] = '\0';
    }
    return length;
}
#endif

bool network_wifi_up(void) { return wifi; }
bool network_config_trusted(void) { return trusted_config; }
bool network_ready(void) { return wifi && !control_restarting(); }
bool audio_local_commands_ready(void) { return local_commands; }
bool audio_turn_is_current(uint32_t turn) { return turn == 42; }
bool audio_approach_prompt(uint32_t turn) { assert(turn == 42); return prompt_available; }
void audio_interrupt(void) { assert(mutexes[0]); ++interruptions; }
void audio_network_lost(void) { assert(mutexes[0]); ++network_interruptions; }

motion_status_t motion_status(void)
{
    if (lease && now >= lease && chassis.result == MOTION_RUNNING) {
        chassis.result = MOTION_ABORTED;
        chassis.stop_reason = "lease";
        chassis.moving = false;
    }
    return chassis;
}

bool motion_arm(bool startup)
{
    assert(mutexes[0]);
    assert(!startup || wifi || local_commands);
    if ((startup && chassis.blocked) || chassis.result == MOTION_RUNNING) return false;
    chassis.armed = true;
    return true;
}

void motion_stop(bool disarm)
{
    assert(mutexes[0]);
    if (disarm) chassis.armed = false;
    if (chassis.result == MOTION_RUNNING) {
        chassis.result = MOTION_ABORTED;
        chassis.stop_reason = disarm ? "lock" : "stop";
    }
    chassis.moving = false;
    lease = 0;
}

uint32_t motion_drive(uint32_t ticket, drive_target_t target, int64_t deadline, motion_source_t source)
{
    assert(mutexes[0]);
    assert(source == SRC_REMOTE || source == SRC_GAMEPAD || !ticket);
    motion_status_t current = motion_status();
    if (!current.armed || !drive_has_input(target) || deadline <= now) return 0;
    if (ticket ? current.ticket != ticket || current.result != MOTION_RUNNING :
                 current.result == MOTION_RUNNING) return 0;
    if (!ticket) ++chassis.ticket;
    lease = deadline;
    chassis.result = MOTION_RUNNING;
    chassis.moving = true;
    return chassis.ticket;
}

bool motion_drive_keep(uint32_t ticket, int64_t deadline)
{
    return motion_drive(ticket, forward, deadline, SRC_REMOTE) != 0;
}

uint32_t motion_submit(action_t action, int speed, int duration_ms, motion_source_t source, int wheel)
{
    (void)wheel;
    if (action < FORWARD || action > WIGGLE) return 0;
    if (source == SRC_CONTINUOUS && !sonar_can_guard(chassis.sonar)) return 0;
    uint32_t ticket = motion_drive(0, (drive_target_t){speed, speed}, now + DRIVE_WEB_LEASE_US, source);
    if (ticket && source == SRC_CONTINUOUS) lease = 0;
    if (ticket) {
        chassis.last_action = action;
        chassis.duration_ms = duration_ms;
        chassis.pwm = speed;
    }
    return ticket;
}

bool motion_renew(uint32_t ticket) { return motion_drive_keep(ticket, now + DRIVE_WEB_LEASE_US); }

static int epoch(void)
{
    cJSON *state = nav_json(NULL);
    int value = cJSON_GetObjectItemCaseSensitive(state, "remote_epoch")->valueint;
    cJSON_Delete(state);
    return value;
}

static void expect_navigation(const char *mode, const char *owner)
{
    cJSON *state = nav_json(NULL);
    assert(!strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(state, "mode")), mode));
    assert(!strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(state, "remote")), owner));
    cJSON_Delete(state);
}

static void tick(void)
{
    control_lock();
    control_tick_locked();
    control_unlock();
}

static void planner_step(void)
{
    if (setjmp(planner_yield) == 0) planner(NULL);
}

static void sound_approach(void)
{
    chassis.sonar = SONAR_OPEN;
    chassis.sample_age_ms = 0;
    assert(!wifi && chassis.armed && !chassis.moving);
    assert(!nav_approach_for_turn(DIR_CENTER, 130, 41));
    assert(nav_approach_for_turn(DIR_UNKNOWN, 130, 42));
    planner_step();
    assert(nav_sound_turn() && !chassis.moving);
    nav_observe_sound(42, DIR_CENTER, now);
    planner_step();
    assert(chassis.moving && chassis.last_action == FORWARD && chassis.pwm == 130 && chassis.duration_ms == 480);
    chassis.result = MOTION_DONE;
    chassis.moving = false;
    planner_step();
    now += 400000;
    ++chassis.measurement;
    planner_step();
    assert(nav_sound_turn() && !chassis.moving);
    nav_observe_sound(42, DIR_LEFT, now);
    planner_step();
    assert(chassis.moving && chassis.last_action == LEFT);
    chassis.blocked = true;
    planner_step();
    assert(!nav_sound_turn() && !chassis.moving && chassis.armed);
    chassis.blocked = false;
    assert(nav_approach_for_turn(DIR_RIGHT, 130, 42));
    planner_step();
    assert(chassis.last_action == RIGHT && chassis.moving);
    chassis.sonar = SONAR_FAULT;
    planner_step();
    assert(!nav_sound_turn() && !chassis.moving);
    chassis.sonar = SONAR_OPEN;
    assert(nav_approach_for_turn(DIR_UNKNOWN, 130, 42));
    now += 10000000;
    planner_step();
    assert(!nav_sound_turn() && !chassis.moving && chassis.armed);
    prompt_available = true;
    assert(nav_approach_for_turn(DIR_UNKNOWN, 130, 42));
    int64_t after_prompt = now + 1200000;
    nav_approach_prompt_done(41, now);
    nav_observe_sound(42, DIR_CENTER, now);
    planner_step();
    assert(!chassis.moving);
    nav_approach_prompt_done(42, after_prompt);
    now = after_prompt - 1;
    nav_observe_sound(42, DIR_CENTER, now);
    planner_step();
    assert(!chassis.moving);
    now = after_prompt + 9999999;
    planner_step();
    assert(nav_sound_turn() == 42 && !chassis.moving);
    nav_observe_sound(41, DIR_CENTER, now);
    planner_step();
    assert(!chassis.moving);
    nav_observe_sound(42, DIR_CENTER, now);
    planner_step();
    assert(chassis.moving && chassis.last_action == FORWARD);
    control_stop(SRC_VOICE, false);
    nav_approach_prompt_done(42, now);
    assert(!nav_sound_turn() && !chassis.moving);
    prompt_available = false;
    puts("PASS offline approach waits for a bearing, issues one step per observation, turns, stops at faults or loss");
}

static void startup(void)
{
    tick();
    assert(!chassis.armed);
    local_commands = true;
    trusted_config = false;
    tick();
    assert(!chassis.armed);
    trusted_config = true;
    tick();
    assert(chassis.armed);
    control_stop(SRC_WEB, true);
    tick();
    assert(!chassis.armed && interruptions == 1);
    assert(control_arm(SRC_WEB, 0));
    puts("PASS startup auto-arm is one-shot and explicit lock latches");
}

static unsigned allocation_number, fail_allocation;

static void *snapshot_alloc(size_t bytes)
{
    return ++allocation_number == fail_allocation ? NULL : malloc(bytes);
}

static void test_snapshot_allocation_failure(const char *known_map)
{
    cJSON_Hooks hooks = {.malloc_fn = snapshot_alloc, .free_fn = free};
    cJSON_InitHooks(&hooks);
    fail_allocation = allocation_number = 0;
    cJSON *complete = nav_json(known_map);
    assert(complete && cJSON_GetObjectItemCaseSensitive(complete, "map_id"));
    if (!known_map) {
        assert(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(complete, "cells")) == GRID_SIDE);
        assert(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(complete, "points")) > 0);
    }
    unsigned allocations = allocation_number;
    cJSON_Delete(complete);
    for (fail_allocation = 1; fail_allocation <= allocations; ++fail_allocation) {
        allocation_number = 0;
        assert(nav_json(known_map) == NULL);
    }
    cJSON_InitHooks(NULL);
}

static void web_and_navigation(void)
{
    cJSON *initial = nav_json(NULL);
    const char *tag = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(initial, "map_id"));
    assert(tag && cJSON_GetObjectItemCaseSensitive(initial, "cells"));
    cJSON *cached = nav_json(tag);
    assert(!cJSON_GetObjectItemCaseSensitive(cached, "cells") && !cJSON_GetObjectItemCaseSensitive(cached, "points"));
    assert(cJSON_GetObjectItemCaseSensitive(cached, "remote_epoch"));
    cJSON_Delete(cached);
    assert(nav_set_origin(true, NORTH) && nav_mark("cache test"));
    cJSON *changed = nav_json(tag);
    test_snapshot_allocation_failure(NULL);
    test_snapshot_allocation_failure(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(changed, "map_id")));
    assert(cJSON_GetObjectItemCaseSensitive(changed, "cells") && cJSON_GetObjectItemCaseSensitive(changed, "points"));
    cJSON_Delete(changed);
    cJSON_Delete(initial);
    int old = epoch();
    assert(old > 0 && !control_web_start(FORWARD, 100, 101, 0, now / 1000));
    assert(nav_set_origin(true, NORTH) && nav_explore());
    assert(!control_web_start(FORWARD, 100, 101, old, now / 1000));
    assert(!control_gamepad_drive(0, forward, now));
    control_stop(SRC_WEB, false);
    assert(chassis.armed && epoch() != old);
    int current = epoch();
    control_web_release(102, current);
    assert(!control_web_start(FORWARD, 100, 102, current, now / 1000));
    assert(!control_web_start(FORWARD, 256, 103, current, now / 1000));
    assert(control_web_start(FORWARD, 255, 103, current, now / 1000));
    expect_navigation("remote", "web");
    control_voice_capture();
    assert(chassis.moving);
    assert(!nav_set_origin(false, NORTH) && !nav_roam_for_turn(100, 0));
    assert(!nav_manual(FORWARD, 100, 200, SRC_WEB, -1));
    assert(!control_gamepad_drive(0, forward, now));
    assert(!control_web_update(LEFT, 256, 103, current, now / 1000));
    assert(control_web_update(LEFT, 255, 103, current, now / 1000));
    assert(!control_web_keep(103, old, now / 1000) && control_web_keep(103, current, now / 1000));
    control_web_release(103, old);
    assert(chassis.moving);
    unsigned audio_before = interruptions;
    control_stop(SRC_VOICE, false);
    assert(chassis.armed && !chassis.moving && interruptions == audio_before);
    expect_navigation("idle", "");
    assert(!control_web_start(FORWARD, 100, 104, current, now / 1000));
    assert(control_web_start(FORWARD, 100, 104, epoch(), now / 1000));
    int before_lock = epoch();
    control_stop(SRC_GAMEPAD, true);
    assert(!chassis.armed && !chassis.moving && interruptions == audio_before + 1);
    assert(control_arm(SRC_WEB, 0));
    assert(!control_web_start(BACK, 100, 105, before_lock, now / 1000));
    puts("PASS control ownership, stop versus lock, stale web starts and releases");
}

static void delayed_web_input(void)
{
    int current = epoch(), session = 610;
    now = 1000000;
    int64_t sent_at = now / 1000;
    assert(!control_web_start(FORWARD, 100, session, current, -1));
    assert(!control_web_start(FORWARD, 100, session, current, sent_at + 1));
    now += DRIVE_WEB_LEASE_US;
    assert(!control_web_start(FORWARD, 100, session, current, sent_at));
    sent_at = now / 1000;
    now += 90000;
    assert(control_web_start(FORWARD, 100, session, current, sent_at));
    assert(lease == sent_at * 1000 + DRIVE_WEB_LEASE_US);
    now += 120000;
    assert(control_web_keep(session, current, sent_at + 80));
    assert(lease == (sent_at + 80) * 1000 + DRIVE_WEB_LEASE_US);
    assert(!control_web_keep(session, current, sent_at - 100));
    control_web_release(session, current);
    assert(!control_web_update(FORWARD, 100, session, current, now / 1000));
    assert(!control_web_start(FORWARD, 100, session, current, now / 1000));
    assert(!chassis.moving);
    assert(control_web_start(FORWARD, 100, session + 1, current, now / 1000));
    now += DRIVE_WEB_LEASE_US;
    assert(control_web_start(FORWARD, 100, session + 2, current, now / 1000));
    assert(!control_web_keep(session + 1, current, now / 1000));
    control_web_release(session + 2, current);
    puts("PASS delayed browser commands retain their original expiry and cannot restart after release");
}

static void gamepad_stop_and_arm(void)
{
    ++now;
    assert(control_gamepad_drive(0, forward, now));
    control_stop(SRC_GAMEPAD, false);
    assert(chassis.armed && !chassis.moving);
    control_stop(SRC_WEB, true);
    chassis.blocked = chassis.drive_blocked = true;
    assert(control_arm(SRC_GAMEPAD, ++now));
    assert(chassis.armed && !chassis.moving);
    chassis.blocked = chassis.drive_blocked = false;
    puts("PASS ordinary gamepad stop preserves enable and a deliberate arm is independent of the forward gate");
}

static void wifi_loss(void)
{
    wifi = true;
    assert(nav_forward_for_turn(100, 42));
    control_voice_capture();
    assert(nav_continuous_active() && chassis.moving);
    control_stop(SRC_VOICE, false);
    assert(!nav_continuous_active() && !chassis.moving);

    ++now;
    uint32_t ticket = control_gamepad_drive(0, forward, now);
    assert(ticket);
    expect_navigation("remote", "gamepad");
    control_voice_capture();
    assert(chassis.moving);
    int current = epoch();
    wifi = false;
    control_wifi_lost();
    assert(network_interruptions == 1 && chassis.moving && chassis.armed && epoch() == current);
    assert(!control_web_start(FORWARD, 100, 106, current, now / 1000));
    assert(control_gamepad_drive(ticket, forward, ++now) == ticket);
    now += DRIVE_PAD_LEASE_US;
    tick();
    expect_navigation("idle", "");
    assert(!chassis.moving && chassis.armed);
    assert(control_web_start(FORWARD, 100, 106, current, now / 1000));
    control_wifi_lost();
    assert(network_interruptions == 2 && !chassis.moving && chassis.armed && epoch() != current);
    assert(control_arm(SRC_WEB, 0));
    assert(!control_gamepad_drive(0, forward, now));
    assert(!control_gamepad_drive(ticket, forward, ++now));
    ticket = control_gamepad_drive(0, forward, now);
    assert(ticket);
    now += DRIVE_PAD_LEASE_US;
    control_wifi_lost(); // Lease expired before the planner cleared ownership.
    assert(network_interruptions == 3 && !chassis.moving && chassis.armed);
    assert(control_arm(SRC_WEB, 0));
    puts("PASS Wi-Fi loss preserves active Bluetooth and arming, stops web, and retires expired leases");
}

static void restore_old_scan_flags(void)
{
    grid_t old = {0};
    cell_pos_t home = {GRID_CENTER, GRID_CENTER};
    grid_set(&old, home, CELL_FREE);
    grid_set(&old, grid_offset(home, NORTH), CELL_FREE);
    grid_set(&old, grid_offset(home, EAST), CELL_BLOCKED);
    for (heading_t direction = NORTH; direction <= WEST; ++direction) grid_mark_scanned(&old, home, direction);
    grid_revalidate_scans(&old);
    assert(grid_scans(&old, home) == ((1u << NORTH) | (1u << EAST)));
    assert(grid_get(&old, grid_offset(home, EAST)) == CELL_BLOCKED);
}

static void sustained_and_scans(void)
{
    chassis.sonar = SONAR_OPEN;
    chassis.blocked = false;
    assert(!wifi && nav_forward_for_turn(130, 42));
    uint32_t ticket = chassis.ticket;
    now += 1500000;
    planner_step();
    control_voice_capture();
    assert(!nav_stop_other_continuous());
    assert(nav_forward_for_turn(130, 42) && chassis.ticket == ticket && chassis.moving);
    chassis.sonar = SONAR_STALE;
    planner_step();
    assert(!chassis.moving && chassis.armed && !nav_continuous_active());
    assert(!nav_forward_for_turn(130, 42) && !nav_roam_for_turn(130, 0));
    chassis.sonar = SONAR_OPEN;
    assert(nav_roam_for_turn(130, 0));
    planner_step();
    assert(chassis.moving && chassis.last_action == FORWARD && !chassis.duration_ms);
    planner_step();
    assert(chassis.moving && chassis.last_action == FORWARD);
    // Even if the obstacle no longer reflects after braking, detour once.
    chassis.result = MOTION_ABORTED;
    chassis.stop_reason = "obstacle";
    chassis.moving = false;
    planner_step();
    ++chassis.measurement;
    chassis.sample_age_ms = 0;
    now += 200000;
    planner_step();
    assert(chassis.moving && (chassis.last_action == LEFT || chassis.last_action == RIGHT));
    chassis.sonar = SONAR_DISTANCE;
    chassis.cm = 4;
    chassis.result = MOTION_ABORTED;
    chassis.stop_reason = "obstacle";
    chassis.moving = false;
    planner_step();
    ++chassis.measurement;
    now += 200000;
    planner_step();
    assert(chassis.moving && chassis.last_action == BACK && chassis.duration_ms == ROAM_BACKOFF_MS);
    chassis.sonar = SONAR_FAULT;
    planner_step();
    assert(!chassis.moving && chassis.armed && !nav_continuous_active());

    assert(nav_set_origin(true, NORTH) && nav_explore());
    for (int i = 0; i < 220; ++i) {
        now += 25000;
        if (i % 3 == 0) ++chassis.measurement;
        planner_step();
        assert(!chassis.moving);
    }
    cJSON *state = nav_json(NULL);
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(state, "message")->valuestring, "sonar_fault"));
    cJSON_Delete(state);
    assert(nav_set_origin(false, NORTH));
    chassis.valid = true;
    chassis.cm = 100;
    chassis.sonar = SONAR_DISTANCE;
    assert(nav_explore());
    bool observed = false;
    for (int i = 0; i < 40 && !observed; ++i) {
        now += 25000;
        if (i % 3 == 0) ++chassis.measurement;
        planner_step();
        state = nav_json(NULL);
        cJSON *rows = cJSON_GetObjectItemCaseSensitive(state, "cells");
        observed = cJSON_GetArrayItem(rows, GRID_CENTER - 1)->valuestring[GRID_CENTER] == '.';
        cJSON_Delete(state);
    }
    assert(observed);
    control_stop(SRC_WEB, false);
    puts("PASS sustained forward, roam turns after an intermittent obstacle, close backoff, and failed map scan retry");
}

static char map_cell(cell_pos_t cell)
{
    cJSON *state = nav_json(NULL);
    cJSON *rows = cJSON_GetObjectItemCaseSensitive(state, "cells");
    char value = cJSON_GetArrayItem(rows, cell.y)->valuestring[cell.x];
    cJSON_Delete(state);
    return value;
}

static void sonar_step(sonar_state_t sonar, int cm, int age_ms)
{
    now += 40000;
    ++chassis.measurement;
    chassis.sonar = sonar;
    chassis.valid = sonar == SONAR_DISTANCE;
    chassis.cm = cm;
    chassis.blocked = sonar_obstacle(sonar, cm, robot_config.stop_cm);
    chassis.sample_age_ms = age_ms;
    planner_step();
}

static void mapped_exploration(void)
{
    const cell_pos_t home = {GRID_CENTER, GRID_CENTER};
    const cell_pos_t north = grid_offset(home, NORTH);
    const cell_pos_t east = grid_offset(home, EAST);
    const cell_pos_t beyond_east = grid_offset(east, EAST);
    chassis.valid = true;
    chassis.cm = 30;
    chassis.sonar = SONAR_DISTANCE;
    assert(nav_set_origin(true, NORTH) && nav_explore());
    for (int i = 0; i < 24 && map_cell(north) == '?'; ++i) sonar_step(SONAR_DISTANCE, 30, 0);
    assert(map_cell(north) == '#' && !chassis.moving);
    control_stop(SRC_WEB, false);

    assert(nav_roam_for_turn(130, 0));
    for (int i = 0; i < 16 && !chassis.moving; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving && chassis.last_action == RIGHT && map_cell(north) == '#');
    chassis.result = MOTION_DONE;
    chassis.moving = false;
    planner_step();
    for (int i = 0; i < 16 && !chassis.moving; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving && chassis.last_action == FORWARD && chassis.duration_ms == robot_config.step_ms);
    assert(map_cell(east) == '?' && map_cell(beyond_east) == '?');

    chassis.result = MOTION_DONE;
    chassis.moving = false;
    chassis.braking = true;
    planner_step();
    assert(map_cell(east) == '.' && map_cell(beyond_east) == '?');
    for (int i = 0; i < 5; ++i) sonar_step(SONAR_DISTANCE, 100, 0);
    chassis.braking = false;
    now += 240000;
    planner_step();
    assert(!chassis.moving);
    for (int i = 0; i < 4; ++i) sonar_step(SONAR_DISTANCE, 100, 400);
    assert(!chassis.moving);
    for (int i = 0; i < 2; ++i) sonar_step(SONAR_DISTANCE, 100, 0);
    assert(!chassis.moving);
    sonar_step(SONAR_DISTANCE, 100, 0);
    assert(chassis.moving && chassis.last_action == FORWARD);

    chassis.result = MOTION_ABORTED;
    chassis.stop_reason = "obstacle";
    chassis.moving = false;
    planner_step();
    assert(!nav_continuous_active());
    cJSON *state = nav_json(NULL);
    assert(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(state, "pose")));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(state, "message")->valuestring, "roam_pose_lost"));
    cJSON_Delete(state);
    puts("PASS mapped roam moves through no echo, preserves obstacles and waits for fresh samples");
}

static bool web_cmd(const char *cmd, action_t action, int token, int64_t stamp)
{
    return nav_web_command(cmd, action, 130, 240, -1, (cell_pos_t){GRID_CENTER, GRID_CENTER},
                           "起点", token, stamp);
}

static void assert_nav_message(const char *message)
{
    cJSON *state = nav_json(NULL);
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(state, "message")->valuestring, message));
    cJSON_Delete(state);
}

static void finish_test_move(void)
{
    chassis.result = MOTION_DONE;
    chassis.moving = false;
    planner_step();
}

static void open_explore_recheck_and_resume(void)
{
    const cell_pos_t home = {GRID_CENTER, GRID_CENTER};
    const cell_pos_t north = grid_offset(home, NORTH);
    const cell_pos_t farther = grid_offset(north, NORTH);
    chassis.sonar = SONAR_OPEN;
    assert(nav_set_origin(true, NORTH) && nav_explore());
    // A single close echo among open returns must prevent the current step.
    planner_step();
    for (int i = 0; i < 4; ++i) sonar_step(SONAR_OPEN, -1, 0);
    sonar_step(SONAR_DISTANCE, 7, 0);
    sonar_step(SONAR_OPEN, -1, 0);
    sonar_step(SONAR_OPEN, -1, 0);
    assert(!chassis.moving);
    control_stop(SRC_WEB, false);

    assert(nav_explore());
    now += 134000000;
    for (int i = 0; i < 20 && !chassis.moving; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving && chassis.last_action == FORWARD && map_cell(north) == '?');
    // The budget expires while the current ticket is active. Let it finish.
    lease = 0;
    now += 800000;
    sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving);
    finish_test_move();
    assert(map_cell(north) == '.' && map_cell(farther) == '?');
    for (int i = 0; i < 5; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert_nav_message("navigation_timeout");
    assert(nav_explore()); // No new origin is required after a graceful stop.
    control_stop(SRC_WEB, false);

    assert(nav_set_origin(false, NORTH));
    const int readings[] = {100, 30, -1, 100};
    const char expected[] = {'.', '#', '#', '.'};
    for (unsigned run = 0; run < sizeof(readings) / sizeof(readings[0]); ++run) {
        assert(web_cmd("recheck_map", STOP, epoch(), now / 1000));
        heading_t heading = NORTH;
        for (int i = 0; i < 150; ++i) {
            int cm = heading == NORTH ? readings[run] : 100;
            sonar_step(cm > 0 ? SONAR_DISTANCE : SONAR_OPEN, cm, 0);
            if (chassis.moving) {
                assert(chassis.last_action == RIGHT || chassis.last_action == LEFT);
                heading = (heading + (chassis.last_action == LEFT ? 3 : 1)) % 4;
                finish_test_move();
            }
        }
        assert_nav_message(readings[run] > 0 ? "map_rechecked" : "map_rechecked_partial");
        assert(map_cell(north) == expected[run]);
        assert(nav_set_origin(false, NORTH));
        if (run == 2) {
            assert(nav_roam_for_turn(130, 0));
            for (int i = 0; i < 20; ++i) sonar_step(SONAR_DISTANCE, 4, 0);
            assert_nav_message("roam_wait_clear");
            for (int i = 0; i < 10; ++i) sonar_step(SONAR_OPEN, -1, 0);
            assert(!chassis.moving && map_cell(north) == '#');
            for (int i = 0; i < 20 && !chassis.moving; ++i) sonar_step(SONAR_DISTANCE, 100, 0);
            assert(chassis.moving && chassis.last_action == FORWARD && map_cell(north) == '.');
            control_stop(SRC_WEB, false);
            assert(nav_set_origin(false, NORTH));
        }
    }
    puts("PASS open-space building, obstacle evidence, graceful budget, and door recheck");
}

static void roam_backtrack_and_auto_resume(void)
{
    const cell_pos_t home = {GRID_CENTER, GRID_CENTER};
    const cell_pos_t north = grid_offset(home, NORTH);
    int previous_speed = robot_config.nav_speed;
    robot_config.nav_speed = 103;
    chassis.sonar = SONAR_OPEN;
    assert(nav_set_origin(true, NORTH) && nav_roam_for_turn(130, 0));
    for (int i = 0; i < 20 && !chassis.moving; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving && chassis.last_action == FORWARD);
    finish_test_move();
    assert(map_cell(north) == '.');
    for (int i = 0; i < 20 && !chassis.moving; ++i) sonar_step(SONAR_DISTANCE, 4, 0);
    assert(chassis.moving && chassis.last_action == BACK && chassis.duration_ms == robot_config.step_ms);
    finish_test_move();
    for (int i = 0; i < 160; ++i) {
        sonar_step(SONAR_DISTANCE, 4, 0);
        assert(!chassis.moving);
    }
    assert_nav_message("roam_wait_clear");
    for (int i = 0; i < 20 && !chassis.moving; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving && chassis.last_action == FORWARD);
    control_stop(SRC_WEB, true);
    for (int i = 0; i < 20; ++i) sonar_step(SONAR_OPEN, -1, 0);
    assert(!chassis.moving && !chassis.armed && !nav_continuous_active());

    assert(control_arm(SRC_WEB, 0));
    assert(nav_roam_for_turn(130, 0)); // The interrupted mapped step invalidated the pose.
    sonar_step(SONAR_DISTANCE, 4, 0);
    assert(chassis.moving && chassis.last_action == BACK && chassis.duration_ms == ROAM_BACKOFF_MS);
    finish_test_move();
    for (int i = 0; i < 160; ++i) {
        sonar_step(SONAR_DISTANCE, 4, 0);
        assert(!chassis.moving);
    }
    assert_nav_message("roam_wait_clear");
    sonar_step(SONAR_OPEN, -1, 0);
    assert(chassis.moving && chassis.last_action == FORWARD);
    control_stop(SRC_WEB, false);
    robot_config.nav_speed = previous_speed;
    puts("PASS mapped and unmapped backoff, parked waiting, automatic resume and emergency cancellation");
}

static void web_command_order(void)
{
    assert(nav_set_origin(true, NORTH));
    int previous = epoch();
    int64_t stamp = now / 1000;
    control_stop(SRC_WEB, true);
    assert(!web_cmd("arm", STOP, previous, stamp) && !chassis.armed);
    assert(web_cmd("arm", STOP, epoch(), stamp) && chassis.armed);
    previous = epoch();
    control_stop(SRC_WEB, false);
    const char *commands[] = {"roam","explore","recheck_map","goto","goto_name","calibrate","move_forward"};
    for (unsigned i = 0; i < sizeof(commands)/sizeof(commands[0]); ++i) {
        assert(!web_cmd(commands[i], FORWARD, previous, stamp));
    }
    assert(!chassis.moving && chassis.armed);
    now += 2000000;
    assert(!web_cmd("move_forward", FORWARD, epoch(), stamp));
    assert(!web_cmd("move_forward", FORWARD, epoch(), now/1000 + 1));
    assert(web_cmd("move_forward", FORWARD, epoch(), now/1000));
    control_stop(SRC_WEB, false);
    unsigned prior = control_gamepad_generation();
    now += 1000;
    control_invalidate_gamepad_input();
    assert(!control_gamepad_drive_report(0, forward, now, prior));
    control_stop(SRC_WEB, true);
    assert(!control_gamepad_arm_report(++now, prior) && !chassis.armed);
    assert(control_gamepad_arm_report(++now, control_gamepad_generation()));
    puts("PASS delayed web arm/navigation/manual input and queued gamepad input lose authorization on stop");
}

static void provisioning_and_restart(void)
{
    int old = epoch();
    assert(control_web_start(FORWARD, 100, 107, old, now / 1000));
    assert(control_enter_provisioning() && control_provisioning());
    assert(!control_enter_provisioning() && !chassis.armed && epoch() != old);
    assert(control_arm(SRC_WEB, 0)); // Diagnostics from the setup AP.
    assert(nav_manual(FORWARD, 100, 200, SRC_WEB, -1));
    assert(control_begin_restart() && control_restarting() && !control_provisioning());
    assert(!control_begin_restart() && !chassis.moving && !chassis.armed);
    assert(!control_arm(SRC_WEB, 0) && !control_arm(SRC_GAMEPAD, ++now));
    assert(!control_web_start(FORWARD, 100, 108, epoch(), now / 1000));
    assert(!control_gamepad_drive(0, forward, now));
    assert(!nav_set_origin(true, NORTH) && !nav_roam_for_turn(100, 0));
    fail_timer = true;
    assert(!control_schedule_restart());
    control_cancel_restart();
    assert(control_provisioning() && !control_restarting() && !chassis.armed);
    assert(!control_schedule_restart());
    fail_timer = false;
    assert(control_begin_restart() && control_schedule_restart());
    assert(restart_at - now == 850000 && !restarts);
    now = restart_at;
    restart_task.callback(NULL);
    assert(restarts == 1 && control_restarting() && !chassis.armed);
    puts("PASS provisioning, restart lockout, timer, and failure recovery");
}

static void gamepad_without_planner(void)
{
    gamepad_gate_t gate = {0};
    drive_target_t target = {0};
    gamepad_input_t neutral = {0}, drive = {.enable = true, .down = true};
    local_commands = true;
    control_stop(SRC_WEB, true);
    assert(gamepad_input_update(&gate, neutral, ++now, 200, &target) == PAD_STOP);
    assert(gamepad_input_update(&gate, drive, ++now, 200, &target) == PAD_DRIVE);
    assert(!control_gamepad_drive(0, target, now) && !chassis.armed);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.arm=true, .enable=true}, ++now, 200, &target) == PAD_STOP);
    assert(!chassis.armed);
    assert(gamepad_input_update(&gate, neutral, ++now, 200, &target) == PAD_STOP);
    assert(gamepad_input_update(&gate, (gamepad_input_t){.arm=true}, ++now, 200, &target) == PAD_ARM);
    assert(control_arm(SRC_GAMEPAD, now) && !chassis.moving);
    assert(gamepad_input_update(&gate, drive, ++now, 200, &target) == PAD_DRIVE);
    uint32_t first = control_gamepad_drive(0, target, now);
    assert(first && chassis.moving);
    now += DRIVE_PAD_LEASE_US;
    assert(gamepad_input_update(&gate, drive, now, 200, &target) == PAD_STOP);
    assert(!motion_status().moving);
    assert(gamepad_input_update(&gate, neutral, ++now, 200, &target) == PAD_STOP);
    assert(gamepad_input_update(&gate, drive, ++now, 200, &target) == PAD_DRIVE);
    uint32_t second = control_gamepad_drive(0, target, now);
    assert(second && first != second && chassis.moving);
    control_gamepad_release(second);
    assert(!chassis.moving && chassis.armed);
    puts("PASS locked rover requires neutral +; gamepad drives and recovers its lease without a planner");
}

int main(int argc, char **argv)
{
    fail_planner = argc == 2 && !strcmp(argv[1], "no-planner");
    control_start();
    nav_start();
    if (fail_planner) {
        assert(planner_error);
        gamepad_without_planner();
        return 0;
    }
    startup();
    web_and_navigation();
    delayed_web_input();
    gamepad_stop_and_arm();
    sound_approach();
    wifi_loss();
    restore_old_scan_flags();
    sustained_and_scans();
    mapped_exploration();
    open_explore_recheck_and_resume();
    roam_backtrack_and_auto_resume();
    web_command_order();
    provisioning_and_restart();
}
