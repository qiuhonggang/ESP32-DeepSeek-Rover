#include "nav.h"
#include "rover_control.h"
#include "control_sdk.h"
#include <stdio.h>
#include <string.h>

static int64_t now = 1000, lease;
static motion_status_t chassis;
static bool wifi, local_commands, fail_timer;
static bool mutexes[2];
static unsigned mutex_count, interruptions, network_interruptions, restarts;
static esp_timer_create_args_t restart_task;
static int64_t restart_at;
static const drive_target_t forward = {100, 100};
robot_config_t robot_config = {.cell_cm = 25};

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

int xTaskCreate(void (*task)(void *), const char *name, unsigned stack_words, void *data,
                unsigned priority, void *handle)
{
    assert(task && !strcmp(name, "planner") && stack_words && priority && !data && !handle);
    return pdPASS;
}

void vTaskDelay(unsigned ticks) { (void)ticks; assert(false); }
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

esp_err_t nvs_open(const char *name, int mode, nvs_handle_t *handle)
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
bool network_ready(void) { return wifi && !control_restarting(); }
bool audio_local_commands_ready(void) { return local_commands; }
bool audio_turn_is_current(uint32_t turn) { return turn == 42; }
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
    if (chassis.blocked || chassis.result == MOTION_RUNNING) return false;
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

uint32_t motion_drive(uint32_t ticket, drive_target_t target, int64_t deadline)
{
    assert(mutexes[0]);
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
    return motion_drive(ticket, forward, deadline) != 0;
}

uint32_t motion_submit(action_t action, int speed, int duration_ms, motion_source_t source, int wheel)
{
    (void)duration_ms; (void)source; (void)wheel;
    if (action < FORWARD || action > WIGGLE) return 0;
    return motion_drive(0, (drive_target_t){speed, speed}, now + DRIVE_WEB_LEASE_US);
}

bool motion_renew(uint32_t ticket) { return motion_drive_keep(ticket, now + DRIVE_WEB_LEASE_US); }

static int epoch(void)
{
    cJSON *state = nav_json();
    int value = cJSON_GetObjectItemCaseSensitive(state, "remote_epoch")->valueint;
    cJSON_Delete(state);
    return value;
}

static void expect_navigation(const char *mode, const char *owner)
{
    cJSON *state = nav_json();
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

static void startup(void)
{
    tick();
    assert(!chassis.armed);
    local_commands = true;
    tick();
    assert(chassis.armed);
    control_stop(SRC_WEB, true);
    tick();
    assert(!chassis.armed && interruptions == 1);
    assert(control_arm(SRC_WEB, 0));
    puts("PASS startup auto-arm is one-shot and explicit lock latches");
}

static void web_and_navigation(void)
{
    int old = epoch();
    assert(old > 0 && !control_web_start(FORWARD, 100, 101, 0));
    assert(nav_set_origin(true, NORTH) && nav_explore());
    assert(!control_web_start(FORWARD, 100, 101, old));
    assert(!control_gamepad_drive(0, forward, now));
    control_stop(SRC_WEB, false);
    assert(chassis.armed && epoch() != old);
    int current = epoch();
    control_web_release(102, current);
    assert(!control_web_start(FORWARD, 100, 102, current));
    assert(!control_web_start(FORWARD, 256, 103, current));
    assert(control_web_start(FORWARD, 255, 103, current));
    expect_navigation("remote", "web");
    assert(!nav_set_origin(false, NORTH) && !nav_roam_for_turn(100, 0));
    assert(!nav_manual(FORWARD, 100, 200, SRC_WEB, -1));
    assert(!control_gamepad_drive(0, forward, now));
    assert(!control_web_update(LEFT, 256, 103, current));
    assert(control_web_update(LEFT, 255, 103, current));
    assert(!control_web_keep(103, old) && control_web_keep(103, current));
    control_web_release(103, old);
    assert(chassis.moving);
    unsigned audio_before = interruptions;
    control_stop(SRC_VOICE, false);
    assert(chassis.armed && !chassis.moving && interruptions == audio_before);
    expect_navigation("idle", "");
    assert(!control_web_start(FORWARD, 100, 104, current));
    assert(control_web_start(FORWARD, 100, 104, epoch()));
    int before_lock = epoch();
    control_stop(SRC_GAMEPAD, true);
    assert(!chassis.armed && !chassis.moving && interruptions == audio_before + 1);
    assert(control_arm(SRC_WEB, 0));
    assert(!control_web_start(BACK, 100, 105, before_lock));
    puts("PASS control ownership, stop versus lock, stale web starts and releases");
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
    int current = epoch();
    wifi = false;
    control_wifi_lost();
    assert(network_interruptions == 1 && chassis.moving && chassis.armed && epoch() == current);
    assert(!control_web_start(FORWARD, 100, 106, current));
    assert(control_gamepad_drive(ticket, forward, ++now) == ticket);
    now += DRIVE_PAD_LEASE_US;
    tick();
    expect_navigation("idle", "");
    assert(!chassis.moving && chassis.armed);
    assert(control_web_start(FORWARD, 100, 106, current));
    control_wifi_lost();
    assert(network_interruptions == 2 && !chassis.moving && !chassis.armed && epoch() != current);
    assert(control_arm(SRC_WEB, 0));
    assert(!control_gamepad_drive(0, forward, now));
    assert(!control_gamepad_drive(ticket, forward, ++now));
    ticket = control_gamepad_drive(0, forward, now);
    assert(ticket);
    now += DRIVE_PAD_LEASE_US;
    control_wifi_lost(); // Lease expired before the planner cleared ownership.
    assert(network_interruptions == 3 && !chassis.moving && !chassis.armed);
    assert(control_arm(SRC_WEB, 0));
    puts("PASS Wi-Fi loss preserves active Bluetooth, locks web, and retires expired leases");
}

static void provisioning_and_restart(void)
{
    int old = epoch();
    assert(control_web_start(FORWARD, 100, 107, old));
    assert(control_enter_provisioning() && control_provisioning());
    assert(!control_enter_provisioning() && !chassis.armed && epoch() != old);
    assert(control_arm(SRC_WEB, 0)); // Diagnostics from the setup AP.
    assert(nav_manual(FORWARD, 100, 200, SRC_WEB, -1));
    assert(control_begin_restart() && control_restarting() && !control_provisioning());
    assert(!control_begin_restart() && !chassis.moving && !chassis.armed);
    assert(!control_arm(SRC_WEB, 0) && !control_arm(SRC_GAMEPAD, ++now));
    assert(!control_web_start(FORWARD, 100, 108, epoch()));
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

int main(void)
{
    control_start();
    nav_start();
    startup();
    web_and_navigation();
    wifi_loss();
    provisioning_and_restart();
}
