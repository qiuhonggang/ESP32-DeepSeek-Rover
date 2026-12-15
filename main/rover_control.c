#include "rover_control.h"
#include "crash_trace.h"
#include "nav.h"
#include "network_config.h"
#include <limits.h>
#include <stdatomic.h>
#include <string.h>
#include "esp_err.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

enum { RETIRED_SESSIONS = 8, RESTART_DELAY_US = 850000 };
typedef enum { RUNNING, PROVISIONING, RESTARTING } control_phase_t;

static SemaphoreHandle_t lock;
static esp_timer_handle_t restart_timer;
static atomic_int phase = RUNNING;
static atomic_uint pad_generation;
static control_phase_t before_restart;
static bool startup_arm_pending;
static atomic_int epoch;
static int retired[RETIRED_SESSIONS];
static unsigned next_retired;
static int64_t invalidated_at = -1;
static struct { motion_source_t source; uint32_t ticket; int session; } remote;

void control_lock(void) { xSemaphoreTake(lock, portMAX_DELAY); }
bool control_try_lock(void) { return xSemaphoreTake(lock, 0) == pdTRUE; }
void control_unlock(void) { xSemaphoreGive(lock); }

bool control_restarting(void) { return atomic_load(&phase) == RESTARTING; }
bool control_provisioning(void) { return atomic_load(&phase) == PROVISIONING; }
bool control_motion_available_locked(void) { return !control_restarting() && !remote.source; }
motion_source_t control_remote_source_locked(void) { return remote.source; }
int control_stop_epoch(void) { return epoch; }

static bool session_retired(int session)
{
    for (unsigned i = 0; i < RETIRED_SESSIONS; ++i) {
        if (retired[i] == session) return true;
    }
    return false;
}

static void retire_session(int session)
{
    if (!session || session_retired(session)) return;
    retired[next_retired] = session;
    next_retired = (next_retired + 1) % RETIRED_SESSIONS;
}

static void end_remote(const char *message, bool disarm)
{
    retire_session(remote.session);
    remote.source = 0;
    remote.ticket = 0;
    remote.session = 0;
    nav_note_remote_locked(message);
    motion_stop(disarm);
}

static void stop_locked(bool disarm)
{
    // Invalidate even a START that has not reached the rover yet.
    epoch = epoch == INT_MAX ? 1 : epoch + 1;
    invalidated_at = esp_timer_get_time();
    control_invalidate_gamepad_input();
    if (disarm) startup_arm_pending = false;
    if (remote.source) end_remote(disarm ? "locked" : "remote_stopped", disarm);
    else nav_stop_locked(disarm);
    memset(retired, 0, sizeof(retired));
    next_retired = 0;
}

static bool arm_locked(motion_source_t source, int64_t received_at)
{
    bool allowed = !trace_recovery_mode() && control_motion_available_locked() && nav_idle_locked();
    if (source == SRC_GAMEPAD) {
        allowed = allowed && received_at > invalidated_at &&
                  drive_input_fresh(esp_timer_get_time(), received_at + DRIVE_PAD_LEASE_US);
    }
    bool armed = allowed && motion_arm(false);
    if (armed) startup_arm_pending = false;
    return armed;
}

bool control_web_arm_locked(void) { return arm_locked(SRC_WEB, 0); }

bool control_arm(motion_source_t source, int64_t received_at)
{
    control_lock();
    bool armed = arm_locked(source, received_at);
    control_unlock();
    return armed;
}

void control_stop(motion_source_t source, bool disarm)
{
    control_lock();
    stop_locked(disarm);
    // A voice stop can still finish its acknowledgement or open a follow-up.
    if (source != SRC_VOICE) audio_interrupt();
    control_unlock();
}

bool control_voice_capture(bool explicit_wake)
{
    control_lock();
    // A confirmed wake cancels the plan, even between two turns of a roam.
    // Do not steal a held manual control or brake on speculative VAD alone.
    bool stop = control_motion_available_locked() && (explicit_wake || !nav_continuous_active()) &&
                (!nav_idle_locked() || motion_status().result == MOTION_RUNNING);
    if (stop) {
        if (explicit_wake) stop_locked(false);
        else nav_stop_locked(false);
    }
    control_unlock();
    return stop;
}

void control_wifi_lost(void)
{
    control_lock();
    motion_status_t chassis = motion_status();
    bool gamepad_driving = remote.source == SRC_GAMEPAD && chassis.ticket == remote.ticket &&
                           chassis.result == MOTION_RUNNING;
    bool local_roam = nav_roam_active_locked() && audio_local_commands_ready();
    if (!gamepad_driving && !local_roam) stop_locked(false);
    audio_network_lost();
    control_unlock();
}

bool control_enter_provisioning(void)
{
    control_lock();
    bool accepted = atomic_load(&phase) == RUNNING;
    if (accepted) {
        atomic_store(&phase, PROVISIONING);
        stop_locked(true);
        audio_interrupt();
    }
    control_unlock();
    return accepted;
}

bool control_begin_restart(void)
{
    control_lock();
    bool accepted = !control_restarting();
    if (accepted) {
        before_restart = atomic_load(&phase);
        atomic_store(&phase, RESTARTING);
        stop_locked(true);
        audio_interrupt();
    }
    control_unlock();
    return accepted;
}

void control_cancel_restart(void)
{
    control_lock();
    if (control_restarting()) atomic_store(&phase, before_restart);
    control_unlock();
}

bool control_schedule_restart(void)
{
    return control_restarting() && esp_timer_start_once(restart_timer, RESTART_DELAY_US) == ESP_OK;
}

static drive_target_t remote_target(action_t action, int speed)
{
    if (speed < 65 || speed > MOTOR_MAX_PWM) return (drive_target_t){0};
    switch (action) {
        case FORWARD: return (drive_target_t){speed, speed};
        case BACK: return (drive_target_t){-speed, -speed};
        case LEFT: return (drive_target_t){-speed, speed};
        case RIGHT: return (drive_target_t){speed, -speed};
        default: return (drive_target_t){0};
    }
}

static void begin_remote(motion_source_t source, uint32_t ticket, int session)
{
    remote.source = source;
    remote.ticket = ticket;
    remote.session = session;
    nav_note_remote_locked("remote_moving");
}

static int64_t web_deadline(int64_t issued_ms)
{
    int64_t now = esp_timer_get_time();
    // Use the time the browser sent the input, including time spent in transit.
    if (issued_ms < 0 || issued_ms > now / 1000) return 0;
    return issued_ms * 1000 + DRIVE_WEB_LEASE_US;
}

bool control_web_command_fresh_locked(int request_epoch, int64_t issued_ms)
{
    int64_t now_ms = esp_timer_get_time() / 1000;
    return request_epoch == epoch && issued_ms >= 0 && issued_ms <= now_ms &&
           now_ms - issued_ms < 2000;
}

bool control_web_start(action_t action, int speed, int session, int request_epoch, int64_t issued_ms)
{
    drive_target_t target = remote_target(action, speed);
    if (session <= 0 || !drive_has_input(target)) return false;
    control_lock();
    control_tick_locked();
    uint32_t ticket = 0;
    if (control_motion_available_locked() && nav_planner_idle_locked() &&
        request_epoch == epoch && !session_retired(session)) {
        ticket = motion_drive(0, target, web_deadline(issued_ms), SRC_REMOTE);
        if (ticket) begin_remote(SRC_REMOTE, ticket, session);
    }
    control_unlock();
    return ticket != 0;
}

static bool web_owns_remote(int session, int request_epoch)
{
    return remote.source == SRC_REMOTE && remote.session == session && request_epoch == epoch;
}

bool control_web_update(action_t action, int speed, int session, int request_epoch, int64_t issued_ms)
{
    drive_target_t target = remote_target(action, speed);
    if (!drive_has_input(target)) return false;
    control_lock();
    bool accepted = web_owns_remote(session, request_epoch) &&
        motion_drive(remote.ticket, target, web_deadline(issued_ms), SRC_REMOTE);
    control_unlock();
    return accepted;
}

bool control_web_keep(int session, int request_epoch, int64_t issued_ms)
{
    control_lock();
    bool accepted = web_owns_remote(session, request_epoch) &&
        motion_drive_keep(remote.ticket, web_deadline(issued_ms));
    control_unlock();
    return accepted;
}

void control_web_release(int session, int request_epoch)
{
    if (session <= 0) return;
    control_lock();
    if (request_epoch == epoch) {
        if (web_owns_remote(session, request_epoch)) end_remote("remote_stopped", false);
        else retire_session(session);
    }
    control_unlock();
}

unsigned control_gamepad_generation(void) { return atomic_load(&pad_generation); }
void control_invalidate_gamepad_input(void) { atomic_fetch_add(&pad_generation, 1); }

bool control_gamepad_arm_report(int64_t received_at, unsigned generation)
{
    control_lock();
    bool armed = generation == control_gamepad_generation() && arm_locked(SRC_GAMEPAD, received_at);
    control_unlock();
    return armed;
}

uint32_t control_gamepad_drive_report(uint32_t ticket, drive_target_t target, int64_t received_at,
                                      unsigned generation)
{
    control_lock();
    // The chassis expires leases itself. Reap a finished owner before a new
    // gesture, even when the optional map planner couldn't start.
    if (!ticket) control_tick_locked();
    bool owner = ticket ? remote.source == SRC_GAMEPAD && remote.ticket == ticket :
                          !remote.source && nav_idle_locked();
    uint32_t accepted = 0;
    if (owner && !control_restarting() && received_at > invalidated_at &&
        generation == control_gamepad_generation()) {
        accepted = motion_drive(ticket, target, received_at + DRIVE_PAD_LEASE_US, SRC_GAMEPAD);
        if (accepted && !ticket) begin_remote(SRC_GAMEPAD, accepted, 0);
    }
    control_unlock();
    return accepted;
}

uint32_t control_gamepad_drive(uint32_t ticket, drive_target_t target, int64_t received_at)
{
    return control_gamepad_drive_report(ticket, target, received_at, control_gamepad_generation());
}

void control_gamepad_release(uint32_t ticket)
{
    if (!ticket) return;
    control_lock();
    if (remote.source == SRC_GAMEPAD && remote.ticket == ticket) end_remote("remote_stopped", false);
    control_unlock();
}

void control_tick_locked(void)
{
    if (startup_arm_pending && !trace_recovery_mode() && network_config_trusted() &&
        (network_wifi_up() || audio_local_commands_ready()) && motion_arm(true)) {
        startup_arm_pending = false;
    }
    if (!remote.source) return;
    motion_status_t chassis = motion_status();
    if (chassis.ticket == remote.ticket && chassis.result == MOTION_RUNNING) return;
    const char *reason = chassis.stop_reason;
    const char *message = "remote_stopped";
    if (reason && !strcmp(reason, "lease")) message = "drive_lease_expired";
    else if (reason && !strcmp(reason, "lock")) message = "locked";
    else if (reason && !strcmp(reason, "obstacle")) message = "travel_obstacle";
    else if (reason && !strcmp(reason, "echo")) message = "travel_sensor_fault";
    end_remote(message, false);
}

static void restart_after_response(void *unused)
{
    (void)unused;
    esp_restart();
}

void control_start(void)
{
    // Never re-arm on a crash, watchdog or brownout. A deliberate power
    // cycle, reset button or settings restart retains normal startup behavior.
    esp_reset_reason_t reset = esp_reset_reason();
    startup_arm_pending = reset == ESP_RST_POWERON || reset == ESP_RST_EXT || reset == ESP_RST_SW;
    lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(lock ? ESP_OK : ESP_ERR_NO_MEM);
    epoch = (int)(esp_random() % INT_MAX) + 1;
    const esp_timer_create_args_t timer = {.callback = restart_after_response, .name = "restart"};
    ESP_ERROR_CHECK(esp_timer_create(&timer, &restart_timer));
}
