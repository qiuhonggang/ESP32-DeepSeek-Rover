#include "nav.h"
#include <stdio.h>
#include <stdatomic.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#define POINTS 6
#define RETIRED_REMOTE_COUNT 8
#define LABEL_BYTES 37
#define MAP_VERSION 1
#define SOUND_FRESH_US 4000000
#define SOUND_WAIT_US 10000000
#define SOUND_FORWARD_MS 480
#define SOUND_LISTEN_US 235000

typedef enum { NAV_IDLE, NAV_EXPLORE, NAV_GOAL, NAV_APPROACH, NAV_FORWARD, NAV_ROAM, NAV_REMOTE } nav_mode_t;
typedef enum { DECIDE, ORIENT, MEASURE } nav_phase_t;

static const cell_pos_t HOME = {GRID_CENTER, GRID_CENTER};
typedef struct {
    uint32_t version;
    int cell_cm;
    grid_t grid;
    struct { char name[LABEL_BYTES]; int16_t x, y; } points[POINTS];
} rover_map_t;

static rover_map_t saved_map;
static SemaphoreHandle_t lock, save_lock;
static bool map_task_ready;
static int retired_remotes[RETIRED_REMOTE_COUNT];
static unsigned next_retired_remote;
static atomic_bool continuous_active, following_sound;
static struct {
    cell_pos_t pos, goal, next, target;
    heading_t heading, desired;
    nav_mode_t mode;
    nav_phase_t phase;
    action_t issued;
    uint32_t ticket, measure_seq;
    direction_t approach_direction;
    action_t approach_detour;
    int approach_turns;
    int64_t sound_at, sound_wake_until;
    int approach_speed;
    int remote_session, roam_turns;
    motion_source_t remote_source;
    action_t roam_turn;
    int readings[3], count;
    bool pose, scanning;
    int steps;
    int64_t settle, deadline, run_until;
    const char *message;
} nav = {.message = "origin_required"};

static const char *const MODE_NAMES[] = {"idle", "explore", "route", "approach", "forward", "roam", "remote"};

static bool unmapped_motion(void)
{
    return nav.mode >= NAV_APPROACH;
}

static void finish_mapped_motion(motion_status_t chassis)
{
    if (!nav.pose) return;
    if (nav.ticket != chassis.ticket || chassis.result != MOTION_DONE) {
        nav.pose = false;
        return;
    }
    if (nav.issued == FORWARD) {
        nav.pos = nav.next;
        grid_set(&saved_map.grid, nav.pos, CELL_FREE);
    } else if (nav.issued == LEFT || nav.issued == RIGHT) {
        nav.heading = (nav.heading + (nav.issued == LEFT ? 3 : 1)) % 4;
    }
}

static bool remote_retired(int session)
{
    for (unsigned i = 0; i < RETIRED_REMOTE_COUNT; ++i) {
        if (retired_remotes[i] == session) return true;
    }
    return false;
}

static void retire_remote(int session)
{
    if (!session || remote_retired(session)) return;
    retired_remotes[next_retired_remote] = session;
    next_retired_remote = (next_retired_remote + 1) % RETIRED_REMOTE_COUNT;
}

static void end(const char *message, bool disarm)
{
    bool unmapped = unmapped_motion();
    if (nav.mode == NAV_REMOTE) {
        if (nav.remote_source == SRC_REMOTE) retire_remote(nav.remote_session);
        nav.remote_session = 0;
        nav.remote_source = 0;
    }
    if (nav.ticket && nav.pose && (!unmapped || nav.mode == NAV_ROAM)) {
        finish_mapped_motion(motion_status());
    }
    nav.ticket = 0;
    nav.mode = NAV_IDLE;
    atomic_store(&continuous_active, false);
    atomic_store(&following_sound, false);
    nav.phase = DECIDE;
    nav.message = unmapped || nav.pose ? message : "origin_required";
    motion_stop(disarm);
}

static bool writable_name(const char *name)
{
    if (!name) return false;
    size_t bytes = strlen(name);
    if (bytes == 0 || bytes >= LABEL_BYTES || !strcmp(name, "起点")) return false;
    for (size_t i = 0; i < bytes; ++i) {
        unsigned char c = name[i];
        if (c < 32 || c == 127) return false;
    }
    return true;
}


bool nav_set_origin(bool clear, heading_t heading)
{
    if (heading < NORTH || heading > WEST) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    motion_status_t status = motion_status();
    bool ok = nav.mode == NAV_IDLE && !status.moving && status.result != MOTION_RUNNING;
    if (ok) {
        if (clear) {
            memset(&saved_map, 0, sizeof(saved_map));
            saved_map.version = MAP_VERSION;
            saved_map.cell_cm = robot_config.cell_cm;
        }
        nav.pos = HOME;
        nav.goal = HOME;
        nav.target = HOME;
        nav.heading = heading;
        nav.pose = true;
        nav.message = "origin_set";
        grid_set(&saved_map.grid, HOME, CELL_FREE);
    }
    xSemaphoreGive(lock);
    return ok;
}

static bool turn_valid(uint32_t turn)
{
    return turn == 0 || (network_ready() && audio_turn_is_current(turn));
}

static bool begin(nav_mode_t mode, cell_pos_t goal, uint32_t turn)
{
    if (!turn_valid(turn)) return false;
    motion_status_t chassis = motion_status();
    if (!map_task_ready || !nav.pose || !chassis.armed || nav.mode != NAV_IDLE ||
        chassis.result == MOTION_RUNNING || chassis.moving) return false;
    if (mode == NAV_GOAL && grid_get(&saved_map.grid, goal) != CELL_FREE) return false;
    nav.mode = mode;
    nav.goal = goal;
    nav.target = nav.pos;
    nav.phase = DECIDE;
    nav.ticket = 0;
    nav.steps = 0;
    nav.run_until = esp_timer_get_time() + 135000000;
    nav.message = mode == NAV_EXPLORE ? "exploring" : "planning";
    return true;
}

bool nav_explore_for_turn(uint32_t turn)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = begin(NAV_EXPLORE, HOME, turn);
    xSemaphoreGive(lock);
    return ok;
}

bool nav_explore(void) { return nav_explore_for_turn(0); }

bool nav_approach_for_turn(direction_t direction, int speed, uint32_t turn)
{
    if (!turn || direction < DIR_LEFT || direction > DIR_RIGHT) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    motion_status_t chassis = motion_status();
    bool accepted = map_task_ready && nav.mode == NAV_IDLE && turn_valid(turn) &&
        chassis.armed && !chassis.blocked && !chassis.moving && !chassis.braking;
    if (accepted) {
        nav.mode = NAV_APPROACH;
        nav.pose = false;
        nav.ticket = 0;
        nav.approach_speed = speed;
        nav.approach_direction = direction;
        nav.approach_detour = STOP;
        nav.approach_turns = 0;
        nav.sound_at = esp_timer_get_time();
        nav.sound_wake_until = nav.sound_at + SOUND_WAIT_US;
        nav.settle = 0;
        nav.message = "approach_measuring";
        atomic_store(&continuous_active, true);
        atomic_store(&following_sound, true);
    }
    xSemaphoreGive(lock);
    return accepted;
}

bool nav_following_sound(void)
{
    return atomic_load(&following_sound);
}

void nav_observe_sound(direction_t direction, int64_t now)
{
    if (direction == DIR_UNKNOWN || !nav_following_sound() ||
        xSemaphoreTake(lock, 0) != pdTRUE) return;
    if (nav.mode == NAV_APPROACH && !nav.ticket && now >= nav.settle - 100000) {
        nav.approach_direction = direction;
        nav.sound_at = now;
        nav.sound_wake_until = now + SOUND_WAIT_US;
    }
    xSemaphoreGive(lock);
}

bool nav_forward_for_turn(int speed, uint32_t turn)
{
    if (!turn) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    uint32_t ticket = 0;
    if (map_task_ready && nav.mode == NAV_IDLE && turn_valid(turn)) {
        ticket = motion_submit(FORWARD, speed, 0, SRC_CONTINUOUS, -1);
        if (ticket) {
            nav.mode = NAV_FORWARD;
            nav.ticket = ticket;
            nav.pose = false;
            nav.message = "forward_moving";
            atomic_store(&continuous_active, true);
        }
    }
    xSemaphoreGive(lock);
    return ticket != 0;
}

bool nav_roam_for_turn(int speed, uint32_t turn)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    motion_status_t chassis = motion_status();
    bool accepted = map_task_ready && nav.mode == NAV_IDLE && turn_valid(turn) &&
                    chassis.armed && !chassis.moving &&
                    !chassis.braking && chassis.result != MOTION_RUNNING;
    if (accepted) {
        nav.mode = NAV_ROAM;
        nav.ticket = 0;
        nav.approach_speed = speed;
        nav.roam_turns = 0;
        nav.roam_turn = RIGHT;
        nav.measure_seq = chassis.measurement;
        nav.target = nav.pos;
        nav.settle = 0;
        nav.message = "roam_measuring";
        atomic_store(&continuous_active, true);
    }
    xSemaphoreGive(lock);
    return accepted;
}

static void begin_remote(motion_source_t source, uint32_t ticket, int session)
{
    nav.mode = NAV_REMOTE;
    nav.remote_source = source;
    nav.remote_session = session;
    nav.ticket = ticket;
    nav.pose = false;
    nav.message = "remote_moving";
}

static drive_target_t remote_target(action_t action, int speed)
{
    switch (action) {
        case FORWARD: return (drive_target_t){speed, speed};
        case BACK: return (drive_target_t){-speed, -speed};
        case LEFT: return (drive_target_t){-speed, speed};
        case RIGHT: return (drive_target_t){speed, -speed};
        default: return (drive_target_t){0};
    }
}

bool nav_remote_start(action_t action, int speed, int session)
{
    if (session <= 0 || action < FORWARD || action > RIGHT || speed < 65 || speed > MOTOR_MAX_PWM) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    uint32_t ticket = 0;
    if (map_task_ready && nav.mode == NAV_IDLE && !remote_retired(session)) {
        ticket = motion_drive(0, remote_target(action, speed), esp_timer_get_time() + DRIVE_WEB_LEASE_US);
        if (ticket) begin_remote(SRC_REMOTE, ticket, session);
    }
    xSemaphoreGive(lock);
    return ticket != 0;
}

static bool web_owns_remote(int session)
{
    return nav.mode == NAV_REMOTE && nav.remote_source == SRC_REMOTE && nav.remote_session == session;
}

bool nav_remote_update(action_t action, int speed, int session)
{
    if (session <= 0 || action < FORWARD || action > RIGHT || speed < 65 || speed > MOTOR_MAX_PWM) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    bool active = web_owns_remote(session) &&
        motion_drive(nav.ticket, remote_target(action, speed), esp_timer_get_time() + DRIVE_WEB_LEASE_US);
    xSemaphoreGive(lock);
    return active;
}

bool nav_remote_keep(int session)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool active = web_owns_remote(session) && motion_drive_keep(nav.ticket, esp_timer_get_time() + DRIVE_WEB_LEASE_US);
    xSemaphoreGive(lock);
    return active;
}

void nav_remote_stop(int session)
{
    if (session <= 0) return;
    xSemaphoreTake(lock, portMAX_DELAY);
    retire_remote(session);
    if (web_owns_remote(session)) end("remote_stopped", false);
    xSemaphoreGive(lock);
}

static bool gamepad_owns_remote(void)
{
    return nav.mode == NAV_REMOTE && nav.remote_source == SRC_GAMEPAD;
}

uint32_t nav_gamepad_drive(uint32_t ticket, drive_target_t target, int64_t received_at)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool owner = ticket ? gamepad_owns_remote() && nav.ticket == ticket : nav.mode == NAV_IDLE;
    uint32_t accepted = 0;
    if (map_task_ready && owner && !network_restarting()) {
        accepted = motion_drive(ticket, target, received_at + DRIVE_PAD_LEASE_US);
        if (accepted && !ticket) begin_remote(SRC_GAMEPAD, accepted, 0);
    }
    xSemaphoreGive(lock);
    return accepted;
}

void nav_gamepad_release(uint32_t ticket)
{
    if (!ticket) return;
    xSemaphoreTake(lock, portMAX_DELAY);
    if (gamepad_owns_remote() && nav.ticket == ticket) end("remote_stopped", false);
    xSemaphoreGive(lock);
}

bool nav_gamepad_arm(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool armed = nav.mode == NAV_IDLE && !network_restarting() && !motion_status().drive_blocked && motion_arm();
    xSemaphoreGive(lock);
    return armed;
}

void nav_wifi_lost(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (!gamepad_owns_remote()) end("locked", true);
    xSemaphoreGive(lock);
}

bool nav_go(cell_pos_t goal)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = begin(NAV_GOAL, goal, 0);
    xSemaphoreGive(lock);
    return ok;
}

bool nav_go_name_for_turn(const char *name, uint32_t turn)
{
    if (!name) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    if (!strcmp(name, "起点")) {
        bool ok = begin(NAV_GOAL, HOME, turn);
        xSemaphoreGive(lock);
        return ok;
    }
    bool ok = false;
    for (int i = 0; i < POINTS; ++i) {
        if (saved_map.points[i].name[0] && !strcmp(name, saved_map.points[i].name)) {
            cell_pos_t goal = {saved_map.points[i].x, saved_map.points[i].y};
            ok = begin(NAV_GOAL, goal, turn);
            break;
        }
    }
    xSemaphoreGive(lock);
    return ok;
}

bool nav_go_name(const char *name) { return nav_go_name_for_turn(name, 0); }

bool nav_mark_for_turn(const char *name, uint32_t turn)
{
    if (!writable_name(name)) return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = false;
    if (nav.mode == NAV_IDLE && nav.pose && !motion_status().moving && turn_valid(turn)) {
        int slot = -1;
        for (int i = 0; i < POINTS; ++i) {
            if (!strcmp(name, saved_map.points[i].name)) {
                slot = i;
                break;
            }
            if (slot < 0 && !saved_map.points[i].name[0]) slot = i;
        }
        if (slot >= 0) {
            strlcpy(saved_map.points[slot].name, name, sizeof(saved_map.points[slot].name));
            saved_map.points[slot].x = nav.pos.x;
            saved_map.points[slot].y = nav.pos.y;
            ok = true;
        }
    }
    xSemaphoreGive(lock);
    return ok;
}

bool nav_mark(const char *name) { return nav_mark_for_turn(name, 0); }

void nav_stop(bool disarm)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    const char *message = disarm ? "locked" : unmapped_motion() ? "approach_cancelled" : "stopped";
    end(message, disarm);
    xSemaphoreGive(lock);
}

bool nav_continuous_active(void)
{
    return atomic_load(&continuous_active);
}

void nav_on_voice_capture(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (nav.mode != NAV_REMOTE && !nav_continuous_active()) end("stopped", false);
    xSemaphoreGive(lock);
}

bool nav_stop_continuous(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool stopped = nav_continuous_active();
    if (stopped) end("approach_cancelled", false);
    xSemaphoreGive(lock);
    return stopped;
}

static uint32_t manual(action_t action, int speed, int ms, motion_source_t source, int wheel, uint32_t turn)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    uint32_t ticket = 0;
    if (nav.mode == NAV_IDLE && (!turn || audio_turn_is_current(turn))) {
        ticket = motion_submit(action, speed, ms, source, wheel);
        if (ticket) {
            nav.pose = false;
            nav.message = "origin_required";
        }
    }
    xSemaphoreGive(lock);
    return ticket;
}

uint32_t nav_manual(action_t action, int speed, int duration_ms, motion_source_t source, int wheel)
{
    return manual(action, speed, duration_ms, source, wheel, 0);
}

uint32_t nav_voice_motion(action_t action, int speed, int duration_ms, uint32_t turn)
{
    return turn ? manual(action, speed, duration_ms, SRC_VOICE, -1, turn) : 0;
}

bool nav_calibrate(action_t action)
{
    int ms;
    switch (action) {
        case FORWARD: ms = robot_config.step_ms; break;
        case LEFT: ms = robot_config.turn_left_ms; break;
        case RIGHT: ms = robot_config.turn_right_ms; break;
        default: return false;
    }
    return manual(action, robot_config.nav_speed, ms, SRC_NAV, -1, 0) != 0;
}

static void start_measure(int64_t now)
{
    nav.measure_seq = motion_status().measurement;
    nav.count = 0;
    nav.settle = now + 160000;
    nav.deadline = now + 1300000;
    nav.phase = MEASURE;
    nav.message = "measuring";
}

static int scan_sample(motion_status_t status)
{
    if (status.measurement == nav.measure_seq) return -2;
    nav.measure_seq = status.measurement;
    nav.readings[nav.count++] = status.valid ? status.cm : -1;
    if (nav.count < 3) return -2;
    int low = 10000, high = 0, sum = 0, count = 0;
    for (int i = 0; i < 3; ++i) {
        int cm = nav.readings[i];
        if (cm < 0) continue;
        if (cm < low) low = cm;
        if (cm > high) high = cm;
        sum += cm;
        ++count;
    }
    if (count < 2) return -1;
    return count == 3 ? sum - low - high : low;
}

static void choose_next(void)
{
    nav.scanning = false;
    if (nav.mode == NAV_EXPLORE && grid_scans(&saved_map.grid, nav.pos) != 15) {
        uint8_t scans = grid_scans(&saved_map.grid, nav.pos);
        for (int i = 0; i < 4; ++i) {
            heading_t candidate = (nav.heading + i) % 4;
            if (!(scans & (1u << candidate))) {
                nav.desired = candidate;
                nav.scanning = true;
                break;
            }
        }
        nav.target = nav.pos;
    } else {
        cell_pos_t *goal = nav.mode == NAV_GOAL ? &nav.goal : NULL;
        if (!grid_next_step(&saved_map.grid, nav.pos, goal, &nav.next, &nav.target)) {
            end(nav.mode == NAV_GOAL ? "no_route" : "exploration_done", false);
            return;
        }
        if (grid_equal(nav.pos, nav.next)) {
            end("arrived", false);
            return;
        }
        nav.desired = grid_bearing(nav.pos, nav.next);
    }
    nav.phase = ORIENT;
    nav.message = "orienting";
}

static const char *approach_abort_reason(const char *reason)
{
    if (!reason) return "approach_refused";
    if (!strcmp(reason, "obstacle")) return "approach_obstacle";
    if (!strcmp(reason, "echo") || !strcmp(reason, "echo_range") || !strcmp(reason, "stale")) {
        return "approach_no_echo";
    }
    if (!strcmp(reason, "lock")) return "locked";
    if (!strcmp(reason, "stop")) return "approach_cancelled";
    if (!strcmp(reason, "lease")) return "drive_lease_expired";
    return "approach_refused";
}

static void voice_drive_tick(int64_t now, motion_status_t chassis)
{
    const int clearance = sonar_approach_clearance(robot_config.stop_cm);
    if (!chassis.armed || chassis.blocked) {
        end(chassis.armed ? "approach_obstacle" : "locked", false);
        return;
    }
    if (nav.ticket) {
        if (chassis.ticket != nav.ticket) {
            end("approach_refused", false);
            return;
        }
        if (chassis.result == MOTION_RUNNING) return;
        bool near_obstacle = nav.issued == FORWARD && chassis.stop_reason &&
            !strcmp(chassis.stop_reason, "obstacle");
        if (chassis.result != MOTION_DONE && !near_obstacle) {
            end(approach_abort_reason(chassis.stop_reason), false);
            return;
        }
        nav.ticket = 0;
        nav.measure_seq = chassis.measurement;
        nav.settle = now + SOUND_LISTEN_US;
        nav.message = "approach_measuring";
        return;
    }
    if (now >= nav.sound_wake_until) {
        end("approach_sound_lost", false);
        return;
    }
    if (now < nav.settle || chassis.braking) return;
    if (nav.settle && (chassis.measurement == nav.measure_seq || chassis.sample_age_ms < 0 ||
                      chassis.sample_age_ms > (now - nav.settle) / 1000)) return;

    bool obstacle = sonar_obstacle(chassis.sonar, chassis.cm, clearance);
    if (now - nav.sound_at >= SOUND_FRESH_US) {
        nav.message = "approach_wait_sound";
        return;
    }
    action_t action = FORWARD;
    if (obstacle) {
        if (nav.approach_turns++ >= 6) {
            end("approach_obstacle", false);
            return;
        }
        if (nav.approach_detour == STOP) {
            nav.approach_detour = nav.approach_direction == DIR_LEFT ? LEFT : RIGHT;
        }
        action = nav.approach_detour;
    } else if (nav.approach_detour == STOP) {
        if (nav.approach_direction == DIR_LEFT) action = LEFT;
        else if (nav.approach_direction == DIR_RIGHT) action = RIGHT;
    }

    int duration_ms = SOUND_FORWARD_MS;
    int speed = nav.approach_speed;
    if (action != FORWARD) {
        duration_ms = (action == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms) / 3;
        speed = robot_config.nav_speed;
    }
    nav.ticket = motion_submit(action, speed, duration_ms, SRC_APPROACH, -1);
    if (!nav.ticket) {
        end("approach_refused", false);
        return;
    }
    nav.issued = action;
    if (action != FORWARD) {
        nav.approach_direction = DIR_CENTER;
        nav.message = obstacle ? "approach_detour" : "approach_turning";
    } else {
        if (nav.approach_detour != STOP) {
            // Heading changed while clearing an obstacle. Reacquire the
            // speaker after the short detour before continuing.
            nav.sound_at = now - SOUND_FRESH_US;
            nav.approach_detour = STOP;
        }
        nav.approach_turns = 0;
        nav.message = "approach_moving";
    }
}

static void continuous_tick(motion_status_t chassis)
{
    if (chassis.ticket == nav.ticket && chassis.result == MOTION_RUNNING) {
        if (nav.mode == NAV_REMOTE || motion_renew(nav.ticket)) return;
        end("drive_lease_expired", false);
    } else {
        end(approach_abort_reason(chassis.stop_reason), false);
    }
}

static void roam_tick(int64_t now, motion_status_t chassis)
{
    const int clearance = sonar_roam_clearance(robot_config.stop_cm);
    if (!chassis.armed) {
        end("locked", false);
        return;
    }
    if (nav.ticket) {
        if (chassis.ticket != nav.ticket) {
            end("approach_refused", false);
            return;
        }
        if (chassis.result == MOTION_RUNNING) {
            if (!chassis.duration_ms && !motion_renew(nav.ticket)) end("drive_lease_expired", false);
            return;
        }
        bool obstacle = chassis.stop_reason && !strcmp(chassis.stop_reason, "obstacle");
        if (chassis.result != MOTION_DONE && !obstacle) {
            end(approach_abort_reason(chassis.stop_reason), false);
            return;
        }
        finish_mapped_motion(chassis);
        nav.ticket = 0;
        nav.target = nav.pos;
        nav.measure_seq = chassis.measurement;
        nav.settle = nav.issued == FORWARD && !obstacle ? 0 : now + 150000;
        nav.message = "roam_measuring";
        return;
    }
    if (now < nav.settle || chassis.braking) return;
    if (nav.settle && (chassis.measurement == nav.measure_seq || chassis.sample_age_ms < 0 ||
                       chassis.sample_age_ms > (now - nav.settle) / 1000)) return;
    if (nav.pose && chassis.valid && chassis.measurement != nav.measure_seq) {
        grid_observe(&saved_map.grid, nav.pos, nav.heading, chassis.cm,
                     robot_config.cell_cm, robot_config.stop_cm);
        grid_mark_scanned(&saved_map.grid, nav.pos, nav.heading);
        nav.measure_seq = chassis.measurement;
    }
    // When tracking a map, leave enough space to complete one whole cell
    // before the ultrasonic guard for continuous forward motion kicks in.
    int forward_cm = clearance + (nav.pose ? robot_config.cell_cm : 0);
    cell_pos_t next = grid_offset(nav.pos, nav.heading);
    bool straight = !sonar_obstacle(chassis.sonar, chassis.cm, forward_cm) &&
                    (!nav.pose || grid_contains(next));
    int speed = nav.approach_speed, duration = 0;
    if (straight) {
        nav.issued = FORWARD;
        nav.roam_turns = 0;
        if (nav.pose) {
            nav.target = nav.next = next;
            speed = robot_config.nav_speed;
            duration = robot_config.step_ms;
        }
        nav.message = "roam_moving";
    } else {
        if (nav.roam_turns >= 4 || !sonar_roam_can_turn(chassis.sonar, chassis.cm)) {
            nav.message = "roam_wait_clear";
            return;
        }
        if (nav.roam_turns++ == 0) nav.roam_turn = nav.roam_turn == LEFT ? RIGHT : LEFT;
        nav.issued = nav.roam_turn;
        duration = nav.issued == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
        speed = robot_config.nav_speed;
        nav.message = "roam_turning";
    }
    nav.ticket = motion_submit(nav.issued, speed, duration, SRC_ROAM, -1);
    if (!nav.ticket) {
        // The sonar or brake state may have changed after taking the snapshot.
        nav.message = "roam_measuring";
        nav.settle = now + 100000;
        if (nav.issued != FORWARD) --nav.roam_turns;
    }
}

static void planner_tick(int64_t now)
{
    if (nav.mode == NAV_IDLE) return;
    motion_status_t chassis = motion_status();
    if (nav.mode == NAV_FORWARD || nav.mode == NAV_REMOTE) {
        continuous_tick(chassis);
        return;
    }
    if (nav.mode == NAV_ROAM) {
        roam_tick(now, chassis);
        return;
    }
    if (nav.mode == NAV_APPROACH) {
        voice_drive_tick(now, chassis);
        return;
    }
    if (now > nav.run_until) {
        end("navigation_timeout", false);
        return;
    }
    if (!chassis.armed || nav.steps >= 32) {
        end(chassis.armed ? "step_limit" : "locked", false);
        return;
    }
    if (nav.ticket) {
        if (chassis.ticket == nav.ticket && chassis.result == MOTION_RUNNING) {
            if (now > nav.deadline) end("motion_timeout", false);
            return;
        }
        if (chassis.ticket != nav.ticket || chassis.result != MOTION_DONE) {
            end("motion_aborted", false);
            return;
        }
        nav.ticket = 0;
        if (nav.issued == FORWARD) {
            nav.pos = nav.next;
            grid_set(&saved_map.grid, nav.pos, CELL_FREE);
            ++nav.steps;
            nav.phase = DECIDE;
        } else {
            nav.heading = (nav.heading + (nav.issued == RIGHT ? 1 : 3)) % 4;
        }
        nav.settle = now + 150000;
        return;
    }
    if (now < nav.settle) return;
    if (nav.phase == DECIDE) {
        choose_next();
        if (nav.mode != NAV_IDLE) nav.deadline = now + 4200000;
        return;
    }
    if (nav.phase == ORIENT) {
        if (nav.desired == nav.heading) {
            start_measure(now);
            return;
        }
        int delta = (nav.desired + 4 - nav.heading) % 4;
        action_t action = delta == 3 ? LEFT : RIGHT;
        int ms = action == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
        nav.ticket = motion_submit(action, robot_config.nav_speed, ms, SRC_NAV, -1);
        if (nav.ticket) {
            nav.issued = action;
            nav.deadline = now + (int64_t)(ms + 750) * 1000;
        } else if (now > nav.deadline) {
            end("turn_blocked", false);
        }
        return;
    }

    int cm = scan_sample(chassis);
    if (cm == -2 && now < nav.deadline) return;
    int clearance = robot_config.stop_cm + 6;
    if (cm > 0) grid_observe(&saved_map.grid, nav.pos, nav.heading, cm, robot_config.cell_cm, clearance);
    if (nav.scanning) {
        grid_mark_scanned(&saved_map.grid, nav.pos, nav.heading);
        nav.phase = DECIDE;
        return;
    }
    if (cm < robot_config.cell_cm + clearance || !chassis.valid || chassis.blocked ||
        chassis.cm < robot_config.cell_cm + clearance) {
        if (cm <= 0 || !chassis.valid) grid_set(&saved_map.grid, nav.next, CELL_UNKNOWN);
        else grid_set(&saved_map.grid, nav.next, CELL_BLOCKED);
        nav.phase = DECIDE; // Plan again with the updated grid, still at the same cell.
        nav.message = "replanning";
        return;
    }
    int ms = robot_config.step_ms;
    nav.ticket = motion_submit(FORWARD, robot_config.nav_speed, ms, SRC_NAV, -1);
    if (nav.ticket) {
        nav.issued = FORWARD;
        nav.deadline = now + (int64_t)(ms + 750) * 1000;
        nav.message = "moving";
    } else {
        end("motion_refused", false);
    }
}

static void nav_task(void *unused)
{
    (void)unused;
    while (true) {
        xSemaphoreTake(lock, portMAX_DELAY);
        planner_tick(esp_timer_get_time());
        xSemaphoreGive(lock);
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

static void load(void)
{
    nvs_handle_t nvs;
    if (nvs_open("rover_map", NVS_READONLY, &nvs) == ESP_OK) {
        size_t size = sizeof(saved_map);
        esp_err_t result = nvs_get_blob(nvs, "grid", &saved_map, &size);
        nvs_close(nvs);
        if (result == ESP_OK && size == sizeof(saved_map) && saved_map.version == MAP_VERSION &&
            saved_map.cell_cm == robot_config.cell_cm) return;
    }
    memset(&saved_map, 0, sizeof(saved_map));
    saved_map.version = MAP_VERSION;
    saved_map.cell_cm = robot_config.cell_cm;
}

bool nav_save(void)
{
    // Serialize saves in snapshot order, but don't hold the navigation lock
    // through flash writes. Stops and lease renewals still need that lock.
    rover_map_t snapshot;
    xSemaphoreTake(save_lock, portMAX_DELAY);
    xSemaphoreTake(lock, portMAX_DELAY);
    bool idle = nav.mode == NAV_IDLE;
    if (idle) snapshot = saved_map;
    xSemaphoreGive(lock);

    bool ok = false;
    nvs_handle_t nvs;
    if (idle && nvs_open("rover_map", NVS_READWRITE, &nvs) == ESP_OK) {
        ok = nvs_set_blob(nvs, "grid", &snapshot, sizeof(snapshot)) == ESP_OK && nvs_commit(nvs) == ESP_OK;
        nvs_close(nvs);
    }
    xSemaphoreGive(save_lock);
    return ok;
}

cJSON *nav_json(void)
{
    cJSON *json = cJSON_CreateObject();
    if (!json) return NULL;
    xSemaphoreTake(lock, portMAX_DELAY);
    rover_map_t snapshot = saved_map;
    const char *mode = MODE_NAMES[nav.mode], *message = nav.message;
    const char *remote = nav.mode != NAV_REMOTE ? "" : gamepad_owns_remote() ? "gamepad" : "web";
    bool pose = nav.pose;
    cell_pos_t pos = nav.pos, target = nav.target;
    heading_t heading = nav.heading;
    xSemaphoreGive(lock);

    cJSON_AddStringToObject(json, "mode", mode);
    cJSON_AddStringToObject(json, "message", message);
    cJSON_AddStringToObject(json, "remote", remote);
    cJSON_AddBoolToObject(json, "pose", pose);
    cJSON_AddNumberToObject(json, "x", pos.x);
    cJSON_AddNumberToObject(json, "y", pos.y);
    cJSON_AddNumberToObject(json, "heading", heading);
    cJSON_AddNumberToObject(json, "goal_x", target.x);
    cJSON_AddNumberToObject(json, "goal_y", target.y);
    cJSON_AddNumberToObject(json, "cell_cm", snapshot.cell_cm);
    cJSON *rows = cJSON_AddArrayToObject(json, "cells");
    for (int y = 0; y < GRID_SIDE; ++y) {
        char row[GRID_SIDE + 1] = {0};
        for (int x = 0; x < GRID_SIDE; ++x) {
            cell_t kind = snapshot.grid.cells[y * GRID_SIDE + x];
            row[x] = kind == CELL_FREE ? '.' : kind == CELL_BLOCKED ? '#' : '?';
        }
        cJSON_AddItemToArray(rows, cJSON_CreateString(row));
    }
    cJSON *points = cJSON_AddArrayToObject(json, "points");
    for (int i = 0; i < POINTS; ++i) {
        if (!snapshot.points[i].name[0]) continue;
        cJSON *item = cJSON_CreateObject();
        if (!item) continue;
        cJSON_AddStringToObject(item, "name", snapshot.points[i].name);
        cJSON_AddNumberToObject(item, "x", snapshot.points[i].x);
        cJSON_AddNumberToObject(item, "y", snapshot.points[i].y);
        cJSON_AddItemToArray(points, item);
    }
    return json;
}

void nav_prompt_context(char *buffer, size_t length)
{
    if (!length) return;
    xSemaphoreTake(lock, portMAX_DELAY);
    int used = snprintf(buffer, length, "地图状态=%s，当前位置=%s，已登记地点：起点",
                        MODE_NAMES[nav.mode], nav.pose ? "已校准（估计）" : "待校准");
    for (int i = 0; i < POINTS && used >= 0 && (size_t)used < length; ++i) {
        if (saved_map.points[i].name[0]) {
            used += snprintf(buffer + used, length - used, "、%s", saved_map.points[i].name);
        }
    }
    xSemaphoreGive(lock);
}

void nav_start(void)
{
    lock = xSemaphoreCreateMutex();
    save_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(lock && save_lock ? ESP_OK : ESP_ERR_NO_MEM);
    load();
    nav.pos = HOME;
    nav.target = HOME;
    map_task_ready = xTaskCreate(nav_task, "planner", 5632, NULL, 4, NULL) == pdPASS;
    if (!map_task_ready) ESP_LOGE("nav", "Navigation task unavailable");
}
