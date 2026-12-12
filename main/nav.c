#include "nav.h"
#include "rover_control.h"
#include <stdio.h>
#include <stdatomic.h>
#include <string.h>
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "rover_store.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#define EXT_RAM_BSS_ATTR
#endif

#define POINTS 6
#define LABEL_BYTES 37
#define MAP_VERSION 1
#define SOUND_FRESH_US 8000000
#define SOUND_WAIT_US 10000000
#define SOUND_TURN_SETTLE_US 235000
#define SOUND_BLOCK_LISTEN_US 550000
#define SOUND_CENTER_DEGREES 7
#define SOUND_PIVOT_DEGREES 20
#define SOUND_BYPASS_MAX_STEPS 3
#define CHASSIS_LENGTH_CM 26
#define ROAM_TURN_ROOM_CM 16
#define ORIENT_TIMEOUT_US 4200000
#define ROAM_RECHECK_US 5000000
#define ROAM_SETTLE_US 150000
#define ROAM_BACKOFF_BUDGET_MS (4 * ROAM_BACKOFF_MS)

typedef enum { NAV_IDLE, NAV_EXPLORE, NAV_GOAL, NAV_RECHECK, NAV_APPROACH, NAV_FORWARD, NAV_ROAM } nav_mode_t;
typedef enum { DECIDE, ORIENT, MEASURE, WAIT_CLEAR, WAIT_SONAR } nav_phase_t;
typedef enum { TRACK_SOUND, CHECK_SOUND_OBSTACLE, BYPASS_SOUND_OBSTACLE, CROSS_SOUND_OBSTACLE } approach_phase_t;

static const cell_pos_t HOME = {GRID_CENTER, GRID_CENTER};
typedef struct {
    uint32_t version;
    int cell_cm;
    grid_t grid;
    struct { char name[LABEL_BYTES]; int16_t x, y; } points[POINTS];
} rover_map_t;

static rover_map_t saved_map;
static EXT_RAM_BSS_ATTR grid_route_workspace_t route_workspace;
static SemaphoreHandle_t save_lock;
static bool map_task_ready;
static atomic_bool continuous_active;
static atomic_uint following_turn;
static struct {
    cell_pos_t pos, goal, next, target;
    heading_t heading, desired, retrace_heading;
    nav_mode_t mode;
    nav_phase_t phase;
    action_t issued;
    uint32_t ticket, measure_seq;
    direction_t approach_direction;
    approach_phase_t approach_phase;
    action_t approach_detour;
    int approach_angle, approach_bypasses, approach_clear_ms, steering;
    bool approach_near, approach_sideways, approach_lateral_blocked, approach_switched_side;
    int64_t sound_at, sound_wake_until;
    int64_t listen_from;
    uint32_t prompt_turn;
    int approach_speed;
    int roam_turns, roam_fresh_samples;
    int roam_reverse_ms, roam_reverse_stalls, roam_reverse_cm;
    action_t roam_turn;
    bool roam_detour, roam_reverse_sample, roam_waiting;
    uint8_t roam_tried, recheck_pending;
    int64_t roam_probe_at;
    uint8_t visited[GRID_COUNT];
    int readings[3], count;
    uint8_t skipped_scans[GRID_COUNT];
    bool incomplete_scan;
    bool pose, scanning;
    int steps, retrace_steps;
    int64_t settle, deadline, run_until;
    const char *message;
} nav = {.message = "origin_required"};

static const char *const MODE_NAMES[] = {"idle", "explore", "route", "recheck", "approach", "forward", "roam"};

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
        if (nav.retrace_heading != nav.heading) nav.retrace_steps = 0;
        nav.retrace_heading = nav.heading;
        ++nav.retrace_steps;
        nav.pos = nav.next;
        grid_set(&saved_map.grid, nav.pos, CELL_FREE);
        if (nav.mode == NAV_ROAM) {
            unsigned index = nav.pos.y * GRID_SIDE + nav.pos.x;
            if (nav.visited[index] < UINT8_MAX) ++nav.visited[index];
        }
    } else if (nav.issued == BACK) {
        nav.pos = nav.next;
        if (nav.retrace_steps > 0) --nav.retrace_steps;
    } else if (nav.issued == LEFT || nav.issued == RIGHT) {
        nav.heading = (nav.heading + (nav.issued == LEFT ? 3 : 1)) % 4;
    }
}

static void end(const char *message, bool disarm)
{
    bool unmapped = unmapped_motion();
    if (nav.ticket && nav.pose && (!unmapped || nav.mode == NAV_ROAM)) {
        finish_mapped_motion(motion_status());
    }
    nav.ticket = 0;
    nav.mode = NAV_IDLE;
    atomic_store(&continuous_active, false);
    atomic_store(&following_turn, 0);
    nav.phase = DECIDE;
    nav.message = message;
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
    control_lock();
    motion_status_t status = motion_status();
    bool ok = control_motion_available_locked() && nav_idle_locked() &&
              !status.moving && status.result != MOTION_RUNNING;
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
        nav.retrace_steps = 0;
        nav.message = "origin_set";
        grid_set(&saved_map.grid, HOME, CELL_FREE);
    }
    control_unlock();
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
    if (!control_motion_available_locked() || !nav_planner_idle_locked() || !nav.pose || !chassis.armed ||
        chassis.result == MOTION_RUNNING || chassis.moving) return false;
    if (mode == NAV_GOAL && grid_get(&saved_map.grid, goal) != CELL_FREE) return false;
    nav.mode = mode;
    nav.goal = goal;
    nav.target = nav.pos;
    nav.phase = DECIDE;
    nav.ticket = 0;
    nav.steps = 0;
    nav.incomplete_scan = false;
    nav.recheck_pending = 15;
    memset(nav.visited, 0, sizeof(nav.visited));
    nav.visited[nav.pos.y * GRID_SIDE + nav.pos.x] = true;
    memset(nav.skipped_scans, 0, sizeof(nav.skipped_scans));
    nav.run_until = esp_timer_get_time() + 135000000;
    nav.message = mode == NAV_EXPLORE ? "exploring" : mode == NAV_RECHECK ? "map_rechecking" : "planning";
    return true;
}

bool nav_explore_for_turn(uint32_t turn)
{
    control_lock();
    bool ok = begin(NAV_EXPLORE, HOME, turn);
    control_unlock();
    return ok;
}

bool nav_explore(void) { return nav_explore_for_turn(0); }

bool nav_approach_for_turn(direction_t direction, int speed, uint32_t turn)
{
    if (!turn || (unsigned)direction > DIR_RIGHT) return false;
    control_lock();
    motion_status_t chassis = motion_status();
    bool accepted = control_motion_available_locked() && nav_planner_idle_locked() && audio_turn_is_current(turn) &&
        chassis.armed && sonar_can_guard(chassis.sonar) && chassis.result != MOTION_RUNNING;
    if (accepted) {
        nav.mode = NAV_APPROACH;
        nav.pose = false;
        nav.ticket = 0;
        nav.approach_speed = speed;
        nav.approach_direction = direction;
        nav.approach_phase = TRACK_SOUND;
        nav.approach_detour = STOP;
        int angle = audio_turn_bearing(turn);
        if (direction == DIR_LEFT) nav.approach_angle = angle > 0 ? angle : 45;
        else if (direction == DIR_RIGHT) nav.approach_angle = angle < 0 ? -angle : 45;
        else nav.approach_angle = 0;
        nav.steering = 0;
        nav.approach_bypasses = 0;
        nav.approach_clear_ms = 0;
        nav.approach_near = false;
        nav.roam_reverse_ms = nav.roam_reverse_stalls = 0;
        nav.roam_reverse_sample = false;
        nav.approach_sideways = nav.approach_lateral_blocked = nav.approach_switched_side = false;
        nav.sound_at = esp_timer_get_time();
        nav.sound_wake_until = nav.sound_at + SOUND_WAIT_US;
        nav.prompt_turn = direction == DIR_UNKNOWN && audio_approach_prompt(turn) ? turn : 0;
        nav.listen_from = nav.prompt_turn ? INT64_MAX : nav.sound_at;
        nav.settle = 0;
        nav.message = direction == DIR_UNKNOWN ? "approach_wait_sound" : "approach_measuring";
        atomic_store(&continuous_active, true);
        atomic_store(&following_turn, turn);
    }
    control_unlock();
    return accepted;
}

uint32_t nav_sound_turn(void)
{
    return atomic_load(&following_turn);
}

void nav_approach_prompt_done(uint32_t turn, int64_t listen_from_us)
{
    control_lock();
    if (turn && nav.mode == NAV_APPROACH && nav.prompt_turn == turn) {
        nav.prompt_turn = 0;
        nav.listen_from = listen_from_us;
        nav.sound_wake_until = listen_from_us + SOUND_WAIT_US;
    }
    control_unlock();
}

void nav_observe_sound(uint32_t turn, int bearing_deg, bool near, int64_t now)
{
    if (!turn || bearing_deg < -90 || bearing_deg > 90 || !control_try_lock()) return;
    bool tracking_forward = nav.issued == FORWARD && nav.approach_phase == TRACK_SOUND;
    if (turn == nav_sound_turn() && !nav.approach_sideways && (!nav.ticket || tracking_forward) &&
        now >= nav.listen_from && now >= nav.settle) {
        direction_t direction = bearing_deg > SOUND_CENTER_DEGREES ? DIR_LEFT :
                                bearing_deg < -SOUND_CENTER_DEGREES ? DIR_RIGHT : DIR_CENTER;
        nav.approach_direction = direction;
        nav.approach_angle = bearing_deg < 0 ? -bearing_deg : bearing_deg;
        nav.approach_near = !nav.ticket && near && nav.approach_angle <= 15;
        nav.sound_at = now;
        nav.sound_wake_until = now + SOUND_WAIT_US;
    }
    control_unlock();
}

bool nav_forward_for_turn(int speed, uint32_t turn)
{
    if (!turn) return false;
    control_lock();
    uint32_t ticket = 0;
    bool valid = control_motion_available_locked() && audio_turn_is_current(turn);
    if (valid && nav.mode == NAV_FORWARD) {
        motion_status_t chassis = motion_status();
        if (chassis.ticket == nav.ticket && chassis.result == MOTION_RUNNING &&
            sonar_can_guard(chassis.sonar) && !chassis.blocked) ticket = nav.ticket;
    } else if (valid && nav_planner_idle_locked()) {
        ticket = motion_submit(FORWARD, speed, 0, SRC_CONTINUOUS, -1);
        if (ticket) {
            nav.mode = NAV_FORWARD;
            nav.ticket = ticket;
            nav.pose = false;
            nav.message = "forward_moving";
            atomic_store(&continuous_active, true);
        }
    }
    control_unlock();
    return ticket != 0;
}

static bool roam_locked(int speed, uint32_t turn)
{
    motion_status_t chassis = motion_status();
    bool accepted = control_motion_available_locked() && nav_planner_idle_locked() && turn_valid(turn) &&
                    chassis.armed && sonar_can_guard(chassis.sonar) && !chassis.moving &&
                    !chassis.braking && chassis.result != MOTION_RUNNING;
    if (accepted) {
        nav.mode = NAV_ROAM;
        nav.ticket = 0;
        nav.approach_speed = speed;
        nav.roam_turns = 0;
        nav.roam_detour = nav.roam_reverse_sample = nav.roam_waiting = false;
        nav.roam_reverse_ms = nav.roam_reverse_stalls = nav.roam_reverse_cm = 0;
        nav.roam_turn = RIGHT;
        nav.roam_tried = 0;
        nav.roam_probe_at = 0;
        memset(nav.skipped_scans, 0, sizeof(nav.skipped_scans));
        memset(nav.visited, 0, sizeof(nav.visited));
        if (nav.pose) nav.visited[nav.pos.y * GRID_SIDE + nav.pos.x] = 1;
        nav.measure_seq = chassis.measurement;
        nav.target = nav.pos;
        nav.settle = 0;
        nav.desired = nav.heading;
        nav.phase = ORIENT;
        nav.deadline = esp_timer_get_time() + ORIENT_TIMEOUT_US;
        nav.message = "roam_measuring";
        atomic_store(&continuous_active, true);
    }
    return accepted;
}

bool nav_roam_for_turn(int speed, uint32_t turn)
{
    control_lock();
    bool accepted = roam_locked(speed, turn);
    control_unlock();
    return accepted;
}

bool nav_idle_locked(void) { return nav.mode == NAV_IDLE; }

bool nav_planner_idle_locked(void) { return map_task_ready && nav_idle_locked(); }

void nav_note_remote_locked(const char *message)
{
    nav.pose = false;
    nav.message = message;
}

bool nav_go(cell_pos_t goal)
{
    control_lock();
    bool ok = begin(NAV_GOAL, goal, 0);
    control_unlock();
    return ok;
}

static bool go_name_locked(const char *name, uint32_t turn)
{
    if (!name) return false;
    if (!strcmp(name, "起点")) return begin(NAV_GOAL, HOME, turn);
    for (int i = 0; i < POINTS; ++i) {
        if (saved_map.points[i].name[0] && !strcmp(name, saved_map.points[i].name)) {
            cell_pos_t goal = {saved_map.points[i].x, saved_map.points[i].y};
            return begin(NAV_GOAL, goal, turn);
        }
    }
    return false;
}

bool nav_go_name_for_turn(const char *name, uint32_t turn)
{
    control_lock();
    bool ok = go_name_locked(name, turn);
    control_unlock();
    return ok;
}

bool nav_go_name(const char *name) { return nav_go_name_for_turn(name, 0); }

bool nav_mark_for_turn(const char *name, uint32_t turn)
{
    if (!writable_name(name)) return false;
    control_lock();
    bool ok = false;
    if (control_motion_available_locked() && nav_idle_locked() && nav.pose &&
        !motion_status().moving && turn_valid(turn)) {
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
    control_unlock();
    return ok;
}

bool nav_mark(const char *name) { return nav_mark_for_turn(name, 0); }

void nav_stop_locked(bool disarm)
{
    const char *message = disarm ? "locked" : unmapped_motion() ? "approach_cancelled" : "stopped";
    end(message, disarm);
}

bool nav_continuous_active(void)
{
    return atomic_load(&continuous_active);
}

bool nav_roam_active_locked(void) { return nav.mode == NAV_ROAM; }

static bool stop_continuous(bool keep_forward)
{
    control_lock();
    bool stopped = nav_continuous_active() && (!keep_forward || nav.mode != NAV_FORWARD);
    if (stopped) end("approach_cancelled", false);
    control_unlock();
    return stopped;
}

bool nav_stop_continuous(void) { return stop_continuous(false); }
bool nav_stop_other_continuous(void) { return stop_continuous(true); }

static uint32_t manual_locked(action_t action, int speed, int ms, motion_source_t source, int wheel, uint32_t turn)
{
    uint32_t ticket = 0;
    if (control_motion_available_locked() && nav_idle_locked() && (!turn || audio_turn_is_current(turn))) {
        ticket = motion_submit(action, speed, ms, source, wheel);
        if (ticket) {
            nav.pose = false;
            nav.message = "origin_required";
        }
    }
    return ticket;
}

static uint32_t manual(action_t action, int speed, int ms, motion_source_t source, int wheel, uint32_t turn)
{
    control_lock();
    uint32_t ticket = manual_locked(action, speed, ms, source, wheel, turn);
    control_unlock();
    return ticket;
}

uint32_t nav_manual(action_t action, int speed, int duration_ms, motion_source_t source, int wheel)
{
    return manual(action, speed, duration_ms, source, wheel, 0);
}

static int voice_travel_cm(action_t action, voice_move_t move, motion_status_t front)
{
    int cell = robot_config.cell_cm;
    if (action == BACK) {
        // A close front return can justify more clearance. It says nothing
        // about the path behind the rover, so bound even a full retreat.
        if (move == VOICE_MOVE_FINE) return 6;
        int distance = 15;
        if (front.valid) {
            int needed = robot_config.stop_cm + cell - front.cm;
            if (needed > distance) distance = needed;
        }
        if (distance > cell) distance = cell;
        return distance > 25 ? 25 : distance;
    }
    int distance = move == VOICE_MOVE_FINE ? 6 : 3 * cell;
    if (distance > 90) distance = 90;
    if (front.valid) {
        int room = voice_forward_room_cm(front.cm);
        if (room < distance) distance = room;
    }
    return distance;
}

uint32_t nav_voice_drive(action_t action, int speed, voice_move_t move, uint32_t turn)
{
    if (!turn || !audio_turn_is_current(turn)) return 0;
    int calibrated = robot_config.nav_speed;
    if (calibrated > robot_config.speed) calibrated = robot_config.speed;
    if (calibrated <= 0 || robot_config.cell_cm <= 0 || speed <= 0) return 0;
    int ms;
    if (action == LEFT || action == RIGHT) {
        int degrees = move == VOICE_MOVE_FINE ? 20 : 90;
        if (move == VOICE_MOVE_FACE) {
            int bearing = audio_turn_bearing(turn);
            int toward = action == LEFT ? bearing : -bearing;
            degrees = toward > 0 ? toward : 45;
        }
        int quarter_ms = action == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
        // Use the measured pivot PWM for a normal turn. Scale both speed
        // and time for a pace override so it doesn't change the target angle.
        speed = calibrated * speed / VOICE_NORMAL_PWM;
        if (speed < 65) speed = 65;
        if (speed > robot_config.speed) speed = robot_config.speed;
        ms = quarter_ms * degrees * calibrated / (90 * speed);
    } else if (action == FORWARD || action == BACK) {
        motion_status_t front = motion_status();
        int distance = voice_travel_cm(action, move, front);
        if (distance <= 0) return 0;
        if (speed > robot_config.speed) speed = robot_config.speed;
        if (action == BACK && speed > DRIVE_REVERSE_MAX) speed = DRIVE_REVERSE_MAX;
        if (move == VOICE_MOVE_FINE && speed > calibrated) speed = calibrated;
        if (action == FORWARD && speed > calibrated) {
            // Keep short moves at calibration speed. Increase PWM gradually
            // as the available path grows from one to three cells.
            int extra = distance - robot_config.cell_cm;
            if (extra < 0) extra = 0;
            speed = calibrated + (speed - calibrated) * extra / (2 * robot_config.cell_cm);
        }
        ms = voice_travel_ms(distance, speed);
    } else if (action == WIGGLE) {
        ms = 240;
    } else {
        return 0;
    }
    return manual(action, speed, ms, SRC_VOICE, -1, turn);
}

static bool calibrate_locked(action_t action)
{
    int ms;
    switch (action) {
        case FORWARD: ms = robot_config.step_ms; break;
        case LEFT: ms = robot_config.turn_left_ms; break;
        case RIGHT: ms = robot_config.turn_right_ms; break;
        default: return false;
    }
    return manual_locked(action, robot_config.nav_speed, ms, SRC_NAV, -1, 0) != 0;
}

bool nav_calibrate(action_t action)
{
    control_lock();
    bool ok = calibrate_locked(action);
    control_unlock();
    return ok;
}

bool nav_web_command(const char *cmd, action_t action, int speed, int duration_ms, int wheel,
                     cell_pos_t goal, const char *place, int epoch, int64_t issued_ms)
{
    if (!cmd) return false;
    control_lock();
    bool ok = false;
    if (control_web_command_fresh_locked(epoch, issued_ms)) {
        if (!strcmp(cmd, "arm")) ok = control_web_arm_locked();
        else if (!strcmp(cmd, "roam")) ok = roam_locked(robot_config.speed, 0);
        else if (!strcmp(cmd, "explore")) ok = begin(NAV_EXPLORE, HOME, 0);
        else if (!strcmp(cmd, "recheck_map")) ok = begin(NAV_RECHECK, HOME, 0);
        else if (!strcmp(cmd, "goto")) ok = begin(NAV_GOAL, goal, 0);
        else if (!strcmp(cmd, "goto_name")) ok = go_name_locked(place, 0);
        else if (!strcmp(cmd, "calibrate")) ok = calibrate_locked(action);
        else ok = manual_locked(action, speed, duration_ms, SRC_WEB, wheel, 0) != 0;
    }
    control_unlock();
    return ok;
}

static void start_measure(int64_t now, uint32_t measurement)
{
    nav.measure_seq = measurement;
    nav.count = 0;
    nav.settle = now + 160000;
    nav.deadline = now + 1300000;
    nav.phase = MEASURE;
    nav.message = nav.mode == NAV_ROAM ? "roam_measuring" : "measuring";
}

enum { SCAN_OPEN = -3, SCAN_WAITING = -2, SCAN_INVALID = -1 };

static int scan_sample(int64_t now, motion_status_t status, int required_cm)
{
    if (status.measurement == nav.measure_seq || status.sample_age_ms < 0 ||
        (int64_t)status.sample_age_ms * 1000 > now - nav.settle) return SCAN_WAITING;
    nav.measure_seq = status.measurement;
    nav.readings[nav.count++] = status.valid ? status.cm : status.sonar == SONAR_OPEN ? SCAN_OPEN : SCAN_INVALID;
    if (nav.count < 3) return SCAN_WAITING;
    int low = 10000, count = 0, open = 0;
    for (int i = 0; i < 3; ++i) {
        int cm = nav.readings[i];
        if (cm == SCAN_OPEN) ++open;
        if (cm < 0) continue;
        if (cm < low) low = cm;
        ++count;
    }
    // A lone distant echo agrees with two open samples for travel, but is
    // insufficient to draw a wall or erase an existing one on the map.
    if (open == 3 || (open == 2 && count == 1 && low >= required_cm)) return SCAN_OPEN;
    return count >= 2 ? low : SCAN_INVALID;
}

static const char *sonar_stop_reason(sonar_state_t sonar, const char *fallback)
{
    if (sonar == SONAR_HELD || sonar == SONAR_FAULT) return "sonar_fault";
    if (sonar == SONAR_STALE || sonar == SONAR_PENDING) return "sonar_stale";
    return fallback;
}

static void roam_wait(int64_t now)
{
    if (nav.phase != WAIT_CLEAR) nav.roam_probe_at = now + ROAM_RECHECK_US;
    nav.phase = WAIT_CLEAR;
    nav.roam_waiting = true;
    nav.message = "roam_wait_clear";
}

static void orient(int64_t now, motion_status_t chassis, motion_source_t source)
{
    if (nav.desired == nav.heading) {
        start_measure(now, chassis.measurement);
        return;
    }
    int delta = (nav.desired + 4 - nav.heading) % 4;
    action_t action = delta == 3 || (delta == 2 && robot_config.turn_left_ms < robot_config.turn_right_ms) ? LEFT : RIGHT;
    int ms = action == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
    if (sonar_can_guard(chassis.sonar)) {
        nav.ticket = motion_submit(action, robot_config.nav_speed, ms, source, -1);
    }
    if (nav.ticket) {
        nav.issued = action;
        nav.deadline = now + (int64_t)(ms + 750) * 1000;
        nav.message = source == SRC_ROAM ? "roam_turning" : "orienting";
    } else if (now > nav.deadline) {
        if (source == SRC_ROAM && sonar_can_guard(chassis.sonar)) roam_wait(now);
        else end(sonar_stop_reason(chassis.sonar, "turn_blocked"), false);
    }
}

static unsigned map_index(cell_pos_t cell)
{
    return cell.y * GRID_SIDE + cell.x;
}

static void skip_bearing(void)
{
    nav.skipped_scans[map_index(nav.pos)] |= (uint8_t)(1u << nav.heading);
    nav.incomplete_scan = true;
    nav.phase = DECIDE;
    nav.message = "replanning";
}

static bool straight_to_frontier(cell_pos_t next)
{
    if (grid_get(&saved_map.grid, next) != CELL_FREE || nav.visited[map_index(next)]) return false;
    for (cell_pos_t cell = next; grid_get(&saved_map.grid, cell) == CELL_FREE; cell = grid_offset(cell, nav.heading)) {
        if (grid_pending_scans(&saved_map.grid, cell, nav.skipped_scans[map_index(cell)])) return true;
    }
    return false;
}

static void choose_next(void)
{
    nav.scanning = false;
    if (nav.mode == NAV_RECHECK) {
        for (unsigned i = 0; i < GRID_HEADINGS; ++i) {
            heading_t heading = grid_heading_by_turn(nav.heading, i);
            if ((nav.recheck_pending & (1u << heading)) &&
                grid_contains(grid_offset(nav.pos, heading))) {
                nav.desired = heading;
                nav.phase = ORIENT;
                return;
            }
        }
        end(nav.incomplete_scan ? "map_rechecked_partial" : "map_rechecked", false);
        return;
    }

    uint8_t unavailable = nav.skipped_scans[map_index(nav.pos)];
    uint8_t ahead = (uint8_t)(1u << nav.heading);
    cell_pos_t forward = grid_offset(nav.pos, nav.heading);
    if (nav.mode == NAV_EXPLORE && (grid_pending_scans(&saved_map.grid, nav.pos, unavailable) & ahead)) {
        nav.scanning = true;
        nav.desired = nav.heading;
        nav.target = nav.pos;
    } else if (nav.mode == NAV_EXPLORE && !(unavailable & ahead) && straight_to_frontier(forward)) {
        nav.next = nav.target = forward;
        nav.desired = nav.heading;
    } else {
        const cell_pos_t *goal = nav.mode == NAV_GOAL ? &nav.goal : NULL;
        grid_route_t route;
        grid_travel_time_t travel = {robot_config.step_ms, robot_config.turn_left_ms, robot_config.turn_right_ms};
        if (!grid_find_route(&saved_map.grid, nav.pos, nav.heading, goal, nav.skipped_scans, travel,
                             &route_workspace, &route)) {
            end(nav.incomplete_scan ? "scan_inconclusive" : goal ? "no_route" : "exploration_done", false);
            return;
        }
        nav.next = route.step;
        nav.target = route.target;
        if (grid_equal(nav.pos, nav.next)) {
            if (goal) {
                end("arrived", false);
                return;
            }
            nav.scanning = true;
            nav.desired = route.scan_heading;
        } else {
            nav.desired = grid_bearing(nav.pos, nav.next);
        }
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

static void approach_settle(int64_t now, motion_status_t chassis, const char *message)
{
    nav.ticket = 0;
    nav.steering = 0;
    nav.measure_seq = chassis.measurement;
    nav.settle = now + SOUND_TURN_SETTLE_US;
    nav.approach_near = false;
    nav.message = message;
}

static bool approach_move(action_t action, int speed, int ms, const char *message)
{
    nav.ticket = motion_submit(action, speed, ms, SRC_APPROACH, -1);
    if (!nav.ticket) return false;
    nav.issued = action;
    nav.message = message;
    return true;
}

static int roam_reverse_duration(void);

static bool approach_backoff(motion_status_t chassis)
{
    int ms = roam_reverse_duration();
    if (!ms || !approach_move(BACK, ROAM_BACKOFF_PWM, ms, "approach_backing")) return false;
    nav.roam_reverse_ms += ms;
    nav.roam_reverse_sample = true;
    nav.roam_reverse_cm = chassis.cm;
    return true;
}

static void check_reverse_progress(motion_status_t chassis)
{
    if (chassis.valid && chassis.cm <= nav.roam_reverse_cm) ++nav.roam_reverse_stalls;
    else nav.roam_reverse_stalls = 0;
    nav.roam_reverse_cm = chassis.cm;
    nav.roam_reverse_sample = false;
}

static void approach_bypass(motion_status_t chassis, bool obstacle)
{
    if (!obstacle && nav.approach_sideways) {
        int steps = nav.approach_bypasses + 1;
        if (steps > SOUND_BYPASS_MAX_STEPS) steps = SOUND_BYPASS_MAX_STEPS;
        approach_move(FORWARD, robot_config.nav_speed, robot_config.step_ms * steps, "approach_bypassing");
    } else if (chassis.blocked && approach_backoff(chassis)) {
        return;
    } else if (nav.approach_sideways) {
        nav.approach_lateral_blocked = true;
        nav.approach_phase = CROSS_SOUND_OBSTACLE;
    } else if (!chassis.blocked) {
        // The center beam can clear an edge before the rear wheels. Allow
        // one grid cell for obstacle depth, then clear the full chassis.
        int travel_cm = chassis.cm + robot_config.cell_cm + CHASSIS_LENGTH_CM;
        nav.approach_clear_ms = travel_cm * robot_config.step_ms / robot_config.cell_cm;
        if (nav.approach_detour == STOP) nav.approach_detour = nav.approach_direction == DIR_LEFT ? LEFT : RIGHT;
        int ms = nav.approach_detour == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
        nav.approach_sideways = approach_move(nav.approach_detour, robot_config.nav_speed, ms, "approach_detour");
    } else {
        nav.message = "approach_wait_clear";
    }
}

static void approach_cross_obstacle(motion_status_t chassis, bool obstacle)
{
    if (nav.approach_sideways) {
        action_t turn = nav.approach_detour == LEFT ? RIGHT : LEFT;
        int ms = turn == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
        if (approach_move(turn, robot_config.nav_speed, ms, "approach_detour")) {
            nav.approach_sideways = false;
        } else if (chassis.blocked) {
            approach_backoff(chassis);
        }
    } else if (obstacle) {
        if (nav.approach_lateral_blocked) {
            if (nav.approach_switched_side) {
                nav.message = "approach_wait_clear";
                return;
            }
            nav.approach_detour = nav.approach_detour == LEFT ? RIGHT : LEFT;
            nav.approach_switched_side = true;
            nav.approach_lateral_blocked = false;
        }
        nav.approach_phase = BYPASS_SOUND_OBSTACLE;
        approach_bypass(chassis, true);
    } else {
        // Rejoin pursuit on the same forward lease used to clear the edge.
        if (approach_move(FORWARD, nav.approach_speed, 0, "approach_moving")) {
            nav.approach_phase = TRACK_SOUND;
            nav.approach_lateral_blocked = nav.approach_switched_side = false;
        }
    }
}

static int approach_steering(int64_t now)
{
    int target = 0;
    // A bearing ages much faster as a steering correction than as a heading.
    if (nav.approach_detour == STOP && now - nav.sound_at < 350000 && nav.approach_direction != DIR_CENTER) {
        target = nav.approach_angle + 8;
        if (target > DRIVE_STEER_MAX) target = DRIVE_STEER_MAX;
        if (nav.approach_direction == DIR_RIGHT) target = -target;
    }
    if (target > nav.steering + 6) target = nav.steering + 6;
    if (target < nav.steering - 6) target = nav.steering - 6;
    nav.steering = target;
    return target;
}

static void voice_drive_tick(int64_t now, motion_status_t chassis)
{
    if (!chassis.armed || !sonar_can_guard(chassis.sonar)) {
        end(chassis.armed ? "approach_no_echo" : "locked", false);
        return;
    }
    bool obstacle = drive_front_blocked(chassis.sonar, chassis.cm, sonar_approach_clearance(robot_config.stop_cm));
    bool fresh = nav.approach_direction != DIR_UNKNOWN && now - nav.sound_at < SOUND_FRESH_US;
    bool tracking_forward = nav.approach_phase == TRACK_SOUND && nav.issued == FORWARD;
    if (nav.ticket) {
        if (chassis.ticket != nav.ticket) {
            end("approach_refused", false);
        } else if ((chassis.result == MOTION_RUNNING && nav.issued == FORWARD && obstacle) ||
                   (chassis.result == MOTION_ABORTED && chassis.stop_reason && !strcmp(chassis.stop_reason, "obstacle"))) {
            if (chassis.result == MOTION_RUNNING) motion_stop(false);
            if (nav.issued == FORWARD && nav.approach_phase == BYPASS_SOUND_OBSTACLE) {
                nav.approach_phase = CROSS_SOUND_OBSTACLE;
                nav.approach_lateral_blocked = true;
            } else {
                if (nav.issued == LEFT || nav.issued == RIGHT) nav.approach_sideways = false;
                nav.approach_phase = CHECK_SOUND_OBSTACLE;
            }
            approach_settle(now, chassis, "approach_check_obstacle");
        } else if (chassis.result == MOTION_RUNNING) {
            if (tracking_forward && !fresh) {
                motion_stop(false);
                approach_settle(now, chassis, "approach_measuring");
            } else if (tracking_forward) {
                if (chassis.elapsed_ms >= robot_config.step_ms && chassis.elapsed_ms >= nav.approach_clear_ms) {
                    nav.roam_reverse_ms = nav.roam_reverse_stalls = 0;
                    nav.approach_detour = STOP;
                    nav.approach_clear_ms = 0;
                    nav.approach_bypasses = 0;
                }
                motion_renew(nav.ticket, approach_steering(now));
            }
        } else if (chassis.result == MOTION_DONE && !tracking_forward) {
            if (nav.issued == FORWARD && nav.approach_phase == BYPASS_SOUND_OBSTACLE) {
                nav.approach_phase = CROSS_SOUND_OBSTACLE;
                if (nav.approach_bypasses < SOUND_BYPASS_MAX_STEPS) ++nav.approach_bypasses;
            }
            approach_settle(now, chassis, "approach_measuring");
        } else {
            end(approach_abort_reason(chassis.stop_reason), false);
        }
        return;
    }
    if (now >= nav.sound_wake_until) {
        end("approach_sound_lost", false);
        return;
    }
    if (now < nav.settle || chassis.moving || chassis.braking) return;
    if (nav.settle && (chassis.measurement == nav.measure_seq || chassis.sample_age_ms < 0 ||
                      chassis.sample_age_ms > (now - nav.settle) / 1000)) return;

    if (nav.roam_reverse_sample) check_reverse_progress(chassis);
    bool pivot = nav.approach_angle >= SOUND_PIVOT_DEGREES && !chassis.blocked;
    if (!fresh && nav.approach_sideways) {
        // Restore the original frame of reference before listening again.
        nav.approach_phase = CROSS_SOUND_OBSTACLE;
        approach_cross_obstacle(chassis, obstacle);
    } else if (!fresh) {
        nav.message = "approach_wait_sound";
    } else if (nav.approach_phase == TRACK_SOUND && obstacle && !pivot) {
        nav.approach_phase = CHECK_SOUND_OBSTACLE;
        approach_settle(now, chassis, "approach_check_obstacle");
    } else if (nav.approach_phase == CHECK_SOUND_OBSTACLE && obstacle) {
        if (nav.approach_near && nav.sound_at >= nav.settle) {
            end("approach_near_source", false);
        } else if (now >= nav.settle + SOUND_BLOCK_LISTEN_US) {
            nav.approach_phase = BYPASS_SOUND_OBSTACLE;
            approach_bypass(chassis, true);
        }
    } else if (nav.approach_phase == BYPASS_SOUND_OBSTACLE) {
        if (!obstacle && !nav.approach_sideways) nav.approach_phase = TRACK_SOUND;
        else approach_bypass(chassis, obstacle);
    } else if (nav.approach_phase == CROSS_SOUND_OBSTACLE) {
        approach_cross_obstacle(chassis, obstacle);
    } else {
        nav.approach_phase = TRACK_SOUND;
        if (!pivot) {
            approach_move(FORWARD, nav.approach_speed, 0, "approach_moving");
        } else {
            action_t turn = nav.approach_direction == DIR_LEFT ? LEFT : RIGHT;
            int calibrated = turn == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
            int ms = calibrated * nav.approach_angle / 90;
            if (ms < 80) ms = 80;
            if (approach_move(turn, robot_config.nav_speed, ms, "approach_turning")) {
                nav.approach_direction = DIR_CENTER;
                nav.approach_angle = 0;
            }
        }
    }
}

static void continuous_tick(motion_status_t chassis)
{
    if (chassis.ticket != nav.ticket || chassis.result != MOTION_RUNNING) {
        end(approach_abort_reason(chassis.stop_reason), false);
    } else if (!sonar_can_guard(chassis.sonar)) {
        end("approach_no_echo", false);
    }
}

static bool mapped_roam_backtrack(int64_t now);

static bool mapped_roam_choose_heading(int64_t now, bool forward_clear)
{
    uint8_t forward = 1u << nav.heading;
    if (forward_clear) nav.roam_tried &= ~forward;
    else nav.roam_tried |= forward;
    nav.skipped_scans[map_index(nav.pos)] |= nav.roam_tried;
    grid_route_t route;
    grid_travel_time_t travel = {robot_config.step_ms, robot_config.turn_left_ms, robot_config.turn_right_ms};
    if (grid_find_unvisited(&saved_map.grid, nav.pos, nav.heading, nav.visited, nav.skipped_scans,
                            travel, &route_workspace, &route)) {
        nav.desired = grid_bearing(nav.pos, route.step);
        if (nav.desired == nav.heading) return false;
        if (nav.desired == (nav.heading + 2) % GRID_HEADINGS && mapped_roam_backtrack(now)) return true;
    } else {
        // Sweep complete or temporarily cut off. Retry old obstructions on the next pass.
        memset(nav.skipped_scans, 0, sizeof(nav.skipped_scans));
        if (forward_clear) return false;
        int fewest = UINT8_MAX + 1;
        for (unsigned i = 1; i < GRID_HEADINGS; ++i) {
            heading_t candidate = grid_heading_by_turn(nav.heading, i);
            if (nav.roam_tried & (1u << candidate)) continue;
            cell_pos_t next = grid_offset(nav.pos, candidate);
            if (grid_get(&saved_map.grid, next) == CELL_BLOCKED) continue;
            int visits = nav.visited[map_index(next)];
            if (visits >= fewest) continue;
            nav.desired = candidate;
            fewest = visits;
        }
        if (fewest > UINT8_MAX) return false;
    }
    nav.target = grid_offset(nav.pos, nav.desired);
    nav.phase = ORIENT;
    nav.deadline = now + ORIENT_TIMEOUT_US;
    nav.message = "replanning";
    return true;
}

static bool start_grid_step(action_t action, motion_source_t source, cell_pos_t next, int64_t now,
                            const char *message)
{
    int ms = robot_config.step_ms;
    nav.ticket = motion_submit(action, robot_config.nav_speed, ms, source, -1);
    if (!nav.ticket) return false;
    nav.issued = action;
    nav.next = next;
    nav.deadline = now + (int64_t)(ms + 750) * 1000;
    nav.message = message;
    return true;
}

static bool mapped_roam_backtrack(int64_t now)
{
    // Only retrace completed straight steps at the same calibrated PWM.
    if (!nav.retrace_steps || nav.retrace_heading != nav.heading || robot_config.nav_speed > DRIVE_REVERSE_MAX) return false;
    cell_pos_t rear = grid_offset(nav.pos, (nav.heading + 2) % GRID_HEADINGS);
    if (grid_get(&saved_map.grid, rear) != CELL_FREE) return false;
    if (!start_grid_step(BACK, SRC_ROAM_BACKTRACK, rear, now, "roam_backing")) return false;
    nav.target = rear;
    return true;
}

static bool roam_ready(int64_t now, motion_status_t chassis)
{
    if (!chassis.armed || chassis.output_fault) {
        end("locked", false);
        return false;
    }
    if (!sonar_can_guard(chassis.sonar)) {
        if (nav.phase != WAIT_SONAR) {
            if (nav.ticket && nav.pose) finish_mapped_motion(chassis);
            nav.ticket = 0;
            motion_stop(false);
            nav.phase = WAIT_SONAR;
        }
        nav.measure_seq = chassis.measurement;
        nav.roam_fresh_samples = 0;
        nav.message = chassis.sonar == SONAR_PENDING || chassis.sonar == SONAR_STALE ?
            "roam_sonar_stale" : "roam_sonar_fault";
        return false;
    }
    if (nav.phase != WAIT_SONAR) return true;
    if (chassis.braking || chassis.moving || chassis.sample_age_ms < 0 ||
        chassis.measurement == nav.measure_seq) return false;
    nav.measure_seq = chassis.measurement;
    if (++nav.roam_fresh_samples >= 3) {
        nav.phase = nav.pose ? ORIENT : DECIDE;
        nav.desired = nav.heading;
        nav.target = nav.pos;
        nav.settle = now;
        nav.deadline = now + ORIENT_TIMEOUT_US;
        nav.message = "roam_measuring";
    }
    return false;
}

static void mapped_roam_tick(int64_t now, motion_status_t chassis)
{
    if (!roam_ready(now, chassis)) return;
    if (nav.ticket) {
        if (chassis.ticket == nav.ticket && chassis.result == MOTION_RUNNING) {
            if (now > nav.deadline) end("roam_pose_lost", false);
            return;
        }
        if (chassis.ticket == nav.ticket && chassis.result == MOTION_ABORTED &&
            chassis.stop_reason && !strcmp(chassis.stop_reason, "obstacle")) {
            // The partial step can't update the grid. Continue using live sonar.
            nav.pose = false;
            nav.ticket = 0;
            nav.phase = DECIDE;
            nav.roam_detour = true;
            nav.measure_seq = chassis.measurement;
            nav.settle = now + ROAM_SETTLE_US;
            nav.target = nav.pos;
            nav.message = "roam_recovering";
            return;
        }
        if (chassis.ticket != nav.ticket || chassis.result != MOTION_DONE) {
            end("roam_pose_lost", false);
            return;
        }
        finish_mapped_motion(chassis);
        nav.ticket = 0;
        if (nav.issued == FORWARD || nav.issued == BACK) {
            if (nav.issued == FORWARD) nav.roam_waiting = false;
            nav.roam_tried = 0;
            nav.target = nav.pos;
            nav.desired = nav.heading;
        }
        nav.phase = ORIENT;
        nav.measure_seq = chassis.measurement;
        nav.settle = nav.desired == nav.heading ? 0 : now + ROAM_SETTLE_US;
        nav.deadline = now + ORIENT_TIMEOUT_US;
        nav.message = "roam_measuring";
        return;
    }
    if (now < nav.settle || chassis.braking || chassis.moving) return;

    cell_pos_t next = grid_offset(nav.pos, nav.heading);
    bool candidate = grid_get(&saved_map.grid, next) != CELL_BLOCKED;
    int clearance = sonar_roam_clearance(robot_config.stop_cm);
    if (clearance < robot_config.stop_cm + 6) clearance = robot_config.stop_cm + 6;
    int required_cm = robot_config.cell_cm + clearance;
    bool recheck_blocked = nav.roam_waiting && grid_contains(next);
    if (nav.phase == WAIT_CLEAR) {
        bool fresh = chassis.measurement != nav.measure_seq && chassis.sample_age_ms >= 0;
        bool open = candidate && chassis.sonar == SONAR_OPEN;
        bool measured_clear = (candidate || recheck_blocked) && chassis.valid && chassis.cm >= required_cm;
        if (fresh && (open || measured_clear)) {
            start_measure(now, chassis.measurement);
        } else if (fresh && !sonar_roam_can_turn(chassis.sonar, chassis.cm)) {
            mapped_roam_backtrack(now);
        } else if (now >= nav.roam_probe_at && sonar_roam_can_turn(chassis.sonar, chassis.cm)) {
            if (!mapped_roam_choose_heading(now, false)) {
                nav.roam_tried = 0;
                if (!mapped_roam_choose_heading(now, false)) nav.roam_probe_at = now + ROAM_RECHECK_US;
            }
        }
        return;
    }
    if (nav.phase == ORIENT) {
        if (nav.desired != nav.heading && (chassis.measurement == nav.measure_seq || chassis.sample_age_ms < 0 ||
                                          chassis.sample_age_ms > (now - nav.settle) / 1000)) return;
        if (nav.desired != nav.heading && !sonar_roam_can_turn(chassis.sonar, chassis.cm)) {
            if (!mapped_roam_backtrack(now)) roam_wait(now);
        } else {
            orient(now, chassis, SRC_ROAM);
        }
        return;
    }

    int cm = scan_sample(now, chassis, required_cm);
    if (cm == SCAN_WAITING && now < nav.deadline) return;
    if (cm > 0 && chassis.valid && chassis.cm < cm) cm = chassis.cm;
    bool open = cm == SCAN_OPEN;
    if ((candidate && open) || ((candidate || recheck_blocked) && cm >= required_cm)) {
        nav.skipped_scans[map_index(nav.pos)] &= ~(1u << nav.heading);
        if (cm > 0) {
            // Only a real distance can reopen an adjacent obstacle while waiting.
            if (!candidate) grid_set(&saved_map.grid, next, CELL_FREE);
            grid_observe(&saved_map.grid, nav.pos, nav.heading, cm, robot_config.cell_cm, robot_config.stop_cm + 6, true);
            grid_mark_scanned(&saved_map.grid, nav.pos, nav.heading);
        }
        if (!nav.roam_waiting && nav.visited[map_index(next)] && mapped_roam_choose_heading(now, true)) return;
        if (start_grid_step(FORWARD, SRC_ROAM, next, now, "roam_moving")) nav.target = next;
        else start_measure(now, chassis.measurement);
        return;
    }
    if (!sonar_roam_can_turn(chassis.sonar, chassis.cm)) {
        if (!mapped_roam_backtrack(now)) roam_wait(now);
    } else if (!mapped_roam_choose_heading(now, false)) {
        roam_wait(now);
    }
}

static int roam_reverse_duration(void)
{
    // Without rear sensing, keep the total retreat within a calibrated step's runtime.
    int budget = robot_config.step_ms < ROAM_BACKOFF_BUDGET_MS ? robot_config.step_ms : ROAM_BACKOFF_BUDGET_MS;
    int remaining = budget - nav.roam_reverse_ms;
    if (nav.roam_reverse_stalls >= 2 || remaining < 80) return 0;
    return remaining < ROAM_BACKOFF_MS ? remaining : ROAM_BACKOFF_MS;
}

static void roam_tick(int64_t now, motion_status_t chassis)
{
    const int clearance = sonar_roam_clearance(robot_config.stop_cm);
    if (!roam_ready(now, chassis)) return;
    if (nav.ticket) {
        if (chassis.ticket != nav.ticket) {
            end("approach_refused", false);
            return;
        }
        if (chassis.result == MOTION_RUNNING) {
            if (!chassis.duration_ms && motion_renew(nav.ticket, 0) && chassis.elapsed_ms >= robot_config.step_ms) {
                nav.roam_reverse_ms = nav.roam_reverse_stalls = 0;
                nav.roam_turns = 0;
            }
            return;
        }
        const char *reason = chassis.result == MOTION_ABORTED ? chassis.stop_reason : NULL;
        bool obstacle = reason && !strcmp(reason, "obstacle");
        bool lease_expired = reason && !strcmp(reason, "lease");
        if (chassis.result != MOTION_DONE && !obstacle && !lease_expired) {
            end(approach_abort_reason(chassis.stop_reason), false);
            return;
        }
        if (obstacle) nav.roam_detour = true;
        else if (nav.issued == LEFT || nav.issued == RIGHT) {
            nav.roam_detour = false;
            nav.roam_reverse_stalls = 0;
        } else if (nav.issued == BACK) {
            nav.roam_turns = 0;
        }
        nav.ticket = 0;
        nav.target = nav.pos;
        nav.measure_seq = chassis.measurement;
        nav.settle = now + ROAM_SETTLE_US;
        nav.message = "roam_measuring";
        return;
    }
    if (now < nav.settle || chassis.braking || chassis.moving) return;
    if (nav.settle && (chassis.measurement == nav.measure_seq || chassis.sample_age_ms < 0 ||
                       chassis.sample_age_ms > (now - nav.settle) / 1000)) return;
    if (nav.roam_reverse_sample) {
        check_reverse_progress(chassis);
    } else if (nav.phase == WAIT_CLEAR && chassis.valid && chassis.cm > nav.roam_reverse_cm) {
        nav.roam_reverse_stalls = 0;
        nav.roam_reverse_cm = chassis.cm;
    }

    bool clear = !drive_front_blocked(chassis.sonar, chassis.cm, clearance);
    bool can_turn = sonar_roam_can_turn(chassis.sonar, chassis.cm);
    // Leave room to swing the front corners after a failed sweep. Measure
    // the gain after each pulse instead of turning as soon as rotation unlocks.
    bool boxed_in = nav.roam_turns >= 2 && chassis.valid && chassis.cm < clearance / 2;
    bool backing_out = nav.roam_detour && nav.roam_reverse_ms && chassis.valid && chassis.cm < ROAM_TURN_ROOM_CM;
    int reverse_ms = (!can_turn || boxed_in || backing_out) ? roam_reverse_duration() : 0;
    if (nav.phase == WAIT_CLEAR) {
        if (clear) {
            nav.roam_detour = false;
        } else if (can_turn && now >= nav.roam_probe_at) {
            nav.roam_turns = 0;
        } else if (!reverse_ms) {
            return;
        }
        nav.phase = DECIDE;
    }
    int speed = nav.approach_speed, duration = 0;
    if (clear && (!nav.roam_detour || chassis.valid)) {
        nav.issued = FORWARD;
        nav.roam_detour = false;
        nav.message = "roam_moving";
    } else if (can_turn && !reverse_ms && nav.roam_turns < GRID_HEADINGS - 1) {
        nav.issued = nav.roam_turn;
        if (nav.roam_turns == 0) nav.issued = nav.roam_turn == LEFT ? RIGHT : LEFT;
        duration = nav.issued == LEFT ? robot_config.turn_left_ms : robot_config.turn_right_ms;
        speed = robot_config.nav_speed;
        if (speed < APPROACH_MAX_PWM) speed = APPROACH_MAX_PWM;
        nav.message = "roam_turning";
    } else if (reverse_ms) {
        nav.issued = BACK;
        speed = ROAM_BACKOFF_PWM;
        duration = reverse_ms;
        nav.message = "roam_backing";
    } else {
        roam_wait(now);
        return;
    }
    nav.ticket = motion_submit(nav.issued, speed, duration, SRC_ROAM, -1);
    if (!nav.ticket) {
        // The sonar or brake state may have changed after taking the snapshot.
        nav.message = "roam_measuring";
        nav.settle = now + 100000;
    } else if (nav.issued == BACK) {
        nav.roam_detour = nav.roam_reverse_sample = true;
        nav.roam_reverse_ms += duration;
        nav.roam_reverse_cm = chassis.cm;
    } else if (nav.issued != FORWARD) {
        nav.roam_turn = nav.issued;
        ++nav.roam_turns;
    }
}

static void planner_tick(int64_t now)
{
    if (nav.mode == NAV_IDLE) return;
    motion_status_t chassis = motion_status();
    if (nav.mode == NAV_FORWARD) {
        continuous_tick(chassis);
        return;
    }
    if (nav.mode == NAV_ROAM) {
        if (nav.pose) mapped_roam_tick(now, chassis);
        else roam_tick(now, chassis);
        return;
    }
    if (nav.mode == NAV_APPROACH) {
        voice_drive_tick(now, chassis);
        return;
    }
    if (!chassis.armed || !sonar_can_guard(chassis.sonar)) {
        end(chassis.armed ? sonar_stop_reason(chassis.sonar, "sonar_fault") : "locked", false);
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
        finish_mapped_motion(chassis);
        nav.ticket = 0;
        if (nav.issued == FORWARD) {
            ++nav.steps;
            nav.visited[map_index(nav.pos)] = true;
            nav.phase = DECIDE;
        }
        nav.settle = now + 150000;
        return;
    }
    if (now < nav.settle || chassis.braking || chassis.moving) return;
    if (now > nav.run_until || nav.steps >= 32) {
        end(nav.steps >= 32 ? "step_limit" : "navigation_timeout", false);
        return;
    }
    if (nav.phase == DECIDE) {
        choose_next();
        if (nav.mode != NAV_IDLE) nav.deadline = now + ORIENT_TIMEOUT_US;
        return;
    }
    if (nav.phase == ORIENT) {
        orient(now, chassis, SRC_NAV);
        return;
    }

    int clearance = robot_config.stop_cm + 6;
    int cm = scan_sample(now, chassis, robot_config.cell_cm + clearance);
    if (cm == SCAN_WAITING && now < nav.deadline) return;
    if (cm > 0) {
        if (chassis.valid && chassis.cm < cm) cm = chassis.cm;
        grid_observe(&saved_map.grid, nav.pos, nav.heading, cm, robot_config.cell_cm, clearance, false);
        grid_mark_scanned(&saved_map.grid, nav.pos, nav.heading);
    }
    if (nav.mode == NAV_RECHECK) {
        nav.recheck_pending &= (uint8_t)~(1u << nav.heading);
        if (cm <= 0) nav.incomplete_scan = true;
        nav.phase = DECIDE;
        nav.message = "map_rechecking";
        return;
    }

    bool open = cm == SCAN_OPEN;
    if (cm <= 0 && !open) {
        skip_bearing();
        return;
    }
    cell_pos_t next = nav.scanning ? grid_offset(nav.pos, nav.heading) : nav.next;
    if (grid_get(&saved_map.grid, next) == CELL_BLOCKED || (!open && cm < robot_config.cell_cm + clearance)) {
        nav.phase = DECIDE;
        nav.message = "replanning";
        return;
    }
    if (!start_grid_step(FORWARD, SRC_NAV, next, now, "moving")) {
        motion_status_t current = motion_status();
        if (!sonar_can_guard(current.sonar)) end(sonar_stop_reason(current.sonar, "sonar_fault"), false);
        else if (current.valid && current.cm < robot_config.cell_cm + clearance) start_measure(now, current.measurement);
        else end("motion_refused", false);
    }
}

static void nav_task(void *unused)
{
    (void)unused;
    while (true) {
        control_lock();
        control_tick_locked();
        planner_tick(esp_timer_get_time());
        control_unlock();
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

static void load(void)
{
    nvs_handle_t nvs;
    if (rover_store_open(STORE_MAP, NVS_READONLY, &nvs) == ESP_OK) {
        size_t size = sizeof(saved_map);
        esp_err_t result = nvs_get_blob(nvs, "grid", &saved_map, &size);
        nvs_close(nvs);
        if (result == ESP_OK && size == sizeof(saved_map) && saved_map.version == MAP_VERSION &&
            saved_map.cell_cm == robot_config.cell_cm) {
            grid_revalidate_scans(&saved_map.grid);
            return;
        }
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
    control_lock();
    bool idle = control_motion_available_locked() && nav_idle_locked();
    if (idle) snapshot = saved_map;
    control_unlock();

    bool ok = false;
    nvs_handle_t nvs;
    if (idle && rover_store_open(STORE_MAP, NVS_READWRITE, &nvs) == ESP_OK) {
        ok = nvs_set_blob(nvs, "grid", &snapshot, sizeof(snapshot)) == ESP_OK && nvs_commit(nvs) == ESP_OK;
        nvs_close(nvs);
    }
    xSemaphoreGive(save_lock);
    return ok;
}

static cJSON *navigation_status(const char *known_map, bool include_map)
{
    cJSON *json = cJSON_CreateObject();
    if (!json) return NULL;
    control_lock();
    rover_map_t snapshot;
    if (include_map) snapshot = saved_map;
    motion_source_t source = control_remote_source_locked();
    const char *mode = source ? "remote" : MODE_NAMES[nav.mode];
    const char *message = nav.message;
    const char *remote = source == SRC_GAMEPAD ? "gamepad" : source == SRC_REMOTE ? "web" : "";
    int remote_epoch = control_stop_epoch();
    bool pose = nav.pose;
    cell_pos_t pos = nav.pos, target = nav.target;
    heading_t heading = nav.heading;
    control_unlock();

    if (!cJSON_AddStringToObject(json, "mode", mode) ||
        !cJSON_AddStringToObject(json, "message", message) ||
        !cJSON_AddStringToObject(json, "remote", remote) ||
        !cJSON_AddNumberToObject(json, "remote_epoch", remote_epoch)) goto failed;
    if (!include_map) return json;
    if (!cJSON_AddBoolToObject(json, "pose", pose) ||
        !cJSON_AddNumberToObject(json, "x", pos.x) ||
        !cJSON_AddNumberToObject(json, "y", pos.y) ||
        !cJSON_AddNumberToObject(json, "heading", heading) ||
        !cJSON_AddNumberToObject(json, "goal_x", target.x) ||
        !cJSON_AddNumberToObject(json, "goal_y", target.y) ||
        !cJSON_AddNumberToObject(json, "cell_cm", snapshot.cell_cm)) goto failed;
    // Only the cells and named points are cached. Pose and control ownership
    // are sent on every request, including immediately after a restart.
    uint32_t hash = 2166136261u;
    const unsigned char *points_bytes = (const unsigned char *)snapshot.points;
    for (size_t i = 0; i < sizeof(snapshot.grid.cells); ++i) hash = (hash ^ snapshot.grid.cells[i]) * 16777619u;
    for (size_t i = 0; i < sizeof(snapshot.points); ++i) hash = (hash ^ points_bytes[i]) * 16777619u;
    char map_id[9];
    snprintf(map_id, sizeof(map_id), "%08lx", (unsigned long)hash);
    if (!cJSON_AddStringToObject(json, "map_id", map_id)) goto failed;
    if (known_map && !strcmp(map_id, known_map)) return json;
    cJSON *rows = cJSON_AddArrayToObject(json, "cells");
    if (!rows) goto failed;
    for (int y = 0; y < GRID_SIDE; ++y) {
        char row[GRID_SIDE + 1] = {0};
        for (int x = 0; x < GRID_SIDE; ++x) {
            cell_t kind = snapshot.grid.cells[y * GRID_SIDE + x];
            row[x] = kind == CELL_FREE ? '.' : kind == CELL_BLOCKED ? '#' : '?';
        }
        cJSON *encoded = cJSON_CreateString(row);
        if (!encoded) goto failed;
        cJSON_AddItemToArray(rows, encoded);
    }
    cJSON *points = cJSON_AddArrayToObject(json, "points");
    if (!points) goto failed;
    for (int i = 0; i < POINTS; ++i) {
        if (!snapshot.points[i].name[0]) continue;
        cJSON *item = cJSON_CreateObject();
        if (!item) goto failed;
        cJSON_AddItemToArray(points, item);
        if (!cJSON_AddStringToObject(item, "name", snapshot.points[i].name) ||
            !cJSON_AddNumberToObject(item, "x", snapshot.points[i].x) ||
            !cJSON_AddNumberToObject(item, "y", snapshot.points[i].y)) goto failed;
    }
    return json;
failed:
    cJSON_Delete(json);
    return NULL;
}

cJSON *nav_json(const char *known_map)
{
    return navigation_status(known_map, true);
}

cJSON *nav_drive_json(void)
{
    return navigation_status(NULL, false);
}

void nav_prompt_context(char *buffer, size_t length)
{
    if (!length) return;
    control_lock();
    const char *mode = control_remote_source_locked() ? "remote" : MODE_NAMES[nav.mode];
    int used = snprintf(buffer, length, "地图状态=%s，当前位置=%s，已登记地点：起点",
                        mode, nav.pose ? "已校准（估计）" : "待校准");
    for (int i = 0; i < POINTS && used >= 0 && (size_t)used < length; ++i) {
        if (saved_map.points[i].name[0]) {
            used += snprintf(buffer + used, length - used, "、%s", saved_map.points[i].name);
        }
    }
    control_unlock();
}

void nav_start(void)
{
    save_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(save_lock ? ESP_OK : ESP_ERR_NO_MEM);
    load();
    nav.pos = HOME;
    nav.target = HOME;
    // The planner updates RAM and submits chassis commands. NVS saves run
    // synchronously on the caller's internal stack.
    map_task_ready = xTaskCreateWithCaps(nav_task, "planner", 5632, NULL, 4, NULL,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS;
    if (!map_task_ready) ESP_LOGE("nav", "Navigation task unavailable");
}
