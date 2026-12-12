// Exercise the production motor loop and its output registers with a deterministic clock.
#include "motion_sdk.h"
#include <setjmp.h>
#include "../main/motion.c"

static int64_t now = 1000;
static uint32_t duty[8];
static int tick;
static jmp_buf finished;
robot_config_t robot_config = {.speed = 180, .stop_cm = 20, .polarity = {1, 1, 1, 1},
                               .nav_speed = 103, .cell_cm = 25, .step_ms = 690};
static uint32_t ticket;
static const struct drive_case {
    motion_source_t source;
    drive_target_t input, expected;
} drive_cases[] = {
    {SRC_GAMEPAD, {255, 255}, {255, 255}},
    {SRC_GAMEPAD, {-255, -255}, {-255, -255}},
    {SRC_GAMEPAD, {255, -255}, {255, -255}},
    {SRC_GAMEPAD, {-255, 255}, {-255, 255}},
    {SRC_GAMEPAD, {-127, -127}, {-127, -127}},
    {SRC_REMOTE, {-255, -255}, {-115, -115}},
    {SRC_REMOTE, {255, 255}, {180, 180}},
};
static const struct drive_case *drive_case;
enum voice_echo { OPEN_PATH, SUDDEN_BLOCK, BRIEF_RETURN };
static const struct voice_case {
    action_t action;
    int requested_ms, actual_ms, left, right;
    enum voice_echo echo;
} voice_cases[] = {
    {FORWARD, 1200, 1200, 180, 180, OPEN_PATH},
    {FORWARD, 1200, 1200, 180, 180, SUDDEN_BLOCK},
    {FORWARD, 1200, 1200, 180, 180, BRIEF_RETURN},
    {BACK, 600, 600, -115, -115, OPEN_PATH},
    {BACK, 2000, VOICE_BACK_MAX_MS, -115, -115, OPEN_PATH},
    {LEFT, 520, 520, -180, 180, OPEN_PATH},
    {RIGHT, 610, 610, 180, -180, OPEN_PATH},
};
static const struct voice_case *voice_case;
static bool grid_forward_case;
static bool approach_forward_case, approach_obstacle;
static bool sampling_sonar, echo_level;
static unsigned sonar_round, triggers;
static int64_t sonar_start;
static const struct {
    bool idle_high;
    int pulse_us; // -1 raises Echo and leaves it high beyond the wait.
    sonar_state_t result;
    bool blocked;
} sonar_rounds[] = {
    {true, 0, SONAR_FAULT, true},
    {false, 0, SONAR_OPEN, false},
    {false, 38000, SONAR_OPEN, false},
    {false, -1, SONAR_OPEN, false},
    {true, 0, SONAR_OPEN, false},
    {true, 0, SONAR_OPEN, false},
    {false, 19 * 58, SONAR_DISTANCE, true},
    {false, -1, SONAR_OPEN, false},
    {true, 0, SONAR_OPEN, false},
    {true, 0, SONAR_OPEN, false},
    {true, 0, SONAR_OPEN, false},
    {true, 0, SONAR_OPEN, false},
    {true, 0, SONAR_HELD, false},
    {false, 20 * 58, SONAR_DISTANCE, false},
};

esp_err_t gpio_set_level(int pin, int value)
{
    if (pin == PIN_TRIG && value) ++triggers;
    return ESP_OK;
}
int gpio_get_level(int pin)
{
    assert(pin == PIN_ECHO);
    return echo_level;
}
int64_t esp_timer_get_time(void)
{
    return now;
}
uint32_t ledc_get_duty(int mode, int channel)
{
    (void)mode;
    return duty[channel];
}
esp_err_t ledc_set_duty(int mode, int channel, uint32_t value)
{
    (void)mode;
    assert(channel >= 0 && channel < 8 && value <= 256);
    duty[channel] = value;
    return ESP_OK;
}
esp_err_t ledc_update_duty(int mode, int channel)
{
    (void)mode;
    (void)channel;
    return ESP_OK;
}

static void check_pwm(int expected)
{
    int pwm[4];
    motion_read_wheel_pwm(pwm);
    for (int i = 0; i < 4; ++i)
        assert(pwm[i] == expected);
}

void vTaskDelayUntil(TickType_t *next, TickType_t period)
{
    assert(sampling_sonar && period == 70);
    motion_status_t sample = motion_status();
    assert(sample.sonar == sonar_rounds[sonar_round].result);
    assert(sample.drive_blocked == sonar_rounds[sonar_round].blocked);
    if (sample.sonar == SONAR_HELD) {
        assert(sample.blocked && motion_arm(true));
        assert(!motion_submit(FORWARD, 100, 0, SRC_CONTINUOUS, -1));
        assert(motion_drive(0, (drive_target_t){100, 100}, now + DRIVE_WEB_LEASE_US, SRC_REMOTE));
        motion_stop(false);
    }
    assert(triggers == (sonar_rounds[sonar_round].idle_high ? 0u : 1u));
    if (++sonar_round == sizeof(sonar_rounds) / sizeof(*sonar_rounds)) longjmp(finished, 1);
    *next += period;
    now = sonar_start + *next * 1000;
    echo_level = sonar_rounds[sonar_round].idle_high;
    triggers = 0;
}

// The end of each motor tick is the observation point for actual PWM writes.
uint32_t ulTaskNotifyTake(int clear, TickType_t ticks)
{
    if (sampling_sonar) {
        if (!ticks) return 0;
        assert(clear == pdTRUE && ticks == 50 && !echo_level);
        int pulse_us = sonar_rounds[sonar_round].pulse_us;
        if (pulse_us) {
            now += 500;
            echo_level = true;
            echo_isr(NULL);
            if (pulse_us > 0) {
                now += pulse_us;
                echo_level = false;
                echo_isr(NULL);
                return 1;
            }
        }
        now = sonar_start + sonar_round * 70000 + ticks * 1000;
        return 0;
    }
    assert(clear == pdTRUE && ticks == pdMS_TO_TICKS(10));
    motion_status_t s = motion_status();
    if (voice_case) {
        bool obstacle = voice_case->echo == SUDDEN_BLOCK;
        bool brief = voice_case->echo == BRIEF_RETURN;
        // At 400 ms a return at 43 cm leaves 15 cm (~236 ms) to travel.
        int duration = brief && tick >= 40 ? 636 : voice_case->actual_ms;
        assert(s.ticket == ticket && s.armed && s.duration_ms == duration);
        if (tick * 10 >= (obstacle ? 850 : duration)) {
            assert(!s.moving && s.result == (obstacle ? MOTION_ABORTED : MOTION_DONE));
            if (obstacle) assert(!strcmp(s.stop_reason, "obstacle"));
            check_pwm(0);
            longjmp(finished, 1);
        }
        assert(s.moving && s.result == MOTION_RUNNING);
        assert(s.sonar == (brief && tick >= 40 && tick < 42 ? SONAR_DISTANCE : SONAR_OPEN));
        int pwm[4];
        motion_read_wheel_pwm(pwm);
        assert(pwm[0] == voice_case->left && pwm[2] == voice_case->left);
        assert(pwm[1] == voice_case->right && pwm[3] == voice_case->right);
        now += 10000;
        ++tick;
        if (obstacle && tick == 85) {
            record_sonar_locked((sonar_voice_clearance(robot_config.stop_cm) - 1) * 58, SONAR_DISTANCE, now);
        } else if (brief && tick == 40) {
            record_sonar_locked(43 * 58, SONAR_DISTANCE, now);
        } else if (tick % 7 == 0) {
            record_sonar_locked(0, SONAR_OPEN, now);
        }
        return 0;
    }
    if (approach_forward_case) {
        int stop_tick = approach_obstacle ? 85 : 830;
        assert(s.ticket == ticket && s.armed);
        if (tick == stop_tick) {
            assert(!s.moving && s.result == MOTION_ABORTED);
            assert(!strcmp(s.stop_reason, approach_obstacle ? "obstacle" : "lease"));
            check_pwm(0);
            longjmp(finished, 1);
        }
        assert(s.moving && s.result == MOTION_RUNNING && s.sonar == SONAR_OPEN);
        int pwm[4];
        motion_read_wheel_pwm(pwm);
        int inner = APPROACH_MAX_PWM * 70 / 100;
        assert(pwm[0] == pwm[2] && pwm[1] == pwm[3]);
        assert(pwm[0] == (tick > 10 && tick <= 30 ? inner : APPROACH_MAX_PWM));
        assert(pwm[1] == (tick > 30 && tick <= 60 ? inner : APPROACH_MAX_PWM));
        if (tick < 800 && tick % 10 == 0) {
            assert(!motion_renew(ticket, DRIVE_STEER_MAX + 1));
            int correction = tick >= 10 && tick < 30 ? 30 : tick >= 30 && tick < 60 ? -30 : 0;
            assert(motion_renew(ticket, correction));
        }
        ++tick;
        now += 10000;
        if (approach_obstacle && tick == stop_tick) {
            int near_cm = sonar_approach_clearance(robot_config.stop_cm) - 1;
            record_sonar_locked(near_cm * 58, SONAR_DISTANCE, now);
        } else if (tick % 7 == 0) {
            record_sonar_locked(0, SONAR_OPEN, now);
        }
        return 0;
    }
    if (grid_forward_case) {
        if (tick == 9) {
            assert(s.result == MOTION_ABORTED && s.armed && !s.moving && !strcmp(s.stop_reason, "obstacle"));
            check_pwm(0);
            longjmp(finished, 1);
        }
        assert(s.moving && s.ticket == ticket);
        check_pwm(103);
        if (tick == 0) record_sonar_locked(0, SONAR_OPEN, now);
        if (tick == 8) record_sonar_locked(8 * 58, SONAR_DISTANCE, now);
        ++tick;
        now += 10000;
        return 0;
    }
    if (drive_case) {
        if (tick == 0) {
            int pwm[4];
            assert(s.ticket == ticket && s.result == MOTION_RUNNING && s.moving);
            motion_read_wheel_pwm(pwm);
            assert(pwm[0] == drive_case->expected.left && pwm[2] == drive_case->expected.left);
            assert(pwm[1] == drive_case->expected.right && pwm[3] == drive_case->expected.right);
            assert(!memcmp(pwm, s.last_wheel_pwm, sizeof(pwm)));
            motion_stop(false);
            s = motion_status();
            assert(!memcmp(pwm, s.last_wheel_pwm, sizeof(pwm)));
            now += DRIVE_BRAKE_US + 10000;
            ++tick;
            return 0;
        }
        assert(!s.moving && s.result == MOTION_ABORTED);
        check_pwm(0);
        longjmp(finished, 1);
    }
    if (tick < 200) {
        assert(s.ticket == ticket && s.result == MOTION_RUNNING && s.moving);
        check_pwm(130);
    } else if (tick == 200) {
        assert(s.result == MOTION_ABORTED && s.armed && !s.moving && !strcmp(s.stop_reason, "echo"));
        check_pwm(0);
        assert(!motion_submit(FORWARD, 130, 0, SRC_CONTINUOUS, -1));
    } else if (tick == 211) {
        record_sonar_locked(0, SONAR_OPEN, now);
        ticket = motion_drive(0, (drive_target_t){110, 110}, now + DRIVE_WEB_LEASE_US, SRC_REMOTE);
        assert(ticket);
    } else if (tick > 211 && tick < 238) {
        assert(s.moving);
        check_pwm(110);
    } else if (tick == 238) {
        assert(s.result == MOTION_ABORTED && s.armed && !strcmp(s.stop_reason, "lease"));
        check_pwm(0);
    } else if (tick == 250) {
        record_sonar_locked(0, SONAR_OPEN, now);
        ticket = motion_submit(FORWARD, 130, 0, SRC_CONTINUOUS, -1);
        assert(ticket);
    } else if (tick > 250 && tick < 267) {
        assert(s.moving);
        check_pwm(130);
    } else if (tick == 267) {
        assert(s.result == MOTION_ABORTED && s.armed && !s.moving && s.sonar == SONAR_STALE);
        check_pwm(0);
    } else if (tick == 279) {
        record_sonar_locked(100 * 58, SONAR_DISTANCE, now);
        assert(motion_submit(FORWARD, 130, 0, SRC_CONTINUOUS, -1));
    } else if (tick == 281) {
        assert(s.moving);
        record_sonar_locked(10 * 58, SONAR_DISTANCE, now);
    } else if (tick == 282) {
        assert(!s.moving && s.armed && !strcmp(s.stop_reason, "obstacle"));
        check_pwm(0);
        longjmp(finished, 1);
    }
    now += 10000;
    ++tick;
    if ((tick < 200 || (tick > 211 && tick < 249)) && tick % 7 == 0)
        record_sonar_locked(0, SONAR_OPEN, now);
    if (tick == 200)
        record_sonar_locked(0, SONAR_FAULT, now);
    return 0;
}

static void reordered_web_keep(void)
{
    uint32_t active = motion_drive(0, (drive_target_t){100, 100}, now + 100000, SRC_REMOTE);
    assert(active);
    assert(motion_drive_keep(active, now + 220000));
    assert(motion_drive_keep(active, now + 140000));
    now += 200000;
    assert(motion_drive_keep(active, now + 20000));
    now += 21000;
    assert(!motion_drive_keep(active, now + 200000));
    motion_stop(false);
    puts("PASS out-of-order web renewals cannot shorten a lease or revive an expired ticket");
}

int main(void)
{
    motion_start();
    sonar_start = now;
    sampling_sonar = echo_level = sonar_rounds[0].idle_high;
    if (!setjmp(finished)) sonar_task(NULL);
    sampling_sonar = false;
    puts("PASS sonar no echo, late echo, sustained overrange, stuck line, near obstacle and recovery");
    record_sonar_locked(0, SONAR_OPEN, now);
    assert(motion_arm(false));
    now += 31LL * 60 * 1000000;
    record_sonar_locked(20 * 58, SONAR_DISTANCE, now);
    assert(motion_status().armed && !motion_status().blocked);
    record_sonar_locked(19 * 58, SONAR_DISTANCE, now);
    assert(motion_status().armed && motion_status().blocked);
    assert(!motion_submit(FORWARD, 130, 200, SRC_WEB, -1));
    assert(!motion_submit(LEFT, 130, 200, SRC_VOICE, -1));
    record_sonar_locked(0, SONAR_FAULT, now);
    assert(!motion_submit(RIGHT, 130, 200, SRC_VOICE, -1));
    assert(!motion_drive(0, (drive_target_t){120, 120}, now + 200000, SRC_GAMEPAD));
    assert(motion_drive(0, (drive_target_t){-100, -100}, now + 200000, SRC_GAMEPAD));
    motion_stop(false);
    assert(motion_submit(BACK, 110, 100, SRC_WEB, -1));
    motion_stop(false);
    record_sonar_locked(0, SONAR_OPEN, now);
    const motion_source_t timed_forward[] = {SRC_WEB, SRC_VOICE, SRC_NAV, SRC_ROAM, SRC_APPROACH};
    for (size_t i = 0; i < sizeof(timed_forward) / sizeof(timed_forward[0]); ++i) {
        assert(motion_submit(FORWARD, 130, 200, timed_forward[i], -1));
        motion_stop(false);
    }
    assert(motion_submit(FORWARD, 130, 0, SRC_ROAM, -1));
    motion_stop(false);
    assert(motion_submit(BACK, 103, 690, SRC_ROAM_BACKTRACK, -1));
    assert(motion_status().duration_ms == 690);
    motion_stop(false);
    record_sonar_locked(0, SONAR_STALE, now);
    assert(!motion_submit(FORWARD, 130, 200, SRC_NAV, -1));
    assert(!motion_submit(BACK, 103, 690, SRC_ROAM_BACKTRACK, -1));
    record_sonar_locked(0, SONAR_OPEN, now);
    reordered_web_keep();
    record_sonar_locked(0, SONAR_OPEN, now);
    ticket = motion_submit(FORWARD, 130, 0, SRC_CONTINUOUS, -1);
    assert(ticket);
    if (!setjmp(finished))
        motor_task(NULL);
    puts("PASS 2 s uninterrupted four-wheel PWM without planner/ASR, hard fault, stale echo, obstacle and "
         "remote lease");
    approach_forward_case = true;
    for (int run = 0; run < 2; ++run) {
        approach_obstacle = run != 0;
        tick = 0;
        now += DRIVE_BRAKE_US + 10000;
        record_sonar_locked(0, SONAR_OPEN, now);
        ticket = motion_submit(FORWARD, robot_config.speed, 0, SRC_APPROACH, -1);
        assert(ticket);
        if (!setjmp(finished)) motor_task(NULL);
    }
    approach_forward_case = false;
    puts("PASS approach powers through no echo for over 8 s, with independent obstacle and lease protection");
    grid_forward_case = true;
    const motion_source_t grid_modes[] = {SRC_NAV, SRC_ROAM};
    for (size_t i = 0; i < sizeof(grid_modes) / sizeof(grid_modes[0]); ++i) {
        tick = 0;
        now += DRIVE_BRAKE_US + 10000;
        record_sonar_locked(100 * 58, SONAR_DISTANCE, now);
        ticket = motion_submit(FORWARD, 103, 690, grid_modes[i], -1);
        assert(ticket);
        if (!setjmp(finished)) motor_task(NULL);
    }
    grid_forward_case = false;
    puts("PASS mapped forward stays powered through no echo and aborts for a near obstacle");
    for (size_t i = 0; i < sizeof(voice_cases) / sizeof(voice_cases[0]); ++i) {
        voice_case = &voice_cases[i];
        tick = 0;
        now += DRIVE_BRAKE_US + 10000;
        record_sonar_locked(0, SONAR_OPEN, now);
        ticket = motion_submit(voice_case->action, 200, voice_case->requested_ms, SRC_VOICE, -1);
        assert(ticket);
        if (!setjmp(finished)) motor_task(NULL);
    }
    voice_case = NULL;
    puts("PASS continuous voice PWM, dynamic obstacle stop, bounded reverse and calibrated pivots");
    now += DRIVE_BRAKE_US + 10000;
    record_sonar_locked(0, SONAR_OPEN, now);
    assert(motion_submit(BACK, 200, 900, SRC_WEB, -1) && motion_status().duration_ms == 250);
    motion_stop(false);
    assert(motion_submit(LEFT, 200, 900, SRC_WEB, -1) && motion_status().duration_ms == 390);
    motion_stop(false);
    assert(motion_submit(FORWARD, 200, 900, SRC_WEB, -1) && motion_status().duration_ms == 700);
    motion_stop(false);
    assert(robot_config.speed == 180);
    for (size_t i = 0; i < sizeof(drive_cases) / sizeof(drive_cases[0]); ++i) {
        drive_case = &drive_cases[i];
        tick = 0;
        now += DRIVE_BRAKE_US + 10000;
        record_sonar_locked(0, SONAR_OPEN, now);
        ticket = motion_drive(0, drive_case->input, now + 200000, drive_case->source);
        assert(ticket);
        if (!setjmp(finished))
            motor_task(NULL);
    }
    puts("PASS four-wheel PWM at global speed 180: gamepad forward/reverse/pivots 255 and reverse 127, "
         "web reverse 115 and forward 180");
    int lf = motor_channel(0);
    assert(MOTOR_PINS[lf] == 15 && MOTOR_PINS[lf + 1] == 16);
    assert(pair(0, -115, false) == ESP_OK && duty[lf] == 0 && duty[lf + 1] == 115);
    robot_config.quiet_pwm = true;
    assert(pair(0, -115, false) == ESP_OK && duty[lf] == 141 && duty[lf + 1] == 256);
    assert(pair(0, 115, false) == ESP_OK && duty[lf] == 256 && duty[lf + 1] == 141);
    puts("PASS left-front direction uses GPIO15 and GPIO16 in both PWM modes");
    return 0;
}
