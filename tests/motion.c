// Exercise the production motor loop and its output registers with a deterministic clock.
#include "motion_sdk.h"
#include <setjmp.h>
#include "../main/motion.c"

static int64_t now = 1000;
static uint32_t duty[8];
static int tick;
static jmp_buf finished;
robot_config_t robot_config = {.speed = 180, .stop_cm = 20, .polarity = {1, 1, 1, 1}};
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

esp_err_t gpio_set_level(int pin, int value)
{
    (void)pin;
    (void)value;
    return ESP_OK;
}
int gpio_get_level(int pin)
{
    (void)pin;
    return 0;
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

// The end of each motor tick is the observation point for actual PWM writes.
uint32_t ulTaskNotifyTake(int clear, TickType_t ticks)
{
    assert(clear == pdTRUE && ticks == pdMS_TO_TICKS(10));
    motion_status_t s = motion_status();
    if (drive_case) {
        if (tick == 0) {
            int pwm[4];
            assert(s.ticket == ticket && s.result == MOTION_RUNNING && s.moving);
            motion_read_wheel_pwm(pwm);
            assert(pwm[0] == drive_case->expected.left && pwm[2] == drive_case->expected.left);
            assert(pwm[1] == drive_case->expected.right && pwm[3] == drive_case->expected.right);
            motion_stop(false);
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

int main(void)
{
    motion_start();
    record_sonar_locked(0, SONAR_OPEN, now);
    assert(motion_arm(false));
    now += 31LL * 60 * 1000000;
    record_sonar_locked(20 * 58, SONAR_DISTANCE, now);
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
    assert(!motion_submit(FORWARD, 130, 200, SRC_NAV, -1));
    assert(!motion_submit(FORWARD, 130, 200, SRC_ROAM, -1));
    assert(motion_submit(FORWARD, 130, 0, SRC_ROAM, -1));
    motion_stop(false);
    ticket = motion_submit(FORWARD, 130, 0, SRC_CONTINUOUS, -1);
    assert(ticket);
    if (!setjmp(finished))
        motor_task(NULL);
    puts("PASS 2 s uninterrupted four-wheel PWM without planner/ASR, hard fault, stale echo, obstacle and "
         "remote lease");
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
    return 0;
}
