#include "robot.h"
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *const ACTIONS[] = {
    "stop", "move_forward", "move_backward", "turn_left", "turn_right", "happy_wiggle",
};
static const int MOTOR_PINS[] = {
    PIN_LF_A, PIN_LF_B, PIN_RF_A, PIN_RF_B, PIN_LR_A, PIN_LR_B, PIN_RR_A, PIN_RR_B,
};
enum { MOTOR_CHANNEL_COUNT = sizeof(MOTOR_PINS) / sizeof(MOTOR_PINS[0]) };
static portMUX_TYPE guard = portMUX_INITIALIZER_UNLOCKED;
static motion_status_t status = {.cm = -1, .sample_age_ms = -1, .wheel = -1, .blocked = true};
static struct {
    action_t action;
    motion_source_t source;
    int speed, duration_ms, wheel, lease_ms;
    int64_t started, until;
    drive_target_t target;
    bool driving;
} command;
static int64_t brake_until, last_measurement;
static int brake_wheel;
static int64_t echo_rise, echo_width;
static bool echo_open, initialized;
static TaskHandle_t motor_handle;
static TaskHandle_t sonar_handle;
static bool steering_brake;

static const int MAX_SAMPLE_AGE_US = 170000;

static sonar_state_t current_sonar(int64_t now)
{
    if (!status.measurement) return SONAR_PENDING;
    return now - last_measurement >= MAX_SAMPLE_AGE_US ? SONAR_STALE : status.sonar;
}

static bool shift_allowed(action_t action, motion_source_t source, int64_t now)
{
    sonar_state_t sonar = current_sonar(now);
    if (action == BACK) {
        bool guarded = source == SRC_ROAM || source == SRC_ROAM_BACKTRACK || source == SRC_APPROACH;
        return !guarded || sonar_can_guard(sonar);
    }
    if (!sonar_can_guard(sonar)) return false;
    int minimum = robot_config.stop_cm;
    if (source == SRC_ROAM) {
        if (action != FORWARD) return sonar_roam_can_turn(sonar, status.cm);
        minimum = sonar_roam_clearance(minimum);
    }
    if (action == FORWARD && source == SRC_APPROACH) minimum = sonar_approach_clearance(minimum);
    if (action == FORWARD && source == SRC_VOICE) minimum = sonar_voice_clearance(minimum);
    return !drive_front_blocked(sonar, status.cm, minimum);
}

action_t action_from_name(const char *name)
{
    if (name) {
        for (int i = STOP; i <= WIGGLE; ++i) {
            if (strcmp(name, ACTIONS[i]) == 0) return (action_t)i;
        }
    }
    return (action_t)-1;
}

const char *action_name(action_t action)
{
    return action >= STOP && action <= WIGGLE ? ACTIONS[action] : "unknown";
}

motion_status_t motion_status(void)
{
    taskENTER_CRITICAL(&guard);
    motion_status_t copy = status;
    int64_t now = esp_timer_get_time();
    copy.braking = now < brake_until || steering_brake;
    if (command.started && command.action != STOP) copy.elapsed_ms = (now - command.started) / 1000;
    int64_t age_us = now - last_measurement;
    if (last_measurement) copy.sample_age_ms = (int)(age_us / 1000);
    copy.sonar = current_sonar(now);
    copy.valid = copy.sonar == SONAR_DISTANCE;
    if (!copy.valid) copy.cm = -1;
    copy.blocked = drive_front_blocked(copy.sonar, copy.cm, robot_config.stop_cm);
    copy.drive_blocked = copy.sonar != SONAR_HELD && copy.blocked;
    taskEXIT_CRITICAL(&guard);
    return copy;
}

static void stop_locked(int64_t now)
{
    if (command.action != STOP && command.started) {
        status.elapsed_ms = (now - command.started) / 1000;
        brake_until = now + DRIVE_BRAKE_US;
        brake_wheel = command.wheel;
    }
    command.action = STOP;
    command.driving = false;
    status.action = STOP;
}

static void abort_locked(const char *reason, int64_t now)
{
    if (status.result == MOTION_RUNNING) {
        status.result = MOTION_ABORTED;
        status.stop_reason = reason;
    }
    stop_locked(now);
}

void motion_stop(bool disarm)
{
    taskENTER_CRITICAL(&guard);
    abort_locked(disarm ? "lock" : "stop", esp_timer_get_time());
    if (disarm) status.armed = false;
    taskEXIT_CRITICAL(&guard);
    if (motor_handle) xTaskNotifyGive(motor_handle);
}

static bool arm_allowed_locked(int64_t now, bool startup)
{
    return initialized && !status.output_fault && !status.moving &&
           status.result != MOTION_RUNNING && now >= brake_until &&
           (!startup || current_sonar(now) == SONAR_HELD || shift_allowed(FORWARD, SRC_WEB, now));
}

bool motion_arm(bool startup)
{
    taskENTER_CRITICAL(&guard);
    int64_t now = esp_timer_get_time();
    bool allowed = arm_allowed_locked(now, startup);
    if (allowed) status.armed = true;
    taskEXIT_CRITICAL(&guard);
    return allowed;
}

uint32_t motion_submit(action_t action, int speed, int duration_ms, motion_source_t source, int wheel)
{
    if (action < FORWARD || action > WIGGLE || wheel < -1 || wheel > 3 ||
        (wheel >= 0 && source != SRC_WEB) || source == SRC_REMOTE || source == SRC_GAMEPAD) return 0;
    bool sustained = action == FORWARD && source == SRC_CONTINUOUS;
    bool leased = action == FORWARD && duration_ms == 0 && (source == SRC_ROAM || source == SRC_APPROACH);
    int maximum = action == FORWARD ? 700 : 390;
    if (source == SRC_NAV) maximum = action == FORWARD ? 1800 : 1700;
    if (source == SRC_VOICE) {
        if (action == FORWARD) maximum = VOICE_FORWARD_MAX_MS;
        if (action == LEFT || action == RIGHT) maximum = 1700;
    }
    if (source == SRC_APPROACH || source == SRC_CONTINUOUS || source == SRC_ROAM) {
        if (action != FORWARD && action != LEFT && action != RIGHT &&
            !((source == SRC_ROAM || source == SRC_APPROACH) && action == BACK)) return 0;
        maximum = action == FORWARD ? 1800 : 1700;
        if ((source == SRC_APPROACH || leased) && speed > APPROACH_MAX_PWM) speed = APPROACH_MAX_PWM;
        if (action == BACK) {
            maximum = ROAM_BACKOFF_MS;
            if (speed > ROAM_BACKOFF_PWM) speed = ROAM_BACKOFF_PWM;
        }
    }
    if (source == SRC_CONTINUOUS && action != FORWARD) return 0;
    if (source == SRC_ROAM_BACKTRACK) {
        if (action != BACK || duration_ms < 80 || duration_ms > 1800) return 0;
        maximum = 1800;
    }
    if (wheel >= 0) maximum = 240;
    if (action == BACK && source == SRC_VOICE) maximum = VOICE_BACK_MAX_MS;
    else if (action == BACK && source != SRC_ROAM_BACKTRACK && maximum > 250) maximum = 250;
    if (speed < 65) speed = 65;
    if (speed > robot_config.speed) speed = robot_config.speed;
    if (action == BACK && speed > DRIVE_REVERSE_MAX) speed = DRIVE_REVERSE_MAX;
    if (duration_ms < MOTION_MIN_MS) duration_ms = MOTION_MIN_MS;
    if (duration_ms > maximum) duration_ms = maximum;
    enum { DRIVE_LEASE_MS = 400 };
    if (leased) duration_ms = DRIVE_LEASE_MS;
    // A spoken "keep going" is owned by the chassis. An HTTP/TTS or planner
    // stall must not turn it into a pulse. Stop, lock, Wi-Fi loss and sonar
    // still interrupt this ticket directly, irrespective of planner timing.
    if (sustained) duration_ms = 0;
    int64_t now = esp_timer_get_time();
    uint32_t ticket = 0;

    taskENTER_CRITICAL(&guard);
    bool stopped = !status.moving && now >= brake_until;
    // A replacement can wait behind the active brake pulse.
    bool waiting_for_brake = (source == SRC_VOICE || source == SRC_CONTINUOUS) &&
                             command.action == STOP && now < brake_until;
    if (status.armed && status.result != MOTION_RUNNING &&
        (stopped || waiting_for_brake) && shift_allowed(action, source, now)) {
        command.action = action;
        command.source = source;
        command.speed = speed;
        command.target = (drive_target_t){speed, speed};
        command.wheel = wheel;
        command.duration_ms = duration_ms;
        command.lease_ms = leased ? DRIVE_LEASE_MS : 0;
        command.driving = false;
        command.started = 0;
        command.until = 0;
        if (++status.ticket == 0) ++status.ticket;
        status.result = MOTION_RUNNING;
        status.action = action;
        status.last_action = action;
        status.wheel = wheel;
        status.pwm = speed;
        status.duration_ms = leased ? 0 : duration_ms;
        status.elapsed_ms = 0;
        status.stop_reason = NULL;
        memset(status.last_wheel_pwm, 0, sizeof(status.last_wheel_pwm));
        ticket = status.ticket;
    }
    taskEXIT_CRITICAL(&guard);
    return ticket;
}

bool motion_renew(uint32_t ticket, int steering)
{
    if (steering < -DRIVE_STEER_MAX || steering > DRIVE_STEER_MAX) return false;
    taskENTER_CRITICAL(&guard);
    int64_t now = esp_timer_get_time();
    int lease = command.lease_ms;
    bool active = lease && ticket && status.ticket == ticket && status.result == MOTION_RUNNING &&
                  status.armed && !command.driving && command.action == FORWARD &&
                  (command.source == SRC_APPROACH || (command.source == SRC_ROAM && !steering)) &&
                  (!command.started || now < command.until);
    if (active) {
        command.target = drive_steer(command.speed, steering);
        if (command.started) command.until = now + lease * 1000;
    }
    taskEXIT_CRITICAL(&guard);
    return active;
}

static bool drive_allowed_locked(drive_target_t target, int64_t now)
{
    sonar_state_t sonar = current_sonar(now);
    // A triggered pulse that never falls can be a module's no-target behavior.
    // Only dead-man remote control can drive in this ambiguous state.
    return (target.left <= 0 && target.right <= 0) ||
           sonar == SONAR_HELD || !drive_front_blocked(sonar, status.cm, robot_config.stop_cm);
}

static bool drive_active_locked(uint32_t ticket, int64_t now)
{
    return ticket && status.ticket == ticket && command.driving && status.armed &&
           drive_input_fresh(now, command.until);
}

uint32_t motion_drive(uint32_t ticket, drive_target_t target, int64_t deadline, motion_source_t source)
{
    if (source == SRC_GAMEPAD) {
        target = drive_limit(target, DRIVE_PAD_MAX_PWM, DRIVE_PAD_MAX_PWM);
    } else {
        target = drive_limit(target, robot_config.speed, DRIVE_REVERSE_MAX);
    }
    if (!drive_has_input(target)) return 0;
    taskENTER_CRITICAL(&guard);
    int64_t now = esp_timer_get_time();
    bool active = drive_active_locked(ticket, now);
    bool starting = !ticket && status.result != MOTION_RUNNING &&
                    (!status.moving || now < brake_until);
    bool accepted = (active || starting) && status.armed &&
                    drive_input_fresh(now, deadline) && drive_allowed_locked(target, now);
    bool changed = false;
    if (accepted) {
        changed = starting || command.target.left != target.left || command.target.right != target.right;
        if (starting) {
            if (++status.ticket == 0) ++status.ticket;
            command.started = 0;
            command.wheel = status.wheel = -1;
            command.lease_ms = command.duration_ms = status.duration_ms = status.elapsed_ms = 0;
            status.result = MOTION_RUNNING;
            status.stop_reason = NULL;
            memset(status.last_wheel_pwm, 0, sizeof(status.last_wheel_pwm));
        }
        if (target.left < 0 && target.right > 0) command.action = LEFT;
        else if (target.left > 0 && target.right < 0) command.action = RIGHT;
        else command.action = target.left + target.right > 0 ? FORWARD : BACK;
        command.target = target;
        command.driving = true;
        command.until = deadline;
        status.action = status.last_action = command.action;
        int left = abs(target.left), right = abs(target.right);
        status.pwm = left > right ? left : right;
        ticket = status.ticket;
    } else if (active && !drive_allowed_locked(target, now)) {
        abort_locked(current_sonar(now) == SONAR_DISTANCE ? "obstacle" : "echo", now);
        changed = true;
    }
    taskEXIT_CRITICAL(&guard);
    if (changed && motor_handle) xTaskNotifyGive(motor_handle);
    return accepted ? ticket : 0;
}

bool motion_drive_keep(uint32_t ticket, int64_t deadline)
{
    taskENTER_CRITICAL(&guard);
    int64_t now = esp_timer_get_time();
    bool active = drive_active_locked(ticket, now) && drive_input_fresh(now, deadline);
    // Concurrent web renewals may arrive out of order.
    if (active && deadline > command.until) command.until = deadline;
    taskEXIT_CRITICAL(&guard);
    return active;
}

static void echo_isr(void *unused)
{
    (void)unused;
    int level = gpio_get_level(PIN_ECHO);
    int64_t now = esp_timer_get_time();
    bool captured = false;
    portENTER_CRITICAL_ISR(&guard);
    if (echo_open && level) echo_rise = now;
    if (echo_open && !level && echo_rise != 0) {
        echo_width = now - echo_rise;
        echo_open = false;
        captured = true;
    }
    portEXIT_CRITICAL_ISR(&guard);
    if (captured && sonar_handle) {
        BaseType_t higher = pdFALSE;
        vTaskNotifyGiveFromISR(sonar_handle, &higher);
        if (higher) portYIELD_FROM_ISR();
    }
}

static void record_sonar_locked(int width_us, sonar_state_t sonar, int64_t now)
{
    status.echo_us = width_us;
    status.sonar = sonar;
    status.cm = sonar == SONAR_DISTANCE ? (width_us + 29) / 58 : -1;
    ++status.measurement;
    last_measurement = now;

    // A new obstacle may enter the beam partway through the move. Remember
    // the shorter deadline even if a later sample misses it. The motor task
    // still handles the immediate obstacle stop independently.
    if (sonar == SONAR_DISTANCE && !command.driving && command.source == SRC_VOICE &&
        command.action == FORWARD && command.started) {
        int room = status.cm - sonar_voice_clearance(robot_config.stop_cm);
        if (room < 0) return;
        int64_t until = now + (int64_t)voice_travel_ms(room, command.speed) * 1000;
        if (until < command.until) {
            command.until = until;
            status.duration_ms = (until - command.started) / 1000;
        }
    }
}

static void sonar_task(void *unused)
{
    (void)unused;
    sonar_handle = xTaskGetCurrentTaskHandle();
    TickType_t next = xTaskGetTickCount();
    int64_t triggered_high_since = 0;
    while (true) {
        ulTaskNotifyTake(pdTRUE, 0);
        bool idle_high = gpio_get_level(PIN_ECHO);
        taskENTER_CRITICAL(&guard);
        echo_rise = echo_width = 0;
        echo_open = !idle_high;
        taskEXIT_CRITICAL(&guard);
        if (!idle_high) {
            gpio_set_level(PIN_TRIG, 1);
            esp_rom_delay_us(12);
            gpio_set_level(PIN_TRIG, 0);
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        }

        taskENTER_CRITICAL(&guard);
        echo_open = false;
        bool high = gpio_get_level(PIN_ECHO);
        int64_t now = esp_timer_get_time();
        // Don't re-trigger while a previous overrange pulse is high. Its start time
        // survives these rounds so a line that never falls still becomes a fault.
        if (!high) triggered_high_since = 0;
        else if (!idle_high) triggered_high_since = echo_width ? 0 : echo_rise;
        int width_us = (int)echo_width;
        sonar_state_t sonar = sonar_classify(width_us, high, triggered_high_since ? now - triggered_high_since : 0);
        record_sonar_locked(width_us, sonar, now);
        taskEXIT_CRITICAL(&guard);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(70));
    }
}

static esp_err_t set_motor_duty(ledc_channel_t channel, uint32_t duty)
{
    // Only the motor task updates these channels, and it never uses LEDC fade.
    esp_err_t error = ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    if (error != ESP_OK) return error;
    return ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

static int motor_channel(int motor)
{
    int physical = robot_config.swap_rear && motor >= 2 ? (motor ^ 1) : motor;
    return physical * 2;
}

void motion_read_wheel_pwm(int pwm[4])
{
    for (int i = 0; i < 4; ++i) {
        int channel = motor_channel(i);
        int a = ledc_get_duty(LEDC_LOW_SPEED_MODE, channel);
        int b = ledc_get_duty(LEDC_LOW_SPEED_MODE, channel + 1);
        pwm[i] = a - b;
    }
}

static esp_err_t pair(int motor, int speed, bool brake)
{
    int first = speed > 0 ? speed : 0;
    int second = speed < 0 ? -speed : 0;
    // 8-bit LEDC on S3: 256 is constant high. Slow decay drives for
    // |speed| ticks and brakes for the remainder of the 256-tick cycle.
    if (brake) {
        first = second = 256;
    } else if (robot_config.quiet_pwm && speed != 0) {
        first = 256 - second;
        second = speed > 0 ? 256 - speed : 256;
    }
    int channel = motor_channel(motor);
    esp_err_t error = set_motor_duty(channel, first);
    if (error != ESP_OK) return error;
    return set_motor_duty(channel + 1, second);
}

static void motor_output_failed(int motor, esp_err_t error)
{
    gpio_set_level(PIN_SLEEP, 0);
    taskENTER_CRITICAL(&guard);
    stop_locked(esp_timer_get_time());
    status.armed = status.moving = false;
    status.output_fault = true;
    status.stop_reason = "pwm";
    status.result = MOTION_ABORTED;
    brake_until = 0;
    taskEXIT_CRITICAL(&guard);

    for (int channel = 0; channel < MOTOR_CHANNEL_COUNT; ++channel) {
        esp_err_t stop_error = ledc_stop(LEDC_LOW_SPEED_MODE, channel, 0);
        if (stop_error != ESP_OK) {
            ESP_LOGE("motion", "Failed to stop PWM channel %d (%s)", channel, esp_err_to_name(stop_error));
        }
    }
    ESP_LOGE("motion", "PWM update failed for motor %d (%s). Chassis locked", motor, esp_err_to_name(error));
}

static void motor_task(void *unused)
{
    (void)unused;
    int previous[4] = {0};
    bool previous_brake[4] = {false}, last_enable = false;
    drive_wheel_t drive_wheels[2] = {0};

    while (true) {
        int output[4] = {0};
        uint32_t finished_ticket = 0;
        taskENTER_CRITICAL(&guard);
        int64_t now = esp_timer_get_time();
        if (command.action != STOP) {
            bool clear = command.driving ? drive_allowed_locked(command.target, now) :
                                           shift_allowed(command.action, command.source, now);
            if (!status.armed || !clear) {
                sonar_state_t sonar = current_sonar(now);
                const char *reason = !status.armed ? "lock" : sonar == SONAR_DISTANCE ? "obstacle" : "echo";
                abort_locked(reason, now);
            } else if (command.driving) {
                // The lease belongs to the most recent input, including while braking.
                if (!drive_input_fresh(now, command.until)) abort_locked("lease", now);
            } else if (now >= brake_until) {
                if (!command.started) {
                    command.started = now;
                    command.until = now + (int64_t)command.duration_ms * 1000;
                }
                if (command.duration_ms && now >= command.until) {
                    if (command.lease_ms) {
                        abort_locked("lease", now);
                    } else {
                        finished_ticket = status.ticket;
                        stop_locked(now);
                    }
                }
            }
        }
        bool brake = now < brake_until;
        drive_output_t left = {0}, right = {0};
        if (command.driving && !brake) {
            if (!command.started) command.started = now;
            left = drive_wheel_output(&drive_wheels[0], command.target.left, now);
            right = drive_wheel_output(&drive_wheels[1], command.target.right, now);
        } else {
            memset(drive_wheels, 0, sizeof(drive_wheels));
            switch (brake ? STOP : command.action) {
                case FORWARD: left.pwm = command.target.left; right.pwm = command.target.right; break;
                case BACK: left.pwm = right.pwm = -command.speed; break;
                case LEFT: left.pwm = -command.speed; right.pwm = command.speed; break;
                case RIGHT: left.pwm = command.speed; right.pwm = -command.speed; break;
                case WIGGLE:
                    left.pwm = ((now - command.started) / 140000) % 2 ? command.speed : -command.speed;
                    right.pwm = -left.pwm;
                    break;
                case STOP: break;
            }
        }
        for (int i = 0; i < 4; ++i) {
            if (command.wheel == -1 || command.wheel == i) {
                output[i] = (i % 2 ? right.pwm : left.pwm) * robot_config.polarity[i];
            }
        }
        status.moving = left.pwm || right.pwm;
        steering_brake = left.brake || right.brake;
        int active_brake_wheel = brake_wheel;
        bool enabled = status.armed || brake;
        uint32_t output_ticket = status.ticket;
        taskEXIT_CRITICAL(&guard);

        if (enabled && !last_enable) gpio_set_level(PIN_SLEEP, 1);
        bool changed = false;
        for (int i = 0; i < 4; ++i) {
            bool brake_this_wheel = (brake && (active_brake_wheel < 0 || active_brake_wheel == i)) ||
                                    (i % 2 ? right.brake : left.brake);
            if (output[i] == previous[i] && brake_this_wheel == previous_brake[i]) continue;
            esp_err_t error = pair(i, output[i], brake_this_wheel);
            if (error != ESP_OK) {
                motor_output_failed(i, error);
                // Keep the notification target valid after a permanent output fault.
                for (;;) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            }
            previous[i] = output[i];
            previous_brake[i] = brake_this_wheel;
            changed = true;
        }
        if (changed && (left.pwm || right.pwm)) {
            taskENTER_CRITICAL(&guard);
            if (status.ticket == output_ticket) memcpy(status.last_wheel_pwm, output, sizeof(output));
            taskEXIT_CRITICAL(&guard);
        }
        if (!enabled && last_enable) gpio_set_level(PIN_SLEEP, 0);
        last_enable = enabled;
        if (finished_ticket) {
            taskENTER_CRITICAL(&guard);
            if (status.ticket == finished_ticket && status.result == MOTION_RUNNING) status.result = MOTION_DONE;
            taskEXIT_CRITICAL(&guard);
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    }
}

void motion_start(void)
{
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << PIN_TRIG) | (1ULL << PIN_SLEEP),
        .mode = GPIO_MODE_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));
    gpio_set_level(PIN_SLEEP, 0);
    const gpio_config_t input = {
        .pin_bit_mask = 1ULL << PIN_ECHO, .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE, .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&input));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_ECHO, echo_isr, NULL));
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = robot_config.quiet_pwm ? 24000 : 1000, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    for (int i = 0; i < MOTOR_CHANNEL_COUNT; ++i) {
        const ledc_channel_config_t channel = {
            .gpio_num = MOTOR_PINS[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = i, .timer_sel = LEDC_TIMER_0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    bool motor = xTaskCreatePinnedToCore(motor_task, "motor", 3072, NULL, 11, &motor_handle, 1) == pdPASS;
    bool sonar = xTaskCreatePinnedToCore(sonar_task, "sonar", 3072, NULL, 10, NULL, 1) == pdPASS;
    taskENTER_CRITICAL(&guard);
    initialized = motor && sonar;
    taskEXIT_CRITICAL(&guard);
    if (!initialized) ESP_LOGE("motion", "Chassis tasks failed to start; outputs locked");
}
