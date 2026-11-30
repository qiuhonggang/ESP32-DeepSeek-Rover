#include "drive.h"
#include <stdlib.h>

drive_target_t drive_limit(drive_target_t target, int max_pwm)
{
    if (target.left + target.right < 0 && max_pwm > DRIVE_REVERSE_MAX) {
        max_pwm = DRIVE_REVERSE_MAX;
    }
    int left = abs(target.left), right = abs(target.right);
    int peak = left > right ? left : right;
    if (peak > max_pwm) {
        target.left = target.left * max_pwm / peak;
        target.right = target.right * max_pwm / peak;
    }
    return target;
}

bool drive_front_blocked(sonar_state_t sonar, int cm, int threshold)
{
    return sonar != SONAR_OPEN && (sonar != SONAR_DISTANCE || cm <= threshold);
}

drive_output_t drive_wheel_output(drive_wheel_t *wheel, int target, int64_t now)
{
    int direction = (target > 0) - (target < 0);
    if (direction != wheel->direction && wheel->pwm) {
        wheel->pwm = 0;
        wheel->neutral_at = now;
    }
    bool brake = direction && wheel->direction && direction != wheel->direction &&
                 now - wheel->neutral_at < DRIVE_BRAKE_US;
    if (brake) return (drive_output_t){.brake = true};
    if (direction) wheel->direction = direction;
    wheel->pwm = target;
    return (drive_output_t){.pwm = target};
}
