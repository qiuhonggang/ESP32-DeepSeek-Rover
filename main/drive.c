#include "drive.h"
#include <stdlib.h>

drive_target_t drive_steer(int speed, int steering)
{
    // Positive bearings are on the vehicle's left. Keep both sides driving forward.
    int inner = speed * (100 - abs(steering)) / 100;
    if (inner < 65) inner = speed < 65 ? speed : 65;
    return (drive_target_t){steering > 0 ? inner : speed, steering < 0 ? inner : speed};
}

drive_target_t drive_limit(drive_target_t target, int max_pwm, int reverse_max_pwm)
{
    // Opposing wheels steer in place or on an arc. A small stick offset
    // must not switch a pivot between full power and the reverse limit.
    if (target.left <= 0 && target.right <= 0 && max_pwm > reverse_max_pwm) {
        max_pwm = reverse_max_pwm;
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
    return !sonar_can_guard(sonar) || sonar_obstacle(sonar, cm, threshold);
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
