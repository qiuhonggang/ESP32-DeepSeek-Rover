// Free-roam checks with the same control fixture and 40 ms ticks as control.c.
#include "room_fixture.inc"

static int half_angle;
static bool contact;

// Sensitivity check only. The nearest of five rays is not a calibrated beam.
static int beam_sonar(const sim_room_t *room)
{
    if (!half_angle) return sim_sonar(room);
    const double rad = 3.141592653589793 / 180;
    double sx = room->x + FRONT_SONAR * cos(room->heading);
    double sy = room->y + FRONT_SONAR * sin(room->heading);
    int nearest = 251;
    for (int n = -2; n <= 2; ++n) {
        double angle = room->heading + half_angle * n * rad / 2;
        double dx = cos(angle), dy = sin(angle);
        for (int cm = 1; cm < nearest; ++cm) {
            if (sim_hits_wall(room, sx + dx * cm, sy + dy * cm, SONAR_HEIGHT)) {
                nearest = cm;
                break;
            }
        }
    }
    return nearest == 251 ? -1 : nearest;
}

#include "room_tick.inc"

int main(int argc, char **argv)
{
    if (argc != 8) return 2;
    half_angle = atoi(argv[1]);
    const double rad = 3.141592653589793 / 180;
    sim_room_t room = {
        .x = atoi(argv[4]), .y = atoi(argv[5]), .heading = atoi(argv[6]) * 3.141592653589793 / 180,
        .width = 240, .height = 240, .has_wall = !strcmp(argv[2], "block"),
        .wall = {100, 80, 140, 160}, .wall_height = 35,
    };
    assert(!sim_body_hits_wall(&room));
    if (atoi(argv[7])) {
        robot_config.speed = MOTOR_MAX_PWM;
        robot_config.nav_speed = 103;
        robot_config.turn_left_ms = robot_config.turn_right_ms = 520;
    }
    control_start();
    nav_start();
    local_commands = wifi = trusted_config = true;
    tick();
    assert(chassis.armed);
    int cm = beam_sonar(&room);
    sonar_step(cm < 0 ? SONAR_OPEN : SONAR_DISTANCE, cm, 0);
    if (atoi(argv[3])) assert(nav_set_origin(true, NORTH));
    assert(nav_roam_for_turn(130, 42));

    double last_x = room.x, last_y = room.y;
    int last_move = 0, max_still = 0;
    for (int i = 0; i < 1800; ++i) {
        sim_room_tick(&room);
        if (contact || !nav_continuous_active()) break;
        if (hypot(room.x - last_x, room.y - last_y) > 5) {
            last_x = room.x;
            last_y = room.y;
            last_move = i;
        }
        if (i - last_move > max_still) max_still = i - last_move;
    }
    const char *outcome = contact ? "contact" : !nav_continuous_active() ? "stopped" :
                          max_still >= 375 ? "stationary" : "ok";
    printf("%s,%d,%d,%d,%d,%d,%.1f,%.1f,%.1f,%d\n", outcome, room.ticks, room.turns, room.moves,
           chassis.last_action, chassis.cm, room.x, room.y, room.heading / rad, max_still);
    return 0;
}
