#pragma once
#include <stdbool.h>

void gamepad_run(void);
bool gamepad_open_pairing(void);
const char *gamepad_status(void);
