#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "nvs.h"

// Start before the Bluetooth loop. Subsequent get/set/delete/confirm calls belong
// to that loop. The confirmation callback runs on the NVS worker.
bool gamepad_store_start(void);
esp_err_t gamepad_store_read_owner(nvs_handle_t owner, uint8_t address[6]);
int gamepad_store_get(void *unused, uint32_t tag, uint8_t *buffer, uint32_t capacity);
int gamepad_store_set(void *unused, uint32_t tag, const uint8_t *value, uint32_t bytes);
void gamepad_store_delete(void *unused, uint32_t tag);
bool gamepad_store_confirm(const uint8_t address[6], bool repair_owner, void (*done)(bool saved));
