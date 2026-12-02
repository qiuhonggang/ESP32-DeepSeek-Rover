#include "gamepad.h"
#include "gamepad_input.h"
#include "rover_control.h"

#include <stdatomic.h>
#include <string.h>
#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <uni.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

enum { SWITCH_VID = 0x057e, SWITCH2_PRO_PID = 0x2069, PAIRING_MS = 30000 };
typedef enum { PAD_STARTING, PAD_UNPAIRED, PAD_PAIRING, PAD_WAITING, PAD_CONNECTED, PAD_UNAVAILABLE } pad_status_t;

static atomic_int status = PAD_STARTING;
static atomic_bool pairing_requested;
static btstack_timer_source_t pairing_timer;
static bool pairing, bound;
static bd_addr_t bound_address;
static uni_hid_device_t *controller;
static uint32_t ticket;
static gamepad_gate_t gate;

static const char *const TAG = "gamepad";
static const char *const NAMESPACE = "rover_pad";

static void load_binding(void)
{
    nvs_handle_t nvs;
    if (nvs_open(NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        size_t bytes = sizeof(bound_address);
        bound = nvs_get_blob(nvs, "address", bound_address, &bytes) == ESP_OK && bytes == sizeof(bound_address);
        nvs_close(nvs);
    }
}

static bool save_binding(const bd_addr_t address)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, "address", address, sizeof(bound_address));
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not store controller binding: %s", esp_err_to_name(err));
        return false;
    }
    memcpy(bound_address, address, sizeof(bound_address));
    bound = true;
    return true;
}

static bool address_matches(const bd_addr_t address)
{
    return bound && memcmp(bound_address, address, sizeof(bound_address)) == 0;
}

static void update_status(void)
{
    if (uni_bt_is_scanning()) uni_bt_stop_scanning_unsafe();
    if (!controller && (pairing || bound)) {
        // Limit idle reconnect scanning so it leaves airtime for the rover's Wi-Fi.
        gap_set_scan_parameters(0, pairing ? 48 : 160, pairing ? 48 : 40);
        uni_bt_start_scanning_and_autoconnect_unsafe();
    }
    atomic_store(&status, controller ? PAD_CONNECTED : pairing ? PAD_PAIRING : bound ? PAD_WAITING : PAD_UNPAIRED);
}

static void pairing_timeout(btstack_timer_source_t *timer)
{
    (void)timer;
    pairing = false;
    update_status();
}

static void start_pairing(void *context)
{
    (void)context;
    if (!controller && !control_restarting()) {
        if (pairing) btstack_run_loop_remove_timer(&pairing_timer);
        pairing = true;
        btstack_run_loop_set_timer(&pairing_timer, PAIRING_MS);
        btstack_run_loop_add_timer(&pairing_timer);
        update_status();
    }
    atomic_store(&pairing_requested, false);
}

static btstack_context_callback_registration_t pair_request = {.callback = start_pairing};

bool gamepad_open_pairing(void)
{
    int current = atomic_load(&status);
    if (current == PAD_STARTING || current == PAD_UNAVAILABLE || current == PAD_CONNECTED) return false;
    if (!atomic_exchange(&pairing_requested, true)) btstack_run_loop_execute_on_main_thread(&pair_request);
    return true;
}

const char *gamepad_status(void)
{
    const char *const names[] = {"starting", "unpaired", "pairing", "waiting", "connected", "unavailable"};
    return names[atomic_load(&status)];
}

static void platform_init(int argc, const char **argv)
{
    (void)argc;
    (void)argv;
}

static void init_complete(void)
{
    btstack_run_loop_set_timer_handler(&pairing_timer, pairing_timeout);
    uni_bt_allow_incoming_connections(false);
    uni_gamepad_set_mappings_type(UNI_GAMEPAD_MAPPINGS_TYPE_SWITCH);
    update_status();
}

static uni_error_t discovered(bd_addr_t address, const char *name, uint16_t cod, uint8_t rssi)
{
    (void)cod;
    (void)rssi;
    bool accepted = !controller && (pairing || address_matches(address)) &&
                    name && strcmp(name, "Nintendo Switch 2 Pro Controller") == 0;
    return accepted ? UNI_ERROR_SUCCESS : UNI_ERROR_IGNORE_DEVICE;
}

static uni_error_t ready(uni_hid_device_t *device)
{
    if (controller || device->conn.protocol != UNI_BT_CONN_PROTOCOL_BLE ||
        uni_hid_device_get_vendor_id(device) != SWITCH_VID ||
        uni_hid_device_get_product_id(device) != SWITCH2_PRO_PID) return UNI_ERROR_IGNORE_DEVICE;

    if (!address_matches(device->conn.btaddr) && (!pairing || !save_binding(device->conn.btaddr))) {
        return UNI_ERROR_IGNORE_DEVICE;
    }
    if (pairing) btstack_run_loop_remove_timer(&pairing_timer);
    pairing = false;
    gate = (gamepad_gate_t){0};
    controller = device;
    update_status();
    return UNI_ERROR_SUCCESS;
}

static void release(void)
{
    if (!ticket) return;
    control_gamepad_release(ticket);
    ticket = 0;
}

static void disconnected(uni_hid_device_t *device)
{
    if (device != controller) return;
    release();
    controller = NULL;
    gate = (gamepad_gate_t){0};
    update_status();
}

static void on_controller_data(uni_hid_device_t *device, uni_controller_t *data)
{
    if (device != controller || data->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
    int64_t now = esp_timer_get_time();
    const uni_gamepad_t *pad = &data->gamepad;
    gamepad_input_t input = {
        .x = pad->axis_x, .y = pad->axis_y,
        .enable = pad->buttons & BUTTON_TRIGGER_R,
        .emergency = pad->buttons & BUTTON_B,
        .arm = pad->misc_buttons & MISC_BUTTON_START,
    };
    drive_target_t target;
    switch (gamepad_input_update(&gate, input, now, robot_config.speed, &target)) {
        case PAD_DRIVE: {
            uint32_t accepted = control_gamepad_drive(ticket, target, now);
            if (accepted) ticket = accepted;
            else {
                release();
                gate.ready = false;
            }
            break;
        }
        case PAD_EMERGENCY:
            control_stop(SRC_GAMEPAD, true);
            ticket = 0;
            break;
        case PAD_ARM:
            release();
            control_arm(SRC_GAMEPAD, now);
            break;
        case PAD_STOP:
            release();
            break;
    }
}

static void connected(uni_hid_device_t *device) { (void)device; }
static void on_oob_event(uni_platform_oob_event_t event, void *data) { (void)event; (void)data; }

void gamepad_run(void)
{
    static struct uni_platform platform = {
        .name = "DeepSeek Rover",
        .init = platform_init,
        .on_init_complete = init_complete,
        .on_device_discovered = discovered,
        .on_device_connected = connected,
        .on_device_ready = ready,
        .on_device_disconnected = disconnected,
        .on_controller_data = on_controller_data,
        .on_oob_event = on_oob_event,
    };
    load_binding();
    uni_platform_set_custom(&platform);
    vTaskPrioritySet(NULL, 5);
    if (btstack_init() == 0 && uni_init(0, NULL) == 0) btstack_run_loop_execute();
    atomic_store(&status, PAD_UNAVAILABLE);
    ESP_LOGE(TAG, "Bluetooth run loop stopped");
}
