#include "gamepad.h"
#include "gamepad_store.h"
#include "gamepad_input.h"
#include "rover_control.h"

#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <ble/le_device_db.h>
#include <ble/le_device_db_tlv.h>
#include <ble/sm.h>
#include <bt/uni_bt_service.h>
#include <parser/uni_hid_parser_switch2.h>
#include <btstack_port_esp32.h>
#include <btstack_run_loop.h>
#include <btstack_tlv.h>
#include <btstack_util.h>
#include <uni.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "nvs.h"

enum { SWITCH_VID = 0x057e, SWITCH2_PRO_PID = 0x2069, PAIRING_MS = 30000 };
typedef enum { PAD_STARTING, PAD_UNPAIRED, PAD_PAIRING, PAD_WAITING, PAD_CONNECTING,
               PAD_CONNECTED, PAD_REPAIR, PAD_UNAVAILABLE } pad_status_t;
typedef enum { INPUT_NONE, INPUT_CENTER, INPUT_READY, INPUT_DRIVING,
               INPUT_OBSTACLE, INPUT_REFUSED, INPUT_ARM_REFUSED } input_status_t;

static atomic_int status = PAD_STARTING;
static atomic_int input_status;
static atomic_uint last_report_ms;
static atomic_bool pairing_requested;
static btstack_timer_source_t pairing_timer;
static bool pairing, bound;
static bool needs_repair, binding_unreadable;
static bd_addr_t bound_address;
static uni_hid_device_t *link;
static uni_hid_device_t *controller;
static bool held, b_down;
typedef struct {
    gamepad_input_t input;
    int64_t at;
    unsigned connection, generation;
    int stop_epoch;
    bool pairing_cue, repeat;
} input_report_t;
enum { REPORT_CAPACITY = 16 };
static input_report_t reports[REPORT_CAPACITY];
static unsigned report_head, report_count;
static portMUX_TYPE report_lock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t report_worker;
static gamepad_timing_t report_timing;
static int64_t last_input_us;
static atomic_uint input_connection;
static atomic_bool stop_requested;
static bool binding_pending;
static struct { bd_addr_t address; bool saved, paired; } binding_write;

static uint32_t ticket;
static int previous_drive_direction;
static gamepad_gate_t gate;

static const char *const TAG = "gamepad";
static const char *const NAMESPACE = "rover_pad";
static const char *const CONFIG_PARTITION = "rover_cfg";

static esp_err_t read_binding(nvs_handle_t nvs)
{
    bd_addr_t address;
    esp_err_t err = gamepad_store_read_owner(nvs, address);
    nvs_close(nvs);
    if (err != ESP_OK) return err;
    memcpy(bound_address, address, sizeof(address));
    bound = true;
    return ESP_OK;
}

static bool load_binding(void)
{
    bound = false;
    nvs_handle_t nvs;
    esp_err_t err = nvs_open_from_partition(CONFIG_PARTITION, NAMESPACE, NVS_READONLY, &nvs);
    if (err == ESP_OK) err = read_binding(nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        // Fall back only on confirmed absence. A failed read of today's owner
        // cannot authorize a controller left over from an earlier firmware.
        err = nvs_open(NAMESPACE, NVS_READONLY, &nvs);
        if (err == ESP_OK) err = read_binding(nvs);
    }
    if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) return true;
    ESP_LOGE(TAG, "Could not verify controller binding: %s", esp_err_to_name(err));
    return false;
}

static void load_startup_binding(void)
{
    binding_unreadable = false;
    if (load_binding()) return;
    vTaskDelay(pdMS_TO_TICKS(50));
    binding_unreadable = !load_binding();
    if (binding_unreadable) ESP_LOGW(TAG, "Controller binding unreadable; start pairing with the SYNC button to recover");
}

static const btstack_tlv_t tlv = {
    .get_tag = gamepad_store_get, .store_tag = gamepad_store_set, .delete_tag = gamepad_store_delete,
};

static bool address_matches(const bd_addr_t address)
{
    return bound && memcmp(bound_address, address, sizeof(bound_address)) == 0;
}

static bool binding_has_key(const bd_addr_t candidate)
{
    for (int i = 0; i < le_device_db_max_count(); ++i) {
        bd_addr_t address;
        int type, size = 0;
        le_device_db_info(i, &type, address, NULL);
        if (type == BD_ADDR_TYPE_UNKNOWN || memcmp(candidate, address, sizeof(bd_addr_t))) continue;
        le_device_db_encryption_get(i, NULL, NULL, NULL, &size, NULL, NULL, NULL);
        if (size == 16) return true;
    }
    return false;
}

static void update_status(void)
{
    if (uni_bt_is_scanning()) uni_bt_stop_scanning_unsafe();
    if (!binding_pending && !link && !controller && (pairing || (bound && !needs_repair))) {
        // Limit idle reconnect scanning so it leaves airtime for the rover's Wi-Fi.
        gap_set_scan_parameters(0, pairing ? 48 : 160, pairing ? 48 : 40);
        uni_bt_start_scanning_and_autoconnect_unsafe();
    }
    atomic_store(&status, binding_pending ? PAD_CONNECTING : controller ? PAD_CONNECTED : link ? PAD_CONNECTING :
        pairing ? PAD_PAIRING : needs_repair ? PAD_REPAIR : bound ? PAD_WAITING : PAD_UNPAIRED);
}

static void on_security_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    if (packet_type != HCI_EVENT_PACKET || hci_event_packet_get_type(packet) != SM_EVENT_REENCRYPTION_COMPLETE ||
        sm_event_reencryption_complete_get_status(packet) != ERROR_CODE_PIN_OR_KEY_MISSING) return;
    bd_addr_t address;
    sm_event_reencryption_complete_get_address(packet, address);
    if (address_matches(address)) {
        // This happens before Bluepad32's platform connected/disconnected callbacks.
        needs_repair = true;
        update_status();
    }
}

static btstack_packet_callback_registration_t security_events = {.callback = on_security_event};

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
    if (current == PAD_STARTING || current == PAD_UNAVAILABLE || current == PAD_CONNECTED ||
        current == PAD_CONNECTING) return false;
    if (!atomic_exchange(&pairing_requested, true)) btstack_run_loop_execute_on_main_thread(&pair_request);
    return true;
}

const char *gamepad_status(void)
{
    const char *const names[] = {"starting", "unpaired", "pairing", "waiting", "connecting",
                                 "connected", "repair", "unavailable"};
    return names[atomic_load(&status)];
}

const char *gamepad_drive_status(void)
{
    static const char *const names[] = {"no_input", "center", "ready", "driving",
                                        "obstacle", "refused", "arm_refused"};
    int state = atomic_load(&input_status);
    uint32_t last = atomic_load(&last_report_ms);
    uint32_t age = (uint32_t)(esp_timer_get_time() / 1000) - last;
    return state != INPUT_NONE && age >= DRIVE_PAD_LEASE_US / 1000 ? "stale" : names[state];
}

static void platform_init(int argc, const char **argv)
{
    (void)argc;
    (void)argv;
    // Configuration is served over Wi-Fi. Keep the controller radio in the central role.
    if (uni_bt_service_is_enabled()) uni_bt_service_set_enabled(false);
}

static void init_complete(void)
{
    ESP_LOGI("startup_heap", "bluetooth internal=%u external=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    btstack_run_loop_set_timer_handler(&pairing_timer, pairing_timeout);
    uni_bt_allow_incoming_connections(false);
    uni_gamepad_set_mappings_type(UNI_GAMEPAD_MAPPINGS_TYPE_SWITCH);
    // Match the Switch driver's 7.5 ms interval from the first link event.
    gap_set_connection_parameters(48, 48, 6, 6, 0, 400, 0, 0);
    needs_repair = binding_unreadable || (bound && !binding_has_key(bound_address));
    sm_add_event_handler(&security_events);
    update_status();
}

static uni_error_t discovered(bd_addr_t address, const char *name, uint16_t cod, uint8_t rssi)
{
    (void)cod;
    (void)rssi;
    bool accepted = !binding_pending && !controller && (pairing || address_matches(address)) &&
                    name && strcmp(name, "Nintendo Switch 2 Pro Controller") == 0;
    return accepted ? UNI_ERROR_SUCCESS : UNI_ERROR_IGNORE_DEVICE;
}

gamepad_timing_t gamepad_timing(void)
{
    taskENTER_CRITICAL(&report_lock);
    gamepad_timing_t copy = report_timing;
    taskEXIT_CRITICAL(&report_lock);
    return copy;
}

// Keep the first report of each gesture and its most recent continuous update.
// The Bluetooth task never waits for the controller or touches motor state here.
static bool queue_report(input_report_t report)
{
    taskENTER_CRITICAL(&report_lock);
    if (report.at) {
        if (last_input_us && report.at > last_input_us) {
            uint32_t gap_ms = (report.at - last_input_us) / 1000;
            if (gap_ms > report_timing.max_gap_ms) report_timing.max_gap_ms = gap_ms;
        }
        last_input_us = report.at;
    }
    bool notify = report_count == 0;
    unsigned next = (report_head + report_count) % REPORT_CAPACITY;
    if (report_count && report.at) {
        input_report_t *last = &reports[(next + REPORT_CAPACITY - 1) % REPORT_CAPACITY];
        report.repeat = last->at && report.connection == last->connection &&
            report.generation == last->generation && report.stop_epoch == last->stop_epoch &&
            drive_input_fresh(report.at, last->at + DRIVE_PAD_LEASE_US) &&
            gamepad_same_gesture(last->input, report.input);
        if (report.repeat && last->repeat) {
            *last = report;
            ++report_timing.merged;
            taskEXIT_CRITICAL(&report_lock);
            return true;
        }
    }
    bool room = report_count < REPORT_CAPACITY;
    if (room) {
        reports[next] = report;
        ++report_count;
    } else ++report_timing.overflows;
    taskEXIT_CRITICAL(&report_lock);
    if (notify) xTaskNotifyGive(report_worker);
    return room;
}

static bool next_report(input_report_t *report)
{
    for (;;) {
        taskENTER_CRITICAL(&report_lock);
        if (report_count) {
            *report = reports[report_head];
            int64_t now = esp_timer_get_time();
            if (report->at && now > report->at) {
                uint32_t wait_ms = (now - report->at) / 1000;
                if (wait_ms > report_timing.max_wait_ms) report_timing.max_wait_ms = wait_ms;
            }
            report_head = (report_head + 1) % REPORT_CAPACITY;
            --report_count;
            taskEXIT_CRITICAL(&report_lock);
            return true;
        }
        taskEXIT_CRITICAL(&report_lock);
        if (!ulTaskNotifyTake(pdTRUE, portMAX_DELAY)) return false;
    }
}

static void binding_written(void *unused)
{
    (void)unused;
    bool connected = controller && !memcmp(controller->conn.btaddr, binding_write.address, sizeof(bd_addr_t));
    binding_pending = false;
    if (binding_write.saved) {
        memcpy(bound_address, binding_write.address, sizeof(bound_address));
        bound = true;
        binding_unreadable = false;
        needs_repair = false;
        if (connected && binding_write.paired) {
            ESP_LOGI(TAG, "Verified pairing key and controller address in flash");
            input_report_t cue = {.connection = atomic_load(&input_connection), .pairing_cue = true};
            queue_report(cue);
        }
    } else {
        needs_repair = !bound || address_matches(binding_write.address);
        if (connected) {
            uni_hid_device_t *failed = controller;
            controller = NULL;
            uni_hid_device_disconnect(failed);
        }
    }
    update_status();
}

static btstack_context_callback_registration_t binding_done = {.callback = binding_written};

static void storage_finished(bool saved)
{
    binding_write.saved = saved;
    btstack_run_loop_execute_on_main_thread(&binding_done);
}

static void reset_input(void)
{
    unsigned connection = atomic_fetch_add(&input_connection, 1) + 1;
    control_invalidate_gamepad_input();
    held = b_down = false;
    taskENTER_CRITICAL(&report_lock);
    report_count = 0;
    last_input_us = 0;
    taskEXIT_CRITICAL(&report_lock);
    input_report_t reset = {.connection = connection};
    queue_report(reset);
}

static uni_error_t ready(uni_hid_device_t *device)
{
    if (controller || device->conn.protocol != UNI_BT_CONN_PROTOCOL_BLE ||
        uni_hid_device_get_vendor_id(device) != SWITCH_VID ||
        uni_hid_device_get_product_id(device) != SWITCH2_PRO_PID) return UNI_ERROR_IGNORE_DEVICE;

    if (binding_pending) return UNI_ERROR_IGNORE_DEVICE;
    bool known = address_matches(device->conn.btaddr);
    bool fresh_pairing = uni_hid_parser_switch2_needs_pair(device);
    if (binding_unreadable && (!pairing || !fresh_pairing)) return UNI_ERROR_IGNORE_DEVICE;
    if (!binding_has_key(device->conn.btaddr) || (known && needs_repair && !fresh_pairing)) {
        if (known) needs_repair = true;
        return UNI_ERROR_IGNORE_DEVICE;
    }
    if (!known && !pairing) return UNI_ERROR_IGNORE_DEVICE;
    binding_write.paired = !known || fresh_pairing;
    memcpy(binding_write.address, device->conn.btaddr, sizeof(binding_write.address));
    binding_pending = gamepad_store_confirm(binding_write.address, binding_unreadable, storage_finished);
    if (!binding_pending) {
        needs_repair = !bound || known;
        return UNI_ERROR_IGNORE_DEVICE;
    }
    if (pairing) btstack_run_loop_remove_timer(&pairing_timer);
    pairing = false;
    needs_repair = false;
    reset_input();
    atomic_store(&input_status, INPUT_NONE);
    controller = device;
    update_status();
    return UNI_ERROR_SUCCESS;
}

static void release(const char *reason)
{
    if (!ticket) return;
    control_gamepad_release(ticket);
    ticket = 0;
    ESP_LOGI(TAG, "Drive released: %s", reason);
}

static void disconnected(uni_hid_device_t *device)
{
    if (device != link && device != controller) return;
    link = NULL;
    if (device == controller) {
        controller = NULL;
        reset_input();
    }
    needs_repair = needs_repair || (bound && !binding_has_key(bound_address));
    update_status();
}

static void on_controller_data(uni_hid_device_t *device, uni_controller_t *data)
{
    if (binding_pending || device != controller || data->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
    int stop_epoch = control_stop_epoch();
    int64_t now = esp_timer_get_time();
    atomic_store(&last_report_ms, (uint32_t)(now / 1000));
    const uni_gamepad_t *pad = &data->gamepad;
    gamepad_input_t input = {
        .x = pad->axis_x, .y = pad->axis_y,
        .up = pad->dpad & DPAD_UP, .down = pad->dpad & DPAD_DOWN,
        .left = pad->dpad & DPAD_LEFT, .right = pad->dpad & DPAD_RIGHT,
        .enable = pad->buttons & BUTTON_TRIGGER_R,
        .emergency = pad->buttons & BUTTON_B,
        .arm = pad->misc_buttons & MISC_BUTTON_START,
    };
    bool driving = gamepad_drive_held(input);
    bool stop_edge = input.emergency && !b_down;
    if (stop_edge || (held && !driving)) control_invalidate_gamepad_input();
    if (stop_edge) atomic_store(&stop_requested, true);
    held = driving;
    b_down = input.emergency;
    input_report_t report = {.input = input, .at = now, .connection = atomic_load(&input_connection),
                             .generation = control_gamepad_generation(), .stop_epoch = stop_epoch};
    if (!queue_report(report)) {
        // Never replay a backlog after the worker stalls. A fresh neutral
        // and enable gesture is required after a discontinuity.
        reset_input();
        held = driving;
        b_down = input.emergency;
    }
}

static void handle_input(input_report_t report)
{
    int64_t now = report.at;
    gamepad_input_t input = report.input;
    bool input_gap = gate.received_at && !drive_input_fresh(now, gate.received_at + DRIVE_PAD_LEASE_US);
    drive_target_t target;
    switch (gamepad_input_update(&gate, input, now, DRIVE_PAD_MAX_PWM, &target)) {
        case PAD_DRIVE: {
            if (report.generation != control_gamepad_generation()) break;
            uint32_t accepted = control_gamepad_drive_report(ticket, target, now, report.generation);
            if (accepted) {
                atomic_store(&input_status, INPUT_DRIVING);
                int left_sign = (target.left > 0) - (target.left < 0);
                int right_sign = (target.right > 0) - (target.right < 0);
                int direction = 3 * left_sign + right_sign;
                if (!ticket || direction != previous_drive_direction) {
                    ESP_LOGI(TAG, "Drive input: stick=(%d,%d) target=(%d,%d)",
                             input.x, input.y, target.left, target.right);
                }
                previous_drive_direction = direction;
                ticket = accepted;
            } else {
                motion_status_t chassis = motion_status();
                ESP_LOGW(TAG, "Drive rejected: armed=%d sonar=%s reason=%s",
                         chassis.armed, sonar_state_name(chassis.sonar),
                         chassis.stop_reason ? chassis.stop_reason : "unavailable");
                release("drive rejected");
                if (chassis.armed && chassis.drive_blocked && (target.left > 0 || target.right > 0)) {
                    gate.blocked_forward = true;
                    atomic_store(&input_status, INPUT_OBSTACLE);
                } else {
                    gate.ready = false;
                    atomic_store(&input_status, INPUT_REFUSED);
                }
            }
            break;
        }
        case PAD_EMERGENCY:
            atomic_store(&input_status, INPUT_CENTER);
            ESP_LOGI(TAG, "B pressed: stopped without locking");
            break;
        case PAD_ARM:
            release("arm requested");
            if (control_gamepad_arm_report(now, report.generation)) {
                atomic_store(&input_status, INPUT_READY);
                ESP_LOGI(TAG, "Plus pressed: motor enabled");
            } else {
                atomic_store(&input_status, INPUT_ARM_REFUSED);
                ESP_LOGW(TAG, "Plus pressed: motor enable refused");
            }
            break;
        case PAD_STOP:
            release(input_gap ? "input timed out" : input.enable ? "stick returned to center" : "ZR released");
            if (gate.blocked_forward) atomic_store(&input_status, INPUT_OBSTACLE);
            else if (gate.ready) {
                if (!input.arm || atomic_load(&input_status) != INPUT_ARM_REFUSED)
                    atomic_store(&input_status, INPUT_READY);
            } else if (atomic_load(&input_status) != INPUT_REFUSED) atomic_store(&input_status, INPUT_CENTER);
            break;
    }
}

static void input_worker(void *unused)
{
    (void)unused;
    unsigned connection = 0;
    int stop_epoch = 0;
    input_report_t report;
    while (next_report(&report)) {
        if (atomic_exchange(&stop_requested, false)) {
            control_stop(SRC_GAMEPAD, false);
            ticket = 0;
            gate.ready = false;
            atomic_store(&input_status, INPUT_CENTER);
        }
        unsigned current = atomic_load(&input_connection);
        int current_epoch = control_stop_epoch();
        if (connection != current || stop_epoch != current_epoch) {
            release("input stream reset");
            gate = (gamepad_gate_t){0};
            connection = current;
            stop_epoch = current_epoch;
            atomic_store(&input_status, INPUT_NONE);
        }
        if (report.connection != connection) continue;
        if (report.pairing_cue) { audio_gamepad_paired(); continue; }
        if (report.stop_epoch != stop_epoch || !report.at) continue;
        if (!drive_input_fresh(esp_timer_get_time(), report.at + DRIVE_PAD_LEASE_US)) {
            release("input expired");
            gate.ready = false;
            continue;
        }
        handle_input(report);
    }
    vTaskDelete(NULL);
}

static void connected(uni_hid_device_t *device)
{
    if (link) return;
    // The library can resume scanning before the GATT handshake finishes.
    link = device;
    update_status();
}

static void on_oob_event(uni_platform_oob_event_t event, void *data) { (void)event; (void)data; }

void gamepad_run(bool system_storage_available)
{
    if (!system_storage_available) {
        atomic_store(&status, PAD_UNAVAILABLE);
        return;
    }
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
    load_startup_binding();
    if (xTaskCreateWithCaps(input_worker, "pad_input", 3584, NULL, 6, &report_worker,
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        atomic_store(&status, PAD_UNAVAILABLE);
        ESP_LOGE(TAG, "Gamepad input worker unavailable");
        return;
    }
    uni_platform_set_custom(&platform);
    vTaskPrioritySet(NULL, 5);
    if (btstack_init() == 0 && gamepad_store_start()) {
        btstack_tlv_set_instance(&tlv, NULL);
        le_device_db_tlv_configure(&tlv, NULL);
        if (uni_init(0, NULL) == 0) btstack_run_loop_execute();
    }
    atomic_store(&status, PAD_UNAVAILABLE);
    ESP_LOGE(TAG, "Bluetooth run loop stopped");
}
