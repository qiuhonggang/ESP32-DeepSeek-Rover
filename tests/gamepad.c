// Run the actual Bluetooth callbacks, input worker and TLV worker in explicit
// scheduling steps. A flash call from a simulated Bluetooth callback fails.
#include "gamepad_sdk.h"
#include "../main/gamepad.c"

struct pad_test_queue {
    size_t count, width, capacity;
    uint8_t items[];
};
static void (*storage_worker)(void *);
static btstack_context_callback_registration_t *bt_next;
static bool bluetooth, corrupt_next_read, fail_write, fail_delete;
static unsigned flashes, pair_tones, disconnects, control_generation, drives, legacy_lookups;
static bool fail_owner_read, wrong_owner_type, corrupt_owner_after_write, corrupt_owner_read;
static unsigned fail_owner_reads;
static const bd_addr_t address = {1, 2, 3, 4, 5, 6};
static const bd_addr_t replacement = {2, 3, 4, 5, 6, 7};
enum { KEY_TAG = 0x4c45 };
static struct {
    size_t n;
    uint8_t data[32];
} saved[2];

void pad_test_log(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}
QueueHandle_t xQueueCreate(unsigned n, size_t width)
{
    QueueHandle_t q = calloc(1, sizeof(*q) + width * n);
    assert(q);
    q->capacity = n;
    q->width = width;
    return q;
}
int xQueueSend(QueueHandle_t q, const void *item, unsigned ticks)
{
    assert(ticks == 0);
    if (q->count == q->capacity)
        return 0;
    memcpy(q->items + q->count++ * q->width, item, q->width);
    return pdTRUE;
}
int xQueueReceive(QueueHandle_t q, void *item, unsigned ticks)
{
    (void)ticks;
    if (!q->count)
        return 0;
    memcpy(item, q->items, q->width);
    memmove(q->items, q->items + q->width, --q->count * q->width);
    return pdTRUE;
}
void xQueueReset(QueueHandle_t q)
{
    q->count = 0;
}
void vQueueDelete(QueueHandle_t q)
{
    free(q);
}
int xTaskCreate(void (*fn)(void *), const char *name, unsigned sz, void *arg, unsigned p, void *h)
{
    (void)sz;
    (void)arg;
    (void)p;
    (void)h;
    assert(!strcmp(name, "pad_store"));
    storage_worker = fn;
    return pdPASS;
}
int xTaskCreateWithCaps(void (*fn)(void *), const char *name, unsigned s, void *a, unsigned p, void *h,
                        unsigned caps)
{
    (void)fn;
    (void)name;
    (void)s;
    (void)a;
    (void)p;
    (void)h;
    (void)caps;
    return pdPASS;
}
void vTaskDelete(void *task)
{
    (void)task;
}
void vTaskDelay(unsigned ticks) { assert(ticks == 50 && !bluetooth); }
static void check_flash(void)
{
    assert(!bluetooth);
    ++flashes;
}
esp_err_t nvs_open_from_partition(const char *p, const char *ns, int m, nvs_handle_t *h)
{
    check_flash();
    (void)p;
    (void)m;
    *h = !strcmp(ns, "BTstack") ? 1 : 2;
    return ESP_OK;
}
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h)
{
    ++legacy_lookups;
    (void)ns;
    (void)mode;
    (void)h;
    check_flash();
    return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *value)
{
    (void)h;
    (void)key;
    check_flash();
    *value = 1;
    return ESP_OK;
}
esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t v)
{
    (void)h;
    (void)key;
    (void)v;
    check_flash();
    return ESP_OK;
}
esp_err_t nvs_entry_find_in_handle(nvs_handle_t h, int t, nvs_iterator_t *it)
{
    (void)h;
    (void)t;
    (void)it;
    check_flash();
    return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_entry_info(nvs_iterator_t it, nvs_entry_info_t *info)
{
    (void)it;
    (void)info;
    assert(false);
    return ESP_FAIL;
}
esp_err_t nvs_entry_next(nvs_iterator_t *it)
{
    (void)it;
    assert(false);
    return ESP_FAIL;
}
void nvs_release_iterator(nvs_iterator_t it)
{
    (void)it;
}
void nvs_close(nvs_handle_t h)
{
    (void)h;
    check_flash();
}
esp_err_t nvs_commit(nvs_handle_t h)
{
    (void)h;
    check_flash();
    return ESP_OK;
}
static int slot(nvs_handle_t h, const char *k)
{
    if (h == 1) {
        assert(!strcmp(k, "00004C45"));
        return 0;
    }
    assert(h == 2 && !strcmp(k, "address"));
    return 1;
}
esp_err_t nvs_get_blob(nvs_handle_t h, const char *k, void *data, size_t *n)
{
    check_flash();
    int i = slot(h, k);
    if (i == 1 && fail_owner_reads) { --fail_owner_reads; return ESP_FAIL; }
    if (i == 1 && fail_owner_read) return ESP_FAIL;
    if (i == 1 && wrong_owner_type) return ESP_ERR_NVS_NOT_FOUND;
    if (!saved[i].n)
        return ESP_ERR_NVS_NOT_FOUND;
    if (data) {
        if (*n < saved[i].n) return ESP_ERR_NVS_INVALID_LENGTH;
        memcpy(data, saved[i].data, saved[i].n);
        if (i == 1 && corrupt_owner_read) {
            ((uint8_t *)data)[0] ^= 1;
            corrupt_owner_read = false;
        }
        if (corrupt_next_read && i == 0) {
            ((uint8_t *)data)[0] ^= 1;
            corrupt_next_read = false;
        }
    }
    *n = saved[i].n;
    return ESP_OK;
}
esp_err_t nvs_find_key(nvs_handle_t h, const char *k, nvs_type_t *type)
{
    check_flash();
    assert(slot(h, k) == 1);
    if (!saved[1].n) return ESP_ERR_NVS_NOT_FOUND;
    *type = wrong_owner_type ? NVS_TYPE_U8 : NVS_TYPE_BLOB;
    return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t h, const char *k, const void *data, size_t n)
{
    check_flash();
    int i = slot(h, k);
    if (fail_write && i == 0) {
        fail_write = false;
        return ESP_FAIL;
    }
    assert(n <= 32);
    saved[i].n = n;
    memcpy(saved[i].data, data, n);
    if (i == 1) wrong_owner_type = false;
    if (i == 1 && corrupt_owner_after_write) {
        corrupt_owner_read = true;
        corrupt_owner_after_write = false;
    }
    return ESP_OK;
}
esp_err_t nvs_erase_key(nvs_handle_t h, const char *k)
{
    check_flash();
    if (fail_delete) {
        fail_delete = false;
        return ESP_FAIL;
    }
    saved[slot(h, k)].n = 0;
    return ESP_OK;
}
void le_device_db_info(int i, int *type, bd_addr_t a, void *irk)
{
    assert(bluetooth && (i == 0 || i == 1) && !irk);
    *type = 0;
    memcpy(a, i ? replacement : address, 6);
}
void le_device_db_encryption_get(int i, void *d, void *r, void *k, int *size, void *a, void *b, void *c)
{
    assert(bluetooth && (i == 0 || i == 1) && !d && !r && !k && !a && !b && !c);
    *size = gamepad_store_get(NULL, KEY_TAG, NULL, 0);
}
void uni_hid_device_disconnect(uni_hid_device_t *device)
{
    assert(bluetooth);
    ++disconnects;
    disconnected(device);
}
void btstack_run_loop_execute_on_main_thread(btstack_context_callback_registration_t *cb)
{
    assert(!bluetooth && !bt_next);
    bt_next = cb;
}
void audio_gamepad_paired(void)
{
    assert(!bluetooth);
    ++pair_tones;
}
int control_stop_epoch(void)
{
    return 15;
}
unsigned control_gamepad_generation(void)
{
    return control_generation;
}
void control_invalidate_gamepad_input(void)
{
    ++control_generation;
}
bool control_restarting(void)
{
    return false;
}
void control_gamepad_release(uint32_t t)
{
    (void)t;
    assert(!bluetooth);
}
void control_stop(motion_source_t s, bool d)
{
    (void)s;
    (void)d;
    assert(!bluetooth);
}
bool control_gamepad_arm_report(int64_t at, unsigned gen)
{
    (void)at;
    (void)gen;
    assert(!bluetooth);
    return true;
}
uint32_t control_gamepad_drive_report(uint32_t t, drive_target_t a, int64_t at, unsigned gen)
{
    (void)t;
    (void)a;
    (void)at;
    (void)gen;
    assert(!bluetooth);
    ++drives;
    return 1;
}
static int64_t simulated_us = 10000;
int64_t esp_timer_get_time(void)
{
    return simulated_us;
}
motion_status_t motion_status(void)
{
    return (motion_status_t){0};
}

// Drive the actual input worker on a simulated clock. While it waits for
// notifications, deliver individual packets or a burst accumulated over 180 ms.
static bool simulate_drive;
static unsigned generated;
unsigned pad_test_wait(void)
{
    if (!simulate_drive || generated == 80000) return 0;
    unsigned burst = generated && generated % 256 == 0 ? 24 : 1;
    if (burst > 80000 - generated) burst = 80000 - generated;
    for (unsigned i = 0; i < burst; ++i) {
        simulated_us += 7500;
        if (generated >= 2) {
            assert(ticket && input_status == INPUT_DRIVING);
            assert(drive_input_fresh(simulated_us, gate.received_at + DRIVE_PAD_LEASE_US));
        }
        uni_controller_t report = {.klass = UNI_CONTROLLER_CLASS_GAMEPAD};
        if (generated) {
            report.gamepad.buttons = BUTTON_TRIGGER_R;
            report.gamepad.axis_y = -300 - (int)(generated % 200);
        }
        bluetooth = true;
        on_controller_data(controller, &report);
        bluetooth = false;
        ++generated;
    }
    return pdTRUE;
}

static void confirm(uni_hid_device_t *d, bool break_link, bool expect_success, unsigned expected_tones)
{
    bluetooth = true;
    connected(d);
    assert(ready(d) == UNI_ERROR_SUCCESS);
    assert(binding_pending && !strcmp(gamepad_status(), "connecting"));
    size_t queued = report_count;
    uni_controller_t input = {.klass = UNI_CONTROLLER_CLASS_GAMEPAD};
    on_controller_data(d, &input);
    assert(report_count == queued);
    if (break_link)
        disconnected(d);
    bluetooth = false;
    storage_worker(NULL);
    assert(bt_next);
    bluetooth = true;
    btstack_context_callback_registration_t *cb = bt_next;
    bt_next = NULL;
    cb->callback(NULL);
    assert(!binding_pending && ((controller == d) == (expect_success && !break_link)));
    unsigned previous_drives = drives;
    if (controller) {
        on_controller_data(d, &input);
        input.gamepad.buttons = BUTTON_TRIGGER_R;
        input.gamepad.dpad = DPAD_UP;
        for (unsigned i = 0; i < 24; ++i) {
            simulated_us += 7500;
            on_controller_data(d, &input);
        }
        assert(report_timing.overflows == 0);
    }
    bluetooth = false;
    input_worker(NULL);
    assert(drives == previous_drives + (controller ? 2 : 0));
    assert(pair_tones == expected_tones);
    bluetooth = true;
    if (controller)
        disconnected(d);
    bluetooth = false;
}

int main(void)
{
    // 24 reports at the controller's 7.5 ms interval exceed the former FIFO.
    // Preserve both edges of the gesture plus its newest analog position.
    for (int i = 0; i < 24; ++i) {
        gamepad_input_t stick = {.enable = true, .y = -300 - i};
        assert(queue_report((input_report_t){.at = 1000 + 7500 * i, .input = stick}));
    }
    input_report_t r;
    assert(report_count == 2 && next_report(&r) && r.at == 1000);
    assert(next_report(&r) && r.at == 173500 && r.input.y == -323);
    assert(!next_report(&r));
    gamepad_input_t transitions[] = {
        {.enable=true,.y=-400}, {.enable=true,.x=400}, {.enable=true},
        {.arm=true}, {.emergency=true}, {0}, {.enable=true,.y=400},
    };
    for (unsigned i=0; i<sizeof(transitions)/sizeof(transitions[0]); ++i)
        assert(queue_report((input_report_t){.at=2000+i, .input=transitions[i]}));
    for (unsigned i=0; i<sizeof(transitions)/sizeof(transitions[0]); ++i)
        assert(next_report(&r) && r.at==2000+i);
    puts("PASS queued stick burst, latest analog position and ordered control edges");
    assert(gamepad_store_start() && storage_worker);
    uni_hid_device_t d = {.conn = {.protocol = UNI_BT_CONN_PROTOCOL_BLE}, .sync = true};
    memcpy(d.conn.btaddr, address, 6);
    uint8_t key[16] = {7}, copy[16];
    unsigned before = flashes;
    bluetooth = true;
    assert(!gamepad_store_set(NULL, KEY_TAG, key, 16));
    assert(gamepad_store_get(NULL, KEY_TAG, copy, 16) == 16 && !memcmp(copy, key, 16));
    assert(flashes == before && !saved[0].n);
    pairing = true;
    confirm(&d, false, true, 1);
    assert(!memcmp(saved[0].data, key, 16) && !memcmp(saved[1].data, address, 6) && !disconnects);
    d.sync = false;
    confirm(&d, false, true, 1);
    d.sync = true;
    key[1] = 9;
    bluetooth = true;
    gamepad_store_delete(NULL, KEY_TAG);
    assert(!gamepad_store_get(NULL, KEY_TAG, NULL, 0));
    assert(!gamepad_store_set(NULL, KEY_TAG, key, 16));
    confirm(&d, false, true, 2);
    assert(!memcmp(saved[0].data, key, 16));
    // Dropping BLE before flash acknowledgement never announces a connection.
    confirm(&d, true, true, 2);
    bluetooth = true;
    key[1] = 10;
    assert(!gamepad_store_set(NULL, KEY_TAG, key, 16));
    fail_write = true;
    confirm(&d, false, false, 2);
    assert(disconnects == 1 && needs_repair);
    confirm(&d, false, true, 3);
    bluetooth = true;
    gamepad_store_delete(NULL, KEY_TAG);
    assert(!gamepad_store_set(NULL, KEY_TAG, key, 16));
    fail_delete = true;
    confirm(&d, false, false, 3);
    assert(disconnects == 2);
    bluetooth = true;
    gamepad_store_delete(NULL, KEY_TAG);
    assert(!gamepad_store_set(NULL, KEY_TAG, key, 16));
    corrupt_next_read = true;
    confirm(&d, false, false, 3);
    assert(disconnects == 3);
    assert(load_binding() && address_matches(address));
    unsigned legacy_before = legacy_lookups;
    fail_owner_read = true;
    assert(!load_binding() && legacy_lookups == legacy_before);
    fail_owner_read = false;
    saved[1].n = 4;
    assert(!load_binding() && legacy_lookups == legacy_before);
    saved[1].n = 6;
    assert(load_binding());
    // A failed replacement must leave the previously verified owner available.
    d.sync = true;
    memcpy(d.conn.btaddr, replacement, 6);
    pairing = true;
    key[0]++;
    bluetooth = true;
    assert(!gamepad_store_set(NULL, KEY_TAG, key, 16));
    fail_write = true;
    unsigned previous_tones = pair_tones;
    confirm(&d, false, false, previous_tones);
    assert(!needs_repair && address_matches(address) && !memcmp(saved[1].data, address, 6));
    pairing = true;
    corrupt_owner_after_write = true;
    confirm(&d, false, false, previous_tones);
    assert(!needs_repair && address_matches(address) && !memcmp(saved[1].data, address, 6));
    memcpy(d.conn.btaddr, address, 6);
    d.sync = false;
    confirm(&d, false, true, previous_tones);
    puts("PASS first pairing, reconnect, same-address SYNC, early disconnect, async TLV set/delete/readback "
         "failures and retry");
    fail_owner_reads = 1;
    load_startup_binding();
    assert(bound && !binding_unreadable && !fail_owner_reads);

    // Corrupt length, oversized record and wrong type must never fall back to
    // the legacy owner. Only a fresh physical SYNC can repair the record.
    legacy_before = legacy_lookups;
    for (int format = 0; format < 3; ++format) {
        saved[1].n = format == 0 ? 4 : format == 1 ? 9 : 6;
        wrong_owner_type = format == 2;
        load_startup_binding();
        assert(!bound && binding_unreadable && legacy_lookups == legacy_before);
        bluetooth = true;
        init_complete();
        assert(!strcmp(gamepad_status(), "repair"));
        assert(discovered(d.conn.btaddr, "Nintendo Switch 2 Pro Controller", 0, 0) == UNI_ERROR_IGNORE_DEVICE);
        bluetooth = false;
        assert(gamepad_open_pairing() && bt_next);
        bluetooth = true;
        bt_next->callback(NULL);
        bt_next = NULL;
        assert(ready(&d) == UNI_ERROR_IGNORE_DEVICE); // Reconnect with an old bond.
        d.sync = true;
        if (format == 0) {
            corrupt_owner_after_write = true;
            confirm(&d, false, false, pair_tones);
            assert(binding_unreadable && saved[1].n == 1 && !strcmp(gamepad_status(), "repair"));
            pairing = true;
        }
        confirm(&d, false, true, pair_tones + 1);
        assert(!binding_unreadable && load_binding() && address_matches(address));
        d.sync = false;
    }
    puts("PASS transient boot read retry, explicit SYNC repair, wrong type and failed repair readback");
    input_worker(NULL);  // Drain the preceding disconnect.
    controller = &d;
    reset_input();
    simulate_drive = true;
    unsigned merged_before = report_timing.merged;
    input_worker(NULL);
    simulate_drive = false;
    assert(generated == 80000 && report_timing.merged > merged_before && !report_timing.overflows);
    assert(gate.received_at == simulated_us && ticket && input_status == INPUT_DRIVING);
    puts("PASS ten simulated minutes of continuous stick input with 180 ms worker stalls");

}
