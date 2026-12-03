#pragma once
#include "control_sdk.h"
#include <stdio.h>
#include <string.h>

#undef ESP_LOGI
#undef ESP_LOGW
#undef ESP_LOGE
void pad_test_log(const char *tag, const char *format, ...);
#define ESP_LOGI pad_test_log
#define ESP_LOGW pad_test_log
#define ESP_LOGE pad_test_log
#define esp_err_to_name(err) ((void)(err), "test failure")
typedef void *TaskHandle_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define taskENTER_CRITICAL(lock) ((void)(lock))
#define taskEXIT_CRITICAL(lock) ((void)(lock))
#define xTaskNotifyGive(task) ((void)(task))
unsigned pad_test_wait(void);
#define ulTaskNotifyTake(clear, wait) ((void)(clear), (void)(wait), pad_test_wait())
typedef struct pad_test_queue *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned entries, size_t item_size);
int xQueueSend(QueueHandle_t q, const void *item, unsigned ticks);
int xQueueReceive(QueueHandle_t q, void *item, unsigned ticks);
void xQueueReset(QueueHandle_t q);
void vQueueDelete(QueueHandle_t q);
int xTaskCreate(void (*fn)(void *), const char *name, unsigned size, void *arg, unsigned prio, void *handle);
void vTaskDelete(void *task);
#define vTaskPrioritySet(task, priority) ((void)(task), (void)(priority))
enum { MALLOC_CAP_INTERNAL = 4, NVS_TYPE_BLOB = 5, NVS_TYPE_U8 = 6,
       ESP_ERR_NVS_INVALID_LENGTH = 40, ESP_ERR_NVS_TYPE_MISMATCH };
typedef int nvs_type_t;
esp_err_t nvs_find_key(nvs_handle_t handle, const char *key, nvs_type_t *type);
#define heap_caps_get_free_size(caps) ((void)(caps), 1234)
typedef void *nvs_iterator_t;
typedef struct {
    char key[16];
} nvs_entry_info_t;
esp_err_t nvs_entry_find_in_handle(nvs_handle_t handle, int type, nvs_iterator_t *it);
esp_err_t nvs_entry_info(nvs_iterator_t it, nvs_entry_info_t *info);
esp_err_t nvs_entry_next(nvs_iterator_t *it);
void nvs_release_iterator(nvs_iterator_t it);

typedef uint8_t bd_addr_t[6];
typedef int uni_error_t, uni_platform_oob_event_t, btstack_timer_source_t;
typedef struct {
    struct {
        int protocol;
        bd_addr_t btaddr;
    } conn;
    bool sync;
} uni_hid_device_t;
typedef struct {
    int axis_x, axis_y, dpad, buttons, misc_buttons;
} uni_gamepad_t;
typedef struct {
    int klass;
    uni_gamepad_t gamepad;
} uni_controller_t;
typedef struct {
    void (*callback)(void *);
} btstack_context_callback_registration_t;
typedef struct {
    void (*callback)(uint8_t, uint16_t, uint8_t *, uint16_t);
} btstack_packet_callback_registration_t;
typedef struct {
    int (*get_tag)(void *, uint32_t, uint8_t *, uint32_t);
    int (*store_tag)(void *, uint32_t, const uint8_t *, uint32_t);
    void (*delete_tag)(void *, uint32_t);
} btstack_tlv_t;
struct uni_platform {
    const char *name;
    void (*init)(int, const char **);
    void (*on_init_complete)(void);
    uni_error_t (*on_device_discovered)(bd_addr_t, const char *, uint16_t, uint8_t);
    void (*on_device_connected)(uni_hid_device_t *);
    uni_error_t (*on_device_ready)(uni_hid_device_t *);
    void (*on_device_disconnected)(uni_hid_device_t *);
    void (*on_controller_data)(uni_hid_device_t *, uni_controller_t *);
    void (*on_oob_event)(uni_platform_oob_event_t, void *);
};
enum {
    UNI_ERROR_SUCCESS = 0,
    UNI_ERROR_IGNORE_DEVICE = 1,
    UNI_BT_CONN_PROTOCOL_BLE = 2,
    UNI_CONTROLLER_CLASS_GAMEPAD = 3,
    HCI_EVENT_PACKET = 4,
    SM_EVENT_REENCRYPTION_COMPLETE = 5,
    ERROR_CODE_PIN_OR_KEY_MISSING = 6,
    BD_ADDR_TYPE_UNKNOWN = 7,
    DPAD_UP = 1,
    DPAD_DOWN = 2,
    DPAD_LEFT = 4,
    DPAD_RIGHT = 8,
    BUTTON_TRIGGER_R = 16,
    BUTTON_B = 32,
    MISC_BUTTON_START = 1,
    UNI_GAMEPAD_MAPPINGS_TYPE_SWITCH = 2
};
#define uni_hid_device_get_vendor_id(d) ((void)(d), 0x057e)
#define uni_hid_device_get_product_id(d) ((void)(d), 0x2069)
#define uni_hid_parser_switch2_needs_pair(d) ((d)->sync)
#define le_device_db_max_count() 2
void le_device_db_info(int i, int *type, bd_addr_t addr, void *irk);
void le_device_db_encryption_get(int i, void *ediv, void *rand, void *ltk, int *size, void *auth1,
                                 void *auth2, void *sc);
void uni_hid_device_disconnect(uni_hid_device_t *d);
void btstack_run_loop_execute_on_main_thread(btstack_context_callback_registration_t *callback);
#define uni_bt_is_scanning() false
#define uni_bt_stop_scanning_unsafe() ((void)0)
#define uni_bt_start_scanning_and_autoconnect_unsafe() ((void)0)
#define gap_set_scan_parameters(...) ((void)0)
#define hci_event_packet_get_type(p) (*(p))
#define sm_event_reencryption_complete_get_status(p) ((p)[1])
#define sm_event_reencryption_complete_get_address(p, a) memcpy(a, (p) + 2, 6)
#define btstack_run_loop_remove_timer(t) ((void)(t))
#define btstack_run_loop_set_timer(t, ms) ((void)(t), (void)(ms))
#define btstack_run_loop_add_timer(t) ((void)(t))
#define btstack_run_loop_set_timer_handler(t, cb) ((void)(t), (void)(cb))
#define sm_add_event_handler(handler) ((void)(handler))
#define uni_bt_service_is_enabled() false
#define uni_bt_service_set_enabled(v) ((void)(v))
#define uni_bt_allow_incoming_connections(v) ((void)(v))
#define uni_gamepad_set_mappings_type(v) ((void)(v))
#define gap_set_connection_parameters(...) ((void)0)
#define uni_platform_set_custom(platform) ((void)(platform))
#define btstack_init() 0
#define btstack_tlv_set_instance(tlv, ctx) ((void)(tlv), (void)(ctx))
#define le_device_db_tlv_configure(tlv, ctx) ((void)(tlv), (void)(ctx))
#define uni_init(argc, argv) ((void)(argc), (void)(argv), 0)
#define btstack_run_loop_execute() ((void)0)
