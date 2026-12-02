#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int esp_err_t;
typedef const struct esp_timer_create_args *esp_timer_handle_t;
typedef struct esp_timer_create_args {
    void (*callback)(void *);
    const char *name;
} esp_timer_create_args_t;

enum { ESP_OK, ESP_ERR_NO_MEM, pdTRUE = 1, pdPASS = 1, NVS_READONLY, NVS_READWRITE };
#define ESP_ERROR_CHECK(call) do { if ((call) != ESP_OK) assert(0 && #call); } while (0)
#define ESP_LOGE(tag, message) assert(0 && message)
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) (ms)

typedef bool *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t lock, unsigned ticks);
void xSemaphoreGive(SemaphoreHandle_t lock);
int xTaskCreate(void (*task)(void *), const char *name, unsigned stack_words, void *data,
                unsigned priority, void *handle);
void vTaskDelay(unsigned ticks);

int64_t esp_timer_get_time(void);
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer);
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t delay);
uint32_t esp_random(void);
void esp_restart(void);

typedef int nvs_handle_t;
esp_err_t nvs_open(const char *name, int mode, nvs_handle_t *handle);
esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *data, size_t *length);
esp_err_t nvs_set_blob(nvs_handle_t handle, const char *key, const void *data, size_t length);
esp_err_t nvs_commit(nvs_handle_t handle);
void nvs_close(nvs_handle_t handle);

#ifndef __APPLE__
size_t test_strlcpy(char *dst, const char *src, size_t size);
#define strlcpy test_strlcpy
#endif
