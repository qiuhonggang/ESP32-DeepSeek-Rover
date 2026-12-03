#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef int esp_err_t;
typedef int ledc_channel_t;
typedef unsigned TickType_t;
typedef int BaseType_t;
typedef void *TaskHandle_t;
typedef int portMUX_TYPE;
enum {
    ESP_OK,
    LEDC_LOW_SPEED_MODE,
    LEDC_TIMER_8_BIT,
    LEDC_TIMER_0,
    LEDC_AUTO_CLK,
    GPIO_MODE_OUTPUT,
    GPIO_MODE_INPUT,
    GPIO_PULLDOWN_ENABLE,
    GPIO_INTR_ANYEDGE
};
enum { pdFALSE = 0, pdTRUE = 1, pdPASS = 1 };
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) (ms)
#define portMUX_INITIALIZER_UNLOCKED 0
#define taskENTER_CRITICAL(lock) assert((*lock)++ == 0)
#define taskEXIT_CRITICAL(lock) assert(--(*lock) == 0)
#define portENTER_CRITICAL_ISR taskENTER_CRITICAL
#define portEXIT_CRITICAL_ISR taskEXIT_CRITICAL
#define portYIELD_FROM_ISR() ((void)0)
#define ESP_ERROR_CHECK(call) assert((call) == ESP_OK)
#define ESP_LOGE(tag, ...)                                                                                   \
    do {                                                                                                     \
        (void)(tag);                                                                                         \
        fprintf(stderr, __VA_ARGS__);                                                                        \
    } while (0)

typedef struct {
    uint64_t pin_bit_mask;
    int mode, pull_down_en, intr_type;
} gpio_config_t;
typedef struct {
    int speed_mode, duty_resolution, timer_num, freq_hz, clk_cfg;
} ledc_timer_config_t;
typedef struct {
    int gpio_num, speed_mode, channel, timer_sel;
} ledc_channel_config_t;
esp_err_t gpio_set_level(int pin, int value);
int gpio_get_level(int pin);
uint32_t ledc_get_duty(int mode, int channel);
esp_err_t ledc_set_duty(int mode, int channel, uint32_t value);
esp_err_t ledc_update_duty(int mode, int channel);
uint32_t ulTaskNotifyTake(int clear, TickType_t ticks);
int64_t esp_timer_get_time(void);
#define ledc_stop(mode, channel, level) ledc_set_duty(mode, channel, level)
#define xTaskNotifyGive(task) ((void)(task))
#define vTaskNotifyGiveFromISR(task, higher) ((void)(task), (void)(higher))
#define xTaskGetCurrentTaskHandle() ((TaskHandle_t)1)
#define xTaskGetTickCount() 0
#define vTaskDelayUntil(next, delay) ((void)(next), (void)(delay))
#define esp_rom_delay_us(delay) ((void)(delay))
#define esp_err_to_name(error) ((void)(error), "fake error")
#define gpio_config(config) ((void)(config), ESP_OK)
#define gpio_install_isr_service(flags) ((void)(flags), ESP_OK)
#define gpio_isr_handler_add(pin, fn, arg) ((void)(pin), (void)(fn), (void)(arg), ESP_OK)
#define ledc_timer_config(config) ((void)(config), ESP_OK)
#define ledc_channel_config(config) ((void)(config), ESP_OK)
#define xTaskCreatePinnedToCore(fn, name, stack, arg, priority, handle, core)                                \
    ((void)(fn), (void)(name), (void)(stack), (void)(arg), (void)(priority), (void)(handle), (void)(core),   \
     pdPASS)
