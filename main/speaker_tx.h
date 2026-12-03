#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "driver/i2s_std.h"

// After an entire descriptor ring has gone over the wire, every buffer owned
// by the previous write has completed. Subtraction also handles EOF wrap.
static inline bool speaker_dma_drained(uint32_t completed, uint32_t submitted, unsigned depth)
{
    return completed - submitted >= depth;
}

static inline bool speaker_write_frame(i2s_chan_handle_t tx, const void *pcm, size_t size, size_t *written)
{
    *written = 0;
    esp_err_t err = i2s_channel_write(tx, pcm, size, written, 40);
    if (err == ESP_ERR_TIMEOUT && *written < size) {
        // IDF can already have copied a prefix when a DMA wait times out.
        size_t retried = 0;
        err = i2s_channel_write(tx, (const uint8_t *)pcm + *written, size - *written, &retried, 20);
        *written += retried;
    }
    return err == ESP_OK && *written == size;
}
