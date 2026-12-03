#include "speaker_tx.h"
#include <assert.h>
#include <string.h>

static const uint8_t frame[] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
static uint8_t queued[sizeof(frame)];
static unsigned calls;
static size_t queued_size, accepted[2];
static esp_err_t errors[2];

esp_err_t i2s_channel_write(i2s_chan_handle_t tx, const void *src, size_t size, size_t *written, uint32_t timeout)
{
    (void)tx;
    assert(calls < 2);
    assert(timeout == (calls ? 20 : 40));
    assert(src == frame + queued_size && size == sizeof(frame) - queued_size);
    *written = accepted[calls];
    assert(*written <= size);
    memcpy(queued + queued_size, src, *written);
    queued_size += *written;
    return errors[calls++];
}

static void check(esp_err_t first, size_t n, esp_err_t second, size_t m, unsigned expected_calls, bool ok)
{
    calls = 0;
    queued_size = 0;
    errors[0] = first;
    accepted[0] = n;
    errors[1] = second;
    accepted[1] = m;
    size_t written = 0;
    assert(speaker_write_frame(NULL, frame, sizeof(frame), &written) == ok);
    assert(written == queued_size);
    assert(calls == expected_calls);
    assert(!memcmp(queued, frame, queued_size));
    if (ok) assert(queued_size == sizeof(frame));
}

int main(void)
{
    check(ESP_OK, 8, ESP_OK, 0, 1, true);
    check(ESP_ERR_TIMEOUT, 4, ESP_OK, 4, 2, true);
    check(ESP_ERR_TIMEOUT, 0, ESP_OK, 8, 2, true);
    check(ESP_ERR_TIMEOUT, 4, ESP_ERR_TIMEOUT, 0, 2, false);
    check(ESP_ERR_TIMEOUT, 4, ESP_ERR_TIMEOUT, 2, 2, false);
    check(ESP_ERR_TIMEOUT, 4, ESP_ERR_INVALID_STATE, 0, 2, false);
    check(ESP_ERR_INVALID_STATE, 0, ESP_OK, 0, 1, false);
    check(ESP_OK, 4, ESP_OK, 0, 1, false);
    for (unsigned depth = 3; depth <= 6; depth += 3) {
        const uint32_t last = UINT32_MAX - 2;
        for (unsigned elapsed = 0; elapsed < depth; ++elapsed)
            assert(!speaker_dma_drained(last + elapsed, last, depth));
        assert(speaker_dma_drained(last + depth, last, depth));
        assert(speaker_dma_drained(last + depth + 17, last, depth));
    }
}
