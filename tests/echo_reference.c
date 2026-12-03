#include "robot.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef void *i2s_chan_handle_t;
typedef struct { void *dma_buf; size_t size; } i2s_event_data_t;
static int frame = MAX_FRAME;
static uint32_t tx_eof;
static bool locked;
static void (*preempt_capture)(void);
static void enter(void) { assert(!locked); locked = true; }
static void leave(void) { assert(locked); locked = false; }
static void resume_irqs(void)
{
    leave();
    if (preempt_capture) {
        void (*run)(void) = preempt_capture;
        preempt_capture = NULL;
        run();
    }
}
#define IRAM_ATTR
#define portENTER_CRITICAL_ISR(lock) enter()
#define portEXIT_CRITICAL_ISR(lock) leave()
#define taskENTER_CRITICAL(lock) enter()
#define taskEXIT_CRITICAL(lock) resume_irqs()
#include "reference_firmware.inc"

static void descriptor(int16_t value, unsigned count)
{
    int32_t stereo[2 * MAX_FRAME];
    for (unsigned i = 0; i < count; ++i) {
        stereo[2*i] = (int32_t)value * 65536;
        stereo[2*i+1] = INT32_MAX; // The echo reference follows left output.
    }
    i2s_event_data_t event = {stereo, count * 2 * sizeof(*stereo)};
    assert(!tx_complete(NULL, &event, NULL));
    memset(stereo, 0, sizeof(stereo)); // The driver clears the DMA descriptor on return.
}

static void lap_reader(void)
{
    for (int i = 1; i <= 12; ++i) descriptor(100 + i, frame);
}

int main(void)
{
    int16_t out[MAX_FRAME];
    uint32_t previous = tx_eof = UINT32_MAX;
    descriptor(-37, frame / 2);
    assert(tx_eof == previous + 1 && read_reference(out, 0) == 0);
    descriptor(INT16_MIN, frame / 2);
    assert(read_reference(out, 0) == 32768);
    for (int i = 0; i < frame; ++i) assert(out[i] == (i < frame / 2 ? -37 : INT16_MIN));
    for (int i = 1; i <= 3; ++i) descriptor(i, frame);
    // The consumer holds newest and delayed frames while the producer publishes
    // more than two full histories. Neither slot can be reused by the ISR.
    preempt_capture = lap_reader;
    assert(read_reference(out, 3) == 3);
    assert(out[0] == -37 && out[frame-1] == INT16_MIN);
    for (unsigned delay = 0; delay < REF_HISTORY; ++delay) {
        assert(read_reference(out, delay) == 112);
        for (int i = 0; i < frame; ++i) assert(out[i] == (int)(112 - delay));
    }
    // A short completion can also cross a frame boundary.
    descriptor(1, frame - 1);
    descriptor(2, 2);
    assert(read_reference(out, 0) == 2 && out[0] == 1 && out[frame-1] == 2);
    descriptor(0, frame - 1);
    assert(read_reference(out, 0) == 2 && out[0] == 2 && out[frame-1] == 0);
    frame = 256;
    descriptor(-20, frame);
    assert(read_reference(NULL, 0) == 20 && speaker_pcm_peak == 20);
    puts("TX echo reference: split DMA, actual samples, 0..3 delays, wrap and preempted capture passed");
}
