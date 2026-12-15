#pragma once

typedef enum {
    TRACE_SILENT, TRACE_WAKE, TRACE_RECORD, TRACE_CUE, TRACE_FOLLOWUP, TRACE_PLAY
} trace_audio_t;

#ifdef ROVER_CRASH_TRACE
#include <stdbool.h>
#include <stdint.h>
struct cJSON;
void trace_boot(void);
void trace_storage_ready(void);
void trace_audio(trace_audio_t audio, int64_t now_us);
bool trace_recovery_mode(void);
void trace_stable_boot(int64_t uptime_us);
void trace_report(struct cJSON *json);
void trace_stage(unsigned stage);
void trace_cloud_phase(const char *phase);
void trace_tts_failure(unsigned path, unsigned bytes, int result, unsigned flags);
extern volatile uint32_t trace_echo_edges;
#else
#define trace_boot() ((void)0)
#define trace_storage_ready() ((void)0)
#define trace_audio(audio, now_us) ((void)0)
#define trace_recovery_mode() (false)
#define trace_stable_boot(uptime_us) ((void)0)
#define trace_report(json) ((void)0)
#define trace_stage(stage) ((void)0)
#define trace_cloud_phase(phase) ((void)0)
#define trace_tts_failure(path, bytes, result, flags) ((void)0)
#endif
