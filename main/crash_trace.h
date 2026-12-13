#pragma once

#ifdef ROVER_CRASH_TRACE
#include <stdint.h>
struct cJSON;
void trace_boot(void);
void trace_report(struct cJSON *json);
void trace_stage(unsigned stage);
void trace_cloud_phase(const char *phase);
void trace_tts_failure(unsigned path, unsigned bytes, int result, unsigned flags);
extern volatile uint32_t trace_echo_edges;
#else
#define trace_boot() ((void)0)
#define trace_report(json) ((void)0)
#define trace_stage(stage) ((void)0)
#define trace_cloud_phase(phase) ((void)0)
#define trace_tts_failure(path, bytes, result, flags) ((void)0)
#endif
