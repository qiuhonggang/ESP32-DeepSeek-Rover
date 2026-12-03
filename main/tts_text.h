#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { TTS_SEGMENT_CHARS = 24, TTS_SEGMENT_BYTES = TTS_SEGMENT_CHARS * 4 };

// Return the byte length of the next UTF-8 segment ready for synthesis.
size_t tts_text_segment(const char *text, size_t bytes, bool final);

// Normalize one bounded segment to characters supported by the mapped voice.
size_t tts_text_for_voice(const char *text, size_t bytes, const int16_t *pinyin,
                          size_t entries, int syllables, char *out, size_t capacity);
