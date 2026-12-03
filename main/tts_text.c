#include "tts_text.h"
#include <ctype.h>
#include <string.h>

size_t tts_text_segment(const char *text, size_t bytes, bool final)
{
    size_t offset = 0, pause = 0, space = 0;
    for (unsigned chars = 1; offset < bytes; ++chars) {
        const char *p = text + offset;
        unsigned char c = (unsigned char)*p;
        size_t width = 1;
        if (c >= 0xf0) width = 4;
        else if (c >= 0xe0) width = 3;
        else if (c >= 0xc0) width = 2;
        if (width > bytes - offset) return final ? bytes : pause;
        offset += width;

        bool decimal = c == '.' && p > text && isdigit((unsigned char)p[-1]) &&
                       (offset < bytes ? isdigit((unsigned char)text[offset]) : !final);
        if ((c == '.' && !decimal) || c == '!' || c == '?' || c == ';' || c == '\n' ||
            (width == 3 && (!memcmp(p, "。", 3) || !memcmp(p, "！", 3) ||
                            !memcmp(p, "？", 3) || !memcmp(p, "；", 3)))) return offset;

        if (chars >= 6 && (c == ',' ||
            (width == 3 && (!memcmp(p, "，", 3) || !memcmp(p, "、", 3))))) pause = offset;
        if (chars >= 6 && c == ' ') space = offset;
        if (chars == TTS_SEGMENT_CHARS) {
            if (pause) return pause;
            if (space) return space;
            bool more_digits = offset < bytes ?
                isdigit((unsigned char)text[offset]) ||
                (text[offset] == '.' && (offset + 1 < bytes ?
                 isdigit((unsigned char)text[offset + 1]) : !final)) :
                !final;
            if (decimal || (isdigit(c) && more_digits)) {
                // Keep an in-progress number together across text chunks.
                const char *number = p;
                while (number > text && (isdigit((unsigned char)number[-1]) || number[-1] == '.')) --number;
                if (number > text) return (size_t)(number - text);
            }
            return offset;
        }
    }
    return final ? offset : pause;
}

size_t tts_text_for_voice(const char *text, size_t bytes, const int16_t *pinyin,
                          size_t entries, int syllables, char *out, size_t capacity)
{
    if (!capacity) return 0;
    size_t used = 0;
    bool audible = false;
    for (size_t i = 0; i < bytes;) {
        const unsigned char *p = (const unsigned char *)text + i;
        const char *piece = NULL;
        size_t width = 1, length = 0;
        if (p[0] < 0x80) {
            if (isalnum(p[0]) || (p[0] == '.' && i && i + 1 < bytes &&
                isdigit((unsigned char)text[i - 1]) && isdigit(p[1]))) {
                piece = text + i;
                length = 1;
                audible = true;
            } else if (p[0] && strchr(".!?;", p[0])) {
                piece = "。";
            } else if (p[0] && strchr(",:\n ", p[0])) {
                piece = "，";
            } else if (p[0] == '-' && i + 1 < bytes && isdigit(p[1])) {
                piece = "负";
            }
        } else if (p[0] >= 0xe0 && p[0] <= 0xef && bytes - i >= 3 &&
                   (p[1] & 0xc0) == 0x80 && (p[2] & 0xc0) == 0x80) {
            width = 3;
            unsigned code = ((p[0] & 15u) << 12) | ((p[1] & 63u) << 6) | (p[2] & 63u);
            unsigned index = code - 0x4e00u;
            if (index < entries && pinyin[2 * index] >= 0 && pinyin[2 * index] < syllables) {
                piece = text + i;
                audible = true;
            } else if (code == 0x3002 || code == 0xff01 || code == 0xff1f || code == 0xff1b) {
                piece = "。";
            } else if (code == 0xff0c || code == 0x3001 || code == 0xff1a) {
                piece = "，";
            }
        }
        i += width;
        if (!piece) continue;
        if (!length) length = 3;
        if (length >= capacity - used) break;
        memcpy(out + used, piece, length);
        used += length;
    }
    if (!audible) used = 0;
    out[used] = 0;
    return used;
}
