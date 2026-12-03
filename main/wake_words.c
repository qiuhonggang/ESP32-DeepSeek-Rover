#include "robot.h"

const wake_option_t wake_options[] = {
    // Keep the original IDs stored in NVS. The first option is the fallback.
    {WAKE_ID_XIAOZHI, "wn9_nihaoxiaozhi_tts", "你好小智", {"你好小志", "你好小子", "你好小知"}},
    {3, "wn9_hilexin", "嗨，乐鑫", {"hi乐鑫", "嗨乐欣"}},
    {4, "wn9_xiaoyaxiaoya_tts2", "小鸭小鸭", {NULL}},
    {5, "wn9_xiaoluxiaolu_tts2", "小鹿小鹿", {"小路小路", "小露小露"}},
    {14, "wn9_miaomiaotongxue_tts", "喵喵同学", {"苗苗同学"}},
};

const unsigned wake_option_count = sizeof(wake_options) / sizeof(wake_options[0]);

unsigned wake_option_index(uint32_t saved_id)
{
    for (unsigned i = 0; i < wake_option_count; ++i) {
        if (wake_options[i].id == saved_id) return i;
    }
    return 0;
}
