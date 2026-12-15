set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/cues.def")
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/cues.def" cue_lines REGEX "^CUE\\(")
set(cue_files "cues/gamepad_paired.pcm")
foreach(line IN LISTS cue_lines)
    string(REGEX MATCH "^CUE\\([A-Z0-9_]+, ([a-z0-9_]+)," match "${line}")
    list(APPEND cue_files "cues/${CMAKE_MATCH_1}.pcm")
endforeach()

idf_component_register(SRCS "main.c" "rover_store.c" "motion.c" "drive.c" "audio.c" "acoustics.c"
                            "wake_words.c" "voice_commands.c" "network.c" "network_config.c" "wifi_order.c" "cloud.c" "harness.c" "audio_wire.c"
                            "rover_control.c" "nav.c" "grid.c" "intent.c" "local_tts.c" "tts_text.c" "tts_pcm_queue.c" "gamepad.c" "gamepad_store.c" "gamepad_input.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2s esp_driver_ledc esp_timer esp_wifi
                  esp_event esp_netif esp_http_server esp_http_client nvs_flash lwip
                  esp_hw_support esp_app_format bootloader_support esp_partition mbedtls esp-sr cjson bluepad32 btstack
    EMBED_FILES ${cue_files})

if(ROVER_CRASH_TRACE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ROVER_CRASH_PROBE=1)
endif()
if(ROVER_CRASH_TRACE OR ROVER_FAULT_LOG)
    target_sources(${COMPONENT_LIB} PRIVATE crash_trace.c fault_log.c)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ROVER_CRASH_TRACE=1)
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
endif()

idf_component_get_property(esp_sr_dir espressif__esp-sr COMPONENT_DIR)
idf_build_get_property(build_dir BUILD_DIR)
idf_build_get_property(idf_python PYTHON)
set(console_html "${CMAKE_CURRENT_SOURCE_DIR}/console.html")
set(console_gzip "${CMAKE_CURRENT_BINARY_DIR}/console.html.gz")
set(gzip_script "${CMAKE_CURRENT_SOURCE_DIR}/../cmake/gzip_asset.py")
add_custom_command(OUTPUT "${console_gzip}"
    COMMAND "${idf_python}" "${gzip_script}" "${console_html}" "${console_gzip}"
    DEPENDS "${console_html}" "${gzip_script}"
    VERBATIM)
target_add_binary_data(${COMPONENT_LIB} "${console_gzip}" BINARY)

set(xiaole_voice "${esp_sr_dir}/esp-tts/esp_tts_chinese/esp_tts_voice_data_xiaole.dat")
set(voice_image "${build_dir}/voice_data.bin")
configure_file("${xiaole_voice}" "${voice_image}" COPYONLY)
file(SIZE "${voice_image}" voice_bytes)
target_compile_definitions(${COMPONENT_LIB} PRIVATE XIAOLE_VOICE_BYTES=${voice_bytes})
esptool_py_flash_to_partition(flash "voice_data" "${voice_image}")
