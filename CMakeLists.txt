cmake_minimum_required(VERSION 3.22)
set(IDF_TARGET esp32s3)
set(PROJECT_VER "1.1.6")
include(cmake/bluepad32.cmake)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
include($ENV{BTSTACK_ROOT}/port/esp32/components/btstack/cmake/BTstack_project.cmake)
project(deepseek_rover)

# The ESP-SR packer writes its image independently of the flash partition table.
idf_build_get_property(rover_build_dir BUILD_DIR)
function(rover_check_image partition image producer)
    partition_table_get_partition_info(capacity "--partition-name ${partition}" "size")
    if(NOT capacity)
        message(FATAL_ERROR "Missing flash partition: ${partition}")
    endif()
    add_custom_target(check_${partition}_image ALL
        COMMAND "${CMAKE_COMMAND}" "-Dimage=${image}" "-Dcapacity=${capacity}"
                "-Dpartition=${partition}" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_image.cmake"
        VERBATIM)
    add_dependencies(check_${partition}_image ${producer})
    add_dependencies(flash check_${partition}_image)
endfunction()
rover_check_image(model "${rover_build_dir}/srmodels/srmodels.bin" srmodels_bin)
rover_check_image(voice_data "${rover_build_dir}/voice_data.bin" partition_table_bin)
