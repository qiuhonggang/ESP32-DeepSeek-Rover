include(FetchContent)
find_package(Git REQUIRED)

if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()

# Bluepad32 5.0.0-beta1 and its exact BTstack submodule revision.
FetchContent_Declare(bluepad32
    URL https://codeload.github.com/ricardoquesada/bluepad32/tar.gz/1e81c8c824913378430e3586f804fccd3fec0f00
    URL_HASH SHA256=76aa9e330ae707f990febb5f7dcb50a9f16bfdbbb7a5a9bffdbe92faa020c613
    # Apply relative to the extracted source even when it is inside the rover Git worktree.
    PATCH_COMMAND "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${FETCHCONTENT_BASE_DIR}"
        "${GIT_EXECUTABLE}" apply "${CMAKE_CURRENT_LIST_DIR}/bluepad32-pro-input.patch")
FetchContent_MakeAvailable(bluepad32)

# FetchContent's stamp does not track edits to external patch files. Also update
# previously populated 1.0.90 build trees without redownloading the dependency.
set(switch2_bond_patch "${CMAKE_CURRENT_LIST_DIR}/bluepad32-switch2-bond.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${switch2_bond_patch}")
set(dependency_git "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${FETCHCONTENT_BASE_DIR}" "${GIT_EXECUTABLE}")
execute_process(COMMAND ${dependency_git} apply --reverse --check "${switch2_bond_patch}"
                WORKING_DIRECTORY "${bluepad32_SOURCE_DIR}" RESULT_VARIABLE already_patched ERROR_QUIET)
if(NOT already_patched EQUAL 0)
    execute_process(COMMAND ${dependency_git} apply "${switch2_bond_patch}"
                    WORKING_DIRECTORY "${bluepad32_SOURCE_DIR}" COMMAND_ERROR_IS_FATAL ANY)
endif()

FetchContent_Declare(btstack
    URL https://codeload.github.com/bluekitchen/btstack/tar.gz/9edb5d82ea6ec4466a393415d65030929330acdf
    URL_HASH SHA256=2c687b14f71b5b2d77bf663b520db9475f425aa013555c5f11d8bd652f8c9858
    PATCH_COMMAND "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${FETCHCONTENT_BASE_DIR}"
        "${GIT_EXECUTABLE}" apply "${CMAKE_CURRENT_LIST_DIR}/btstack-freertos-timers.patch")
FetchContent_MakeAvailable(btstack)

# Apply the rover-only feature selection to fresh and already populated builds.
set(btstack_mesh_patch "${CMAKE_CURRENT_LIST_DIR}/btstack-no-mesh.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${btstack_mesh_patch}")
execute_process(COMMAND ${dependency_git} apply --reverse --check "${btstack_mesh_patch}"
                WORKING_DIRECTORY "${btstack_SOURCE_DIR}" RESULT_VARIABLE mesh_patch_present ERROR_QUIET)
if(NOT mesh_patch_present EQUAL 0)
    execute_process(COMMAND ${dependency_git} apply "${btstack_mesh_patch}"
                    WORKING_DIRECTORY "${btstack_SOURCE_DIR}" COMMAND_ERROR_IS_FATAL ANY)
endif()

set(ENV{BTSTACK_ROOT} "${btstack_SOURCE_DIR}")
list(APPEND EXTRA_COMPONENT_DIRS "${bluepad32_SOURCE_DIR}/src/components")
