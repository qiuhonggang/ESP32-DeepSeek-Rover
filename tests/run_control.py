"""Run the vehicle control and navigation regression tests on a host compiler."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[1]
CJSON = REPO / "managed_components/espressif__cjson/cJSON"
HEADERS = (
    "esp_err.h", "esp_log.h", "esp_random.h", "esp_system.h", "esp_timer.h", "nvs.h",
    "esp_heap_caps.h", "freertos/FreeRTOS.h", "freertos/idf_additions.h", "freertos/semphr.h", "freertos/task.h",
)

with tempfile.TemporaryDirectory(prefix="rover-control-") as directory:
    sdk = Path(directory)
    for name in HEADERS:
        header = sdk / name
        header.parent.mkdir(exist_ok=True)
        header.write_text('#include "control_sdk.h"\n')
    program = sdk / "rover-control"
    subprocess.run([
        *shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra",
        "-Werror", "-Wno-deprecated-declarations", "-DROVER_CRASH_TRACE=1",
        *shlex.split(os.environ.get("CFLAGS", "")), "-I", sdk, "-I", "tests", "-I", "main", "-I", CJSON,
        "tests/control.c", "main/rover_control.c", "main/gamepad_input.c", "main/nav.c", "main/grid.c",
        "main/drive.c", "main/acoustics.c", CJSON / "cJSON.c",
        "-lm", "-o", program,
    ], cwd=REPO, check=True)
    subprocess.run([program], check=True)
    for boot in ["no-planner", "panic", "brownout", "recovery"]:
        subprocess.run([program, boot], check=True)
    store = sdk / "rover-store"
    subprocess.run([
        *shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
        *shlex.split(os.environ.get("CFLAGS", "")), "-I", sdk, "-I", "tests", "-I", "main",
        "tests/store.c", "main/rover_store.c", "-o", store,
    ], cwd=REPO, check=True)
    subprocess.run([store], check=True)

    motion_headers = sdk / "motion-sdk"
    for name in ("driver/gpio.h", "driver/ledc.h", "esp_err.h", "esp_log.h", "esp_rom_sys.h",
                 "esp_timer.h", "freertos/FreeRTOS.h", "freertos/task.h"):
        header = motion_headers / name
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text('#include "motion_sdk.h"\n')
    motion = sdk / "motion"
    subprocess.run([
        *shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
        *shlex.split(os.environ.get("CFLAGS", "")), "-I", motion_headers, "-I", "tests", "-I", "main",
        "tests/motion.c", "main/drive.c", "-o", motion,
    ], cwd=REPO, check=True)
    subprocess.run([motion], check=True)

    pad_headers = sdk / "pad-sdk"
    for name in ("ble/le_device_db.h", "ble/le_device_db_tlv.h", "ble/sm.h", "bt/uni_bt_service.h",
                 "parser/uni_hid_parser_switch2.h", "btstack_port_esp32.h", "btstack_run_loop.h",
                 "btstack_tlv.h", "btstack_util.h", "uni.h", "esp_log.h", "esp_heap_caps.h",
                 "esp_timer.h", "nvs.h", "freertos/FreeRTOS.h", "freertos/task.h",
                 "freertos/idf_additions.h", "freertos/queue.h"):
        header = pad_headers / name
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text('#include "gamepad_sdk.h"\n')
    pad = sdk / "gamepad"
    subprocess.run([
        *shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
        *shlex.split(os.environ.get("CFLAGS", "")), "-I", pad_headers, "-I", "tests", "-I", "main",
        "tests/gamepad.c", "main/gamepad_store.c", "main/gamepad_input.c", "-o", pad,
    ], cwd=REPO, check=True)
    subprocess.run([pad], check=True)
