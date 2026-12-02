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
    "freertos/FreeRTOS.h", "freertos/semphr.h", "freertos/task.h",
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
        "-Werror", "-Wno-deprecated-declarations",
        *shlex.split(os.environ.get("CFLAGS", "")), "-I", sdk, "-I", "tests", "-I", "main", "-I", CJSON,
        "tests/control.c", "main/rover_control.c", "main/nav.c", "main/grid.c", CJSON / "cJSON.c",
        "-lm", "-o", program,
    ], cwd=REPO, check=True)
    subprocess.run([program], check=True)
