"""Compile the production panic, boot and NVS paths with simulated hardware."""
from pathlib import Path
import tempfile, os, shlex, subprocess, re

repo = Path(__file__).resolve().parents[1]
main = repo / "main"
cjson = repo / "managed_components/espressif__cjson/cJSON"
with tempfile.TemporaryDirectory(prefix="rover-reset-") as tmp:
    work = Path(tmp)
    for header in ("esp_system.h", "esp_app_desc.h", "esp_attr.h", "esp_debug_helpers.h",
                   "esp_memory_utils.h", "esp_private/panic_internal.h", "esp_wifi.h",
                   "esp_heap_caps.h", "esp_timer.h", "xtensa_context.h", "freertos/FreeRTOS.h",
                   "freertos/task.h", "nvs.h"):
        p = work / header
        p.parent.mkdir(parents=True, exist_ok=True)
        p.touch()
    # The host has no Xtensa EPC registers. Preserve all other panic code.
    source = (main / "crash_trace.c").read_text()
    source, n = re.subn(r'__asm__ volatile\("rsr.epc[14].*?;', 'epc = 0;', source)
    assert n == 2
    (work / "crash.inc").write_text(source)
    binary = work / "faults"
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-deprecated-declarations",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", str(work), "-I", str(main), "-I", str(cjson),
                    repo / "tests/fault_log.c", cjson / "cJSON.c", "-lm", "-o", binary], check=True)
    subprocess.run([binary], check=True)
