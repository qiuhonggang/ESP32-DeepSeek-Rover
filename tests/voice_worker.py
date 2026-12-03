"""Compile the production MultiNet worker with a deterministic FIFO and fake decoder."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="rover-voice-worker-") as d:
    work = Path(d)
    for name in ("model_path.h", "esp_mn_models.h", "esp_mn_speech_commands.h", "esp_log.h",
                 "esp_heap_caps.h", "freertos/FreeRTOS.h", "freertos/idf_additions.h",
                 "freertos/queue.h", "freertos/task.h"):
        header = work / name
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text("typedef struct models srmodel_list_t;\n" if name == "model_path.h" else "")
    binary = work / "voice_worker"
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", str(work), "-I", str(root / "main"),
                    str(root / "tests/voice_worker.c"), "-o", str(binary)], check=True)
    subprocess.run([binary], check=True)
