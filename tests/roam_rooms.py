"""Run 408 independent free-roam simulations. Optional --csv writes every outcome."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CJSON = ROOT / "managed_components/espressif__cjson/cJSON"
SPREADS = (0, 5, 10, 15)
GROUPS = {
    "straight": [(45, 45, 0), (125, 105, 90), (215, 45, 180), (125, 210, 270)],
    "corner": [(v, v, angle) for v in (16, 18, 21, 26, 36) for angle in (180, 225, 270)],
    "angle": [(45, 45, angle) for angle in range(0, 360, 15)],
    "block": [(45, y, 0) for y in (65, 72, 76, 85, 115, 140, 164, 170)],
}


def build(tmp):
    for name in ("esp_err.h", "esp_log.h", "esp_random.h", "esp_system.h", "esp_timer.h", "nvs.h",
                 "esp_heap_caps.h", "freertos/FreeRTOS.h", "freertos/idf_additions.h", "freertos/semphr.h",
                 "freertos/task.h"):
        header = tmp / name
        header.parent.mkdir(exist_ok=True)
        header.write_text('#include "control_sdk.h"\n')

    # Reuse the chassis, sonar origin, rectangular footprint and motion integration.
    # Return the first overlap to the runner instead of aborting the entire matrix.
    control = (ROOT / "tests/control.c").read_text()
    begin = control.index("static void sim_room_tick(")
    tick = control[begin:control.index("static void voice_drive_room(", begin)]
    hit = tick.index("if (sim_body_hits_wall(room))")
    resume = tick.index("        room->elapsed +=", hit)
    tick = tick[:hit] + "if (sim_body_hits_wall(room)) { contact = true; return; }\n" + tick[resume:]
    (tmp / "room_fixture.inc").write_text(control[:begin])
    (tmp / "room_tick.inc").write_text(tick.replace("sim_sonar(room)", "beam_sonar(room)"))

    binary = tmp / "rooms"
    subprocess.run([
        *shlex.split(os.getenv("CC", "cc")), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
        "-Wno-deprecated-declarations", "-Wno-unused-function", *shlex.split(os.getenv("CFLAGS", "")),
        "-UNDEBUG", "-I", tmp, "-I", "tests", "-I", "main", "-I", CJSON, "tests/roam_rooms.c",
        "main/rover_control.c", "main/gamepad_input.c", "main/nav.c", "main/grid.c",
        "main/drive.c", "main/acoustics.c", CJSON / "cJSON.c", "-lm", "-o", binary,
    ], cwd=ROOT, check=True)
    return binary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--default-calibration", action="store_true",
                        help="Use the 1.2.5 stock 520/520 ms turns and PWM 103 instead of asymmetric test turns")
    args = parser.parse_args()
    cases = [(half, group, mapped, *pose) for half in SPREADS for group, poses in GROUPS.items()
             for mapped in (0, 1) for pose in poses]
    assert len(cases) == 408
    with tempfile.TemporaryDirectory(prefix="rover-rooms-") as directory:
        binary = build(Path(directory))

        def simulate(case):
            # A fresh process restores the same boot state for every start.
            line = subprocess.check_output([binary, *map(str, case), str(int(args.default_calibration))],
                                           text=True, timeout=15)
            return (*case, *line.strip().split(","))

        with ThreadPoolExecutor(max_workers=4) as pool:
            rows = list(pool.map(simulate, cases))
    fields = "half_deg group mapped x y angle result ticks turns moves action echo end_x end_y end_angle still_ticks"
    if args.csv:
        with args.csv.open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(fields.split())
            writer.writerows(rows)
    for half in SPREADS:
        counts = Counter(row[6] for row in rows if row[0] == half)
        print(f"Half-angle {half:2}°: {dict(counts)}")
    failures = [row for row in rows if row[6] != "ok" or row[7] != "1800"]
    if failures:
        print(fields)
        for row in failures[:12]:
            print(*row)
        raise SystemExit(f"FAIL {len(failures)}/{len(rows)} rooms")
    print("PASS 408 rooms with no footprint overlap, premature stop or 15 s without progress")


if __name__ == "__main__":
    main()
