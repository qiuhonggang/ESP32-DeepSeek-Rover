"""Exercise configuration migration and Wi-Fi recovery without a device."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile
import sys

repo = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="rover-network-") as tmp:
    root = Path(tmp)
    for header in ["esp_err.h", "esp_log.h", "esp_random.h", "esp_system.h", "esp_timer.h", "nvs.h",
                   "esp_heap_caps.h", "freertos/FreeRTOS.h", "freertos/idf_additions.h", "freertos/semphr.h",
                   "freertos/task.h"]:
        (root / header).parent.mkdir(parents=True, exist_ok=True)
        (root / header).write_text('#include "control_sdk.h"\n')
    network = (repo / "main/network.c").read_text()
    handlers = ["on_allocation_failure", "begin_http_request", "out_of_memory", "save_config",
                "authorize", "send_json", "json_structure_allowed", "read_json", "get_text", "socket_ipv4",
                "physical_password_reset", "get_password_status", "post_password", "get_config",
                "get_int", "get_bool", "read_field", "apply_wifi_profiles", "apply_config", "post_config"]
    # Compile the actual driver-neutral HTTP handler bodies against host transports.
    functions = []
    for name in handlers:
        match = re.search(r"^static [^\n]+?\b" + name + r"\([^\n]*\)\n\{.*?^\}", network, re.M | re.S)
        if not match:
            raise ValueError(f"Missing firmware handler {name}")
        functions.append(match.group())
    (root / "http_handlers.inc").write_text("\n".join(functions))
    for path, method, handler in [("/api/config", "GET", "get_config"),
                                  ("/api/password", "GET", "get_password_status"),
                                  ("/api/password", "POST", "post_password")]:
        assert f'.uri = "{path}", .method = HTTP_{method}, .handler = {handler}' in network
    clock = re.search(r"^static void update_time_sync\(.*?^\}", network, re.M | re.S)
    browser_clock = re.search(r"^static bool set_browser_clock\(.*?^\}", network, re.M | re.S)
    assert clock and browser_clock
    (root / "time_sync.inc").write_text(clock.group() + "\n" + browser_clock.group())
    discovery = [re.search(r"^static [^\n]+?\b" + name + r"\([^\n]*\)\n\{.*?^\}", network, re.M | re.S)
                 for name in ("start_console_mdns", "wifi_event")]
    assert all(discovery)
    (root / "network_discovery.inc").write_text("\n".join(match.group() for match in discovery))
    ws_begin = network.index("typedef struct {\n    int session, epoch;")
    config_source = (repo / "main/network_config.c").read_text()
    matches = re.search(r"^bool network_password_matches\(.*?^\}", config_source, re.M | re.S)
    assert matches
    (root / "network_remote.inc").write_text(matches.group() + "\n" +
                                           network[ws_begin:network.index("static esp_err_t get_memory", ws_begin)])
    resource = re.search(r"^static void add_resource_status\(.*?^}", network, re.M | re.S)
    assert resource
    (root / "resources_status.inc").write_text(resource.group())
    scope_start = network.index("typedef enum {\n    STATUS_FULL")
    (root / "status_handler.inc").write_text(network[scope_start:network.index("static uint32_t socket_ipv4", scope_start)])
    assert '.uri = "/api/status", .method = HTTP_GET, .handler = get_status' in network
    cloud = (repo / "main/cloud.c").read_text()
    (root / "cloud_status.inc").write_text(cloud[cloud.index("static void add_memory_status_locked("):
                                                 cloud.index("static void release_payload(")])
    cjson = repo / "managed_components/espressif__cjson/cJSON"
    defaults = (repo / "sdkconfig.defaults").read_text()
    limit = re.search(r"^CONFIG_CJSON_NESTING_LIMIT=(\d+)$", defaults, re.M).group(1)
    for name, sources in [
        ("ntp-1", ["-DCONFIG_LWIP_SNTP_MAX_SERVERS=1", "tests/network_time_sync.c", cjson / "cJSON.c"]),
        ("ntp-2", ["-DCONFIG_LWIP_SNTP_MAX_SERVERS=2", "tests/network_time_sync.c", cjson / "cJSON.c"]),
        ("settings", ["tests/network_config.c", "main/network_config.c", "main/wifi_order.c"]),
        ("discovery", ["tests/network_discovery.c"]),
        ("remote", ["tests/network_remote.c", cjson / "cJSON.c"]),
        ("status", ["tests/network_status.c", "main/rover_control.c", "main/gamepad_input.c",
                    "main/nav.c", "main/grid.c", "main/drive.c", "main/acoustics.c", cjson / "cJSON.c"]),
        ("http", ["tests/network_http.c", "main/wake_words.c", "main/network_config.c", "main/wifi_order.c", cjson / "cJSON.c"]),
    ]:
        program = root / name
        subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra",
                        "-Werror", "-Wno-deprecated-declarations", *shlex.split(os.environ.get("CFLAGS", "")),
                        f"-DCJSON_NESTING_LIMIT={limit}", "-I", root,
                        "-I", "tests", "-I", "main", "-I", cjson, *sources, "-lm", "-o", program], cwd=repo, check=True)
        subprocess.run([program], check=True)
        if name == "status" and "--browser" in sys.argv[1:]:
            fixtures = subprocess.check_output([program, "--fixtures"])
            subprocess.run([sys.executable, repo / "tests/console_views.py"], input=fixtures, check=True)
