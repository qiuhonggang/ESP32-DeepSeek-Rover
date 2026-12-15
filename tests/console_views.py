"""Optional Chromium smoke test. Run python3 tests/network_regression.py --browser."""
import asyncio
import json
import os
from pathlib import Path
import sys
from time import monotonic
from urllib.parse import parse_qs, urlsplit

from playwright.async_api import async_playwright, expect

repo = Path(__file__).resolve().parents[1]
fixtures = dict((name, json.loads(data)) for line in sys.stdin if "\t" in line
                for name, data in [line.split("\t", 1)])


async def main():
    async with async_playwright() as playwright:
        browser = await playwright.chromium.launch(channel=os.getenv("ROVER_BROWSER_CHANNEL", "chrome"))
        page = await browser.new_page()
        errors, calls, commands, password_requests = [], [], [], []
        page.on("pageerror", lambda err: errors.append(str(err)))
        slow_status = False
        remote_sim = None
        sockets, remote_jobs = [], []
        hold_started = asyncio.Event()
        started = monotonic()
        config = dict(speed=180, volume=28, stop_cm=20, wifi_limit=4, wifi_networks=[],
                      polarity=[1]*4, wake_options=["你好"], wake_choice=0, mic_rms=140)

        def rover_time():
            return int(5000 + (monotonic() - started) * 1000)

        async def remote_socket(socket):
            sockets.append(socket)

            async def receive(message):
                command = json.loads(message)
                assert command.pop("key") == "123456"
                cmd = command["cmd"]
                reply = dict(session=command.get("session", 0), seq=command.get("seq", 0),
                             epoch=fixtures["remote"]["nav"]["remote_epoch"], time=rover_time(), error="")
                if cmd == "remote_sync":
                    return socket.send(json.dumps(reply))
                commands.append(command)
                state = remote_sim
                if state is not None:
                    if cmd in ("remote_start", "remote_update"):
                        state.update(expires=command["issued_ms"] + 270, session=command["session"])
                        if state.get("delay_start") and cmd == "remote_start":
                            await asyncio.sleep(.26)
                    elif cmd == "remote_keep":
                        if state["offline"]:
                            return
                        deadline = command["issued_ms"] + 270
                        if command["session"] != state["session"] or reply["time"] >= min(state["expires"], deadline):
                            state["expired"] += 1
                            reply["error"] = "remote_expired"
                        else:
                            state["expires"] = max(state["expires"], deadline)
                            state["keeps"] += 1
                        if state["drop_next"]:
                            state["drop_next"] = False
                            return
                        await asyncio.sleep(.22 if state.get("delay_start") else .18)
                    elif cmd == "remote_stop":
                        state.update(session=None, expires=0)
                socket.send(json.dumps(reply))

            socket.on_message(lambda message: remote_jobs.append(asyncio.create_task(receive(message))))

        async def route(req):
            path = urlsplit(req.request.url)
            if path.path == "/":
                return await req.fulfill(path=repo / "main/console.html", content_type="text/html")
            if path.path == "/api/config":
                return await req.fulfill(json=config)
            if path.path == "/api/password":
                if req.request.method == "GET":
                    return await req.fulfill(json={"can_reset_password": True})
                supplied = (await req.request.all_headers()).get("x-console-key", "")
                password_requests.append((supplied, req.request.post_data_json))
                return await req.fulfill(status=401 if supplied == "wrong-password" else 200, body="test")
            stamp = lambda: {"X-Rover-Time": str(rover_time())}
            if path.path == "/api/control":
                command = req.request.post_data_json
                commands.append(command)
                if command["cmd"] == "set_clock":
                    assert req.request.headers["x-console-key"] == "123456"
                    assert isinstance(command["unix_seconds"], int)
                    for name in ("voice", "voice_detail"):
                        fixtures[name].update(clock=True, clock_timed_out=False)
                return await req.fulfill(body="ok", headers=stamp())
            assert path.path == "/api/status", path
            params = parse_qs(path.query)
            view = params["view"][0]
            calls.append((view, params.get("map_id")))
            if slow_status and view == "remote":
                hold_started.set()
                await asyncio.sleep(.8)
            if remote_sim is not None and view == "remote" and remote_sim["fail_status"]:
                remote_sim["fail_status"] = False
                return await req.fulfill(status=503, body="test status failure")
            name = "map_first" if view == "map" and "map_id" not in params else view
            await req.fulfill(json=fixtures[name], headers=stamp())

        await page.route("**/*", route)
        await page.route_web_socket("**/api/remote", remote_socket)
        await page.goto("http://rover.test/")
        await page.locator("#key").fill("123456")
        await page.locator("#login button").click()
        await expect(page.locator("#drive_nav")).not_to_have_text("等待导航状态")
        await expect(page.locator("#drive_gate")).to_have_text("无回波 · 允许前进")
        assert calls[0][0] == "drive"
        fixtures["voice"].update(clock=False, clock_timed_out=True, key_set=True)
        await page.locator("#tab-voice").click()
        await expect(page.locator("#mic_level")).to_have_text("0 RMS")
        await expect(page.locator("#cloud")).to_contain_text("公网校时超时")
        await page.locator("#set_clock").click()
        await expect(page.locator("#set_clock")).to_be_hidden()
        await expect(page.locator("#cloud")).to_have_text("就绪")
        await page.locator("#voice_details summary").click()
        await expect(page.locator("#audio_io")).to_contain_text("口令队列溢出 7 次")
        await expect(page.locator("#voice_stop")).to_contain_text("本地已下发停车 · 峰值 RMS 690 · 门限 664 · 本地候选 停车 90 分")
        fixtures["voice_detail"].update(voice_stop_result="wake")
        await expect(page.locator("#voice_stop")).to_contain_text("唤醒已取消行驶")
        await expect(page.locator("#voice_stop")).not_to_contain_text("候选")
        fixtures["voice_detail"].update(wake_ready=True, wake_hits=4, wake_cue=3,
            firmware="1.2.8", boot_reason="power_on", fault_storage="ok", faults=[
                dict(reason="panic", version="1.2.7", stage=10, last_ms=13500, audio="wake_cue",
                     core=1, addresses="00000000 00000000 42000123 42000456"),
                dict(reason="brownout")])
        await expect(page.locator("#audio_boot")).to_contain_text("1.2.8 · 上电或复位")
        await expect(page.locator("#audio_faults")).to_contain_text("唤醒应答 · 核心 1 · 42000123")
        await expect(page.locator("#audio_faults")).to_contain_text("欠压复位")
        fixtures["voice_detail"].update(fault_storage="volatile")
        await expect(page.locator("#audio_faults")).to_contain_text("未确认写入闪存")
        fixtures["voice_detail"].update(fault_storage="ok", faults=[])
        await expect(page.locator("#audio_faults")).to_have_text("暂无记录")
        await expect(page.locator("#wake")).to_contain_text("WakeNet 命中 4 次 · 提示音入队 3 次")
        fixtures["voice_detail"]["key_set"] = True
        fixtures["voice_detail"]["cloud"].update(
            phase="flash_stream_timeout", endpoint_ms=520, queue_ms=19, asr_ms=770, asr_requests=2,
            asr_connect_ms=145, asr_upload_ms=120, asr_headers_ms=499, intent_ms=360, http_reused=True, asr_reused=True)
        await expect(page.locator("#cloud")).to_have_text("Flash 长时间没有返回新文字")
        await expect(page.locator("#stream_timings")).to_contain_text("收音收尾 520 ms · 排队 19 ms")
        await expect(page.locator("#stream_timings")).to_contain_text("2 次请求，建连 145，上传 120，等响应 499 ms")
        await expect(page.locator("#stream_timings")).to_contain_text("动作判断 360 ms")
        await expect(page.locator("#stream_timings")).to_contain_text("语音识别复用 HTTPS")
        fixtures["voice_detail"]["cloud"].update(phase="tts_stream_incomplete", tts_path="deepseek_http", tts_retried=True)
        await expect(page.locator("#cloud")).to_contain_text("语音流未完整返回")
        await expect(page.locator("#stream_timings")).to_contain_text("已切换合成方式重试")
        await page.locator("#tab-map").click()
        await expect(page.locator("#nav_state")).to_contain_text("每格")
        await expect(page.locator("[data-cal=move_forward]")).to_be_enabled()
        await page.wait_for_function("!pending && !!currentMap?.map_id")
        await page.evaluate("refresh()")
        assert [c[1] is not None for c in calls if c[0] == "map"] == [False, True]
        fixtures["map"]["nav"].update(pose=True, message="navigation_timeout")
        await page.evaluate("refresh()")
        await expect(page.locator("[data-command=explore]")).to_have_text("继续建图")
        await page.locator("[data-command=recheck_map]").click()
        await expect(page.locator("#notice")).to_contain_text("请求已接受")
        recheck = next(c for c in commands if c["cmd"] == "recheck_map")
        assert isinstance(recheck["epoch"], int) and isinstance(recheck["issued_ms"], int)
        await page.locator("#tab-diag").click()
        fixtures["diag"]["motor"]["last_wheel_pwm"] = [-115, 0, 0, 0]
        await page.evaluate("refresh()")
        await expect(page.locator("#diag_wheel_output")).to_have_text("-115 / 0 / 0 / 0")
        await page.locator("#read_resources").click()
        await expect(page.locator("#heap_internal")).to_contain_text("64.0 KiB")
        await page.locator("#tab-settings").click()
        await expect(page.locator("#wifi_current")).to_contain_text("test")
        await expect(page.locator("#wifi_current")).to_contain_text("192.168.1.9")
        await expect(page.locator("#wifi_console_url")).to_have_attribute("href", "http://xiaozhi.local")
        url = fixtures["settings"].pop("console_url")
        await page.evaluate("refresh()")
        await expect(page.locator("#wifi_console")).to_be_hidden()
        await expect(page.locator("#wifi_current")).to_contain_text("192.168.1.9")
        fixtures["settings"]["console_url"] = url
        await expect(page.locator('[name="hands_free"],[name="name_mode"]')).to_have_count(0)
        every_turn = page.get_by_role("checkbox", name="每句话都要唤醒（多人环境）")
        barge = page.get_by_role("checkbox", name="播报时可直接开口打断")
        await every_turn.check()
        await expect(barge).to_be_disabled()
        await every_turn.uncheck()
        await expect(barge).to_be_enabled()
        await expect(page.get_by_role("combobox", name="麦克风输入")).to_have_count(0)
        await page.locator("#tab-drive").click()
        await page.locator("#open_remote").click()
        forward = page.locator("[data-remote=move_forward]")
        await expect(forward).to_be_enabled()
        await page.wait_for_function("!pending")
        # A slow status response must not stall start, renewal, release or emergency stop.
        slow_status = True
        await page.evaluate("void refresh()")
        await asyncio.wait_for(hold_started.wait(), 3)
        await page.keyboard.down("ArrowUp")
        for _ in range(30):
            if sum(c["cmd"] == "remote_keep" for c in commands) >= 2:
                break
            await asyncio.sleep(.02)
        assert sum(c["cmd"] == "remote_keep" for c in commands) >= 2
        await page.keyboard.up("ArrowUp")
        await page.locator("#remote [data-command=emergency]").click()
        await page.locator("#remote [data-command=stop]").click()
        slow_status = False
        await page.wait_for_function("!remoteHold")
        assert {c["cmd"] for c in commands} >= {"remote_start", "remote_keep", "remote_stop", "emergency", "stop"}
        assert len({c["session"] for c in commands if c["cmd"].startswith("remote_")}) == 1

        # Keep the pointer held across a lost keep request, delayed replies and a failed status read.
        await page.wait_for_function("!pending")
        remote_sim = dict(session=None, expires=0, drop_next=True, offline=False,
                          keeps=0, expired=0, fail_status=False)
        start = len(commands)
        box = await forward.bounding_box()
        await page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)
        await page.mouse.down()
        await asyncio.sleep(.3)
        remote_sim["fail_status"] = True
        remote_sim["drop_next"] = True
        await page.evaluate("void refresh()")
        await asyncio.sleep(2.7)
        assert remote_sim["keeps"] >= 30 and not remote_sim["expired"], remote_sim
        assert not remote_sim["fail_status"]
        await expect(forward).to_have_attribute("aria-pressed", "true")
        assert not any(c["cmd"] == "remote_stop" for c in commands[start:])
        await page.mouse.up()
        await expect(forward).to_have_attribute("aria-pressed", "false")
        for _ in range(20):
            if remote_sim["session"] is None:
                break
            await asyncio.sleep(.02)
        assert remote_sim["session"] is None
        released = len(commands)
        await asyncio.sleep(.35)
        assert not any(c["cmd"] == "remote_keep" for c in commands[released:])

        # A normally delivered reverse start with a 260 ms reply no longer hits the HTTP cutoff.
        reverse = page.locator("[data-remote=move_backward]")
        remote_sim.update(delay_start=True)
        await page.keyboard.down("ArrowDown")
        await asyncio.sleep(.55)
        await expect(reverse).to_have_attribute("aria-pressed", "true")
        assert not remote_sim["expired"] and len(sockets) == 1
        fixtures["remote"]["motor"]["last_wheel_pwm"] = [-115, -115, -115, -115]
        await page.keyboard.up("ArrowDown")
        await page.evaluate("refresh()")
        await expect(page.locator("#remote_output")).to_contain_text("-115 / -115 / -115 / -115")

        # A complete interruption ends the hold and cannot trigger a new start while still held.
        remote_sim.update(offline=True, delay_start=False)
        start = len(commands)
        await page.keyboard.down("ArrowUp")
        await expect(page.locator("#remote_error")).to_contain_text("续期", timeout=2000)
        await expect(forward).to_have_attribute("aria-pressed", "false")
        await asyncio.sleep(.35)
        assert sum(c["cmd"] == "remote_start" for c in commands[start:]) == 1
        assert any(c["cmd"] == "remote_stop" for c in commands[start:])
        await page.keyboard.up("ArrowUp")
        remote_sim = None

        # The rover can take the physical gamepad while the modal is open.
        fixtures["remote"]["nav"].update(mode="remote", remote="gamepad")
        await page.evaluate("refresh()")
        await expect(forward).to_be_disabled()
        await expect(page.locator("#remote_state")).to_contain_text("手柄控制中")
        await page.locator("#close_remote").click()
        await page.wait_for_function("!pending && !remoteDialog.open")
        delays = await page.evaluate("""() => {
          activeUntil = 0;
          return ['drive','map','diag','voice','settings','remote'].map(scope => pollDelay(scope, {}))
            .concat(pollDelay('drive', {moving:true}));
        }""")
        assert delays == [1500, 1500, 1500, 2500, 10000, 650, 650]
        assert {view for view, _ in calls} == set(fixtures) - {"live_cached", "map_first"}
        await page.clock.install()
        await page.locator("#tab-settings").click()
        await page.wait_for_function("!pending")
        count = len(calls)
        await page.clock.fast_forward(9000)
        assert len(calls) == count
        await page.clock.fast_forward(1000)
        await page.wait_for_function("!pending")
        assert len(calls) == count + 1 and calls[-1][0] == "settings"
        # Chromium headless does not background tabs when switching focus. Deliver the browser's
        # hidden/visible event and let real page timers run through a full settings interval.
        await page.evaluate("""() => {
          Object.defineProperty(document, 'hidden', {configurable:true, value:true});
          document.dispatchEvent(new Event('visibilitychange'));
        }""")
        await page.clock.fast_forward(12000)
        assert len(calls) == count + 1
        await page.evaluate("""() => {
          delete document.hidden;
          document.dispatchEvent(new Event('visibilitychange'));
        }""")
        await page.wait_for_function("!pending")
        assert len(calls) == count + 2 and calls[-1][0] == "settings"

        form = page.locator("#password_form")
        for name in ("new_password", "confirm_password"):
            await form.locator(f"[name={name}]").fill("updated-password")
        await form.locator("[name=current_password]").fill("wrong-password")
        await form.locator("button").click()
        await expect(page.locator("#notice")).to_contain_text("当前密码有误")
        assert await page.evaluate("key") == "123456"
        await form.locator("[name=current_password]").fill("123456")
        await form.locator("button").click()
        await page.wait_for_function("key === 'updated-password'")

        await page.locator("#logout").click()
        await page.locator("#recovery summary").click()
        form = page.locator("#recover_form")
        await expect(form).to_be_visible()
        for name in ("new_password", "confirm_password"):
            await form.locator(f"[name={name}]").fill("recovered-password")
        await form.locator("button").click()
        await page.wait_for_function("key === 'recovered-password' && online")
        assert password_requests == [
            ("wrong-password", {"new_password": "updated-password"}),
            ("123456", {"new_password": "updated-password"}),
            ("", {"new_password": "recovered-password"}),
        ]
        assert not errors, errors
        await asyncio.gather(*remote_jobs)
        await browser.close()
        print("PASS Chrome: browser clock recovery, page projections, cached map, voice details, resource snapshot, polling intervals, "
              "remote jitter, release, link loss, stop, emergency, gamepad ownership, hidden/visible timers, password change and recovery")


asyncio.run(main())
