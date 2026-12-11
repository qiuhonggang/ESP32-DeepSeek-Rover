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
        hold_started = asyncio.Event()
        started = monotonic()
        config = dict(speed=180, volume=28, stop_cm=20, wifi_limit=4, wifi_networks=[],
                      polarity=[1]*4, wake_options=["你好"], wake_choice=0)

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
            stamp = lambda: {"X-Rover-Time": str(int(5000 + (monotonic() - started)*1000))}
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
            name = "map_first" if view == "map" and "map_id" not in params else view
            await req.fulfill(json=fixtures[name], headers=stamp())

        await page.route("**/*", route)
        await page.goto("http://rover.test/")
        await page.locator("#key").fill("123456")
        await page.locator("#login button").click()
        await expect(page.locator("#drive_nav")).not_to_have_text("等待导航状态")
        await expect(page.locator("#drive_gate")).to_have_text("无回波 · 允许前进")
        assert calls[0][0] == "drive"
        fixtures["voice"].update(clock=False, clock_timed_out=True, key_set=True)
        await page.locator("#tab-voice").click()
        await expect(page.locator("#mic_left")).to_have_text("0 RMS")
        await expect(page.locator("#cloud")).to_contain_text("公网校时超时")
        await page.locator("#set_clock").click()
        await expect(page.locator("#set_clock")).to_be_hidden()
        await expect(page.locator("#cloud")).to_have_text("就绪")
        await page.locator("#voice_details summary").click()
        await expect(page.locator("#audio_io")).to_contain_text("口令队列溢出 7 次")
        fixtures["voice_detail"].update(wake_ready=True, unseparated_wakes=4, wake_cue=3)
        await expect(page.locator("#wake")).to_contain_text("WakeNet 命中 4 次 · 提示音入队 3 次")
        fixtures["voice_detail"]["key_set"] = True
        fixtures["voice_detail"]["cloud"].update(phase="flash_stream_timeout")
        await expect(page.locator("#cloud")).to_have_text("Flash 长时间没有返回新文字")
        fixtures["voice_detail"]["cloud"].update(phase="tts_stream_incomplete", tts_path="deepseek_http", tts_retried=True)
        await expect(page.locator("#cloud")).to_contain_text("语音流未完整返回")
        await expect(page.locator("#stream_timings")).to_contain_text("已尝试 HTTP 重新播报")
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
        hands_free = page.get_by_role("checkbox", name="近距离免唤醒")
        every_turn = page.get_by_role("checkbox", name="每句话都要唤醒（多人环境）")
        name_mode = page.get_by_role("checkbox", name="叫名字模式")
        await expect(hands_free).not_to_be_checked()
        await every_turn.check()
        await hands_free.check()
        await expect(every_turn).not_to_be_checked()
        await name_mode.check()
        await expect(hands_free).not_to_be_checked()
        await expect(page.get_by_role("checkbox", name="播报时可直接开口打断")).to_be_disabled()
        await every_turn.check()
        await expect(name_mode).not_to_be_checked()
        await every_turn.uncheck()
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
        # The rover can take the physical gamepad while the modal is open.
        fixtures["remote"]["nav"].update(mode="remote", remote="gamepad")
        await page.evaluate("refresh()")
        await expect(forward).to_be_disabled()
        await expect(page.locator("#remote_state")).to_contain_text("手柄控制中")
        await page.locator("#close_remote").click()
        await page.wait_for_function("!pending && !remoteDialog.open")
        assert {c["cmd"] for c in commands} >= {"remote_start", "remote_keep", "remote_stop", "emergency", "stop"}
        assert len({c["session"] for c in commands if c["cmd"].startswith("remote_")}) == 1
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
        await browser.close()
        print("PASS Chrome: browser clock recovery, page projections, cached map, voice details, resource snapshot, polling intervals, "
              "slow status during remote renew/release, stop, emergency, gamepad ownership, hidden/visible timers, password change and recovery")


asyncio.run(main())
