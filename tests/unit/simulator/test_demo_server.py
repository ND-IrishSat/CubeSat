import json
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from simulator.server import MODES, SCENARIOS, SPEEDS, SUBMODES, DemoService, make_server  # noqa: E402


@pytest.fixture
def running(tmp_path):
    service = DemoService(preset="normal", speed=100.0, running=True, log_dir=tmp_path)
    server = make_server(service, "127.0.0.1", 0, serve_static=False)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    service.start()
    yield service, f"http://127.0.0.1:{server.server_address[1]}"
    server.shutdown()
    server.server_close()
    service.stop()


def get(url):
    with urllib.request.urlopen(url, timeout=5) as response:
        return response.status, response.headers, response.read()


def post(url, payload, origin=None):
    request = urllib.request.Request(url, data=json.dumps(payload).encode(), method="POST")
    if origin:
        request.add_header("Origin", origin)
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read())
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read())


def test_config_describes_the_demo(running):
    _, base = running
    config = json.loads(get(base + "/api/config")[2])
    assert config["name"] == "SHAMROCK" and config["speeds"] == [10, 50, 100, 250, 500] == [int(v) for v in SPEEDS]
    assert [m["key"] for m in config["modes"]] == ["BOOT", "DETUMBLE", "ORIENT_TRANSITION", "OPERATIONAL", "SAFE"]
    assert [m["key"] for m in config["submodes"]] == [m["key"] for m in SUBMODES]
    assert [s["name"] for s in config["scenarios"]] == ["normal", "detumble", "operational"] == [s["name"] for s in SCENARIOS]
    assert MODES == config["modes"]
    assert config["station"]["name"] == "Notre Dame" and len(config["spacecraft"]["wheel_axes_body"]) == 3


def test_stream_frames_advance_and_carry_the_views_data(running):
    _, base = running
    frames = []
    with urllib.request.urlopen(base + "/api/stream", timeout=5) as response:
        assert response.headers["Content-Type"] == "text/event-stream"
        deadline = time.time() + 5.0
        while len(frames) < 6 and time.time() < deadline:
            line = response.readline().decode()
            if line.startswith("data: "):
                frames.append(json.loads(line[6:]))
    assert len(frames) == 6 and frames[-1]["t"] > frames[0]["t"]
    f = frames[-1]
    assert f["mode"] in ("BOOT", "DETUMBLE") and f["submode"] is None and f["q_target"] is None and f["err_deg"] is None
    assert f["scenario"] == "normal" and f["stable"] is False and isinstance(f["torquers_on"], bool)
    for key in ("r_eci", "sun_eci", "station_eci", "wheel_rpm", "q"):
        assert len(f[key]) in (3, 4)
    assert 450 < f["alt_km"] < 550 and -90 <= f["lat_deg"] <= 90


def test_commands_change_the_run(running):
    service, base = running
    assert post(base + "/api/command", {"cmd": "pause"}) == (200, {"ok": True})
    t = service.frame_json()["t"]
    time.sleep(0.2)
    assert service.frame_json()["t"] == t
    assert post(base + "/api/command", {"cmd": "speed", "value": 10})[0] == 200
    assert service.speed == 10.0
    assert service.frame_json()["dt"] == 0.1
    assert post(base + "/api/command", {"cmd": "speed", "value": 250})[0] == 200
    assert service.frame_json()["dt"] == 0.25  # the bigger step that lets 250x keep up
    assert post(base + "/api/command", {"cmd": "speed", "value": 500})[0] == 200
    assert service.frame_json()["dt"] == 0.5
    assert post(base + "/api/command", {"cmd": "speed", "value": 10})[0] == 200
    assert post(base + "/api/command", {"cmd": "scenario", "value": "operational"})[0] == 200
    frame = service.frame_json()
    assert frame["scenario"] == "operational" and frame["mode"] == "OPERATIONAL" and frame["submode"] is not None
    share = frame["orbit_share_pct"]
    assert share and abs(sum(share.values()) - 100.0) < 0.5  # shares of the time run so far add up
    for bad in ({"cmd": "speed", "value": 2}, {"cmd": "scenario", "value": "tour"}, {"cmd": "warp"}, {"value": 1}):
        status, body = post(base + "/api/command", bad)
        assert status == 400 and body["ok"] is False


def test_commands_from_other_sites_are_refused(running):
    service, base = running
    status, body = post(base + "/api/command", {"cmd": "pause"}, origin="https://example.com")
    assert status == 403 and service.running


def test_recording_memory_disk_and_export(running, tmp_path):
    service, base = running
    deadline = time.time() + 5.0
    while service.frame_json()["rows"] < 3 and time.time() < deadline:
        time.sleep(0.05)
    assert post(base + "/api/command", {"cmd": "mark", "value": "hello  there"})[0] == 200
    assert post(base + "/api/command", {"cmd": "disk", "value": True})[0] == 200
    path = Path(service.frame_json()["log_path"])
    assert path.parent == tmp_path
    time.sleep(0.5)
    post(base + "/api/command", {"cmd": "pause"})  # stop new rows so memory and disk can be compared
    time.sleep(0.1)
    post(base + "/api/command", {"cmd": "disk", "value": False})
    status, headers, body = get(base + "/api/export.csv")
    text = body.decode()
    assert status == 200 and "attachment" in headers["Content-Disposition"]
    assert text.splitlines()[0].startswith("t,mode,reason,event,")
    assert "BOOT" in text or "DETUMBLE" in text
    assert "hello there" in text
    assert path.read_text() == text


def test_unknown_routes_are_404(running):
    _, base = running
    for path in ("/api/nope", "/index.html"):
        with pytest.raises(urllib.error.HTTPError) as caught:
            get(base + path)
        assert caught.value.code == 404


def test_sim_thread_holds_the_lock_one_tick_at_a_time(tmp_path):
    """A reader waits at most about one tick for the newest frame, not a batch."""
    service = DemoService(preset="normal", speed=250.0, running=True, log_dir=tmp_path)
    tick = service.loop.tick

    def slow_tick():
        time.sleep(0.02)
        return tick()

    service.loop.tick = slow_tick
    service.start()
    try:
        time.sleep(0.3)  # let debt build so the loop has many ticks to do
        waits = []
        for _ in range(15):
            start = time.monotonic()
            service.frame_json()
            waits.append(time.monotonic() - start)
            time.sleep(0.013)
    finally:
        service.stop()
    # Twenty ticks under one hold would be about 0.4 s; one tick is about 0.02 s.
    # The margin is wide because a loaded machine can delay any thread.
    assert max(waits) < 0.2


def test_stream_keeps_its_rate_when_frames_are_slow_to_build(running, monkeypatch):
    service, base = running
    build = service.frame_json

    def slow_frame():
        time.sleep(0.02)
        return build()

    monkeypatch.setattr(service, "frame_json", slow_frame)
    arrivals = []
    with urllib.request.urlopen(base + "/api/stream", timeout=5) as response:
        while len(arrivals) < 32:
            if response.readline().decode().startswith("data: "):
                arrivals.append(time.monotonic())
    gaps = sorted(b - a for a, b in zip(arrivals[1:], arrivals[2:]))
    median = gaps[len(gaps) // 2]
    # Paced at 30 Hz (33 ms) on a fixed schedule; sleeping a full period after
    # each 20 ms build would give about 53 ms. The median ignores the odd late
    # wake-up on a loaded machine.
    assert median < 0.045
