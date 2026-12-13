"""Independent acceptance tests for the offline simulation."""

import hashlib
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import pytest
from bus import Bus
from engine import Simulation, manual
from server import Host
from world import Terrain, contact, fixture, layout, perception, randomize


def test_rust_integrity():
    src = Path(__file__).resolve().parents[2] / "UMRS" / "src"
    for path, expected in [
        ("main.rs", "8f0ea106c938f1eed27dd5b72401ce1c59466f6b9180e35bc1439a1057c67623"),
        (
            "planner.rs",
            "6edf4b7be5c7b3c275596a2f78a7901d83ad36f0d1c1838b0c2f29e778158cf7",
        ),
    ]:
        assert (
            hashlib.sha256(
                (src / path).read_bytes().replace(b"\r\n", b"\n")
            ).hexdigest()
            == expected
        )


def test_can():
    bus = Bus()
    bus.command(0, [-160, -160, 160, 160, 0], -127, 64)
    bus.feedback(10, 1, 532, -5, [90, -1, 0])
    assert [f["id"] for f in bus.frames] == [
        "02050481",
        "02050482",
        "02050483",
        "02050484",
        "02050485",
        "00100001",
        "02052C80",
        "02051841",
        "02051842",
        "02051843",
        "02051844",
        "02051845",
        "02051881",
        "00200001",
        "00200002",
    ]
    assert all(f["extended"] for f in bus.frames)
    assert [f["data_hex"] for f in bus.frames] == [
        "000020C300000001",
        "000020C300000001",
        "0000204300000001",
        "0000204300000001",
        "0000000000000001",
        "81FF400000000000",
        "FFFFFFFFFFFFFFFF",
        "000020C300000000",
        "000020C300000000",
        "0000204300000000",
        "0000204300000000",
        "0000000000000000",
        "0000803F00000000",
        "14020000A0C0",
        "28239CFF0000",
    ]
    bus.watchdog(100)
    assert bus.act == -127
    bus.watchdog(101)
    assert (bus.act, bus.belt) == (0, 0)


@pytest.mark.parametrize("scenario", ["Stationary", "Straight line", "Rotation"])
def test_ideal(scenario):
    s = Simulation(scenario)
    for _ in range(s.limit):
        s.step()
    assert s.summary()["result"] == "PASS"
    assert s.replay(1)["tick"] == 1
    s.close()


def test_cycle_and_json(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    s = Simulation()
    for _ in range(s.limit):
        s.step()
    exported = Path(s.export())
    assert exported.parent == tmp_path / "sim_test"
    doc = json.loads(exported.read_bytes())
    assert list(doc)[-1] == "summary"
    assert doc["summary"]["result"] == "PASS"
    assert doc["initial_state"]["sensors"]["rpm"] == [0] * 5
    assert len(doc["trace"]) == 14400
    original = Terrain(fixture()).h
    height = original.copy()
    frames = 0
    for tick, row in enumerate(doc["trace"], 1):
        assert row["tick"] == tick and row["time_us"] == tick * 10000
        for frame in row["can_frames"]:
            assert frame["sequence"] == frames
            frames += 1
        if row["terrain_patch"]:
            i, j, w, h, delta = row["terrain_patch"]
            height[j : j + h, i : i + w] += delta
    assert frames == 96480
    np.testing.assert_array_equal(height, s.soil.h)
    assert np.maximum(original - height, 0).sum() * 0.1 == pytest.approx(20)
    assert (height - original)[45:135, 428:648].sum() * 0.1 == pytest.approx(20)
    assert doc["trace"][7299]["pose"]["x"] == pytest.approx(5.38)
    assert doc["trace"][7299]["material"]["load_l"] == pytest.approx(20)
    assert doc["summary"]["distance_m"] == pytest.approx(8.76)
    assert doc["summary"]["contacts"] == 0
    assert doc["summary"]["camera_samples"] == 4320
    s.close()
    # Irregular read-only polling and speed changes cannot affect physics.
    host = Host()
    host.command({"cmd": "start"})
    for tick in range(host.sim.limit):
        if tick % 73 == 0:
            host.command({"cmd": "rate", "rate": 10 if tick % 2 else 0.25})
            host.snapshot()
        host.advance()
    assert doc["summary"]["trace_sha256"] == host.sim.summary()["trace_sha256"]
    host.sim.close()


def test_perception():
    items = layout([{"kind": "rock", "x": 2.5, "z": 0.9, "r": 0.2}])
    hist = deque(maxlen=5)
    for i in range(3):
        msg = perception(1, 0.9, math.pi / 2, items, hist)
        assert bool(msg["obstacles"]) == (i == 2)
    assert msg["aruco_pos"] == pytest.approx([0.0, 0.0, 1.0, math.pi / 2])
    assert msg["localization_mode"] == "ARUCO_LOCKED"
    assert perception(1, 0.9, 0, items, hist)["aruco_pos"] == []
    assert perception(3, 0.9, math.pi / 2, items, hist)["aruco_pos"] == []


def test_arena():
    assert randomize(8) == randomize(8) != randomize(9)
    assert len(randomize(108)) == 6
    for x, z in [(1, 0.9), (3.5, 2.5), (0.1, 2.1), (5.1, 0.9)]:
        with pytest.raises(ValueError):
            layout([{"kind": "rock", "x": x, "z": z, "r": 0.2}])
    assert contact(3.6, 2.6, 0.1, []) == "column"
    assert contact(0.5, 0.5, 0, []) == "perimeter"
    assert contact(3, 2, 0, fixture()) == "rock-0"


def test_host_and_manual(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    h = Host()
    h.command({"cmd": "reset", "scenario": "Manual"})
    h.command({"cmd": "start"})
    h.command({"cmd": "controls", "keys": ["w"]})
    for _ in range(100):
        h.advance()
    assert h.sim.x == pytest.approx(1.034910948)
    assert manual("adws")["rpm"] == [0] * 5
    assert manual("q")["rpm"][4] == -1120
    assert manual("e")["belt"] == -127
    assert manual("qe")["belt"] == 0
    with pytest.raises(ValueError):
        h.command({"cmd": "reset"})
    h.command({"cmd": "pause"})
    assert not h.sim.keys
    assert h.command({"cmd": "seek", "tick": 1})["replay"]["tick"] == 1
    h.command({"cmd": "step"})
    h.command({"cmd": "stop"})
    data = json.loads(Path(h.command({"cmd": "export"})["file"]).read_bytes())
    assert len(data["trace"]) == 101
    assert data["summary"]["result"] == "MANUAL"
    h.sim.close()


def test_penalty_and_failure():
    s = Simulation("Manual", layout([{"kind": "rock", "x": 2.9, "z": 0.9, "r": 0.15}]))
    s.keys = {"w"}
    for _ in range(4400):
        s.step()
    assert s.contacts_count == 1 and s.penalty == 50
    assert s.x < 2.41
    s.close()


def test_illegal_dig_and_empty_discharge():
    soil = Terrain([])
    events = []
    assert soil.transfer(3, 0.9, math.pi / 2, 1, events, 12) is None
    assert events == ["dig outside excavation"]
    assert soil.transfer(5, 0.9, 0, -1, events, 0) is None
    assert soil.deposited == 0


def test_live_export_seek_and_reset(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    host = Host()
    host.command({"cmd": "start"})
    for _ in range(1000):
        host.advance()
    saved = Path(host.command({"cmd": "export"})["file"])
    assert host.state == "running"
    doc = json.loads(saved.read_bytes())
    assert doc["summary"]["result"] == "INCOMPLETE"
    assert doc["summary"]["checks"]["terrain balance"]
    host.command({"cmd": "pause"})
    assert host.command({"cmd": "seek", "tick": 500})["replay"]["soil"] == []
    dug = host.command({"cmd": "seek", "tick": 1000})["replay"]
    assert len(dug["soil"]) == 1
    assert dug["soil"][0][2] == pytest.approx(-20 / 176.4)
    host.command({"cmd": "step"})
    newer = Path(host.command({"cmd": "export"})["file"])
    assert newer != saved
    assert json.loads(newer.read_bytes())["trace"][:-1] == doc["trace"]
    old = host.sim
    with pytest.raises(ValueError):
        host.command(
            {"cmd": "reset", "items": [{"kind": "rock", "x": 1, "z": 1, "r": 0.2}]}
        )
    assert old is host.sim and not old.trace.closed
    host.command({"cmd": "reset", "randomize": True, "seed": 42})
    assert old.trace.closed and host.sim.items == randomize(42)
    host.sim.close()


def test_yaw_wrap_and_terrain_signals():
    sim = Simulation("Manual")
    sim.yaw = math.pi - 0.0001
    sim.keys = {"d"}
    for _ in range(10):
        sim.step()
    assert -180 < sim.angles[0] < -179
    assert sim.bus.frames[-1]["values"][0] == int(sim.angles[0] * 100)
    sim.close()
    sim = Simulation(
        "Manual", [{"kind": "crater", "x": 2.9, "z": 0.9 + 1.06625 / 2, "r": 0.22}]
    )
    sim.keys = {"w"}
    for _ in range(4700):
        sim.step()
    assert sim.contacts_count == 1
    assert sim.angles[1] < -8 and sim.angles[2] < -4
    sim.close()
