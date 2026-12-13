"""Exercises the release adapter and unchanged UMRS decision logic."""

import json
import math
from pathlib import Path

import autonomy
import pytest
from bus import Bus
from engine import Simulation
from server import Host


def test_umrs_mission_is_closed_loop(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    host = Host()
    try:
        host.command({"cmd": "reset", "scenario": "UMRS mission"})
        host.command({"cmd": "start"})
        for _ in range(600):
            host.advance()
        host.command({"cmd": "pause"})
        controller = host.sim.controller
        process = controller.process
        assert controller.calls == 300
        assert controller.perceptions == 179
        assert controller.feedback == 6 * 299 + 2 * 59
        assert host.sim.replay(21)["controller"]["key"] == "g"
        assert host.sim.replay(25)["controller"]["mode"] == "Excavate"
        assert host.sim.replay(25)["inputs"]["rpm"][4] == 0
        assert host.sim.replay(25)["sensors"]["perception"]["aruco_pos"]
        assert host.sim.replay(37)["controller"]["localization"].startswith("ARUCO")
        assert host.sim.replay(501)["controller"]["estimate"]["x"] > 0.5
        assert host.sim.phase in ("AutoTurn", "AutoDrive")
        assert host.sim.summary()["checks"]["A* navigation"]
        assert host.sim.soil.removed == 0
        assert host.sim.x > 1
        host.command({"cmd": "step"})
        assert controller.calls == 301
        assert (
            host.command({"cmd": "seek", "tick": 121})["replay"]["controller"]["tick"]
            == 120
        )
        path = host.command({"cmd": "export"})["file"]
        doc = json.loads(Path(path).read_bytes())
        assert doc["metadata"]["input_source"] == "UMRS"
        assert doc["input_schedule"] == []
        assert doc["summary"]["result"] == "INCOMPLETE"
        assert doc["summary"]["controller"]["cycles"] == 301
        assert doc["trace"][600]["can_frames"][-1]["data_hex"] == "FFFFFFFFFFFFFFFF"
        host.command({"cmd": "start"})
        host.advance()
        host.command({"cmd": "stop"})
        assert process.poll() == 0
        host.command({"cmd": "reset", "scenario": "Stationary"})
        assert host.sim.controller is None
    finally:
        host.sim.close()


def test_simulated_clock_and_turn():
    traces = []
    for rate in (0.25, 10):
        h = Host()
        try:
            h.command({"cmd": "reset", "scenario": "UMRS turn"})
            h.command({"cmd": "rate", "rate": rate})
            h.command({"cmd": "start"})
            while h.state == "running":
                h.advance()
                if rate == 10 and h.sim.tick == 83:
                    h.command({"cmd": "pause"})
                    h.command({"cmd": "step"})
                    h.command({"cmd": "start"})
            report = h.sim.summary()
            assert report["result"] == "PASS"
            assert h.sim.controller.process is None
            assert 80 < math.degrees(h.sim.yaw) - 90 < 90
            assert h.sim.bus.rpm == [0] * 5
            traces.append(report["trace_sha256"])
        finally:
            h.sim.close()
    assert traces[0] == traces[1]


def test_rust_actuator_feedback():
    s = Simulation("UMRS excavate")
    try:
        while not s.done:
            s.step()
        assert s.summary()["result"] == "PASS"
        assert 5 < s.soil.load < 10 and s.depth < 0.5
        assert s.replay(40)["inputs"]["rpm"][4] == -1120
    finally:
        s.close()


def test_missing_adapter_never_substitutes_script(monkeypatch, tmp_path):
    monkeypatch.setattr(autonomy, "executable", lambda: tmp_path / "missing")
    h = Host()
    try:
        h.command({"cmd": "reset", "scenario": "UMRS mission"})
        with pytest.raises(ValueError, match="adapter missing"):
            h.command({"cmd": "step"})
        assert h.state == "stopped" and h.sim.tick == h.sim.bus.count == 0
        assert h.sim.summary()["result"] == "FAIL"
        h.command({"cmd": "reset", "scenario": "Full cycle"})
        h.command({"cmd": "step"})
        assert h.sim.tick == 1
    finally:
        h.sim.close()


def test_corrupt_motor_batch_is_atomic():
    bus = Bus()
    bus.command(0, [-160, -160, 160, 160, 0], 0, 0)
    batch = [[int(f["id"], 16), list(bytes.fromhex(f["data_hex"]))] for f in bus.frames]
    target = Bus()
    with pytest.raises(ValueError):
        target.receive(0, batch[:-1])
    batch[2][1][-1] = 0
    with pytest.raises(ValueError):
        target.receive(0, batch)
    assert target.count == 0 and target.rpm == [0] * 5
