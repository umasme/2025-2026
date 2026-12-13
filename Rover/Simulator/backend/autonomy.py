"""Tick-synchronized, simulator-only UMRS child process. No device fallback."""

import json
import math
import queue
import subprocess
import sys
import threading
from pathlib import Path

# Menu key and maximum simulation length in 10 ms ticks.
MODES = {
    "UMRS mission": ("g", 90000),
    "UMRS turn": ("1", 6000),
    "UMRS excavate": ("7", 18000),
}
START_TICK = 20  # wait for initial motor, IMU and actuator feedback


def executable():
    name = "umrs-sim.exe" if sys.platform == "win32" else "umrs-sim"
    if getattr(sys, "frozen", False):
        return Path(sys.executable).parent / name
    return Path(__file__).resolve().parents[1] / "adapter" / "target" / "release" / name


def read_responses(stream, replies):
    try:
        with stream:
            for line in stream:
                replies.put(line)
    finally:
        replies.put(None)


class Controller:
    def __init__(self, scenario):
        self.scenario = scenario
        self.process = None
        self.replies = queue.Queue()
        self.state = {}
        self.transitions = []
        self.calls = self.perceptions = self.feedback = 0
        self.reason = None
        self.peak_error = 0.0

    def start(self):
        binary = executable()
        if not binary.is_file():
            raise ValueError(
                "UMRS adapter missing. Build adapter/Cargo.toml in release mode or extract the full Windows package."
            )
        self.process = subprocess.Popen(
            [str(binary)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            creationflags=subprocess.CREATE_NO_WINDOW if sys.platform == "win32" else 0,
        )
        threading.Thread(
            target=read_responses, args=(self.process.stdout, self.replies), daemon=True
        ).start()

    def close(self):
        proc, self.process = self.process, None
        if proc is None:
            return
        try:
            proc.stdin.close()
        except OSError:
            pass
        try:
            proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    def cycle(self, tick, bus, previous, perception, x, z):
        if self.process is None:
            self.start()
        feedback = [
            [int(f["id"], 16), list(bytes.fromhex(f["data_hex"]))]
            for f in previous
            if f["direction"] == "feedback"
        ]
        key = MODES[self.scenario][0] if tick == START_TICK else None
        request = {
            "tick": tick,
            "key": key,
            "feedback": feedback,
            "perception": json.dumps(perception, allow_nan=False)
            if perception is not None
            else None,
        }
        try:
            self.process.stdin.write(
                json.dumps(request, allow_nan=False).encode() + b"\n"
            )
            self.process.stdin.flush()
            raw = self.replies.get(timeout=5)
            if not raw:
                raise ValueError("UMRS exited before responding")
            reply = json.loads(raw)
            if reply["version"] != 1 or reply["tick"] != tick:
                raise ValueError("Unexpected UMRS version or tick")
            estimate = reply["estimate"]
            error = math.hypot(estimate["x"] - x, estimate["z"] - z)
            if not math.isfinite(error) or not math.isfinite(estimate["yaw"]):
                raise ValueError("Invalid UMRS pose")
            mode = reply["mode"] or "Initializing"
            command = bus.receive(tick, reply.pop("frames"))
        except queue.Empty as exc:
            raise ValueError("UMRS timed out after 5 seconds") from exc
        except (KeyError, IndexError, TypeError, OverflowError) as exc:
            raise ValueError("Malformed UMRS response") from exc
        self.calls += 1
        self.feedback += len(feedback)
        self.perceptions += int(perception is not None)
        self.peak_error = max(self.peak_error, error)
        if mode != self.state.get("mode"):
            self.transitions.append({"tick": tick, "mode": mode})
        self.state = dict(reply, mode=mode, error_m=error, key=key)
        if tick >= START_TICK + 12 and mode in ("Manual", "MissionComplete"):
            self.reason = reply["status"] or mode
        return command

    def report(self):
        return {
            "cycles": self.calls,
            "feedback_frames_sent": self.feedback,
            "perception_messages_sent": self.perceptions,
            "transitions": self.transitions,
            "peak_position_error_m": self.peak_error,
            "end_reason": self.reason,
            "last": self.state,
        }

    def checks(self, tick):
        modes = {change["mode"] for change in self.transitions}
        checks = {
            "UMRS cadence": self.calls == (tick + 1) // 2,
            "motor feedback sent": self.feedback > 0,
            "perception sent": self.perceptions > 0,
        }
        if self.scenario == "UMRS mission":
            checks["A* navigation"] = bool(modes & {"AutoTurn", "AutoDrive"})
            checks["mission complete"] = "MissionComplete" in modes
        elif self.scenario == "UMRS turn":
            checks["turn complete"] = self.reason == "TEST TURN COMPLETE"
        else:
            checks["excavation complete"] = self.reason == "[TEST] EXCAVATION COMPLETE"
        return checks
