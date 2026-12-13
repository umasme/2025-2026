"""Run the packaged Python and Rust workers through the actual GUI protocol."""

import json
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path

from validate import verify


def require(condition, message):
    if not condition:
        raise ValueError(message)


def run(executable):
    with subprocess.Popen(
        [str(executable.resolve(strict=True))],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    ) as proc:
        inbox = queue.Queue()

        def read():
            for line in proc.stdout:
                inbox.put(line)
            inbox.put(None)

        threading.Thread(target=read, daemon=True).start()

        def receive(until):
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                try:
                    raw = inbox.get(timeout=10)
                except queue.Empty as exc:
                    raise TimeoutError("Worker stopped responding") from exc
                require(raw, "Unexpected worker exit")
                msg = json.loads(raw)
                require(msg["type"] != "error", msg.get("error"))
                if until(msg):
                    return msg
            raise TimeoutError("Expected simulator state was never reached")

        number = 0

        def command(cmd, **params):
            nonlocal number
            number += 1
            proc.stdin.write(
                json.dumps({"cmd": cmd, "request": number, **params}).encode() + b"\n"
            )
            proc.stdin.flush()
            return receive(lambda m: m.get("request") == number and m["type"] == "ack")

        try:
            require(
                receive(lambda m: m["type"] == "ready")["scenario"] == "Full cycle",
                "Wrong default",
            )
            command("rate", rate=10)
            command("reset", scenario="UMRS turn")
            command("start")
            receive(lambda m: m["tick"] >= 100)
            paused = command("pause")
            require(paused["state"] == "paused", "Could not pause")
            require(command("step")["tick"] == paused["tick"] + 1, "Single tick failed")
            command("start")
            turn = receive(lambda m: m["state"] == "completed")
            require(turn["checks"]["result"] == "PASS", "Turn failed")
            path = Path(command("export")["file"])
            require(
                path.parent.resolve() == (Path.cwd() / "sim_test").resolve(),
                "Wrong export directory",
            )
            require(verify(path) == "PASS", "Turn export failed")
            command("reset", scenario="UMRS mission")
            command("start")
            receive(lambda m: m["tick"] >= 5100 or m["state"] == "completed")
            mission = command("stop")
            report = mission["checks"]["controller"]
            states = {v["mode"] for v in report["transitions"]}
            require(
                {"Excavate", "AutoTurn", "AutoDrive"} <= states,
                "Missing autonomous state transitions",
            )
            require(
                report["feedback_frames_sent"] > 0
                and report["perception_messages_sent"] > 0,
                "Missing feedback",
            )
            require(
                mission["checks"]["result"] == "INCOMPLETE",
                "Stopped mission should be incomplete",
            )
            require(command("shutdown")["state"] == "offline", "Shutdown failed")
            require(proc.wait(timeout=5) == 0, "Worker exit failed")
            print("PASS  Packaged turn, export, planner navigation and shutdown")
        finally:
            if proc.poll() is None:
                proc.stdin.close()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(
            "Usage: python examples/check_worker.py <RoverSimulationEngine executable>"
        )
    run(Path(sys.argv[1]))
