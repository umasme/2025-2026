"""Line-delimited JSON process protocol. stdout is reserved for the Flutter client."""

import json
import queue
import sys
import threading
import time

from autonomy import MODES
from engine import DT, SCHEDULES, Simulation
from world import GEOMETRY, ROVER, fixture, randomize


class Host:
    def __init__(self):
        self.sim = Simulation()
        self.state = "ready"
        self.rate = 1.0
        self.seq = 0

    def snapshot(self, kind="snapshot", **extra):
        s = self.sim
        self.seq += 1
        return dict(
            version=1,
            type=kind,
            seq=self.seq,
            run=s.id,
            state=self.state,
            rate=self.rate,
            scenario=s.scenario,
            scenarios=[*SCHEDULES, *MODES],
            controller=s.controller.state if s.controller else None,
            tick=s.tick,
            limit=s.limit,
            phase=s.phase,
            pose=s.pose(),
            speed=s.speed,
            material=s.soil.levels(),
            sensors=s.sensors(),
            frames=s.last_frames,
            items=s.items,
            soil=[[*key, h] for key, h in s.surface.items()],
            seed=s.seed,
            path=s.path[:: max(1, len(s.path) // 400)],
            geometry=GEOMETRY,
            rover=ROVER,
            checks=s.summary()
            if self.state in ("completed", "stopped", "paused")
            else None,
            count=s.bus.count,
            contacts=s.contacts_count,
            events=s.events[-6:],
            **extra,
        )

    def command(self, msg):
        action = msg["cmd"]
        s = self.sim
        if action == "shutdown":
            self.state = "offline"
        elif action == "reset":
            if self.state == "running":
                raise ValueError("Pause before resetting")
            which = msg.get("scenario", s.scenario)
            seed = int(msg.get("seed", s.seed))
            items = msg.get("items", s.items)
            if msg.get("randomize"):
                items = randomize(seed)
            elif msg.get("default"):
                items, seed = fixture(), 2027
            self.sim = Simulation(which, items, seed)
            s.close()
            self.state = "ready"
        elif action == "start" and self.state in ("ready", "paused"):
            self.state = "running"
        elif action == "pause" and self.state == "running":
            s.keys.clear()
            self.state = "paused"
        elif action == "step" and self.state in ("ready", "paused"):
            self.state = "paused"
            self.advance()
        elif action == "stop" and self.state in ("running", "paused"):
            s.keys.clear()
            self.state = "stopped"
            s.disconnect()
        elif action == "controls" and s.scenario == "Manual":
            s.keys = set(msg["keys"]) if self.state == "running" else set()
        elif action == "rate" and msg["rate"] in (0.1, 0.25, 0.5, 1, 2, 5, 10):
            self.rate = msg["rate"]
        elif action == "export":
            return {"file": s.export()}
        elif action == "seek" and self.state != "running":
            return {"replay": s.replay(int(msg["tick"]))}
        else:
            raise ValueError(f"{action} unavailable while {self.state}")
        return {}

    def advance(self):
        try:
            self.sim.step()
        except (OSError, ValueError) as exc:
            self.state = "stopped"
            if self.sim.controller:
                self.sim.controller.reason = f"Controller error: {exc}"
            self.sim.disconnect()
            raise
        if self.sim.done:
            self.sim.disconnect()
            self.state = "completed"


def read_commands(inbox):
    for line in sys.stdin:
        inbox.put(line)
        # Don't block a daemon reader in the buffered stream at interpreter exit.
        try:
            command = json.loads(line)
            if isinstance(command, dict) and command.get("cmd") == "shutdown":
                return
        except ValueError:
            continue
    inbox.put('{"cmd":"shutdown"}')


def emit(data):
    print(json.dumps(data, allow_nan=False, separators=(",", ":")), flush=True)


def serve():
    host = Host()
    inbox = queue.Queue()
    threading.Thread(target=read_commands, args=(inbox,), daemon=True).start()
    emit(host.snapshot("ready"))
    due = last = time.monotonic()
    try:
        while host.state != "offline":
            timeout = (
                max(0.0, due - time.monotonic()) if host.state == "running" else None
            )
            try:
                line = inbox.get(timeout=timeout)
            except queue.Empty:
                try:
                    host.advance()
                except (OSError, ValueError) as exc:
                    emit(host.snapshot("error", error=str(exc)))
                    continue
                due += DT / host.rate
                now = time.monotonic()
                if now - last >= 1 / 30 or host.state == "completed":
                    emit(host.snapshot())
                    last = now
                continue
            request = None
            try:
                msg = json.loads(line)
                if not isinstance(msg, dict):
                    raise TypeError("Expected command object")
                request = msg.get("request")
                extra = host.command(msg)
                if msg["cmd"] in ("start", "rate", "export"):
                    due = time.monotonic() + DT / host.rate
                emit(host.snapshot("ack", request=request, **extra))
            except (OSError, KeyError, ValueError, TypeError, OverflowError) as err:
                emit(host.snapshot("error", request=request, error=str(err)))
    finally:
        host.sim.close()


if __name__ == "__main__":
    serve()
