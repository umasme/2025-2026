"""Fixed-step physics. Only the host knows about wall time or interactive pacing."""

import json
import os
import tempfile
from collections import deque
from datetime import UTC, datetime
from hashlib import sha256
from math import atan2, cos, degrees, hypot, pi, sin
from pathlib import Path
from uuid import uuid4

from autonomy import MODES, START_TICK, Controller
from bus import Bus
from world import GEOMETRY, ROVER, Terrain, contact, fixture, inside, layout, perception

DT = 0.01
MPS_PER_RPM = 2 * pi * ROVER["radius"] / (60 * ROVER["gear"])
TRAVEL = 0.073 / MPS_PER_RPM


# Each segment ends at the specified exclusive tick. All inputs are raw devices.
def inputs(v=0, turn=0, dig=0, act=0, belt=0):
    return {
        "rpm": [-v - turn, -v - turn, v - turn, v - turn, dig],
        "actuator": act,
        "belt": belt,
    }


SCHEDULES = {
    "Full cycle": [
        (200, "Initialize", inputs()),
        (500, "Lower tool", inputs(act=127)),
        (1000, "Excavate", inputs(dig=-1120, belt=-127)),
        (1300, "Retract", inputs(act=-127)),
        (7300, "Traverse", inputs(TRAVEL)),
        (8160, "Deposit", inputs(belt=-127)),
        (14160, "Return", inputs(-TRAVEL)),
        (14400, "Settle", inputs()),
    ],
    "Straight line": [
        (200, "Idle", inputs()),
        (1200, "Forward", inputs(160)),
        (1400, "Stop", inputs()),
        (2400, "Reverse", inputs(-160)),
        (2600, "Settle", inputs()),
    ],
    "Rotation": [
        (1000, "Right", inputs(turn=160)),
        (2000, "Left", inputs(turn=-160)),
        (2100, "Settle", inputs()),
    ],
    "Stationary": [(500, "Hold", inputs())],
    "Manual": [(90000, "Manual", inputs())],
}


def encode(value):
    return json.dumps(
        value, allow_nan=False, sort_keys=True, separators=(",", ":")
    ).encode()


def manual(keys):
    drive = int("w" in keys) - int("s" in keys)
    spin = int("d" in keys) - int("a" in keys)
    if "q" in keys and "e" in keys:
        return inputs()
    dig = "q" in keys
    return inputs(
        drive * 160,
        spin * 120,
        -1120 if dig else 0,
        127 if dig else -127,
        -127 if dig or "e" in keys else 0,
    )


class Simulation:
    def __init__(self, scenario="Full cycle", items=None, seed=2027):
        self.id = uuid4().hex
        self.scenario = scenario
        self.controller = Controller(scenario) if scenario in MODES else None
        self.schedule = [] if self.controller else SCHEDULES[scenario]
        self.limit = MODES[scenario][1] if self.controller else self.schedule[-1][0]
        self.pending_camera = None
        self.items = fixture() if items is None else layout(items)
        self.seed = seed
        self.bus = Bus()
        self.soil = Terrain(self.items)
        self.x, self.z, self.yaw = 1.0, 0.9, pi / 2
        self.tick = 0
        self.depth = self.belt = self.turns = self.distance = self.speed = self.peak = (
            0.0
        )
        self.history = deque(maxlen=5)
        self.camera = None
        self.contacts = set()
        self.events = []
        self.keys = set()
        self.phase = "Ready"
        self.command = inputs()
        self.angles = [90.0, 0.0, 0.0]
        self.path = [[self.x, self.z]]
        self.first = {
            "pose": self.pose(),
            "sensors": self.sensors(),
            "material": self.soil.levels(),
        }
        # Aggregate identical terrain changes for viewport rendering and seeking.
        self.patches = []
        self.surface = {}
        # The recording spans commands. The host closes it on reset and shutdown.
        self.trace = tempfile.TemporaryFile()  # noqa: SIM115
        self.digest = sha256()
        self.offsets = []
        self.last_frames = []
        self.checkpoints = {}
        self.camera_count = 0
        self.contacts_count = 0
        self.penalty = 0

    @property
    def done(self):
        return self.tick >= self.limit or bool(
            self.controller and self.controller.reason
        )

    def disconnect(self):
        if self.controller:
            self.controller.close()

    def close(self):
        self.disconnect()
        self.trace.close()

    def pose(self):
        return {"x": self.x, "z": self.z, "yaw": self.yaw}

    def sensors(self):
        return {
            "rpm": self.bus.rpm.copy(),
            "m1_turns": self.turns,
            "depth_cm": self.depth,
            "adc": int(42.73 * self.depth + 20),
            "belt_cm": round(self.belt * 844.27) / 844.27,
            "imu_deg": self.angles,
            "perception": self.camera,
        }

    def motion(self, events):
        m = self.bus.rpm
        left = -sum(m[:2]) * 0.5 * MPS_PER_RPM
        right = sum(m[2:4]) * 0.5 * MPS_PER_RPM
        v = (left + right) / 2
        delta = (left - right) * DT / ROVER["track"]
        heading = self.yaw + delta * 0.5
        x = self.x + v * sin(heading) * DT
        z = self.z + v * cos(heading) * DT
        yaw = (self.yaw + delta + pi) % (2 * pi) - pi
        collision = contact(x, z, yaw, self.items)
        contacts = set()
        if collision:
            contacts.add(collision)
            v = 0.0
        else:
            self.x, self.z, self.yaw = x, z, yaw
        self.turns += m[0] * DT / 60
        self.distance += abs(v) * DT
        self.speed = v
        self.peak = max(self.peak, abs(v))
        # Wheel contacts sample the terrain independently of motor rotation.
        h = []
        for f in (0.26, -0.26):
            for lateral in (-ROVER["track"] / 2, ROVER["track"] / 2):
                wx = self.x + sin(self.yaw) * f + cos(self.yaw) * lateral
                wz = self.z + cos(self.yaw) * f - sin(self.yaw) * lateral
                h.append(self.soil.h[int(wz * 100), int(wx * 100)])
                for i, o in enumerate(self.items):
                    if (
                        o["kind"] == "crater"
                        and hypot(wx - o["x"], wz - o["z"]) <= o["r"]
                    ):
                        contacts.add(f"crater-{i}")
        self.angles = [
            degrees(self.yaw),
            degrees(atan2(h[0] + h[1] - h[2] - h[3], 1.04)),
            degrees(atan2(h[0] + h[2] - h[1] - h[3], 2 * ROVER["track"])),
        ]
        for name in sorted(contacts - self.contacts):
            events.append(name)
            self.contacts_count += 1
            if "-" in name:
                o = self.items[int(name.split("-")[1])]
                if o["x"] >= 2.5 and not inside(
                    o["x"], o["z"], GEOMETRY["construction"]
                ):
                    self.penalty = min(
                        100, self.penalty + (50 if not self.penalty else 25)
                    )
        self.contacts = contacts

    def tools(self, events):
        self.depth = min(
            12.0,
            max(0.0, self.depth + self.bus.act / 127 * ROVER["actuator_cm_s"] * DT),
        )
        travel = self.bus.belt / 127 * ROVER["belt_cm_s"] * DT
        self.belt += travel
        if self.bus.rpm[4] < 0 and self.depth > 0 and travel < 0:
            litres = -travel * 0.8 * self.depth / 12
        elif self.bus.rpm[4] == 0 and travel < 0 and self.depth < 0.1:
            litres = travel * 0.5
        else:
            return None
        return self.soil.transfer(self.x, self.z, self.yaw, litres, events, self.depth)

    def step(self):
        t = self.tick
        if self.done:
            return
        previous, self.bus.frames = self.bus.frames, []
        events = []
        if self.controller and t % 2 == 0:
            self.command = self.controller.cycle(
                t, self.bus, previous, self.pending_camera, self.x, self.z
            )
            self.pending_camera = None
            self.phase = self.controller.state["mode"]
        elif t % 2 == 0:
            _, self.phase, self.command = next(
                segment for segment in self.schedule if t < segment[0]
            )
            if self.scenario == "Manual":
                self.command = manual(self.keys)
            self.bus.command(t, **self.command)
        self.bus.watchdog(t)
        self.motion(events)
        if self.controller and self.contacts:
            self.controller.reason = "Contact: " + ", ".join(sorted(self.contacts))
        patch = self.tools(events)
        self.tick += 1
        if self.controller and self.tick == self.limit and not self.controller.reason:
            self.controller.reason = "Simulation time limit reached"
        if patch:
            key = tuple(patch[:2])
            self.patches.append((self.tick, key, patch[-1]))
            self.surface[key] = self.surface.get(key, 0) + patch[-1]
        fresh = t * 30 // 100 != self.tick * 30 // 100
        if fresh:
            self.camera = perception(self.x, self.z, self.yaw, self.items, self.history)
            self.camera_count += 1
            if self.controller:
                self.pending_camera = self.camera
        sensors = self.sensors()
        self.bus.feedback(
            self.tick, self.turns, sensors["adc"], sensors["belt_cm"], self.angles
        )
        if self.bus.frames:
            self.last_frames = self.bus.frames
        if self.tick % 20 == 0:
            self.path.append([self.x, self.z])
        if self.tick in (500, 1000, 1200, 7300, 8160):
            self.checkpoints[self.tick] = {
                **self.pose(),
                **self.soil.levels(),
                "adc": sensors["adc"],
            }
        for event in events:
            if (
                not self.events
                or self.events[-1]["event"] != event
                or self.events[-1]["end"] < t
            ):
                self.events.append(
                    {"tick": self.tick, "end": self.tick, "event": event}
                )
            else:
                self.events[-1]["end"] = self.tick
        row = encode(
            {
                "tick": self.tick,
                "time_us": self.tick * 10000,
                "phase": self.phase,
                "inputs": self.command,
                **({"controller": self.controller.state} if self.controller else {}),
                "pose": self.pose(),
                "count": self.bus.count,
                "contacts": self.contacts_count,
                "speed": self.speed,
                "sensors": sensors,
                "camera_sample": fresh,
                "can_frames": self.bus.frames,
                "material": self.soil.levels(),
                "terrain_patch": patch,
                "events": events,
            }
        )
        self.offsets.append(self.trace.tell())
        self.trace.write(row + b"\n")
        self.digest.update(row + b"\n")

    def replay(self, tick):
        if not 1 <= tick <= self.tick:
            raise ValueError("No recording at this tick")
        self.trace.seek(self.offsets[tick - 1])
        row = json.loads(self.trace.readline())
        self.trace.seek(0, 2)
        surface = {}
        for t, key, delta in self.patches:
            if t > tick:
                break
            surface[key] = surface.get(key, 0) + delta
        row["soil"] = [[*key, h] for key, h in surface.items()]
        row["path"] = self.path[: tick // 20 + 1 : max(1, tick // 8000)]
        return row

    def summary(self):
        soil = self.soil
        error = abs(soil.removed - soil.load - soil.deposited)
        checks = {
            "material conserved": error < 1e-7,
            "terrain balance": abs(soil.volume_delta_l() + soil.load) < 1e-7,
            "no violations": not self.events,
            "minimum obstacles": all(
                sum(o["kind"] == kind for o in self.items) >= 3
                for kind in ("rock", "crater")
            ),
            "camera cadence": self.camera_count == self.tick * 30 // 100,
            "CAN cadence": self.bus.count
            == 7 * ((self.tick + 1) // 2)
            + 6 * (self.tick // 2)
            + 2 * (self.tick // 10),
        }
        if self.controller:
            checks.update(self.controller.checks(self.tick))
            if self.scenario == "UMRS mission":
                checks["material in 2027 target"] = soil.scored > 0
            if self.scenario == "UMRS turn":
                checks["physical turn"] = abs(abs(self.yaw) - pi) < 0.18
            if self.scenario == "UMRS excavate":
                checks["physical cut"] = soil.removed > 0 and self.depth < 0.5
        elif self.tick == self.limit and self.scenario != "Manual":
            checks["return pose"] = (
                hypot(self.x - 1, self.z - 0.9) < 0.001
                and abs(self.yaw - pi / 2) < 0.001
            )
            if self.scenario == "Full cycle":
                checks.update(
                    {
                        "depth calibration": self.checkpoints[500]["adc"] == 532,
                        "berm approach": abs(self.checkpoints[7300]["x"] - 5.38)
                        < 0.001,
                        "20 L scored": abs(soil.scored - 20) < 0.001,
                    }
                )
            elif self.scenario == "Straight line":
                checks["10 s displacement"] = (
                    abs(self.checkpoints[1200]["x"] - 1.34910948) < 0.001
                )
            elif self.scenario == "Rotation":
                checks["turn angle"] = (
                    abs(self.checkpoints[1000]["yaw"] - pi / 2 - 0.654836077) < 0.001
                )
            else:
                checks["stationary"] = self.distance == 0
        result = (
            "INCOMPLETE"
            if not self.done
            else ("PASS" if all(checks.values()) else "FAIL")
        )
        if self.scenario == "Manual":
            result = "MANUAL"
        return {
            "result": result,
            "checks": checks,
            "final_pose": self.pose(),
            "ticks": self.tick,
            "duration_us": self.tick * 10000,
            "distance_m": self.distance,
            "peak_mps": self.peak,
            "material": soil.levels(),
            "balance_error_l": error,
            "frames": self.bus.count,
            "camera_samples": self.camera_count,
            "contacts": self.contacts_count,
            "penalty": self.penalty,
            "events": self.events,
            "trace_sha256": self.digest.hexdigest(),
            "calibration": "provisional",
            **({"controller": self.controller.report()} if self.controller else {}),
        }

    def export(self):
        directory = Path.cwd() / "sim_test"
        directory.mkdir(exist_ok=True)
        name = self.scenario.lower().replace(" ", "_")
        stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")
        dest = (
            directory / f"simulation_{name}_seed-{self.seed}_{stamp}_{self.id[:8]}.json"
        )
        meta = {
            "schema_version": 1,
            "run_id": self.id,
            "guidebook": "2026-27 Figure 9",
            "scenario": self.scenario,
            "seed": self.seed,
            "dt_us": 10000,
            "angles": "radians, clockwise from +Z unless marked deg",
            "patch": "[x,z,width,height,delta_m] in 1 cm cells, initial crater depth 0.20 m parabolic",
            "geometry": GEOMETRY,
            "rover": ROVER,
            "obstacles": self.items,
            "profile": "ideal, provisional geometry and rates",
            "input_source": "keyboard" if self.scenario == "Manual" else "script",
            "sensor_model": {
                "camera_hz": 30,
                "front_fov_deg": 80,
                "bands": 16,
                "range_m": [0.4, 3.0],
                "rear_fov_deg": 20,
                "rear_range_m": [0.5, 6.5],
                "confirmation": [3, 5],
                "imu_hz": 10,
                "actuator_hz": 10,
                "motor_hz": 50,
                "motor_position": "rotations (assumed)",
            },
            "assumptions": [
                "nominal perimeter and column",
                "construction and starting zone bounds",
                "ideal traction",
                "centered cameras and ideal marker yaw",
                "uniform patch transfer",
                "estimated chassis footprint and actuator rates",
            ],
        }
        if self.controller:
            meta.update(
                input_source="UMRS",
                controller={
                    "key": MODES[self.scenario][0],
                    "start_tick": START_TICK,
                    "period_ticks": 2,
                    "transport": "isolated simulation pipes",
                    "initial_estimate_xz": [0.5, 0.5],
                    "preset": 1 if self.scenario == "UMRS mission" else None,
                    "preset_berm_xz": [6.8, 2.57],
                    "mission_excavation_and_dump": "simulated by UMRS timers",
                },
            )
        tmp = dest.with_suffix(".tmp")
        try:
            with tmp.open("xb") as out:
                out.write(
                    b'{"metadata":'
                    + encode(meta)
                    + b',"initial_state":'
                    + encode(self.first)
                )
                out.write(b',"input_schedule":' + encode(self.schedule) + b',"trace":[')
                self.trace.seek(0)
                for i, row in enumerate(self.trace):
                    if i:
                        out.write(b",")
                    out.write(row)
                out.write(b'],"summary":' + encode(self.summary()) + b"}\n")
            os.replace(tmp, dest)
        finally:
            self.trace.seek(0, 2)
            tmp.unlink(missing_ok=True)
        return str(dest)
