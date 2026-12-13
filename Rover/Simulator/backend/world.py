"""2027 Figure 9 nominal frame, X right, Z up. All distances in metres."""

import random
from math import atan2, cos, hypot, isfinite, pi, sin

import numpy as np

# Assumptions are named here so a new survey doesn't require GUI changes.
GEOMETRY = {
    "length": 6.88,
    "width": 5.0,
    "excavation_end": 2.5,
    "start": [0, 0, 2, 2],
    "construction": [3.88, 0, 6.88, 1.5],
    "berm": [4.28, 0.45, 6.48, 1.35],
    "column": [3.35, 2.4, 3.85, 2.9],
    "duct": 0.17,
    "marker": [0, 0.9],
    "soil_depth": 0.45,
}
ROVER = {
    "radius": 0.13335,
    "track": 1.06625,
    "gear": 64,
    "length": 0.686,
    "width": 1.12,
    "tool_offset": 0.33,
    "discharge_offset": -0.32,
    "capacity_l": 20,
    "actuator_cm_s": 4,
    "belt_cm_s": 5,
}
DEFAULT = [
    ("rock", 2.96, 2.04, 0.18),
    ("rock", 4.58, 3.82, 0.17),
    ("rock", 6.03, 2.33, 0.20),
    ("crater", 3.29, 4.11, 0.23),
    ("crater", 4.77, 2.02, 0.21),
    ("crater", 5.95, 4.22, 0.24),
]


def inside(x, z, box):
    return box[0] <= x <= box[2] and box[1] <= z <= box[3]


def box_distance(x, z, box):
    return hypot(max(box[0] - x, 0, x - box[2]), max(box[1] - z, 0, z - box[3]))


def layout(items):
    if len(items) > 60:
        raise ValueError("Maximum 60 obstacles")
    result = []
    for item in items:
        kind = item["kind"]
        x, z, r = [float(item[k]) for k in ("x", "z", "r")]
        if kind not in ("rock", "crater") or not all(map(isfinite, (x, z, r))):
            raise ValueError("Invalid obstacle")
        lo, hi = (0.15, 0.20) if kind == "rock" else (0.20, 0.25)
        if not lo <= r <= hi:
            raise ValueError("Check the diameter limits")
        if min(x, z, 6.88 - x, 5 - z) < r + 0.17:
            raise ValueError("Keep obstacles clear of perimeter ducts")
        if any(
            box_distance(x, z, GEOMETRY[key]) <= r
            for key in ("start", "column", "berm")
        ):
            raise ValueError("Reserved area")
        if any(hypot(x - o["x"], z - o["z"]) <= r + o["r"] for o in result):
            raise ValueError("Overlapping obstacles")
        result.append({"kind": kind, "x": x, "z": z, "r": r})
    return result


def fixture():
    return layout([{"kind": k, "x": x, "z": z, "r": r} for k, x, z, r in DEFAULT])


def randomize(seed):
    rng = random.Random(seed)
    items = []
    for kind in ["rock"] * 3 + ["crater"] * 3:
        for _ in range(500):
            o = {
                "kind": kind,
                "x": round(rng.uniform(2.8, 6.4), 3),
                "z": round(rng.uniform(0.5, 4.5), 3),
                "r": rng.randint(15, 20) / 100
                if kind == "rock"
                else rng.randint(20, 25) / 100,
            }
            if (
                o["x"] - o["r"] < 2.5
                or box_distance(o["x"], o["z"], GEOMETRY["construction"]) <= o["r"]
            ):
                continue
            try:
                items = layout(items + [o])
                break
            except ValueError:
                continue
        else:
            raise ValueError("Cannot fit layout")
    return items


def extents(yaw):
    a, b = ROVER["length"] / 2, ROVER["width"] / 2
    return abs(sin(yaw)) * a + abs(cos(yaw)) * b, abs(cos(yaw)) * a + abs(sin(yaw)) * b


def contact(x, z, yaw, items):
    # Separating axes for the oriented chassis and axis-aligned column.
    hx, hz = extents(yaw)
    if min(x - hx, z - hz, 6.88 - x - hx, 5 - z - hz) <= GEOMETRY["duct"]:
        return "perimeter"
    a, b = ROVER["length"] / 2, ROVER["width"] / 2
    s, c = sin(yaw), cos(yaw)
    left, bottom, right, top = GEOMETRY["column"]
    dx, dz = x - (left + right) / 2, z - (bottom + top) / 2
    u, v = (right - left) / 2, (top - bottom) / 2
    if (
        abs(dx) <= hx + u
        and abs(dz) <= hz + v
        and abs(dx * s + dz * c) <= a + abs(s) * u + abs(c) * v
        and abs(dx * c - dz * s) <= b + abs(c) * u + abs(s) * v
    ):
        return "column"
    for i, o in enumerate(items):
        dx, dz = o["x"] - x, o["z"] - z
        if (
            o["kind"] == "rock"
            and box_distance(dx * s + dz * c, dx * c - dz * s, [-a, -b, a, b]) <= o["r"]
        ):
            return f"rock-{i}"
    return None


class Terrain:
    """1 cm grid. A patch delta records a uniform signed height change in metres."""

    def __init__(self, items):
        self.h = np.zeros((500, 688))
        for o in items:
            if o["kind"] == "crater":
                z, x = np.ogrid[:500, :688]
                d2 = ((x + 0.5) / 100 - o["x"]) ** 2 + ((z + 0.5) / 100 - o["z"]) ** 2
                self.h -= 0.20 * np.maximum(0, 1 - d2 / o["r"] ** 2)
        self.initial = self.h.copy()
        self.load = self.removed = self.deposited = self.scored = 0.0

    def transfer(self, x, z, yaw, litres, events, depth_cm):
        digging = litres > 0
        offset = ROVER["tool_offset" if digging else "discharge_offset"]
        i, j = (
            round((x + sin(yaw) * offset) * 100),
            round((z + cos(yaw) * offset) * 100),
        )
        # Provisional 42 cm square footprint. One metre of cut is 176.4 L.
        if i < 21 or i > 667 or j < 21 or j > 479:
            events.append("tool outside arena")
            return None
        patch = self.h[j - 21 : j + 21, i - 21 : i + 21]
        if digging:
            if i + 21 > 250:
                events.append("dig outside excavation")
                return None
            litres = min(
                litres,
                ROVER["capacity_l"] - self.load,
                max(0.0, (min(0.45, depth_cm / 100) + float(patch.min())) * 176.4),
            )
            self.removed += litres
        else:
            if not inside(x, z, GEOMETRY["construction"]):
                events.append("unload outside construction")
            litres = max(litres, -self.load)
            self.deposited -= litres
        if not litres:
            return None
        self.load += litres
        patch -= litres / 176.4
        self.scored = float(
            np.maximum(self.h[45:135, 428:648] - self.initial[45:135, 428:648], 0).sum()
            * 0.1
        )
        return [i - 21, j - 21, 42, 42, -litres / 176.4]

    def volume_delta_l(self):
        # Each centimetre-square cell holds 0.1 litres per metre of height.
        return float((self.h - self.initial).sum()) * 0.1

    def levels(self):
        return {
            "load_l": self.load,
            "removed_l": self.removed,
            "deposited_l": self.deposited,
            "scored_l": self.scored,
            "outside_l": max(0.0, self.deposited - self.scored),
        }


def ray(x, z, angle, items):
    # First visible intersection with solid vertical surfaces. A depression
    # doesn't automatically generate a positive-height detection.
    s, c = sin(angle), cos(angle)
    best = 10.0
    for box in ([0.17, 0.17, 6.71, 4.83], GEOMETRY["column"]):
        lo, hi = -100.0, 100.0
        for p, d, m, n in ((x, s, box[0], box[2]), (z, c, box[1], box[3])):
            if abs(d) < 1e-10:
                if not m <= p <= n:
                    hi = -101.0
            else:
                near, far = sorted(((m - p) / d, (n - p) / d))
                lo, hi = max(lo, near), min(hi, far)
        if hi >= max(0, lo):
            best = min(best, hi if lo < 0 else lo)
    for o in items:
        if o["kind"] == "crater":
            continue
        dx, dz = o["x"] - x, o["z"] - z
        det = o["r"] ** 2 - (dx * c - dz * s) ** 2
        if det >= 0:
            distance = dx * s + dz * c - det**0.5
            if 0 < distance < best:
                best = distance
    return best


def perception(x, z, yaw, items, history):
    hits = {}
    for i in range(16):
        angle = (i - 7.5) * pi / 36
        distance = ray(x, z, yaw + angle, items)
        depth = distance * cos(angle)
        if 0.4 <= depth <= 3:
            hits[i] = {
                "type": "point_cloud",
                "rel_x": distance * sin(angle),
                "rel_z": depth,
            }
    history.append(set(hits))
    confirmed = [p for i, p in hits.items() if sum(i in h for h in history) >= 3]
    dx, dz = GEOMETRY["marker"][0] - x, GEOMETRY["marker"][1] - z
    a = yaw + pi
    right, forward = dx * cos(a) - dz * sin(a), dx * sin(a) + dz * cos(a)
    distance = hypot(dx, dz)
    # Allow visibility up to the perimeter marker through the duct margin.
    visible = (
        0.5 <= distance <= 6.5
        and abs(atan2(right, forward)) <= pi / 18
        and ray(x, z, atan2(dx, dz), items) >= distance - 0.18
    )
    return {
        "localization_mode": "ARUCO_LOCKED" if visible else "BLIND (ENC)",
        "aruco_pos": [right, 0.0, forward, yaw] if visible else [],
        "vo_dx": 0.0,
        "vo_dz": 0.0,
        "vo_status": "NONE",
        "imu_yaw_rate": 0.0,
        "obstacles": confirmed,
    }
