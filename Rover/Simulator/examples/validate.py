"""Run the default script headlessly, or audit a saved validation JSON."""

import hashlib
import json
import sys
from pathlib import Path


def verify(path):
    doc = json.loads(path.read_bytes())
    meta = doc["metadata"]
    report = doc["summary"]
    if meta["schema_version"] != 1 or meta["dt_us"] != 10000:
        raise ValueError("Unexpected trace format")
    digest = hashlib.sha256()
    frames = samples = 0
    for tick, row in enumerate(doc["trace"], 1):
        if row["tick"] != tick or row["time_us"] != tick * 10000:
            raise ValueError(f"Broken clock at tick {tick}")
        samples += int(row["camera_sample"])
        for frame in row["can_frames"]:
            if (
                frame["sequence"] != frames
                or len(bytes.fromhex(frame["data_hex"])) != frame["dlc"]
            ):
                raise ValueError(f"Invalid CAN sequence or length at frame {frames}")
            frames += 1
        encoded = json.dumps(
            row, sort_keys=True, separators=(",", ":"), allow_nan=False
        )
        digest.update((encoded + "\n").encode())
    checks = {
        "trace hash": digest.hexdigest() == report["trace_sha256"],
        "ticks": len(doc["trace"]) == report["ticks"],
        "clock": report["duration_us"] == report["ticks"] * 10000,
        "frames": frames == report["frames"],
        "camera": samples == report["camera_samples"],
        "pose": doc["trace"][-1]["pose"] == report["final_pose"],
        "material": doc["trace"][-1]["material"] == report["material"],
    }
    for field, valid in checks.items():
        if not valid:
            raise ValueError(f"Export disagrees with summary for {field}")
    print(f"Verified {path}")
    print(
        f"{report['result']}  {report['ticks']} ticks  {frames} CAN frames  {samples} camera samples"
    )
    print(
        f"{report['distance_m']:.3f} m  {report['material']['scored_l']:.3f} L in target  {report['contacts']} contacts"
    )
    print(f"SHA-256  {digest.hexdigest()}")
    return report["result"]


def run_default():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
    from engine import Simulation

    run = Simulation()
    try:
        for _ in range(run.limit):
            run.step()
        return Path(run.export())
    finally:
        run.close()


if __name__ == "__main__":
    if len(sys.argv) > 2:
        sys.exit("Usage: python examples/validate.py [saved-run.json]")
    path = Path(sys.argv[1]) if len(sys.argv) == 2 else run_default()
    try:
        status = verify(path)
    except (ValueError, IndexError, KeyError, TypeError, OSError) as error:
        sys.exit(f"Invalid recording: {error}")
    sys.exit(0 if status == "PASS" else 1)
