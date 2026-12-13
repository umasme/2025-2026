"""Deterministic classic CAN. No host interfaces or hardware are opened."""

import math
import struct

from can import Message

VELOCITY = 0x02050480
RPM = 0x02051840
POSITION = 0x02051881
HEARTBEAT = 0x02052C80
AUX = 0x100001
FEEDBACK = 0x200001
IMU = 0x200002


class Bus:
    def __init__(self):
        self.rpm = [0.0] * 5
        self.act = self.belt = 0
        self.last_aux = 0
        self.frames = []
        self.count = 0

    def frame(self, tick, direction, address, fmt, *values):
        msg = Message(
            arbitration_id=address,
            is_extended_id=True,
            timestamp=tick / 100,
            data=struct.pack("<" + fmt, *values),
            check=True,
        )
        decoded = struct.unpack("<" + fmt, msg.data)
        self.frames.append(
            {
                "sequence": self.count,
                "tick": tick,
                "timestamp_us": tick * 10000,
                "direction": direction,
                "id": f"{address:08X}",
                "extended": True,
                "dlc": msg.dlc,
                "data_hex": msg.data.hex().upper(),
                "values": decoded,
            }
        )
        self.count += 1
        return decoded

    def command(self, tick, rpm, actuator, belt):
        for i, speed in enumerate(rpm):
            data = self.frame(tick, "command", VELOCITY + i + 1, "f3xB", speed, 1)
            self.rpm[i] = data[0]
        self.act, self.belt = self.frame(tick, "command", AUX, "hh4x", actuator, belt)
        self.last_aux = tick
        self.frame(tick, "command", HEARTBEAT, "8B", *([255] * 8))

    def receive(self, tick, frames):
        """Validate a complete Rust output batch before applying any device changes."""
        ids = [VELOCITY + i for i in range(1, 6)] + [AUX, HEARTBEAT]
        if [address for address, _ in frames] != ids:
            raise ValueError("Incomplete or out-of-order UMRS CAN commands")
        data = [bytes(payload) for _, payload in frames]
        if any(len(buf) != 8 for buf in data) or data[6] != b"\xff" * 8:
            raise ValueError("Invalid UMRS frame length or heartbeat")
        if any(buf[4:] != b"\0\0\0\1" for buf in data[:5]) or data[5][4:] != bytes(4):
            raise ValueError("Unexpected UMRS CAN payload")
        rpm = [struct.unpack("<f4x", buf)[0] for buf in data[:5]]
        if not all(map(math.isfinite, rpm)):
            raise ValueError("Invalid UMRS RPM")
        actuator, belt = struct.unpack("<hh4x", data[5])
        # All padding and flags were verified, so encoding preserves the raw bytes.
        self.command(tick, rpm, actuator, belt)
        return {"rpm": rpm, "actuator": actuator, "belt": belt}

    def watchdog(self, tick):
        if tick - self.last_aux > 100:
            self.act = self.belt = 0

    def feedback(self, tick, turns, adc, belt_cm, angles):
        if tick % 2 == 0:
            for i, speed in enumerate(self.rpm):
                self.frame(tick, "feedback", RPM + i + 1, "f4x", speed)
            self.frame(tick, "feedback", POSITION, "f4x", turns)
        if tick % 10 == 0:
            self.frame(tick, "feedback", FEEDBACK, "Hf", adc, belt_cm)
            self.frame(tick, "feedback", IMU, "hhh", *(int(a * 100) for a in angles))
