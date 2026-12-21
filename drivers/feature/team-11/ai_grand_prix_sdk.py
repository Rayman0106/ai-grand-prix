"""Standard-library driver SDK for the AI Grand Prix v1 pipe protocol."""

from __future__ import annotations

import json
import math
import sys
from collections.abc import Callable
from contextlib import redirect_stdout
from dataclasses import dataclass
from typing import Any, BinaryIO, Literal


PROTOCOL_VERSION = 1
_INIT_LIMIT = 4 * 1024 * 1024
_OBSERVATION_LIMIT = 64 * 1024
_COMMAND_LIMIT = 4096
TireCompound = Literal["soft", "medium", "hard"]


@dataclass(frozen=True, slots=True)
class Command:
    """Steering is [-1, 1]. Pedals and deployment are in [0, 1]."""

    steering: float
    throttle: float
    brake: float
    ers_deploy: float = 0.0
    pit: TireCompound | None = None
    ers_harvest: float = 0.0


@dataclass(frozen=True, slots=True)
class TrackSample:
    s: float
    x: float
    y: float
    heading_radians: float
    width_meters: float
    curvature: float
    normal_x: float
    normal_y: float
    left_buffer_meters: float
    right_buffer_meters: float
    grade: float = 0.0
    bank_slope: float = 0.0
    bank_curvature: float = 0.0
    vertical_rate: float = 0.0


@dataclass(frozen=True, slots=True)
class Track:
    length_meters: float
    starting_line_s: float
    samples: tuple[TrackSample, ...]
    straight_mode_zones: tuple[tuple[float, float], ...] = ()
    brake_balance_zones: tuple[tuple[int, float], ...] = ()

    @classmethod
    def from_message(cls, data: dict[str, Any]) -> Track:
        samples = tuple(TrackSample(**sample) for sample in data["samples"])
        length = data["length_meters"]
        if len(samples) < 2 or len(samples) != length:
            raise ValueError("Track must provide one sample for each metre")
        if any(sample.s != index for index, sample in enumerate(samples)):
            raise ValueError("Track samples must start at zero and be ordered by metre")
        zones = tuple((zone["start_s"], zone["end_s"]) for zone in data.get("straight_mode_zones") or ())
        brake_zones = tuple((zone["turn"], zone["start_s"]) for zone in data.get("brake_balance_zones") or ())
        return cls(length, data["starting_line_s"], samples, zones, brake_zones)

    def _interval(self, s: float) -> tuple[TrackSample, TrackSample, float]:
        wrapped = s % self.length_meters
        index = int(wrapped)
        return self.samples[index], self.samples[(index + 1) % len(self.samples)], wrapped - index

    def sample(self, s: float) -> TrackSample:
        """Interpolate one track cross-section, wrapping at the end of the track."""
        a, b, fraction = self._interval(s)
        nx = _interpolate(a.normal_x, b.normal_x, fraction)
        ny = _interpolate(a.normal_y, b.normal_y, fraction)
        magnitude = math.hypot(nx, ny)
        if magnitude < 1e-4:
            nx, ny = a.normal_x, a.normal_y
        else:
            nx, ny = nx / magnitude, ny / magnitude
        return TrackSample(
            s % self.length_meters,
            _interpolate(a.x, b.x, fraction),
            _interpolate(a.y, b.y, fraction),
            math.atan2(nx, -ny),
            _interpolate(a.width_meters, b.width_meters, fraction),
            _interpolate(a.curvature, b.curvature, fraction),
            nx,
            ny,
            _interpolate(a.left_buffer_meters, b.left_buffer_meters, fraction),
            _interpolate(a.right_buffer_meters, b.right_buffer_meters, fraction),
            _interpolate(a.grade, b.grade, fraction),
            _interpolate(a.bank_slope, b.bank_slope, fraction),
            _interpolate(a.bank_curvature, b.bank_curvature, fraction),
            _interpolate(a.vertical_rate, b.vertical_rate, fraction),
        )

    def curvature_at(self, s: float) -> float:
        a, b, fraction = self._interval(s)
        return _interpolate(a.curvature, b.curvature, fraction)


Observation = dict[str, Any]
Driver = Callable[[Observation], Command]
DriverFactory = Callable[[str, Track], Driver]


def serve(create_driver: DriverFactory, *, brake_balance: tuple[float, ...] | None = None,
          starting_compound: TireCompound | None = None) -> None:
    """Initialize once, then call the driver once per observation until stdin closes."""
    source = sys.stdin.buffer
    destination = sys.stdout.buffer
    with redirect_stdout(sys.stderr):
        initialization = _read_frame(source, _INIT_LIMIT)
        if initialization is None:
            return
        _expect(initialization, "init")
        track = Track.from_message(initialization["track"])
        driver = create_driver(initialization["car_id"], track)
        ready = {"type": "ready", "version": PROTOCOL_VERSION}
        if brake_balance is not None and track.brake_balance_zones:
            ready["brake_balance"] = brake_balance
        if starting_compound is not None:
            ready["starting_compound"] = starting_compound
        _write_frame(destination, ready)

        last_tick = -1
        while (observation := _read_frame(source, _OBSERVATION_LIMIT)) is not None:
            _expect(observation, "observation")
            tick = observation["tick"]
            if type(tick) is not int or tick <= last_tick:
                raise ValueError("Observation ticks must be strictly increasing integers")
            command = driver(observation)
            message = {
                "type": "command",
                "version": PROTOCOL_VERSION,
                "tick": tick,
                "steering": command.steering,
                "throttle": command.throttle,
                "brake": command.brake,
                "ers_deploy": command.ers_deploy,
                "pit": command.pit,
            }
            if command.ers_harvest:
                message["ers_harvest"] = command.ers_harvest
            _write_frame(destination, message)
            last_tick = tick


def _interpolate(a: float, b: float, fraction: float) -> float:
    return a + (b - a) * fraction


def _read_frame(source: BinaryIO, limit: int) -> dict[str, Any] | None:
    line = source.readline(limit + 1)
    if not line:
        return None
    if len(line) > limit or not line.endswith(b"\n"):
        raise ValueError("Malformed or oversized pipe frame")
    value = json.loads(line.decode("utf-8"))
    if not isinstance(value, dict):
        raise ValueError("Each pipe frame must be a JSON object")
    return value


def _expect(message: dict[str, Any], expected_type: str) -> None:
    version = message.get("version")
    if message.get("type") != expected_type or type(version) is not int or version != PROTOCOL_VERSION:
        raise ValueError(f"Expected a version {PROTOCOL_VERSION} {expected_type} frame")


def _write_frame(destination: BinaryIO, message: dict[str, Any]) -> None:
    encoded = json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8") + b"\n"
    if len(encoded) > _COMMAND_LIMIT:
        raise ValueError("Controller response exceeds the pipe frame limit")
    destination.write(encoded)
    destination.flush()
