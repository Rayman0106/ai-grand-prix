"""AI Grand Prix practice opponent using the public v1 driver protocol."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

from ai_grand_prix_sdk import Command, Observation, Track, serve
from baseline import _inverse_slip_curve, steering_for_curvature
from silverstone_corridors import SILVERSTONE_CORRIDORS
from silverstone_line import SILVERSTONE_BRAKE_BALANCE, SILVERSTONE_OFFSETS


_MASS = 768.0
_GRAVITY = 9.81
_DOWNFORCE = 3.15 / _MASS
_DRAG = 0.83 / _MASS
_ROLL = 0.18
_GRIP_LEVELS = (0.55, 0.67, 0.79, 0.91, 1.03, 1.15)
_CORNERING_FACTOR = 1.08
_BRAKING_FACTOR = 1.04
_TRACK_MARGIN = 1.5
_REAR_BRAKE_USE = 0.9
_TIRE_LOADS = tuple(_MASS * _GRAVITY * share / 2 for share in (0.45, 0.45, 0.55, 0.55))


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


def angle(value: float) -> float:
    return (value + math.pi) % math.tau - math.pi


def drag(speed_squared: float) -> float:
    return _ROLL + _DRAG * speed_squared


def available_grip(speed_squared: float, factor: float, vertical_rate: float) -> float:
    normal = max(0.1 * _GRAVITY, _GRAVITY + speed_squared * vertical_rate)
    return 2.05 * _GRAVITY * factor * ((normal + _DOWNFORCE * speed_squared) / _GRAVITY) ** 0.7


def periodic_offset(values: tuple[float, ...], s: float, length: float) -> float:
    """Catmull-Rom interpolation of offsets spaced evenly around the lap."""
    n = len(values)
    index = (s % length) * n / length
    i = int(index)
    u = index - i
    p0, p1, p2, p3 = (values[(i + j) % n] for j in (-1, 0, 1, 2))
    return p1 + 0.5 * u * (p2 - p0 + u * (2 * p0 - 5 * p1 + 4 * p2 - p3
                                          + u * (3 * (p1 - p2) - p0 + p3)))


def silverstone_offset(s: float, length: float) -> float:
    return periodic_offset(SILVERSTONE_OFFSETS, s, length) if length == 5891 else 0.0


@dataclass(frozen=True, slots=True)
class LinePoint:
    offset: float
    heading: float
    curvature: float
    grade: float
    bank: float
    vertical_rate: float
    distance: float


class LapPlan:
    """Periodic line and a distance-domain braking envelope for each grip level."""

    def __init__(self, track: Track, lane: float | None = None,
                 offsets: Callable[[float], float] | None = None,
                 levels: tuple[float, ...] = _GRIP_LEVELS, iterations: int = 14) -> None:
        self.length = track.length_meters
        self.levels = levels
        count = round(self.length / 3.0)
        self.step = self.length / count
        roads = [track.sample(i * self.step) for i in range(count)]
        if offsets is not None:
            offsets = [offsets(road.s) for road in roads]
        else:
            offsets = [
                silverstone_offset(road.s, self.length) if lane is None else
                clamp(lane, _TRACK_MARGIN - road.width_meters / 2, road.width_meters / 2 - _TRACK_MARGIN)
                for road in roads
            ]
        x = [road.x + road.normal_x * d for road, d in zip(roads, offsets)]
        y = [road.y + road.normal_y * d for road, d in zip(roads, offsets)]
        segment = [math.hypot(x[(i + 1) % count] - x[i], y[(i + 1) % count] - y[i]) for i in range(count)]
        headings = [
            math.atan2(y[(i + 2) % count] - y[i - 2], x[(i + 2) % count] - x[i - 2])
            for i in range(count)
        ]
        curvatures = [
            angle(headings[(i + 2) % count] - headings[i - 2]) /
            sum(segment[j % count] for j in range(i - 2, i + 2))
            for i in range(count)
        ]
        self.points = tuple(
            LinePoint(d, headings[i], curvatures[i], road.grade,
                      road.bank_slope + 2 * road.bank_curvature * d,
                      road.vertical_rate, segment[i])
            for i, (road, d) in enumerate(zip(roads, offsets))
        )
        self.speed_squared = tuple(self.braking_envelope(grip, iterations) for grip in levels)

    def locate(self, s: float) -> tuple[int, int, float]:
        index = (s % self.length) / self.step
        i = int(index)
        return i, (i + 1) % len(self.points), index - i

    def braking_envelope(self, grip: float, iterations: int = 14) -> tuple[float, ...]:
        caps = []
        # Inlined available_grip with the same arithmetic, for start-up time.
        floor = 0.1 * _GRAVITY
        for point in self.points:
            curvature, banking, vertical = point.curvature, _GRAVITY * point.bank, point.vertical_rate
            # The upper bracket is above the car's reachable speed.
            lo, hi = 0.0, 115.0**2
            for _ in range(iterations):
                speed_squared = (lo + hi) * 0.5
                normal = max(floor, _GRAVITY + speed_squared * vertical)
                capacity = 2.05 * _GRAVITY * grip * ((normal + _DOWNFORCE * speed_squared) / _GRAVITY) ** 0.7
                if abs(curvature * speed_squared - banking) <= capacity * _CORNERING_FACTOR:
                    lo = speed_squared
                else:
                    hi = speed_squared
            caps.append(lo)

        # Start two laps upstream so braking plans can cross the timing line.
        count = len(self.points)
        for index in range(count * 2 - 1, -1, -1):
            i = index % count
            j = (i + 1) % count
            point = self.points[i]
            downstream = caps[j]
            lateral = abs(point.curvature * downstream - _GRAVITY * point.bank)
            capacity = available_grip(downstream, grip, point.vertical_rate)
            brake = _BRAKING_FACTOR * math.sqrt(max((0.96 * capacity)**2 - lateral**2, 0.0))
            caps[i] = min(caps[i], downstream + 2 * point.distance * (brake + drag(downstream) + _GRAVITY * point.grade))
        return tuple(caps)

    def reference(self, s: float) -> tuple[float, float, float]:
        i, j, u = self.locate(s)
        a, b = self.points[i], self.points[j]
        return (a.offset + u * (b.offset - a.offset), a.heading + u * angle(b.heading - a.heading),
                a.curvature + u * (b.curvature - a.curvature))

    def speed(self, s: float, grip: float) -> float:
        i, j, u = self.locate(s)
        levels = self.levels
        level = clamp((grip - levels[0]) / 0.12, 0.0, len(levels) - 1)
        k = min(int(level), len(levels) - 2)
        low, high = self.speed_squared[k], self.speed_squared[k + 1]
        a = low[i] + u * (low[j] - low[i])
        b = high[i] + u * (high[j] - high[i])
        return math.sqrt(max(0.0, a + (level - k) * (b - a)))

    def transit_times(self, grip: float, power: float = 520_000.0) -> tuple[float, ...]:
        """Cumulative time along the line for a flying lap.

        Speeds follow the braking envelope, limited by a forward pass for
        drive power and rear-axle traction, so exits are not over-credited.
        """
        level = clamp((grip - self.levels[0]) / 0.12, 0.0, len(self.levels) - 1)
        caps = self.speed_squared[int(round(level))]
        count = len(self.points)
        speed_squared = list(caps)
        for index in range(2 * count):
            i, j = index % count, (index + 1) % count
            point = self.points[i]
            v2 = speed_squared[i]
            lateral = abs(point.curvature * v2 - _GRAVITY * point.bank)
            capacity = available_grip(v2, grip, point.vertical_rate)
            traction = 0.6 * math.sqrt(max(capacity**2 - lateral**2, 0.0))
            drive = min(traction, power / (_MASS * max(math.sqrt(v2), 5.0)))
            speed_squared[j] = min(caps[j], v2 + 2 * point.distance * (drive - drag(v2) - _GRAVITY * point.grade))
        elapsed = [0.0]
        for i, point in enumerate(self.points):
            v = 0.5 * (math.sqrt(speed_squared[i]) + math.sqrt(speed_squared[(i + 1) % count]))
            elapsed.append(elapsed[-1] + point.distance / max(v, 3.0))
        return tuple(elapsed)

    def transit(self, elapsed: tuple[float, ...], start: float, end: float) -> float:
        """Time between two stations using a table from transit_times."""
        def at(s: float) -> float:
            laps, rest = divmod(s, self.length)
            i, _, u = self.locate(rest)
            return laps * elapsed[-1] + elapsed[i] + u * (elapsed[i + 1] - elapsed[i])
        return at(end) - at(start)


_TIME_GRIP = 0.91
_CORRIDOR_CLEARANCE = 3.55


class Corridor:
    """A passing trajectory that leaves one side of the track for an opponent.

    ``side`` is +1 when this car passes on the right. ``family`` is ``abs`` when
    the bound is an offset from the centreline and ``rel`` when it is measured
    from the racing line.
    """

    def __init__(self, track: Track, key: tuple[str, int, float], offsets: Callable[[float], float]) -> None:
        self.family, self.side, self.bound = key
        # Passing grips stay inside 0.67-1.03, so four levels suffice.
        self.plan = LapPlan(track, offsets=offsets, levels=_GRIP_LEVELS[1:5], iterations=11)
        self.elapsed = self.plan.transit_times(_TIME_GRIP)

    def offset(self, s: float) -> float:
        return self.plan.reference(s)[0]

    def transit(self, start: float, end: float) -> float:
        return self.plan.transit(self.elapsed, start, end)


class PassingLines:
    """Side-restricted passing corridors with their own geometry, braking and timing.

    On Silverstone the corridors are minimum-curvature lines generated offline
    (silverstone_corridors.py). Elsewhere they fall back to constant lanes.
    """

    def __init__(self, track: Track) -> None:
        self.center = LapPlan(track, 0.0)
        self.length = track.length_meters
        corridors = []
        if self.length == 5891:
            for key, values in SILVERSTONE_CORRIDORS.items():
                corridors.append(Corridor(track, key, lambda s, values=values: periodic_offset(values, s, 5891)))
        else:
            for bound in (1.0, 2.5, 4.0):
                for side in (-1, 1):
                    lane = side * bound

                    def offsets(s: float, lane: float = lane) -> float:
                        width = track.sample(s).width_meters
                        return clamp(lane, _TRACK_MARGIN - width / 2, width / 2 - _TRACK_MARGIN)
                    corridors.append(Corridor(track, ("abs", side, lane), offsets))
        self.corridors = tuple(corridors)


@dataclass(frozen=True, slots=True)
class TrafficCar:
    car_id: str
    gap: float
    offset: float
    forward_speed: float
    acceleration: float
    lateral_speed: float
    line_offset: float
    line_lateral_speed: float
    follows_line: bool = False
    same_race_position: bool = True

    def predicted_offset(self, seconds: float) -> float:
        return self.offset + self.lateral_speed * min(seconds, 0.55)

    def predicted_bias(self, seconds: float) -> float:
        return self.offset - self.line_offset + (self.lateral_speed - self.line_lateral_speed) * min(seconds, 0.5)


class Traffic:
    """Chooses a passing corridor and preserves room for cars alongside."""

    def __init__(self, track: Track, passing_lines: PassingLines) -> None:
        self.track = track
        self.passing_lines = passing_lines
        self.launch_offset: float | None = None
        self.corridor: Corridor | None = None
        # Corridor used for geometry and speed while blending back to the line.
        self.returning: Corridor | None = None
        self.pass_car: str | None = None
        self.pass_started = 0.0
        self.pass_checked = 0.0
        self.pass_grip_scale = 0.92
        self.waiting_for_straight = False
        self.wait_until = 0.0
        self.wait_leader: str | None = None
        self.last_wait_distance = -math.inf
        self.attack_window_end = 0.0
        self.defense_lane: float | None = None
        self.defense_car: str | None = None
        self.defense_until = 0.0
        self.last_defense_distance = -math.inf
        self.yield_lane: float | None = None
        self.yield_until = 0.0
        self.lane = 0.0
        self.lane_weight = 0.0
        self.lane_weight_rate = 0.0
        self.grip_scale = 1.0
        self.hold_low = -math.inf
        self.hold_high = math.inf
        self.previous_speed: dict[str, tuple[float, float]] = {}
        # Per-car tracking error against two path models: holding an offset
        # from the centreline, or following the racing line with a bias.
        self.model_error: dict[str, tuple[float, float]] = {}
        self.attacking = False
        self.defending = False
        self.following = False

    def opponents(self, observation: Observation, line: LapPlan) -> list[TrafficCar]:
        car = observation["self"]
        length = self.track.length_meters
        neighbors = []
        dt = observation["delta_seconds"]
        observed_speed = {}
        for other in observation["cars"]:
            if other["id"] == car["id"]:
                continue
            gap = (other["track_s"] - car["track_s"] + length / 2) % length - length / 2
            road = self.track.samples[int(other["track_s"] % length)]
            vx, vy = other["velocity_x"], other["velocity_y"]
            forward = vx * -road.normal_y + vy * road.normal_x
            lateral = vx * road.normal_x + vy * road.normal_y
            reference, heading, _ = line.reference(other["track_s"])
            line_speed = -forward * math.sin(heading - road.heading_radians)
            hold_error, line_error = self.model_error.get(other["id"], (1.0, 1.0))
            rate = min(1.0, 0.6 * dt)
            hold_error += rate * (min(abs(lateral), 6.0) - hold_error)
            line_error += rate * (min(abs(lateral - line_speed), 6.0) - line_error)
            self.model_error[other["id"]] = (hold_error, line_error)
            if not -48.0 < gap < 133.0:
                continue
            old_speed, old_accel = self.previous_speed.get(other["id"], (forward, 0.0))
            acceleration = old_accel + 0.14 * (clamp((forward - old_speed) / dt, -35.0, 12.0) - old_accel)
            observed_speed[other["id"]] = (forward, acceleration)
            neighbors.append(TrafficCar(other["id"], gap, other["track_d"], forward, acceleration,
                                        clamp(lateral, -8.0, 8.0),
                                        reference, line_speed, line_error < 0.7 * hold_error,
                                        abs(other["race_distance_meters"] - car["race_distance_meters"] - gap)
                                        < length * 0.5))
        self.previous_speed = observed_speed
        return neighbors

    def predicted_path(self, other: TrafficCar, line: LapPlan, station: float, seconds: float) -> float:
        """Offset of another car once it reaches ``station``."""
        if other.follows_line:
            return line.reference(station)[0] + other.predicted_bias(seconds)
        return other.predicted_offset(seconds)

    def corridor_clear(self, corridor: Corridor, s: float, d: float, speed: float, line: LapPlan,
                       leader: TrafficCar, neighbors: list[TrafficCar], horizon: float) -> bool:
        """Check the corridor against every car that will be alongside."""
        width = self.track.sample(s).width_meters
        if abs(corridor.offset(s + 0.5 * speed)) > width / 2 - 0.9:
            return False
        steps = int(horizon / 0.2) + 1
        for k in range(1, steps + 1):
            t = k * 0.2
            station = s + speed * t
            own = d + (corridor.offset(station) - d) * min(1.0, t / 1.3)
            for other in neighbors:
                gap = other.gap + (other.forward_speed - speed) * t
                # Keep a time margin to closing cars, not only overlap.
                closing = other.forward_speed - speed
                if not -9.0 - 1.2 * max(0.0, closing) < gap < 10.0 + 0.8 * max(0.0, -closing):
                    continue
                theirs = self.predicted_path(other, line, s + other.gap + other.forward_speed * t, t)
                need = _CORRIDOR_CLEARANCE if other is leader else 3.3
                if corridor.side * (own - theirs) < need and (other is leader or abs(own - theirs) < need):
                    return False
        return True

    def passing_corridor(self, s: float, d: float, speed: float, leader: TrafficCar, line: LapPlan,
                         neighbors: list[TrafficCar], side: int = 0) -> Corridor | None:
        closing = max(speed - leader.forward_speed, 2.5)
        horizon = clamp((leader.gap + 16.0) / closing, 1.2, 4.5)
        end = s + leader.gap + leader.forward_speed * horizon + 25.0
        best, best_cost = None, math.inf
        for corridor in self.passing_lines.corridors:
            if side and corridor.side != side:
                continue
            if not self.corridor_clear(corridor, s, d, speed, line, leader, neighbors, horizon):
                continue
            cost = corridor.transit(s, end) + 0.05 * abs(corridor.offset(s + 0.8 * speed) - d)
            if cost < best_cost:
                best, best_cost = corridor, cost
        return best

    def next_leader(self, s: float, speed: float, line: LapPlan, neighbors: list[TrafficCar],
                    passed: TrafficCar) -> TrafficCar | None:
        """A slower car close ahead of the one just passed, so the pass continues past it."""
        ahead = [other for other in neighbors if other is not passed
                 and 0.0 < other.gap < max(40.0, 0.95 * speed)
                 and other.forward_speed < speed + 2.0
                 and abs(other.offset - line.reference(s + other.gap)[0]) < 4.0]
        return min(ahead, key=lambda other: other.gap) if ahead else None

    def plan_attack(self, observation: Observation, line: LapPlan, grip: float,
                    leader: TrafficCar, neighbors: list[TrafficCar]) -> Corridor | None:
        car = observation["self"]
        return self.passing_corridor(car["track_s"], car["track_d"], car["speed_mps"],
                                     leader, line, neighbors)

    def end_pass(self) -> None:
        self.returning = self.corridor
        self.corridor = None
        self.pass_car = None

    def release_ready(self, s: float, speed: float, line: LapPlan, grip: float, vertical_rate: float) -> bool:
        """Rejoin the racing line only where the two paths meet or the road is straight."""
        corridor = self.corridor
        if corridor is None:
            return True
        stations = [s + advance * max(speed, 10.0) for advance in (0.0, 0.4, 0.8, 1.2)]
        if max(abs(corridor.offset(x) - line.reference(x)[0]) for x in stations) < 1.2:
            return True
        curve = max(max(abs(line.reference(x)[2]), abs(corridor.plan.reference(x)[2])) for x in stations)
        return speed**2 * curve < 0.3 * available_grip(speed**2, grip, vertical_rate)

    def rear_escape(self, s: float, d: float, speed: float, margin: float,
                    neighbors: list[TrafficCar]) -> float | None:
        threatening = [car for car in neighbors if car.gap < -6.0 and car.forward_speed > speed + 8.0
                       and -car.gap < 1.9 * (car.forward_speed - speed)
                       and abs(car.predicted_offset(0.55) - d) < 2.3]
        if not threatening:
            return None
        rear = min(threatening, key=lambda car: -car.gap / (car.forward_speed - speed))
        lanes = [clamp(rear.predicted_offset(0.55) + side * 4.1, -margin, margin) for side in (-1, 1)]
        free = [lane for lane in lanes if abs(lane - rear.predicted_offset(0.55)) > 3.4
                and all(abs(lane - car.predicted_offset(0.6)) > 3.2 for car in neighbors if car is not rear
                        and abs(car.gap + 0.6 * (car.forward_speed - speed)) < 11.0)]
        return min(free, key=lambda lane: abs(lane - d)) if free else None

    def save_for_straight(self, observation: Observation, leader: TrafficCar, line: LapPlan,
                          corridor: Corridor | None) -> bool:
        car = observation["self"]
        s, speed = car["track_s"], car["speed_mps"]
        distance, now = car["race_distance_meters"], observation["time_seconds"]
        modes = observation.get("race_modes") or {}
        closing = speed - leader.forward_speed
        if (self.defending or observation["pit_phase"] != "racing" or leader.acceleration < -7.0
                or leader.gap <= 8.5 or leader.gap >= 0.95 * max(leader.forward_speed, 15.0)):
            self.wait_leader = None
            return False
        if (closing > 13.0 or modes.get("recharge_remaining_joules", 0.0) < 150_000
                or car["battery_fraction"] >= 0.36 or modes.get("straight_mode")):
            return False
        if self.wait_leader == leader.car_id and now < self.wait_until:
            return True
        if corridor is None or distance - self.last_wait_distance < 300.0:
            return False
        to_straight = min(((start - s) % line.length for start, _ in self.track.straight_mode_zones),
                          default=math.inf)
        # Compare the time lost following with the time cost of this corridor.
        # Allow a small cost for recovering energy before the next straight.
        wait = to_straight / max(leader.forward_speed, 15.0)
        laps = observation.get("race_laps")
        if (not 0.55 <= wait <= 3.2 or
                (laps is not None and laps * line.length - distance < to_straight + 80.0)):
            return False
        stations = [s + to_straight * f for f in (0.25, 0.5, 0.75, 1.0)]
        free_time = sum(to_straight / (4 * clamp(line.speed(x, 0.91), 14.0, 85.0)) for x in stations)
        pass_time = corridor.transit(s, s + to_straight)
        lost_time = max(0.0, wait - free_time)
        traffic_margin = 0.12 if leader.gap / max(closing, 1.0) > 1.4 else 0.0
        if lost_time > max(0.0, pass_time - free_time) + traffic_margin + 0.20:
            return False
        self.wait_until = now + wait
        self.attack_window_end = self.wait_until + 2.5
        self.wait_leader = leader.car_id
        self.last_wait_distance = distance
        return True

    def defensive_lane(self, observation: Observation, line: LapPlan, grip: float,
                       neighbors: list[TrafficCar], margin: float, front_blocked: bool) -> float | None:
        car = observation["self"]
        s, d, speed = car["track_s"], car["track_d"], car["speed_mps"]
        now, distance = observation["time_seconds"], car["race_distance_meters"]
        if self.defense_lane is not None:
            other = next((rival for rival in neighbors if rival.car_id == self.defense_car), None)
            if other is not None and (now < self.defense_until or abs(other.gap) < 10.0):
                return self.defense_lane
            self.defense_lane = None
            self.defense_car = None
        if (front_blocked or now < 8.0 or speed < 35.0 or distance - self.last_defense_distance < 240.0
                or observation["pit_phase"] != "racing"):
            return None
        rivals = [other for other in neighbors if other.same_race_position and -42.0 < other.gap < -15.0
                  and 3.0 < other.forward_speed - speed < 14.0
                  and 1.9 < -other.gap / (other.forward_speed - speed) < 3.4]
        if not rivals or any(-15.0 <= other.gap <= 12.0 for other in neighbors):
            return None
        stations = [s + speed * t for t in (0.85, 1.2, 1.65, 2.1)]
        if min(line.speed(x, grip) for x in stations) > 0.9 * speed:
            return None
        apex = max(stations, key=lambda x: abs(self.track.curvature_at(x)))
        curve = self.track.curvature_at(apex)
        if abs(curve) < 0.006 or speed > line.speed(s, grip) + 0.8:
            return None
        inside = -math.copysign(1.0, curve)
        road = self.track.sample(apex)
        room = min(margin, road.width_meters / 2 - _TRACK_MARGIN)
        lane = clamp(d + 2.55 * inside, -room + 1.25, room - 1.25)
        if (lane - d) * inside < 0.8 or abs(self.track.curvature_at(s)) * speed**2 > 12.0:
            return None
        # Move only before overlap, with room for the other car on either
        # side. Hold the selected lane instead of reacting to feints.
        for other in neighbors:
            for t in (0.45, 0.85, 1.2):
                gap = other.gap + (other.forward_speed - speed) * t
                aim = d + (lane - d) * min(1.0, t / 1.2)
                if abs(gap) < 8.0 and abs(aim - other.predicted_offset(t)) < 3.5:
                    return None
        rival = min(rivals, key=lambda other: -other.gap / (other.forward_speed - speed))
        self.last_defense_distance = distance
        self.defense_lane = lane
        self.defense_car = rival.car_id
        self.defense_until = now + 2.5
        return lane

    def update(self, observation: Observation, line: LapPlan, reference: float,
               grip: float) -> tuple[float, float, float]:
        car = observation["self"]
        s, d, speed = car["track_s"], car["track_d"], car["speed_mps"]
        dt = observation["delta_seconds"]
        road = self.track.samples[int(s % line.length)]
        neighbors = self.opponents(observation, line)
        time = observation["time_seconds"]
        course = car["heading_radians"] + car["sideslip_angle_radians"]
        lateral_speed = -speed * math.sin(course - road.heading_radians)
        if self.launch_offset is None:
            self.launch_offset = d
        launching = time < 4.1 and bool(neighbors)
        desired = self.launch_offset if launching else None
        margin = road.width_meters / 2 - 1.5
        safe_width = 3.25
        self.attacking = False
        self.waiting_for_straight = False
        self.defending = any(-22.0 < other.gap < -6.0 and other.forward_speed > speed + 2.0
                             for other in neighbors)

        blocking = []
        for other in neighbors:
            closing = speed - other.forward_speed
            if other.gap <= 0.0 or other.gap > 28.0 + max(0.0, closing) * 2.35:
                continue
            base_ahead, _, _ = line.reference(s + max(other.gap, 0.0))
            relative_time = clamp(other.gap / max(closing, 5.0), 0.0, 1.8)
            if min(abs(base_ahead - other.predicted_offset(relative_time)),
                   abs(d - other.offset)) < safe_width:
                blocking.append(other)

        if not launching:
            if self.pass_car is not None:
                passed = next((other for other in neighbors if other.car_id == self.pass_car), None)
                stalled = (passed is not None and time - self.pass_started > 3.2 and passed.gap > 9.0
                           and passed.forward_speed > speed - 3.0)
                clear = (passed is not None and passed.gap <
                         -max(14.0, 11.0 + max(0.0, passed.forward_speed - speed) * 0.55))
                if passed is None or passed.gap > 92.0 or stalled:
                    self.pass_car = None
                elif clear:
                    # Carry on past a queue rather than cutting into a short gap.
                    following = self.next_leader(s, speed, line, neighbors, passed)
                    corridor = None
                    if following is not None:
                        corridor = self.passing_corridor(s, d, speed, following, line, neighbors,
                                                         self.corridor.side)
                    if corridor is None:
                        self.pass_car = None
                    else:
                        self.corridor = corridor
                        self.pass_car = following.car_id
                        self.pass_started = time
                elif time - self.pass_checked > 0.3 and passed.gap > 2.0:
                    # Re-plan on the committed side when the target moves.
                    self.pass_checked = time
                    closing = max(speed - passed.forward_speed, 2.5)
                    horizon = clamp((passed.gap + 16.0) / closing, 1.2, 4.5)
                    if not self.corridor_clear(self.corridor, s, d, speed, line, passed, neighbors, horizon):
                        corridor = self.passing_corridor(s, d, speed, passed, line, neighbors, self.corridor.side)
                        if corridor is not None:
                            self.corridor = corridor
            if self.pass_car is None and self.corridor is not None and self.release_ready(
                    s, speed, line, grip, road.vertical_rate):
                self.end_pass()
            if blocking and self.corridor is None:
                leader = min(blocking, key=lambda other: other.gap)
                ahead_curve = max(abs(line.reference(s + advance * speed)[2]) for advance in (0.0, 0.5, 1.05, 1.65))
                can_move = speed**2 * ahead_curve < 0.51 * available_grip(speed**2, grip, road.vertical_rate)
                free_speed = line.speed(s + 0.85 * speed, grip)
                waiting = self.wait_leader == leader.car_id and self.save_for_straight(observation, leader, line, None)
                window = (self.wait_leader == leader.car_id and time < self.attack_window_end
                          and (time >= self.wait_until or (observation.get("race_modes") or {}).get("straight_mode")))
                pass_worthwhile = free_speed - leader.forward_speed > 10.0 and (
                    leader.forward_speed < 49.0 or speed - leader.forward_speed > 8.0 or window)
                if waiting:
                    self.waiting_for_straight = True
                elif leader.gap > 5.0 and leader.acceleration > -9.0 and pass_worthwhile and can_move:
                    corridor = self.plan_attack(observation, line, grip, leader, neighbors)
                    if corridor is not None and self.save_for_straight(observation, leader, line, corridor):
                        self.waiting_for_straight = True
                    elif corridor is not None:
                        self.corridor = corridor
                        self.pass_car = leader.car_id
                        self.wait_leader = None
                        self.pass_started = self.pass_checked = time
                        # A fast catch needs more braking margin on an
                        # unfamiliar line. Hold the margin through the pass.
                        self.pass_grip_scale = 0.86 if speed - leader.forward_speed > 4.0 else 0.92
            if self.corridor is not None:
                desired = self.corridor.offset(s)
                self.attacking = abs(desired - d) < 1.5
            elif time >= self.yield_until and blocking and speed > 22.0:
                # A close car ahead can force us to brake while a much faster
                # car approaches from behind. Leave a clear corridor early.
                curvature = max(abs(self.track.curvature_at(s + advance * speed))
                                for advance in (0.0, 0.6, 1.25))
                if speed**2 * curvature < 0.34 * available_grip(speed**2, grip, road.vertical_rate):
                    escape = self.rear_escape(s, d, speed, margin, neighbors)
                    if escape is not None:
                        self.yield_lane = escape
                        self.yield_until = time + 1.65
            if self.corridor is None and time < self.yield_until:
                desired = self.yield_lane
            elif self.corridor is None and self.returning is None:
                defensive = self.defensive_lane(observation, line, grip, neighbors, margin, bool(blocking))
                if defensive is not None:
                    desired = defensive
                    self.defending = True

        # Preserve the side of an overlapping car until both ends are clear.
        separation_accel = 0.0
        self.hold_low, self.hold_high = -math.inf, math.inf
        for other in neighbors:
            future_gap = other.gap + 0.5 * (other.forward_speed - speed) + 0.125 * min(other.acceleration, 0.0)
            near_overlap = abs(other.gap) < 9.5 or (other.gap * future_gap >= 0.0 and abs(future_gap) < 6.0)
            if not near_overlap or abs(other.offset - d) < 1.2:
                continue
            if other.offset > d:
                self.hold_high = min(self.hold_high, other.predicted_offset(0.22) - safe_width)
            else:
                self.hold_low = max(self.hold_low, other.predicted_offset(0.22) + safe_width)
            side = 1.0 if other.offset > d else -1.0
            separation = abs(other.offset - d)
            separation_speed = side * (other.lateral_speed - lateral_speed)
            projected = separation + 0.42 * separation_speed
            space = clamp(margin + side * d, 0.0, 1.0)
            correction = side * space * clamp((safe_width - projected) * 3.5, 0.0, 7.0)
            if abs(correction) > abs(separation_accel):
                separation_accel = correction
        if self.hold_low > self.hold_high:
            self.hold_low = self.hold_high = 0.5 * (self.hold_low + self.hold_high)
        if self.hold_low > -math.inf or self.hold_high < math.inf:
            requested = reference if desired is None else desired
            allowed = clamp(requested, self.hold_low, self.hold_high)
            if allowed != requested:
                desired = allowed

        if self.corridor is None and self.returning is not None:
            if self.lane_weight < 0.02 or desired is not None:
                self.returning = None
            else:
                self.lane = clamp(self.returning.offset(s), self.hold_low, self.hold_high)
        lane_rate = 0.0
        if desired is not None:
            desired = clamp(desired, -margin, margin)
            if self.corridor is not None or self.lane_weight < 0.02:
                self.lane = desired
            else:
                lane_rate = clamp(3.5 * (desired - self.lane), -4.2, 4.2)
                self.lane += lane_rate * dt
        if observation["tick"] == 0 and launching:
            self.lane_weight = 1.0
        destination = 1.0 if desired is not None else 0.0
        maximum_rate = min(1.85, 3.4 / max(1.0, abs(self.lane - reference)))
        rate = clamp(3.1 * (destination - self.lane_weight), -maximum_rate, maximum_rate)
        self.lane_weight_rate += clamp(rate - self.lane_weight_rate, -7.5 * dt, 7.5 * dt)
        self.lane_weight = clamp(self.lane_weight + self.lane_weight_rate * dt, 0.0, 1.0)
        applied = clamp(reference + self.lane_weight * (self.lane - reference), -margin, margin)
        lane_change_speed = clamp(self.lane_weight_rate * (self.lane - reference)
                                  + self.lane_weight * lane_rate, -4.1, 4.1)

        speed_limit = math.inf
        grip_scale = 1.0
        self.following = False
        current_bias = d - reference
        path = self.corridor or self.returning
        for other in neighbors:
            if other.gap <= 0.0:
                continue
            entry_speed = max(0.0, other.forward_speed + 0.24 * min(0.0, other.acceleration))
            closing = max(2.0, speed - entry_speed)
            prediction = clamp((other.gap - 6.0) / closing, 0.0, 0.9)
            own_bias = current_bias + clamp(applied - d, -3.5 * prediction, 3.5 * prediction)
            # Compare both cars where we would meet, each on its own path:
            # our corridor or line bias, and the other's line or held lane.
            station = s + other.gap
            line_there = line.reference(station)[0]
            if path is not None and self.lane_weight > 0.0:
                own_there = line_there + self.lane_weight * (path.offset(station) - line_there)
            else:
                own_there = line_there + own_bias
            gap_at_catch = abs(own_there - self.predicted_path(other, line, station, prediction))
            if other.follows_line:
                gap_now = abs(current_bias - other.predicted_bias(0.0))
            else:
                gap_now = abs(d - other.offset)
            lateral_gap = abs(d - other.predicted_offset(prediction))
            if min(gap_at_catch, gap_now) > safe_width and (other.gap >= 15.0 or lateral_gap > 3.35):
                continue
            clearance = max(0.0, other.gap - 8.5)
            safe_stop_speed = math.sqrt(entry_speed**2 + 2.0 * 8.0 * clearance)
            follow = max(0.0, entry_speed + (clearance - 0.25 * speed) * 1.5)
            speed_limit = min(speed_limit, safe_stop_speed, follow)
            grip_scale = min(grip_scale, 1.0 - 0.10 * clamp((68.0 - other.gap) / 51.0, 0.0, 1.0))
            self.following |= other.gap < 65.0
        self.grip_scale += 0.13 * (grip_scale - self.grip_scale)
        return speed_limit, lane_change_speed, separation_accel


class PracticeDriver:
    """Tracks a racing line and allocates its grip to steering, braking and drive."""

    def __init__(self, track: Track) -> None:
        self.track = track
        self.plan = LapPlan(track)
        self.passing_lines = PassingLines(track)
        self.road_plan = self.passing_lines.center
        self.traffic = Traffic(track, self.passing_lines)
        self.grip = 0.92
        self.brake_zones = sorted((start % track.length_meters, share) for (_, start), share
                                  in zip(track.brake_balance_zones, SILVERSTONE_BRAKE_BALANCE))
        self.pit_intent_lap: int | None = None

    def front_share(self, s: float) -> float:
        """Front brake share of the BBAL zone at this station."""
        zones = self.brake_zones
        if not zones:
            return 0.52
        s %= self.track.length_meters
        share = zones[-1][1]
        for start, value in zones:
            if start > s:
                break
            share = value
        return share

    def update_grip(self, car: dict) -> None:
        steering = car["steering"]
        # Invert the load-sensitive tyre model to estimate temperature, wear
        # and surface effects. Using each wheel load separates weight transfer.
        normalized_load = sum((max(25.0, tire["load_n"]) / nominal) ** 0.7 * nominal
                              for tire, nominal in zip(car["tires"], _TIRE_LOADS)) / _MASS
        measured = (steering["front_grip_accel"] + steering["rear_grip_accel"]) / (2.05 * normalized_load)
        self.grip += 0.055 * (clamp(measured, 0.54, 1.12) - self.grip)

    def __call__(self, observation: Observation) -> Command:
        car = observation["self"]
        speed = car["speed_mps"]
        s = car["track_s"]
        d = car["track_d"]
        estimate = car["steering"]
        self.update_grip(car)
        offset, heading, _ = self.plan.reference(s)
        preview_s = s + 1.5 + speed * 0.105
        _, _, future_curvature = self.plan.reference(preview_s)
        road = self.track.samples[int(s % self.plan.length)]
        traffic_limit, lane_change_speed, separation_accel = self.traffic.update(observation, self.plan, offset, self.grip)
        weight = self.traffic.lane_weight
        corridor = self.traffic.corridor or self.traffic.returning
        bias = weight * (self.traffic.lane - offset)
        if weight > 0.001:
            if corridor is None:
                _, road_heading, _ = self.road_plan.reference(s)
                _, _, road_curvature = self.road_plan.reference(preview_s)
                parallel_curvature = road_curvature / max(0.75, 1.0 + road_curvature * self.traffic.lane)
            else:
                lane_offset, road_heading, _ = corridor.plan.reference(s)
                _, _, parallel_curvature = corridor.plan.reference(preview_s)
                lane_offset = clamp(lane_offset, self.traffic.hold_low, self.traffic.hold_high)
                bias = weight * (lane_offset - offset)
            future_curvature += weight * (parallel_curvature - future_curvature)
            heading += weight * angle(road_heading - heading)
            heading -= math.atan2(lane_change_speed, max(speed, 15.0))
        error = d - clamp(offset + bias, -road.width_meters / 2 + 1.5, road.width_meters / 2 - 1.5)
        sideslip = car["sideslip_angle_radians"]
        yaw_rate = car["yaw_rate_radians_per_second"]
        course_error = angle(heading - car["heading_radians"] - sideslip)
        horizon = 10.0 + 0.43 * speed
        curvature = future_curvature + 2.4 * error / horizon**2 + 2.25 * course_error / horizon
        offset_rate = -speed * math.sin(angle(car["heading_radians"] + sideslip - road.heading_radians))
        projected_offset = d + 0.28 * offset_rate
        projected_road = self.track.samples[int((s + 0.28 * speed) % self.plan.length)]
        boundary_error = max(0.0, abs(projected_offset) - (projected_road.width_meters / 2 - 1.25))
        boundary_accel = math.copysign(clamp(5.2 * boundary_error, 0.0, 11.0), projected_offset)
        curvature += (separation_accel + boundary_accel) / max(speed**2, 9.0**2)
        steering = steering_for_curvature(estimate, curvature)
        rear_slip = 0.0
        if speed > 7.0:
            rear_arm = estimate["rear_arm_meters"]
            rear_slip = math.atan2(speed * math.sin(sideslip) - rear_arm * yaw_rate, speed * math.cos(sideslip))
            lateral_demand = (estimate["curvature_demand_scale"] * speed**2 * curvature
                              + estimate["road_lateral_demand"])
            rear_share = lateral_demand * estimate["front_arm_meters"] / (
                estimate["wheel_base_meters"] * max(estimate["rear_grip_accel"], 0.1))
            target_sideslip = rear_arm * curvature - _inverse_slip_curve(clamp(rear_share, -0.9, 0.9))
            correction = (0.66 * (sideslip - target_sideslip) + 0.115 * (speed * curvature - yaw_rate))
            steering = clamp(steering + clamp(correction, -0.30, 0.30) / estimate["max_steer_angle_radians"], -1.0, 1.0)

        future_s = s + speed * 0.13
        planning_grip = self.grip * self.traffic.grip_scale * (1.0 - weight * 0.17)
        target = min(self.corner_speed(future_s, planning_grip, weight, corridor), traffic_limit)
        next_target = min(self.corner_speed(future_s + 5.0, planning_grip, weight, corridor), traffic_limit)
        preview_brake = min(0.0, (next_target**2 - target**2) / 10.0)
        race_modes = observation.get("race_modes") or {}
        resistance = drag(speed**2)
        if race_modes:
            air_speed_scale = 1.0 - car.get("air_velocity_deficit", 0.0)
            drag_scale = 0.65 if race_modes["straight_mode"] else 1.0
            resistance = _ROLL + _DRAG * speed**2 * drag_scale * air_speed_scale**2
        acceleration = resistance + 6.2 * (target - speed) + preview_brake
        acceleration += _GRAVITY * road.grade
        if abs(error) > 2.5 and speed > 10.0:
            acceleration = min(acceleration, 5.0 - 2.5 * (abs(error) - 2.5))
        if speed > 12.0:
            # Keep rear drive from taking grip from a loaded rear axle.
            excess_slip = max(0.0, abs(rear_slip) - 0.075)
            acceleration = min(acceleration, 12.0 - 190.0 * excess_slip)
            if excess_slip > 0.035 and speed < traffic_limit + 7.0:
                acceleration = max(acceleration, -7.0)
            if boundary_error > 0.15:
                acceleration = min(acceleration, 3.0 - 3.4 * boundary_error)
        if acceleration < 0.0:
            # Keep each axle inside its friction ellipse at the fixed brake
            # dial. Axle grip comes from the observed loads, so it includes
            # weight transfer and lost downforce in a wake. The rear keeps a
            # margin because a saturated rear axle spins the car.
            share = observation.get("held_front_brake_share")
            if share is None:
                share = self.front_share(s)
            lateral = abs(estimate["actual_lateral_accel"])
            base = estimate["wheel_base_meters"]
            front_grip = estimate["front_grip_accel"]
            rear_grip = estimate["rear_grip_accel"]
            front_lateral = lateral * estimate["rear_arm_meters"] / base
            rear_lateral = lateral * estimate["front_arm_meters"] / base
            front = math.sqrt(max(front_grip**2 - front_lateral**2, (0.25 * front_grip)**2))
            rear = math.sqrt(max(rear_grip**2 - rear_lateral**2, (0.25 * rear_grip)**2))
            acceleration = max(acceleration, -min(front / share, _REAR_BRAKE_USE * rear / (1.0 - share)))
        throttle = clamp(acceleration / car["capabilities"]["max_drive_acceleration"], 0.0, 1.0)
        brake = clamp(-acceleration / car["maximum_brake_deceleration_mps2"], 0.0, 1.0)
        charge = car["battery_fraction"]
        deploy = self.deploy(charge, speed, target)
        harvest = 0.0
        if race_modes.get("lap_recharge_limit_joules", 0.0) > 0:
            if throttle > 0.65 and speed + 1.0 < target:
                if self.traffic.attacking:
                    deploy = max(deploy, clamp(charge * (4.5 if race_modes["overtake"] else 3.2), 0.0, 1.0))
                elif self.traffic.defending:
                    deploy = max(deploy, clamp(charge * 2.5, 0.0, 0.85))
                elif self.traffic.following:
                    deploy *= 0.72
            if (brake == 0.0 and throttle < 1.0 and charge < 0.58 and abs(rear_slip) < 0.10
                    and not (self.traffic.defending and throttle > 0.65 and speed < target - 1.0)
                    and race_modes["recharge_remaining_joules"] > 0.0):
                # Reserve wheel power first. Charge with the unused part of
                # the ICE output while a corner or traffic caps the pedal.
                wheel_watts = _MASS * (speed + 2.0) * throttle * car["capabilities"]["max_drive_acceleration"]
                harvest = clamp((395_000.0 - wheel_watts) * 0.85 / 350_000.0, 0.0,
                                min(0.65, 2.1 * (0.58 - charge)))
                if harvest > 0:
                    deploy = 0.0
            if self.traffic.waiting_for_straight:
                deploy = 0.0
        return self.pit_approach(observation, Command(steering, throttle, brake, deploy, None, harvest))

    def pit_approach(self, observation: Observation, command: Command) -> Command:
        car = observation["self"]
        wear = max(tire["wear"] for tire in car["tires"])
        laps = observation.get("race_laps")
        lap = observation["completed_laps"] + 1
        remaining = laps - lap if laps is not None else 1
        if remaining < 1 or observation["pit_phase"] not in ("racing", "requested"):
            return command
        s, speed = car["track_s"], car["speed_mps"]
        distance = (self.track.starting_line_s - s) % self.track.length_meters
        if self.track.length_meters != 5891 or not 170.0 <= distance <= 309.0:
            return command
        degraded = wear > 0.75 or remaining >= 8 and (wear > 0.56 or wear > 0.34 and self.grip < 0.82)
        # Silverstone solo A/B puts a service and rejoin near 22 seconds.
        # Budget a little more before committing to a medium-to-soft stop.
        medium_to_soft = (car["compound"].endswith("/medium") and lap >= 6
                          and remaining <= 19 and 1.45 * remaining > 24.0)
        if self.pit_intent_lap != lap:
            if not degraded and not medium_to_soft:
                return command
            if self.traffic.defending or self.traffic.corridor is not None:
                return command
            rivals = [other for other in observation["cars"] if other["id"] != car["id"]]
            if any(other["pit_phase"] not in ("racing", "requested")
                   or (other["pit_phase"] == "requested"
                       and 0.0 < (other["track_s"] - s) % self.track.length_meters < 180.0)
                   for other in rivals):
                return command
            # Estimate rejoin traffic using physical track offsets so a
            # lapped car still counts. Keep a conservative time window.
            rejoin_busy = any(19.0 < ((s - other["track_s"]) % self.track.length_meters) / 62.0 < 26.0
                              for other in rivals)
            if rejoin_busy and not degraded:
                return command
            self.pit_intent_lap = lap
        compound = "soft" if medium_to_soft or remaining <= 13 else "medium"
        target = min(42.0, math.sqrt(24.0**2 + 10.0 * max(0.0, distance - 170.0)))
        correction = 2.7 * (target - speed)
        brake = max(command.brake, clamp(-correction / car["maximum_brake_deceleration_mps2"], 0.0, 1.0))
        throttle = min(command.throttle, clamp(correction / car["capabilities"]["max_drive_acceleration"], 0.0, 1.0))
        steering = command.steering
        if distance < 279.0 and self.traffic.corridor is None and not self.traffic.defending:
            aim = self.track.sample(s + 12.0 + 0.52 * speed)
            dx, dy = aim.x + aim.normal_x - car["x"], aim.y + aim.normal_y - car["y"]
            heading = car["heading_radians"]
            curve = 2.0 * (-math.sin(heading) * dx + math.cos(heading) * dy) / max(dx**2 + dy**2, 1.0)
            steering = steering_for_curvature(car["steering"], curve)
        return Command(steering, throttle, brake, 0.0, compound)

    @staticmethod
    def deploy(charge: float, speed: float, target: float) -> float:
        if speed < 24.0 or speed > target + 0.3:
            return 0.0
        weight = clamp((100.0 - speed) / 75.0, 0.12, 1.0)
        return clamp(weight + 2.1 * (charge - 0.1), 0.0, 1.0)

    def corner_speed(self, s: float, grip: float, weight: float, corridor: Corridor | None) -> float:
        speed = self.plan.speed(s, grip)
        if corridor is not None:
            alternate = corridor.plan.speed(s, grip * self.traffic.pass_grip_scale)
            share = max(0.65, weight) if corridor is self.traffic.corridor else min(1.0, 3.0 * weight)
            return speed + share * min(0.0, alternate - speed)
        if weight > 0.001:
            alternate = self.road_plan.speed(s, grip * 0.92)
            speed += weight * min(0.0, alternate - speed)
        return speed


if __name__ == "__main__":
    serve(lambda _car_id, track: PracticeDriver(track), brake_balance=SILVERSTONE_BRAKE_BALANCE)
