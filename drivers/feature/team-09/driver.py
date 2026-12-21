"""Team 9 Silverstone controller. Phase 2, physics v7, seed 42.

Start 2026-11-29T02:44:00Z. Submit window 03:19:00Z–03:29:00Z.
Soft start. One stop to hard on races of 12 laps or more once wear is high.
"""

from __future__ import annotations

import math

import numpy as np

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

MASS = 768.0
GRAVITY = 9.81
MU = 2.15  # soft; live axle grip rescales the profile
DOWNFORCE = 3.15
DRAG = 0.83
LOAD_SENS = 0.30
# Share of the modelled lateral limit used for the planned line. Live grip
# and the in-corner limiter trim this further.
PLAN_USAGE = 0.75
BRAKE_USAGE = 0.72
CAR_HALF_WIDTH = 0.95
EDGE_MARGIN = 1.35

PEAK_SLIP = 0.13962634
_TAIL = 0.7
_SHAPE = 2.0 - 2.0 / math.pi * math.asin(_TAIL)
_STIFFNESS = math.tan(math.pi / (2.0 * _SHAPE)) / PEAK_SLIP
_INVERSION = 0.9
_FULL_SLIP = 0.35


def _limit_slope(values: np.ndarray, slope: float) -> np.ndarray:
    """Keep a circular trace from changing faster than `slope` per sample."""
    out = values.copy()
    count = len(out)
    for _ in range(3):
        for index in range(count):
            nxt = (index + 1) % count
            out[nxt] = min(max(out[nxt], out[index] - slope), out[index] + slope)
        for index in range(count - 1, -1, -1):
            nxt = (index + 1) % count
            out[index] = min(max(out[index], out[nxt] - slope), out[nxt] + slope)
    return out


def _smooth(values: np.ndarray, radius: int) -> np.ndarray:
    if radius <= 0:
        return values.copy()
    kernel = np.ones(2 * radius + 1, dtype=np.float64) / (2 * radius + 1)
    padded = np.concatenate((values[-radius:], values, values[:radius]))
    return np.convolve(padded, kernel, mode="valid")


def _wrap_index(index: int, length: int) -> int:
    return index % length


def _signed_delta(delta: float, length: float) -> float:
    half = length * 0.5
    return (delta + half) % length - half


def _inverse_slip(force_share: float, peak_scale: float) -> float:
    scale = max(peak_scale, 0.05)
    share = min(0.995, max(-0.995, force_share))
    return scale * math.tan(math.asin(share) / _SHAPE) / _STIFFNESS


def _angle_for(steering: dict, curvature: float) -> float:
    """Port of SteeringEstimate.AngleFor. Returns a road-wheel angle in radians."""
    wheel_base = max(float(steering["wheel_base_meters"]), 1e-4)
    front_arm = max(float(steering["front_arm_meters"]), 1e-4)
    rear_arm = max(float(steering["rear_arm_meters"]), 1e-4)
    front_capacity = max(float(steering["front_grip_accel"]), 1e-4)
    rear_capacity = max(float(steering["rear_grip_accel"]), 1e-4)
    holdable = _INVERSION * min(
        front_capacity * wheel_base / rear_arm,
        rear_capacity * wheel_base / front_arm,
    )
    demand_scale = float(steering["curvature_demand_scale"])
    road = float(steering["road_lateral_demand"])
    lateral = demand_scale * float(steering["speed_meters_per_second"]) ** 2 * curvature + road
    corner = min(holdable, max(-holdable, lateral))
    front_share = rear_arm / wheel_base * corner
    rear_share = front_arm / wheel_base * corner
    slip = _inverse_slip(front_share / front_capacity, float(steering["front_peak_slip_angle_ratio"]))
    slip -= _inverse_slip(rear_share / rear_capacity, 1.0)
    loaded = _FULL_SLIP * max(front_capacity + rear_capacity, 1e-4)
    lateral_load = min(1.0, max(0.0, abs(float(steering["actual_lateral_accel"])) / loaded))
    kinematic = math.atan(wheel_base * curvature)
    feedback = float(steering["curvature_feedback_gain"]) * wheel_base * (
        curvature - float(steering["actual_curvature"])
    )
    maximum = max(float(steering["max_steer_angle_radians"]), 0.0)
    return min(maximum, max(-maximum, kinematic + slip * lateral_load + feedback))


def _lat_capacity(speed: float) -> float:
    """Whole-car lateral acceleration from static load sensitivity, m/s^2."""
    weight = MASS * GRAVITY
    load = weight + DOWNFORCE * speed * speed
    ratio = load / weight
    return MU * GRAVITY * ratio ** (1.0 - LOAD_SENS)


def _brake_capacity(speed: float) -> float:
    drag_accel = DRAG * speed * speed / MASS
    return BRAKE_USAGE * _lat_capacity(speed) + drag_accel + 0.18


class _Plan:
    def __init__(self, track: Track) -> None:
        samples = track.samples
        self.length = float(track.length_meters)
        self.start_s = float(track.starting_line_s)
        self.n = len(samples)
        self.x = np.array([s.x for s in samples], dtype=np.float64)
        self.y = np.array([s.y for s in samples], dtype=np.float64)
        self.heading = np.array([s.heading_radians for s in samples], dtype=np.float64)
        self.kappa = np.array([s.curvature for s in samples], dtype=np.float64)
        self.width = np.array([s.width_meters for s in samples], dtype=np.float64)
        self.nx = np.array([s.normal_x for s in samples], dtype=np.float64)
        self.ny = np.array([s.normal_y for s in samples], dtype=np.float64)
        half = np.maximum(self.width * 0.5 - EDGE_MARGIN, 0.4)
        kappa_s = _smooth(self.kappa, 8)
        offset = self._racing_offset(kappa_s, half)
        self.offset = offset
        self.line_x = self.x + offset * self.nx
        self.line_y = self.y + offset * self.ny
        self.line_kappa = self._path_curvature(self.line_x, self.line_y)
        hx = np.roll(self.line_x, -1) - np.roll(self.line_x, 1)
        hy = np.roll(self.line_y, -1) - np.roll(self.line_y, 1)
        self.line_heading = np.arctan2(hy, hx)
        self.speed = self._speed_profile(kappa_s)

    def _racing_offset(self, kappa: np.ndarray, half: np.ndarray) -> np.ndarray:
        # Positive curvature is a left turn. Positive offset is to the right,
        # so the inside of a left turn is a negative offset. Keep the shift
        # small and heavily filtered so the path curvature stays near the centreline.
        shaped = _smooth(kappa, 18)
        raw = np.clip(-shaped / 0.012, -1.0, 1.0) * half * 0.22
        return np.clip(_smooth(raw, 28), -half * 0.35, half * 0.35)

    def _path_curvature(self, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        span = 5
        x0, y0 = np.roll(px, span), np.roll(py, span)
        x2, y2 = np.roll(px, -span), np.roll(py, -span)
        a = np.hypot(px - x0, py - y0)
        b = np.hypot(x2 - px, y2 - py)
        c = np.hypot(x2 - x0, y2 - y0)
        area = (px - x0) * (y2 - y0) - (x2 - x0) * (py - y0)
        kappa = 2.0 * area / np.maximum(a * b * c, 1e-3)
        return _smooth(kappa, 6)

    def _speed_profile(self, center_kappa: np.ndarray) -> np.ndarray:
        n = self.n
        # Keep sharp peaks. A box smooth hides the apex and the car arrives too fast.
        absolute = np.abs(center_kappa)
        kappa = np.maximum.reduce([np.roll(absolute, -shift) for shift in range(12)])
        speed = np.empty(n, dtype=np.float64)
        for index in range(n):
            bend = float(kappa[index])
            if bend < 0.0015:
                speed[index] = 102.0
                continue
            low, high = 12.0, 102.0
            for _ in range(16):
                mid = 0.5 * (low + high)
                if mid * mid * bend <= _lat_capacity(mid) * PLAN_USAGE:
                    low = mid
                else:
                    high = mid
            speed[index] = low
        for _ in range(6):
            for index in range(n - 1, -1, -1):
                nxt = speed[(index + 1) % n]
                allowed = math.sqrt(max(0.0, nxt * nxt + 2.0 * _brake_capacity(nxt) * 1.0))
                if speed[index] > allowed:
                    speed[index] = allowed
        return _smooth(speed, 3)

    def sample_speed(self, station: float) -> float:
        wrapped = station % self.length
        index = int(wrapped) % self.n
        fraction = wrapped - index
        return float(self.speed[index] * (1.0 - fraction) + self.speed[(index + 1) % self.n] * fraction)

    def ahead(self, station: float, distance: float) -> tuple[float, float, float, float]:
        wrapped = (station + distance) % self.length
        index = int(wrapped) % self.n
        fraction = wrapped - math.floor(wrapped)
        nxt = (index + 1) % self.n
        x = self.line_x[index] * (1.0 - fraction) + self.line_x[nxt] * fraction
        y = self.line_y[index] * (1.0 - fraction) + self.line_y[nxt] * fraction
        offset = self.offset[index] * (1.0 - fraction) + self.offset[nxt] * fraction
        kappa = self.line_kappa[index] * (1.0 - fraction) + self.line_kappa[nxt] * fraction
        return float(x), float(y), float(offset), float(kappa)


class _Controller:
    def __init__(self, car_id: str, track: Track) -> None:
        self.car_id = car_id
        self.plan = _Plan(track)
        self.grip_scale = 1.0
        self.prev_steer = 0.0
        self.pitted = False
        self.pit_armed = False
        self.saw_pit = False

    def __call__(self, observation: Observation) -> Command:
        me = observation["self"]
        steering_state = me["steering"]
        speed = float(me["speed_mps"])
        station = float(me["track_s"])
        lateral = float(me["track_d"])
        heading = float(me["heading_radians"])
        index = int(station) % self.plan.n
        half_width = float(self.plan.width[index]) * 0.5
        self._update_grip(speed, steering_state)

        race_laps = int(observation.get("race_laps") or 1)
        completed = int(observation["completed_laps"])
        pit_phase = str(observation.get("pit_phase") or "racing")
        wear = self._wear(me)
        self._update_pit_plan(race_laps, completed, pit_phase, wear)

        line_shift, throttle_cap, extra_brake = self._traffic(
            observation, me, speed, half_width, lateral, float(self.plan.kappa[index])
        )
        preview = max(16.0, min(42.0, 14.0 + 0.32 * speed))
        if abs(float(self.plan.kappa[index])) > 0.012:
            preview = min(preview, 18.0)
        aim_x, aim_y, line_d, line_kappa = self.plan.ahead(station, preview)
        nx = float(self.plan.nx[index])
        ny = float(self.plan.ny[index])
        aim_x += line_shift * nx
        aim_y += line_shift * ny
        dx = aim_x - float(me["x"])
        dy = aim_y - float(me["y"])
        left = -math.sin(heading) * dx + math.cos(heading) * dy
        kappa_cmd = 2.0 * left / max(dx * dx + dy * dy, 16.0)
        # If the car is already near the edge, bias the aim back to the centreline.
        if abs(lateral) > half_width - 1.6:
            kappa_cmd += max(-0.04, min(0.04, 0.008 * lateral))
        kappa_cmd = max(-0.22, min(0.22, kappa_cmd))
        wheel = math.atan(3.1 * kappa_cmd)
        max_wheel = max(float(steering_state["max_steer_angle_radians"]), 0.2)
        steer = max(-1.0, min(1.0, wheel / max_wheel))
        steer = self.prev_steer + max(-0.045, min(0.045, steer - self.prev_steer))
        self.prev_steer = steer

        sideslip = float(me["sideslip_angle_radians"])
        if abs(sideslip) > 0.30:
            steer = self.prev_steer + max(-0.2, min(0.2, 0.35 * sideslip))
            self.prev_steer = steer
            throttle_cap = min(throttle_cap, 0.15)

        grip_now = self.grip_scale
        profile = min(self.plan.sample_speed(station), self.plan.sample_speed(station + 8.0))
        profile *= math.sqrt(max(0.55, min(1.2, grip_now)))
        if race_laps <= 3 and completed == 0:
            profile *= 0.97
        if self.pit_armed:
            signed = _signed_delta(station - self.plan.start_s, self.plan.length)
            if -900.0 <= signed < -165.0:
                profile = min(profile, 38.0)

        if abs(lateral) > half_width - 1.4:
            profile = min(profile, max(26.0, speed * 0.8))

        throttle, brake = self._pedals(speed, profile, steering_state, float(self.plan.kappa[index]))
        throttle = min(throttle, throttle_cap)
        brake = min(1.0, brake + extra_brake)
        if brake > 0.02:
            throttle = 0.0

        deploy, harvest = self._ers(observation, me, speed, throttle, brake, race_laps, completed)
        pit = self._pit_command(station, pit_phase)
        if pit is not None:
            self.saw_pit = True

        return Command(
            steering=max(-1.0, min(1.0, steer)),
            throttle=max(0.0, min(1.0, throttle)),
            brake=max(0.0, min(1.0, brake)),
            ers_deploy=deploy,
            ers_harvest=harvest,
            pit=pit,
        )

    def _update_grip(self, speed: float, steering_state: dict) -> None:
        if speed < 25.0:
            return
        if abs(float(steering_state["actual_lateral_accel"])) > 8.0:
            return
        observed = float(steering_state["front_grip_accel"]) + float(steering_state["rear_grip_accel"])
        predicted = _lat_capacity(speed)
        if observed < 8.0 or predicted < 8.0:
            return
        ratio = max(0.62, min(1.18, observed / predicted))
        self.grip_scale = 0.97 * self.grip_scale + 0.03 * ratio

    def _wear(self, me: dict) -> float:
        tires = me.get("tires") or []
        if not tires:
            return 0.0
        return sum(float(tire["wear"]) for tire in tires) / len(tires)

    def _update_pit_plan(self, race_laps: int, completed: int, pit_phase: str, wear: float) -> None:
        if pit_phase == "service":
            self.pitted = True
            self.pit_armed = False
        if pit_phase == "racing" and self.saw_pit and not self.pitted:
            self.saw_pit = False
        remaining = race_laps - completed
        if self.pitted or race_laps < 12 or remaining < 7 or completed < 2:
            return
        if wear > 0.40:
            self.pit_armed = True

    def _pit_command(self, station: float, pit_phase: str) -> str | None:
        if not self.pit_armed or self.pitted or pit_phase != "racing":
            return None
        signed = _signed_delta(station - self.plan.start_s, self.plan.length)
        if -325.0 <= signed < -175.0:
            return "hard"
        return None

    def _line_heading(self, station: float) -> float:
        wrapped = station % self.plan.length
        index = int(wrapped) % self.plan.n
        fraction = wrapped - index
        a = float(self.plan.line_heading[index])
        b = float(self.plan.line_heading[(index + 1) % self.plan.n])
        return a + fraction * _signed_delta(b - a, math.tau)

    def _lookahead(self, speed: float, index: int) -> float:
        bend = abs(float(self.plan.line_kappa[index]))
        distance = 8.0 + 0.30 * speed
        if bend > 0.01:
            distance = min(distance, 16.0)
        elif bend > 0.004:
            distance = min(distance, 24.0)
        return max(9.0, min(46.0, distance))

    def _clip_line(self, offset: float, half_width: float) -> float:
        limit = max(0.3, half_width - EDGE_MARGIN)
        return max(-limit, min(limit, offset))

    def _pedals(self, speed: float, profile: float, steering_state: dict, kappa: float) -> tuple[float, float]:
        error = speed - profile
        max_brake = max(float(steering_state.get("max_steer_angle_radians", 0.8)), 0.2)
        # The command brake is a fraction of the car's brake authority, not of the tyre limit.
        # maximum_brake is on the parent; 57 m/s^2 is the published actuator ceiling.
        brake_authority = 57.0
        if error > 0.6:
            desired = min(_brake_capacity(speed), error * 4.2 + 2.0)
            brake = min(1.0, desired / brake_authority)
            throttle = 0.0
        elif error > -0.8:
            throttle = max(0.0, min(1.0, 0.45 + (-error) * 0.7))
            brake = 0.0
        else:
            throttle = 1.0
            brake = 0.0

        grip = max(
            8.0,
            float(steering_state["front_grip_accel"]) + float(steering_state["rear_grip_accel"]),
        )
        lat_use = abs(float(steering_state["actual_lateral_accel"])) / grip
        # Rear-drive car: leave the rear a share of the circle once the corner is loaded.
        if lat_use > 0.62:
            throttle = min(throttle, max(0.0, (0.96 - lat_use) / 0.34))
        if lat_use > 0.90 and speed > 18.0:
            brake = max(brake, min(0.35, (lat_use - 0.90) * 2.0))
            throttle = 0.0
        if brake > 0.02 and lat_use > 0.40:
            brake *= max(0.2, 1.0 - lat_use)
        # Finish the big brake on the straight. Trail-braking on this fixed
        # balance steps the rear out once the corner is loaded.
        if abs(kappa) > 0.008 and error < 8.0:
            brake = min(brake, 0.05 if error < 3.0 else 0.12)
            if brake > 0.02:
                throttle = 0.0
        _ = max_brake
        return throttle, brake

    def _ers(
        self,
        observation: Observation,
        me: dict,
        speed: float,
        throttle: float,
        brake: float,
        race_laps: int,
        completed: int,
    ) -> tuple[float, float]:
        if brake > 0.02 or throttle < 0.35:
            return 0.0, 0.0
        battery = float(me["battery_fraction"])
        modes = observation.get("race_modes") or {}
        limited = bool(modes.get("power_limited"))
        overtake = bool(modes.get("overtake"))
        # Qualifying: the out lap stores the battery, the flying lap spends it.
        if race_laps <= 3 and completed == 0:
            if battery < 0.92 and speed > 62.0:
                return 0.0, 0.45
            return (0.35 if speed < 50.0 else 0.0), 0.0
        if battery <= 0.04:
            return 0.0, 0.0
        if overtake or (race_laps <= 3 and completed >= 1):
            return 1.0, 0.0
        if limited and battery < 0.55 and speed > 60.0:
            return 0.0, 0.55
        if speed < 68.0:
            return (1.0 if battery > 0.12 else 0.4), 0.0
        if battery > 0.45:
            return 0.55, 0.0
        if battery < 0.22 and speed > 74.0:
            return 0.0, 0.5
        return 0.2, 0.0

    def _traffic(
        self,
        observation: Observation,
        me: dict,
        speed: float,
        half_width: float,
        my_lateral: float,
        curvature: float,
    ) -> tuple[float, float, float]:
        my_distance = float(me["race_distance_meters"])
        shift = 0.0
        throttle_cap = 1.0
        extra_brake = 0.0
        straight = abs(curvature) < 0.004 and speed > 35.0
        for car in observation["cars"]:
            if car["id"] == self.car_id:
                continue
            if str(car.get("pit_phase") or "racing") not in ("racing", "requested"):
                continue
            gap = float(car["race_distance_meters"]) - my_distance
            lateral_gap = float(car["track_d"]) - my_lateral
            overlap = abs(lateral_gap) < 2.05
            if 0.0 < gap < 14.0 and overlap:
                throttle_cap = 0.0
                if gap < 6.0 and straight:
                    extra_brake = max(extra_brake, 0.06)
            elif -6.0 < gap <= 0.0 and overlap:
                throttle_cap = min(throttle_cap, 0.7)
            if straight and 4.0 < gap < 80.0 and abs(lateral_gap) < 3.0:
                direction = -1.0 if lateral_gap >= 0.0 else 1.0
                room = half_width - CAR_HALF_WIDTH - (my_lateral if direction > 0.0 else -my_lateral)
                if room > 1.8:
                    shift += direction * min(1.15, 0.9 * (80.0 - gap) / 80.0)
        limit = max(0.0, half_width - EDGE_MARGIN - abs(my_lateral) - 0.4)
        return max(-limit, min(limit, shift)), throttle_cap, extra_brake


def create_driver(car_id: str, track: Track) -> Driver:
    return _Controller(car_id, track)


if __name__ == "__main__":
    serve(create_driver, starting_compound="soft")
