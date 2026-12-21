"""Team 05 - AI Grand Prix, Silverstone (2026 spec, Phase 2).

Controller
==========
Path
    The published reference line is followed with a pure-pursuit controller.
    The look-ahead is long and grows with speed, so a lateral offset is
    corrected gently instead of snapping the wheel.

Speed
    A speed profile is built once, at start-up, from the curvature of the
    line: the corner limit at every metre, then a backward pass that
    brakes into each corner and a forward pass that limits the exit.
    Because the profile is built once and never recomputed, the target
    speed is smooth - it cannot jump between two corners and make the car
    brake hard in the middle of one.

    The grip the tyres have is read live from the observation and used to
    scale the profile, so temperature, wear and compound move the target
    with the car.

Steering
    A port of the engine's own steering law (``SteeringEstimate.AngleFor``
    and ``TireSlipCurve.InverseEvaluate``): the geometric angle for the
    requested curvature, plus the slip compensation the tyres need, faded
    in with load, plus curvature feedback, plus a damper on the yaw error
    so the car cannot build up rotation.

Friction circle
    There is no combined-grip limiter on this car, so the driver keeps the
    two uses of the tyres apart itself: throttle and brake are limited by
    what is left of the grip after the lateral demand has been served.

Recovery
    Off the ideal line, sideways, or after a contact, the driver backs off:
    less throttle, less steering, less speed.  That keeps a rejoin slow
    and predictable instead of a dive across a live line.
"""

from __future__ import annotations

import math
import os

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

# --------------------------------------------------------------------------
# constants
# --------------------------------------------------------------------------
G = 9.81
MASS_KG = 768.0
DOWNFORCE_PER_V2 = 3.15          # N per (m/s)^2
LOAD_EXPONENT = 0.70             # grip ~ load^0.7 (load sensitivity 0.3)
NOMINAL_GRIP_GAIN = 4.30         # grip = gain * load^0.7, calibrated live
CORNER_SHARE = 0.68              # share of the grip a corner may spend
LAT_GAIN = NOMINAL_GRIP_GAIN * CORNER_SHARE

PEAK_SLIP_ANGLE = 0.13962634
TAIL_FORCE_SHARE = 0.7
_SHAPE = 2.0 - (2.0 / math.pi) * math.asin(TAIL_FORCE_SHARE)
_STIFFNESS = math.tan(math.pi / (2.0 * _SHAPE)) / PEAK_SLIP_ANGLE

V_MAX = 88.0                     # m/s, power limited top speed
YAW_DAMP = 0.05                  # steer per rad/s of yaw error

DEBUG = bool(os.environ.get("TEAM05_DEBUG"))

# Tunables may be overridden by the environment for local testing only; the
# defaults are the values that are submitted.
def _env(name: str, default: float) -> float:
    try:
        return float(os.environ[name])
    except (KeyError, TypeError, ValueError):
        return default


CORNER_SHARE = _env("T05_CORNER_SHARE", 0.68)
A_BRAKE_PLAN = _env("T05_BRAKE", 13.0)
A_ACCEL_PLAN = _env("T05_ACCEL", 7.0)
BRAKE_GAIN = _env("T05_BRAKE_GAIN", 6.0)
STEER_LIMIT_RAD = _env("T05_STEER_LIMIT", 0.40)
LOOKAHEAD_MIN = _env("T05_LOOK_MIN", 12.0)
LOOKAHEAD_PER_V = _env("T05_LOOK_V", 0.45)
LOOKAHEAD_MAX = _env("T05_LOOK_MAX", 34.0)
LAT_GAIN = NOMINAL_GRIP_GAIN * CORNER_SHARE


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else (high if value > high else value)


def _inverse_slip(share: float, peak_scale: float = 1.0) -> float:
    """TireSlipCurve.InverseEvaluate."""
    scale = max(peak_scale, 0.05)
    share = _clamp(share, -0.995, 0.995)
    return scale * math.tan(math.asin(share) / _SHAPE) / _STIFFNESS


def _load(speed: float) -> float:
    """Normal load of the car as an acceleration (m/s^2)."""
    return G + DOWNFORCE_PER_V2 * speed * speed / MASS_KG


def _nominal_grip(speed: float) -> float:
    return NOMINAL_GRIP_GAIN * (_load(speed) ** LOAD_EXPONENT)


class Plan:
    """Track geometry and the speed profile it implies."""

    def __init__(self, track: Track) -> None:
        samples = track.samples
        self.n = len(samples)
        self.length = float(track.length_meters)
        self.x = [s.x for s in samples]
        self.y = [s.y for s in samples]
        self.curvature = [float(s.curvature) for s in samples]
        self.zones = tuple(getattr(track, "straight_mode_zones", ()) or ())
        self.straight = self._straight_mask()
        self.profile = self._build_profile()

    def in_zone(self, track_s: float) -> bool:
        """True where the FIA projection allows the straight mode bonus."""
        for start, end in self.zones:
            if start <= end:
                if start <= track_s <= end:
                    return True
            elif track_s >= start or track_s <= end:
                return True
        return False

    def _straight_mask(self) -> list[bool]:
        """True where the reference line is flat enough to deploy energy."""
        mask = []
        for i in range(self.n):
            lo = max(0, i - 25)
            hi = min(self.n, i + 26)
            peak = 0.0
            for j in range(lo, hi):
                v = abs(self.curvature[j])
                if v > peak:
                    peak = v
            mask.append(peak < 0.0035)
        return mask

    def is_straight(self, index: int) -> bool:
        return self.straight[index % self.n]

    def _corner_limit(self, kappa: float) -> float:
        kappa = abs(kappa)
        if kappa < 3e-4:
            return V_MAX
        speed = 20.0
        for _ in range(24):
            budget = LAT_GAIN * (_load(speed) ** LOAD_EXPONENT)
            nxt = math.sqrt(max(budget / kappa, 1.0))
            speed = 0.5 * speed + 0.5 * nxt
            speed = _clamp(speed, 4.0, V_MAX)
        return speed

    def _build_profile(self) -> list[float]:
        n = self.n
        speeds = [self._corner_limit(k) for k in self.curvature]
        # backward pass: brake into every corner (the track is a loop, so a
        # few rounds are needed for the limit to travel round the lap)
        for _ in range(4):
            for i in range(n - 1, -1, -1):
                nxt = speeds[(i + 1) % n]
                limit = math.sqrt(nxt * nxt + 2.0 * A_BRAKE_PLAN)
                if limit < speeds[i]:
                    speeds[i] = limit
        # forward pass: limit the acceleration out of a corner
        for _ in range(2):
            for i in range(n):
                prev = speeds[(i - 1) % n]
                limit = math.sqrt(prev * prev + 2.0 * A_ACCEL_PLAN)
                if limit < speeds[i]:
                    speeds[i] = limit
        return speeds

    def target_at(self, index: int, scale: float) -> float:
        return _clamp(self.profile[index % self.n] * scale, 5.0, V_MAX)


def create_driver(car_id: str, track: Track) -> Driver:
    plan = Plan(track)
    n = plan.n
    length = plan.length
    log = None
    if DEBUG:
        try:
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "driver-debug.csv")
            log = open(path, "w", newline="")
            log.write("t,s,d,v,target,grip,factor,k_ref,k_cmd,steer,"
                      "throttle,brake,slip,yaw,lat\n")
        except OSError:
            log = None

    def drive(observation: Observation) -> Command:
        self_state = observation["self"]
        steering_state = self_state["steering"]
        capabilities = self_state["capabilities"]

        speed = float(self_state["speed_mps"])
        track_s = float(self_state["track_s"])
        track_d = float(self_state["track_d"])
        heading = float(self_state["heading_radians"])
        car_x = float(self_state["x"])
        car_y = float(self_state["y"])
        battery = float(self_state.get("battery_fraction") or 0.0)
        slip_angle = float(self_state.get("sideslip_angle_radians") or 0.0)
        yaw_rate = float(self_state.get("yaw_rate_radians_per_second") or 0.0)

        # ---- grip the tyres have now, and how it compares to nominal ----
        front_grip = max(float(steering_state["front_grip_accel"]), 1e-4)
        rear_grip = max(float(steering_state["rear_grip_accel"]), 1e-4)
        grip_now = front_grip + rear_grip
        factor = _clamp(grip_now / max(_nominal_grip(speed), 1e-4), 0.70, 1.05)
        scale = math.sqrt(factor)

        # ---- target speed from the profile ----
        base = int(track_s) % n
        target = plan.target_at(base, scale)

        # ---- steering: pure pursuit with a long, speed scaled look-ahead --
        lookahead = _clamp(LOOKAHEAD_MIN + LOOKAHEAD_PER_V * speed,
                           LOOKAHEAD_MIN, LOOKAHEAD_MAX)
        aim_index = int((track_s + lookahead)) % n
        dx = plan.x[aim_index] - car_x
        dy = plan.y[aim_index] - car_y
        left = -math.sin(heading) * dx + math.cos(heading) * dy
        curvature_cmd = 2.0 * left / max(dx * dx + dy * dy, 1.0)
        curvature_cmd = _clamp(curvature_cmd, -0.30, 0.30)

        wheel_base = max(float(steering_state["wheel_base_meters"]), 1e-4)
        front_arm = max(float(steering_state["front_arm_meters"]), 1e-4)
        rear_arm = max(float(steering_state["rear_arm_meters"]), 1e-4)
        peak_ratio = float(steering_state["front_peak_slip_angle_ratio"])
        feedback_gain = float(steering_state["curvature_feedback_gain"])
        max_angle = max(float(steering_state["max_steer_angle_radians"]), 0.0)
        actual_curvature = float(steering_state["actual_curvature"])
        lateral_scale = float(steering_state["curvature_demand_scale"])
        road_demand = float(steering_state["road_lateral_demand"])

        holdable = 0.9 * min(front_grip * wheel_base / rear_arm,
                             rear_grip * wheel_base / front_arm)
        demand = lateral_scale * speed * speed * curvature_cmd + road_demand
        corner = _clamp(demand, -holdable, holdable)
        front_share = rear_arm / wheel_base * corner
        rear_share = front_arm / wheel_base * corner
        slip = (_inverse_slip(front_share / front_grip, peak_ratio)
                - _inverse_slip(rear_share / rear_grip))
        actual_lateral = float(steering_state["actual_lateral_accel"])
        loaded = 0.35 * max(grip_now, 1e-4)
        lateral_load = _clamp(abs(actual_lateral) / loaded, 0.0, 1.0)
        feedforward = math.atan(wheel_base * curvature_cmd) + slip * lateral_load
        feedback = feedback_gain * wheel_base * (curvature_cmd - actual_curvature)
        # damper on the yaw error: the rotation the driver did not ask for
        yaw_error = yaw_rate - speed * curvature_cmd
        steer_angle = feedforward + feedback - YAW_DAMP * yaw_error
        steer_angle = _clamp(steer_angle, -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        steer = _clamp(steer_angle / max(max_angle, 1e-4), -1.0, 1.0)

        # ---- recovery: sideways, or off the ideal line, means back off ----
        recovery = 0.0
        if abs(slip_angle) > 0.12:
            recovery = max(recovery, min(1.0, (abs(slip_angle) - 0.12) / 0.20))
        if abs(track_d) > 4.0:
            recovery = max(recovery, min(1.0, (abs(track_d) - 4.0) / 4.0))
        if abs(yaw_rate) > 0.55:
            recovery = max(recovery, min(1.0, (abs(yaw_rate) - 0.55) / 0.6))
        if recovery > 0.0:
            steer = steer * (1.0 - 0.45 * recovery)
            target = min(target, max(6.0, speed * 0.75))

        # ---- longitudinal: throttle and brake inside the friction circle --
        lateral_demand = abs(speed * speed * curvature_cmd)
        long_budget = math.sqrt(max(0.0, grip_now * grip_now
                                    - lateral_demand * lateral_demand))
        error_speed = target - speed
        max_drive = float(capabilities.get("max_drive_acceleration") or 12.0)
        brake_cap = min(45.0, long_budget * 0.85)
        throttle = 0.0
        brake = 0.0
        if error_speed > 0.0:
            # The engine clips the request to the power the powertrain can
            # deliver, so the driver must ask for the grip it has and let the
            # powertrain decide how much of it the ERS covers.  Capping the
            # request at the base-power limit would leave the ERS with
            # nothing to add.
            wanted = min(error_speed * 1.5, max_drive, long_budget * 0.85)
            throttle = _clamp(wanted / max(max_drive, 1e-4), 0.0, 1.0)
            # The pack only discharges when the requested wheel power is
            # above the 400 kW base power of the ICE, so on the straights the
            # request has to be large enough to leave head room for the
            # deployment.  It is only useful where the car is not using the
            # grip for cornering, otherwise the extra power just spins the
            # tyres or pushes the car off the line.
            if speed > 48.0 and lateral_demand < 0.45 * grip_now:
                floor = 560.0 / max(speed, 12.0)
                if floor > wanted:
                    wanted = min(floor, max_drive, long_budget * 0.85)
                    throttle = _clamp(wanted / max(max_drive, 1e-4), 0.0, 1.0)
        elif error_speed < -0.1:
            wanted = min(-error_speed * BRAKE_GAIN, brake_cap)
            brake = _clamp(wanted / 57.0, 0.0, 1.0)
        if recovery > 0.0:
            throttle = throttle * (1.0 - 0.70 * recovery)

        # ---- keep clear of the car in front ----
        for other in observation.get("cars") or []:
            if other.get("id") == car_id:
                continue
            gap = (float(other.get("track_s", 0.0)) - track_s) % length
            if gap > length * 0.5:
                gap -= length
            lateral = float(other.get("track_d", 0.0)) - track_d
            if 0.0 < gap < 32.0 and abs(lateral) < 3.5:
                other_speed = float(other.get("speed_mps", 0.0))
                cap = other_speed + max(0.0, gap - 14.0) * 0.40
                if cap < target:
                    target = cap
                    if target < speed - 0.5:
                        brake = max(brake, _clamp((speed - target) * 0.10,
                                                  0.0, 0.6))
                        throttle = 0.0

        # ---- energy ----
        # The engine deploys the ERS only while the brake is off, the
        # throttle is pressed and nothing is being harvested, so the request
        # is made on the straights where the extra power is worth having and
        # the pack holds enough charge for it.  The pack refills itself from
        # the energy the rear axle gives back under braking.
        ers_deploy = 0.0
        ers_harvest = 0.0
        straight = plan.in_zone(track_s) or plan.is_straight(base)
        if straight and brake == 0.0 and throttle > 0.0 and battery > 0.05:
            ers_deploy = 1.0

        if log is not None:
            log.write(f"{float(observation.get('time_seconds', 0.0)):.2f},"
                      f"{track_s:.1f},{track_d:.2f},{speed:.2f},{target:.2f},"
                      f"{grip_now:.2f},{factor:.3f},{plan.curvature[base]:.4f},"
                      f"{curvature_cmd:.4f},{steer:.3f},{throttle:.2f},"
                      f"{brake:.2f},{slip_angle:.3f},{yaw_rate:.3f},"
                      f"{lateral_demand:.2f}\n")

        return Command(steering=steer, throttle=throttle, brake=brake,
                       ers_deploy=ers_deploy, pit=None, ers_harvest=ers_harvest)

    return drive


if __name__ == "__main__":
    serve(create_driver, starting_compound="medium")
