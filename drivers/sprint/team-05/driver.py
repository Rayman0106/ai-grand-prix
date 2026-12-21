"""Team 05 - AI Grand Prix, Silverstone (2026 spec).

Controller
==========
Path
    The published reference line is followed directly.  Its curvature comes
    from the track data, and a pure-pursuit controller turns that line into
    the curvature the car is asked for.

Steering
    A port of the engine's own steering law (``SteeringEstimate.AngleFor``
    and ``TireSlipCurve.InverseEvaluate``), fed with the live numbers the
    observation carries: what each axle can give right now, the lateral
    acceleration the car is actually doing and the curvature it is actually
    on.  It is the road-wheel angle a driver who knew the car would choose:
    the geometric angle, plus the slip compensation the tyres need, faded in
    with load, plus curvature feedback.

Speed
    Corner speed comes from the grip the tyres actually have.  The
    observation reports what the axles can give; the tyre model says how that
    grows with speed, because downforce grows with the square of it and grip
    with the 0.7 power of load.  The live reading calibrates that growth for
    cold rubber, temperature and wear, so the target speed follows the car.
    A braking look-ahead then says where the brakes have to be, using the
    deceleration the friction circle can actually deliver.

Friction circle
    There is no combined-grip limiter on this car, so the driver keeps the
    two uses of the tyres apart itself: throttle and brake are both limited
    by what is left of the grip after the lateral demand has been served.
"""

from __future__ import annotations

import math
import os

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

# --------------------------------------------------------------------------
# constants taken from the published kit source
# --------------------------------------------------------------------------
G = 9.81
MASS_KG = 768.0
DOWNFORCE_PER_V2 = 3.15          # N per (m/s)^2
BASE_MU = {"soft": 2.15, "medium": 2.05, "hard": 1.96}
PEAK_SLIP_ANGLE = 0.13962634
TAIL_FORCE_SHARE = 0.7
_SHAPE = 2.0 - (2.0 / math.pi) * math.asin(TAIL_FORCE_SHARE)
_STIFFNESS = math.tan(math.pi / (2.0 * _SHAPE)) / PEAK_SLIP_ANGLE

CORNER_SAFETY = 0.90             # share of the grip spent in a corner
BRAKE_SAFETY = 0.70              # share of the grip a brake application may use
POWER_SAFETY = 0.90
LOAD_EXPONENT = 0.70             # grip ~ load^0.7 (load sensitivity 0.3)
DEBUG = bool(os.environ.get("TEAM05_DEBUG"))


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


class Plan:
    """Track geometry and the speed limits it implies."""

    def __init__(self, track: Track) -> None:
        samples = track.samples
        self.n = len(samples)
        self.length = float(track.length_meters)
        self.x = [s.x for s in samples]
        self.y = [s.y for s in samples]
        self.curvature = [float(s.curvature) for s in samples]

    def corner_limit(self, index: int, gain: float) -> float:
        """Lateral acceleration the corner at ``index`` may use (m/s^2)."""
        kappa = abs(self.curvature[index % self.n])
        if kappa < 3e-4:
            return 1e9
        speed = 20.0
        for _ in range(24):
            budget = gain * (_load(speed) ** LOAD_EXPONENT)
            nxt = math.sqrt(max(budget / kappa, 1.0))
            speed = 0.5 * speed + 0.5 * nxt
            speed = _clamp(speed, 4.0, 120.0)
        return speed


def create_driver(car_id: str, track: Track) -> Driver:
    plan = Plan(track)
    n = plan.n
    length = plan.length
    gain = 1.0
    log = None
    if DEBUG:
        try:
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "driver-debug.csv")
            log = open(path, "w", newline="")
            log.write("t,s,d,v,target,grip,gain,k_ref,k_cmd,steer,throttle,brake,bat\n")
        except OSError:
            log = None

    def drive(observation: Observation) -> Command:
        nonlocal gain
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

        # ---- grip the tyres have now, and how it grows with speed ----
        front_grip = max(float(steering_state["front_grip_accel"]), 1e-4)
        rear_grip = max(float(steering_state["rear_grip_accel"]), 1e-4)
        grip_now = front_grip + rear_grip
        # calibrate: grip = gain * load^0.7
        gain = _clamp(grip_now / (_load(speed) ** LOAD_EXPONENT), 2.0, 8.0)

        lateral_scale = float(steering_state["curvature_demand_scale"])
        road_demand = float(steering_state["road_lateral_demand"])
        actual_lateral = float(steering_state["actual_lateral_accel"])

        # ---- friction circle: what is left for braking / driving ----
        long_budget = math.sqrt(max(0.0, grip_now * grip_now
                                    - actual_lateral * actual_lateral))
        brake_budget = min(28.0, long_budget * BRAKE_SAFETY)

        # ---- target speed ----
        base = int(track_s) % n
        target = plan.corner_limit(base, gain * CORNER_SAFETY)
        for ahead in range(5, 500, 5):
            index = (base + ahead) % n
            limit = plan.corner_limit(index, gain * CORNER_SAFETY)
            allowed = math.sqrt(limit * limit + 2.0 * brake_budget * ahead)
            if allowed < target:
                target = allowed

        # ---- steering: pure pursuit onto the reference line ----
        lookahead = _clamp(0.55 * speed, 6.0, 24.0)
        aim_index = int((track_s + lookahead)) % n
        dx = plan.x[aim_index] - car_x
        dy = plan.y[aim_index] - car_y
        left = -math.sin(heading) * dx + math.cos(heading) * dy
        curvature_cmd = 2.0 * left / max(dx * dx + dy * dy, 1.0)
        curvature_cmd = _clamp(curvature_cmd,
                               -float(capabilities.get("max_curvature_request") or 0.32),
                               float(capabilities.get("max_curvature_request") or 0.32))

        wheel_base = max(float(steering_state["wheel_base_meters"]), 1e-4)
        front_arm = max(float(steering_state["front_arm_meters"]), 1e-4)
        rear_arm = max(float(steering_state["rear_arm_meters"]), 1e-4)
        peak_ratio = float(steering_state["front_peak_slip_angle_ratio"])
        feedback_gain = float(steering_state["curvature_feedback_gain"])
        max_angle = max(float(steering_state["max_steer_angle_radians"]), 0.0)
        actual_curvature = float(steering_state["actual_curvature"])

        holdable = 0.9 * min(front_grip * wheel_base / rear_arm,
                             rear_grip * wheel_base / front_arm)
        demand = lateral_scale * speed * speed * curvature_cmd + road_demand
        corner = _clamp(demand, -holdable, holdable)
        front_share = rear_arm / wheel_base * corner
        rear_share = front_arm / wheel_base * corner
        slip = (_inverse_slip(front_share / front_grip, peak_ratio)
                - _inverse_slip(rear_share / rear_grip))
        loaded = 0.35 * max(front_grip + rear_grip, 1e-4)
        lateral_load = _clamp(abs(actual_lateral) / loaded, 0.0, 1.0)
        feedforward = math.atan(wheel_base * curvature_cmd) + slip * lateral_load
        feedback = feedback_gain * wheel_base * (curvature_cmd - actual_curvature)
        steer_angle = _clamp(feedforward + feedback, -max_angle, max_angle)
        steer = _clamp(steer_angle / max(max_angle, 1e-4), -1.0, 1.0)

        # ---- longitudinal ----
        error_speed = target - speed
        max_drive = float(capabilities.get("max_drive_acceleration") or 12.0)
        available_drive = float(capabilities.get("available_drive_acceleration") or max_drive)
        throttle = 0.0
        brake = 0.0
        if error_speed > 0.0:
            wanted = min(error_speed * 2.0, max_drive, available_drive,
                         long_budget * POWER_SAFETY)
            throttle = _clamp(wanted / max(max_drive, 1e-4), 0.0, 1.0)
        elif error_speed < -0.2:
            wanted = min(-error_speed * 3.0, brake_budget, 57.0)
            brake = _clamp(wanted / 57.0, 0.0, 1.0)

        # ---- energy ----
        ers_deploy = 0.0
        if throttle > 0.05 and brake == 0.0 and battery > 0.06 and error_speed > 0.25:
            ers_deploy = 1.0

        # ---- keep clear of the car in front ----
        for other in observation.get("cars") or []:
            if other.get("id") == car_id:
                continue
            gap = (float(other.get("track_s", 0.0)) - track_s) % length
            if gap > length * 0.5:
                gap -= length
            lateral = float(other.get("track_d", 0.0)) - track_d
            if 0.0 < gap < 30.0 and abs(lateral) < 3.0:
                other_speed = float(other.get("speed_mps", 0.0))
                cap = other_speed + max(0.0, gap - 12.0) * 0.45
                if cap < target:
                    target = cap
                    if target < speed - 0.5:
                        brake = max(brake, _clamp((speed - target) * 0.2, 0.0, 0.5))
                        throttle = 0.0
                        ers_deploy = 0.0

        if log is not None:
            log.write(f"{float(observation.get('time_seconds', 0.0)):.2f},{track_s:.1f},"
                      f"{track_d:.2f},{speed:.2f},{target:.2f},{grip_now:.2f},"
                      f"{gain:.3f},{plan.curvature[base]:.4f},{curvature_cmd:.4f},"
                      f"{steer:.3f},{throttle:.2f},{brake:.2f},{battery:.2f}\n")

        return Command(steering=steer, throttle=throttle, brake=brake,
                       ers_deploy=ers_deploy, pit=None, ers_harvest=0.0)

    return drive


if __name__ == "__main__":
    serve(create_driver)
