"""Two trusted baseline profiles for the local Silverstone pilot."""

from __future__ import annotations

import argparse
import math

from ai_grand_prix_sdk import Command, Observation, Track, serve


_SLIP_SHAPE = 2.0 - 2.0 / math.pi * math.asin(0.7)
_SLIP_STIFFNESS = math.tan(math.pi / (2.0 * _SLIP_SHAPE)) / 0.13962634
_EPSILON = 1e-4


def _clamp(value: float, lower: float, upper: float) -> float:
    return min(upper, max(lower, value))


def _inverse_slip_curve(force_share: float, peak_scale: float = 1.0) -> float:
    share = _clamp(force_share, -0.995, 0.995)
    return max(peak_scale, 0.05) * math.tan(math.asin(share) / _SLIP_SHAPE) / _SLIP_STIFFNESS


def steering_for_curvature(estimate: dict[str, float], curvature: float) -> float:
    """Normalize the upstream steering estimate for use in a Command."""
    wheelbase = max(estimate["wheel_base_meters"], _EPSILON)
    front_arm = max(estimate["front_arm_meters"], _EPSILON)
    rear_arm = max(estimate["rear_arm_meters"], _EPSILON)
    front_grip = max(estimate["front_grip_accel"], _EPSILON)
    rear_grip = max(estimate["rear_grip_accel"], _EPSILON)
    speed = estimate["speed_meters_per_second"]
    lateral_demand = estimate["curvature_demand_scale"] * speed * speed * curvature + estimate["road_lateral_demand"]
    holdable = 0.9 * min(front_grip * wheelbase / rear_arm, rear_grip * wheelbase / front_arm)
    corner = _clamp(lateral_demand, -holdable, holdable)

    front_share = rear_arm / wheelbase * corner / front_grip
    rear_share = front_arm / wheelbase * corner / rear_grip
    slip_compensation = _inverse_slip_curve(front_share, estimate["front_peak_slip_angle_ratio"]) - _inverse_slip_curve(rear_share)
    loaded_share = 0.35 * max(estimate["front_grip_accel"] + estimate["rear_grip_accel"], _EPSILON)
    lateral_load = _clamp(abs(estimate["actual_lateral_accel"]) / loaded_share, 0.0, 1.0)
    feedforward = math.atan(wheelbase * curvature) + slip_compensation * lateral_load
    feedback = estimate["curvature_feedback_gain"] * wheelbase * (curvature - estimate["actual_curvature"])
    max_lock = estimate["max_steer_angle_radians"]
    return _clamp((feedforward + feedback) / max_lock, -1.0, 1.0) if max_lock > 0 else 0.0


class BaselineDriver:
    """Conservative centreline pursuit with traffic speed matching and optional pit stop."""

    def __init__(self, track: Track, profile: str) -> None:
        self.track = track
        self.makes_pit_stop = profile == "pit"
        self.deployment = 0.8 if self.makes_pit_stop else 0.25
        self.pit_entered = False

    def __call__(self, observation: Observation) -> Command:
        car = observation["self"]
        track_s = car["track_s"]
        speed = car["speed_mps"]
        aim = self.track.sample(track_s + 12.0 + 0.6 * speed)
        lane = 0.0
        target = 72.0
        for other in observation["cars"]:
            if other["id"] == car["id"]:
                continue
            gap = other["race_distance_meters"] - car["race_distance_meters"]
            if not -14.0 <= gap <= 65.0:
                continue
            if other["pit_phase"] not in ("racing", "requested"):
                lane = -3.4
            elif gap > 0.0 and abs(other["track_d"] - car["track_d"]) < 3.0:
                target = min(target, other["speed_mps"] + max(0.0, gap - 12.0) * 0.6)

        dx = aim.x + aim.normal_x * lane - car["x"]
        dy = aim.y + aim.normal_y * lane - car["y"]
        heading = car["heading_radians"]
        left = -math.sin(heading) * dx + math.cos(heading) * dy
        curvature = 2.0 * left / max(dx * dx + dy * dy, 1.0)
        tightest = max(abs(self.track.curvature_at(track_s + offset)) for offset in range(0, 201, 10))
        target = min(target, math.sqrt(14.0 / max(tightest, _EPSILON)))

        acceleration = _clamp(2.0 * (target - speed), -20.0, 12.0)
        steering = steering_for_curvature(car["steering"], curvature)
        throttle = _clamp(acceleration / car["capabilities"]["max_drive_acceleration"], 0.0, 1.0)
        brake = _clamp(-acceleration / car["maximum_brake_deceleration_mps2"], 0.0, 1.0)
        if observation["pit_phase"] in ("entry", "lane", "service", "exit"):
            self.pit_entered = True
        compound = "hard" if self.makes_pit_stop and not self.pit_entered else None
        return Command(steering, throttle, brake, self.deployment, compound)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("pit", "stay"), help="Defaults to pit for car-01, stay for others.")
    options = parser.parse_args()
    serve(lambda car_id, track: BaselineDriver(track, options.profile or ("pit" if car_id == "car-01" else "stay")))


if __name__ == "__main__":
    main()
