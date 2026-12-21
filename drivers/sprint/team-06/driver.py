"""Team 06 controller for the AI Grand Prix Silverstone challenge.

Strategy summary
----------------
* Offline: build a per-metre cornering speed profile from the track curvature,
  then propagate braking limits backwards and acceleration limits forwards so
  the profile is drivable from a standstill.
* Online: pure-pursuit steering with a short lateral-error term, speed
  tracking against the profile, ERS deployment on straights / when chasing,
  harvesting when the battery is low.
* Tyres: start on the medium compound; a no-stop race is the default plan.
"""

from __future__ import annotations

import math

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

G = 9.80665
TWO_PI = 2.0 * math.pi

# --- the game's own tyre slip curve (mirrored from Core/Cars/TireSlipCurve.cs) ---
_TAIL = 0.7
_SHAPE = 2.0 - 2.0 / math.pi * math.asin(_TAIL)
_STIFFNESS = math.tan(math.pi / (2.0 * _SHAPE)) / 0.13962634


def _slip_inverse(share: float, peak_scale: float = 1.0) -> float:
    scale = max(peak_scale, 0.05)
    s = max(-0.995, min(0.995, share))
    return scale * math.tan(math.asin(s) / _SHAPE) / _STIFFNESS


FULL_SLIP_SHARE = 0.35
INVERSION_SHARE = 0.9


def steer_angle_for(steer: dict, curvature: float) -> float:
    """Mirror of SteeringEstimate.AngleFor: curvature -> road-wheel angle."""
    wb = max(steer["wheel_base_meters"], 1e-4)
    fa = max(steer["front_arm_meters"], 1e-4)
    ra = max(steer["rear_arm_meters"], 1e-4)
    fg = max(steer["front_grip_accel"], 1e-4)
    rg = max(steer["rear_grip_accel"], 1e-4)
    ratio = max(steer["front_peak_slip_angle_ratio"], 0.05)
    fb_gain = steer["curvature_feedback_gain"]
    max_steer = max(steer["max_steer_angle_radians"], 0.0)
    v = steer["speed_meters_per_second"]
    demand = (steer["curvature_demand_scale"] * v * v * curvature
              + steer["road_lateral_demand"])
    holdable = INVERSION_SHARE * min(fg * wb / ra, rg * wb / fa)
    corner = max(-holdable, min(holdable, demand))
    front_share = ra / wb * corner
    rear_share = fa / wb * corner
    slip_comp = (_slip_inverse(front_share / fg, ratio)
                 - _slip_inverse(rear_share / rg))
    loaded = FULL_SLIP_SHARE * max(fg + rg, 1e-4)
    lateral_load = max(0.0, min(1.0, abs(steer["actual_lateral_accel"]) / loaded))
    kinematic = math.atan(wb * curvature)
    feedforward = kinematic + slip_comp * lateral_load
    feedback = fb_gain * wb * (curvature - steer["actual_curvature"])
    return max(-max_steer, min(max_steer, feedforward + feedback))


# --- vehicle model constants (grand-prix spec, 768 kg, 3.15 N per m/s^2 downforce) ---
MU_LAT = 0.80          # cornering grip multiplier on (g + downforce a)
MU_BRAKE = 1.00        # braking multiplier on (g + downforce a)
DOWNFORCE_A = 0.00400  # 3.15 / 768 ~= 0.0041 m/s^2 of load per m/s^2 of speed
DRIVE_ACCEL = 12.0
V_MAX = 112.0          # m/s cap for the profile


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# Target speed measured from the V4 practice companion over one clean lap
# (96.8 s), sampled every 10 m.  Used as the base profile: it already carries
# the real braking points, so the controller only has to track it.
_V4_SPEED: list[float] = [70.2, 70.77, 71.54, 72.27, 72.95, 73.59, 74.2, 74.77, 75.31, 6.82, 16.65, 22.43, 26.95, 30.8, 34.16, 37.16, 39.88, 42.35, 44.69, 46.88, 48.93, 50.87, 52.73, 54.51, 56.23, 57.87, 59.44, 60.96, 62.43, 63.83, 65.19, 66.5, 67.76, 68.93, 69.87, 70.7, 71.47, 72.13, 72.65, 73.06, 73.24, 73.31, 73.33, 73.26, 73.26, 73.52, 73.93, 74.42, 74.94, 75.47, 75.99, 76.51, 77.02, 77.51, 77.99, 78.44, 78.84, 79.22, 79.56, 79.34, 79.06, 79.31, 79.54, 79.67, 79.72, 79.8, 79.94, 80.13, 80.34, 80.58, 80.82, 81.06, 81.33, 81.6, 81.87, 82.15, 82.43, 82.7, 82.39, 79.58, 74.84, 69.11, 63, 56.93, 51.08, 45.61, 40.77, 36.15, 32.23, 30.36, 30.67, 30.25, 30.3, 32.7, 35.44, 38.07, 40.61, 43, 45.22, 44.35, 39.82, 34.82, 30.5, 26.67, 23.47, 23.54, 25.24, 28.46, 31.95, 35.18, 38.06, 40.67, 43.07, 45.31, 47.39, 49.31, 51.1, 52.78, 54.35, 55.81, 57.16, 58.41, 59.53, 59.25, 57.56, 57.43, 58.13, 59.11, 60.2, 61.34, 62.5, 63.78, 65.12, 66.44, 67.71, 68.96, 70.16, 71.33, 72.46, 73.56, 74.62, 75.66, 76.66, 77.64, 78.59, 79.51, 80.39, 81.23, 82, 82.72, 83.39, 84.02, 84.59, 85.12, 85.6, 86.05, 86.47, 86.86, 87.23, 87.57, 87.89, 88.19, 88.47, 88.74, 88.99, 89.23, 89.45, 89.66, 89.85, 90.04, 90.21, 90.38, 90.53, 90.68, 90.82, 90.95, 91.08, 91.19, 91.31, 91.41, 91.52, 91.62, 91.71, 91.57, 89.56, 85.55, 80.36, 74.68, 68.85, 63.06, 57.67, 53.69, 50.43, 46.72, 44.04, 42.66, 41.28, 40.85, 40.66, 40.31, 39.73, 38.99, 39.41, 41.17, 43.29, 45.42, 47.45, 49.4, 51.24, 52.48, 50.48, 46.84, 44.67, 41.82, 39.27, 38.39, 37.82, 37.3, 36.91, 36.55, 36.46, 37.56, 38.92, 40.24, 41.08, 42.08, 43.24, 44.63, 46.22, 47.99, 49.77, 51.5, 53.15, 54.74, 56.27, 57.72, 59.12, 60.46, 61.74, 62.97, 64.16, 65.29, 66.38, 67.41, 68.37, 69.29, 70.33, 71.42, 72.45, 73.45, 74.41, 75.31, 76.1, 75.17, 74.97, 74.97, 75.51, 76.25, 76.86, 77.34, 77.73, 78.22, 78.85, 79.46, 80.04, 80.6, 81.13, 81.63, 82.11, 82.55, 82.97, 83.37, 83.74, 84.09, 84.42, 84.74, 85.03, 85.32, 85.58, 85.84, 86.08, 86.31, 86.53, 86.73, 86.93, 87.11, 87.29, 87.46, 87.62, 87.77, 87.91, 88.05, 88.17, 88.3, 88.41, 88.52, 88.61, 88.7, 88.76, 88.8, 88.71, 88.39, 87.81, 86.9, 85.45, 82.25, 80.41, 78.46, 74.34, 72.53, 72.41, 72.1, 71.35, 70.97, 71.1, 71.19, 71.51, 71.95, 72.41, 72.88, 73.32, 73.76, 74.17, 74.57, 74.94, 75.3, 75.63, 75.94, 76.24, 76.51, 76.78, 77.02, 77.25, 77.47, 77.67, 77.86, 78.04, 78.21, 78.37, 78.51, 78.65, 78.77, 78.89, 79, 79.1, 79.2, 79.28, 79.36, 79.44, 79.5, 79.56, 79.61, 79.65, 79.69, 79.71, 79.73, 79.74, 79.75, 79.75, 79.68, 78.8, 77.97, 77.79, 77.85, 77.92, 78.01, 78.12, 77.75, 75.69, 74.79, 72.95, 71.16, 70.64, 70.47, 69.69, 68.56, 67.7, 67.8, 68.39, 69.04, 69.65, 70.21, 70.7, 71.09, 71.41, 71.23, 69.21, 66, 63.15, 62.33, 62.26, 61.88, 62.01, 62.75, 62.88, 59.97, 55.96, 51.34, 48.83, 49.12, 49.08, 48.53, 48.05, 47.08, 47.13, 47.39, 48.34, 49.84, 51.41, 52.99, 54.51, 56.01, 57.49, 58.92, 60.3, 61.63, 61.81, 62.22, 63.35, 64.27, 65.04, 65.82, 66.58, 67.3, 67.96, 68.58, 69.17, 69.9, 70.66, 71.39, 72.08, 72.73, 73.36, 73.95, 74.5, 75.03, 75.53, 76.01, 76.46, 76.89, 77.3, 77.69, 78.08, 78.45, 78.81, 79.15, 79.49, 79.81, 80.11, 80.41, 80.69, 80.95, 81.19, 81.42, 81.63, 81.84, 82.04, 82.23, 82.42, 82.61, 82.8, 82.98, 83.16, 83.33, 83.5, 83.66, 83.81, 83.96, 84.1, 84.24, 84.38, 84.52, 84.65, 84.78, 84.91, 85.04, 85.16, 85.29, 85.41, 85.53, 85.64, 85.75, 85.85, 85.94, 86.03, 86.11, 85.89, 85.65, 85.41, 85.17, 84.93, 84.69, 84.46, 84.03, 82.23, 78.61, 74.34, 70.77, 66.73, 62.48, 60.3, 59.89, 57.89, 56.7, 56.09, 55.58, 52.78, 51.39, 51.38, 51.25, 51.56, 52.56, 53.82, 55.1, 56.36, 57.6, 58.86, 60.06, 61.16, 62.19, 63.15, 64.04, 64.86, 65.63, 66.36, 67.02, 67.63, 68.21, 68.77, 69.3, 69.79, 70.25, 70.69, 71.11, 71.5, 71.87, 72.22, 72.56, 72.87, 73.17, 73.46, 73.73, 73.5, 70.82, 65.94, 60.14, 54.25, 48.53, 43.15, 38.26, 33.69, 30.24, 29.29, 30.84, 32.37, 34.99, 37.9, 39.89, 37.78, 35.43, 34.56, 34.37, 33.53, 33.74, 36.35, 38.96, 41.45, 43.79, 45.95, 47.94, 49.79, 51.5, 53.09, 54.54, 55.86, 57.11, 58.25, 58.93, 59.46, 59.8, 60.58, 61.62, 62.7, 63.75, 64.76, 65.85, 66.96, 67.99, 68.95]

# Racing line measured from the same reference lap: target lateral
# offset from the centre line, every 10 m.
_V4_LINE: list[float] = [4.31, 4.13, 3.85, 3.58, 3.31, 3.07, 2.85, 2.64, 2.47, 4.75, 4.78, 4.78, 4.77, 4.76, 4.76, 4.75, 4.69, 4.24, 3.44, 2.68, 2.24, 2.15, 2.31, 2.6, 2.94, 3.28, 3.61, 3.9, 4.16, 4.38, 4.55, 4.61, 4.54, 4.23, 3.62, 2.61, 1.23, -0.44, -2.07, -3.35, -4.04, -4.11, -3.7, -2.84, -1.61, -0.17, 1.16, 2.22, 2.98, 3.41, 3.54, 3.38, 3.03, 2.84, 2.92, 3.16, 3.53, 3.91, 4.3, 4.83, 5.02, 4.77, 4.65, 4.76, 4.84, 4.28, 3.44, 2.57, 1.58, 0.62, -0.1, -0.6, -0.99, -1.19, -1.17, -0.96, -0.59, -0.06, 0.6, 1.36, 2.2, 3.08, 3.94, 4.69, 5.18, 5.2, 4.45, 3.02, 1.36, 0.14, 0.67, 2.1, 3.99, 5.57, 5.85, 4.99, 3.39, 1.43, -0.59, -2.4, -3.67, -4.17, -3.76, -2.62, -1.35, -2.57, -4.43, -4.78, -4.63, -4.69, -4.76, -4.77, -4.65, -4.56, -4.61, -4.59, -4.41, -4.11, -3.63, -2.97, -2.04, -0.71, 0.99, 2.82, 4.24, 4.57, 3.01, 0.81, -0.86, -2.3, -3.44, -4.23, -4.7, -4.96, -5.02, -4.97, -4.84, -4.65, -4.41, -4.15, -3.87, -3.58, -3.29, -3, -2.72, -2.44, -2.17, -1.92, -1.68, -1.46, -1.26, -1.07, -0.9, -0.75, -0.61, -0.49, -0.39, -0.3, -0.23, -0.18, -0.15, -0.13, -0.13, -0.15, -0.19, -0.24, -0.29, -0.36, -0.44, -0.53, -0.65, -0.79, -0.96, -1.15, -1.37, -1.6, -1.85, -2.11, -2.38, -2.66, -2.94, -3.22, -3.48, -3.73, -3.94, -4.11, -4.21, -4.25, -4.2, -4.01, -3.64, -3.16, -3.03, -3.4, -3.53, -3.23, -2.4, -0.93, 0.79, 2.53, 3.97, 4.38, 4.35, 3.67, 2.5, 1.55, 1.04, 0.85, 0.82, 0.8, 0.71, 0.78, 1.13, 2.08, 3.11, 3.87, 4.52, 4.86, 4.88, 5.02, 5.34, 4.73, 4.13, 3.71, 3.06, 2.62, 2.07, 1.85, 2.07, 2.92, 3.88, 4.47, 4.69, 4.67, 4.5, 4.22, 3.85, 3.42, 2.9, 2.3, 1.57, 0.71, -0.24, -1, -1.64, -1.82, -1.53, -1.37, -1.24, -1.08, -1.02, -1.15, -1.56, -2.35, -3.5, -4.1, -3.71, -3.16, -2.62, -2.08, -1.32, -0.27, 0.79, 1.8, 2.67, 3.34, 3.83, 4.16, 4.34, 4.43, 4.43, 4.38, 4.29, 4.16, 4.03, 3.88, 3.74, 3.59, 3.45, 3.32, 3.2, 3.09, 3, 2.92, 2.86, 2.82, 2.8, 2.8, 2.84, 2.9, 2.98, 3.08, 3.18, 3.28, 3.36, 3.39, 3.34, 3.17, 2.81, 2.19, 1.25, -0.01, -1.59, -2.98, -3.57, -3.44, -3.39, -3.68, -3.84, -4.16, -4.67, -4.91, -5.22, -5.22, -4.57, -3.1, -1.16, 0.53, 1.93, 3.02, 3.81, 4.27, 4.48, 4.54, 4.48, 4.34, 4.11, 3.78, 3.38, 2.9, 2.34, 1.73, 1.1, 0.59, 0.19, -0.2, -0.63, -1.09, -1.56, -2.02, -2.46, -2.85, -3.17, -3.42, -3.61, -3.77, -3.9, -4, -4.06, -4.07, -4.01, -3.85, -3.56, -3.13, -2.55, -1.81, -0.87, 0.25, 1.5, 2.81, 4.06, 4.83, 5.04, 5.09, 5.06, 4.7, 3.92, 2.8, 1.05, -1.32, -3.42, -4.55, -4.92, -4.32, -2.81, -0.97, 0.79, 1.86, 2.25, 2.37, 2.51, 2.8, 3.23, 3.6, 3.94, 4.31, 4.68, 5.01, 5.13, 5.09, 4.67, 4, 3.25, 2.44, 1.51, 0.21, -1.38, -2.59, -3.6, -4.36, -4.55, -4.72, -4.76, -4.65, -4.46, -3.9, -3.09, -2.25, -1.16, -0.21, 0.57, 1.34, 2.16, 2.79, 3.32, 4.05, 4.93, 5.25, 5.04, 5.11, 4.55, 3.18, 1.45, -0.25, -1.62, -2.7, -3.46, -4, -4.34, -4.51, -4.56, -4.52, -4.41, -4.25, -4.06, -3.85, -3.62, -3.38, -3.14, -2.9, -2.67, -2.44, -2.22, -2.01, -1.81, -1.62, -1.44, -1.26, -1.1, -0.94, -0.78, -0.63, -0.48, -0.33, -0.19, -0.05, 0.08, 0.2, 0.32, 0.44, 0.55, 0.65, 0.75, 0.85, 0.93, 1.01, 1.08, 1.14, 1.17, 1.19, 1.18, 1.15, 1.09, 0.99, 0.84, 0.65, 0.44, 0.23, 0.1, 0.2, 0.48, 0.79, 1.06, 1.3, 1.53, 1.84, 2.29, 2.81, 3.31, 3.76, 4.15, 4.45, 4.61, 4.58, 4.31, 3.76, 2.93, 1.79, 0.65, -0.26, -1.19, -1.87, -1.9, -1.99, -2.23, -2.57, -2.87, -3.51, -4.15, -4.41, -4.4, -4.27, -4, -3.52, -2.9, -1.61, 0.06, 1.65, 2.91, 3.85, 4.45, 4.79, 4.94, 4.82, 4.75, 4.78, 4.67, 4.21, 3.75, 3.41, 3.15, 2.76, 2.22, 1.66, 1.07, 0.44, -0.2, -0.85, -1.47, -2.06, -2.62, -3.15, -3.65, -4.08, -4.41, -4.62, -4.7, -4.59, -4.04, -2.65, 0.03, 3.56, 4.94, 4.57, 3.31, 0.61, -2.04, -3.91, -4.98, -5.33, -4.61, -2.43, 0.64, 3.1, 4.47, 4.94, 4.9, 4.76, 4.72, 4.6, 4.33, 3.89, 3.41, 2.59, 1.45, 0.05, -1.73, -3.29, -3.66, -2.56, -0.49, 1.55, 3.03, 3.98, 4.54, 4.79, 4.88, 4.8, 4.64]


def _interp_line(s: float) -> float:
    """Lateral offset of the reference racing line at station s."""
    m = len(_V4_LINE)
    if not m:
        return 0.0
    idx = (s % (m * 10.0)) / 10.0
    i = int(idx) % m
    j = (i + 1) % m
    f = idx - int(idx)
    return _V4_LINE[i] * (1.0 - f) + _V4_LINE[j] * f


def build_profile(track: Track) -> list[float]:
    """Every-metre target speed, interpolated from the V4 reference lap."""
    n = int(track.length_meters)
    if not _V4_SPEED:
        return [V_MAX] * n
    m = len(_V4_SPEED)
    base = []
    for k in range(n):
        idx = k / 10.0
        i = int(idx) % m
        j = (i + 1) % m
        f = idx - int(idx)
        base.append(_V4_SPEED[i] * (1.0 - f) + _V4_SPEED[j] * f)
    # Circular smoothing: trims single-sample spikes in the measured lap.
    for _ in range(3):
        base = [(base[(k - 2) % n] + base[(k - 1) % n] + base[k]
                 + base[(k + 1) % n] + base[(k + 2) % n]) / 5.0 for k in range(n)]
    base = [min(p * 0.85, 65.0) for p in base]
    # Braking must happen before the corner, not in it: propagate each
    # deceleration backwards so the car arrives at corner speed already slow.
    for _ in range(2):
        for k in range(n - 1, -1, -1):
            nxt = base[(k + 1) % n]
            a_br = 1.15 * (G + DOWNFORCE_A * base[k] * base[k])
            allowed = math.sqrt(nxt * nxt + 2.0 * a_br)
            if allowed < base[k]:
                base[k] = allowed
    return base


def create_driver(car_id: str, track: Track) -> Driver:
    n = int(track.length_meters)
    profile = build_profile(track)

    state = {
        "last_target_d": 0.0,
        "launch_timer": 0.0,
        "pit_planned": False,
        "last_steer": 0.0,
    }

    def drive(obs: Observation) -> Command:
        me = obs["self"]
        speed = me["speed_mps"]
        s = me["track_s"]
        d = me["track_d"]
        heading = me["heading_radians"]
        steer_limits = me["steering"]
        wb = steer_limits["wheel_base_meters"]
        max_steer = max(0.05, steer_limits["max_steer_angle_radians"])
        modes = obs.get("race_modes") or {}

        # ---------- steering: pure pursuit on the reference line ----------
        L = 12.0 + 0.25 * speed
        L = min(L, 45.0)
        aim_s = s + L
        aim = track.sample(aim_s)
        # Follow the measured reference line, pulled slightly inboard for margin.
        td = _interp_line(aim_s) * 0.85
        aim_x = aim.x + td * aim.normal_x
        aim_y = aim.y + td * aim.normal_y
        alpha = wrap_angle(math.atan2(aim_y - me["y"], aim_x - me["x"]) - heading)
        kappa = 2.0 * math.sin(alpha) / max(L, 1.0)
        kappa = max(-0.035, min(0.035, kappa))
        wheel_angle = steer_angle_for(steer_limits, kappa)
        steering = max(-1.0, min(1.0, wheel_angle / max_steer))
        # Damp the command a little; a raw 60 Hz feedback can ring at the limit.
        steering = 0.62 * state["last_steer"] + 0.38 * steering
        state["last_steer"] = steering

        # ---------- speed: follow the profile with physics-aware pedals ----------
        idx = int(s) % n
        v_des = profile[idx]
        # Look a touch ahead so braking starts on time.
        ahead = profile[(idx + 6) % n]
        v_des = min(v_des, ahead)
        # Traffic: if a car is directly ahead and slower, follow at a gap.
        for car in obs.get("cars", ()):
            if car["id"] == me["id"]:
                continue
            gap = car["race_distance_meters"] - me["race_distance_meters"]
            lat = abs(car["track_d"] - d)
            if 0.0 < gap < 22.0 and lat < 2.6:
                follow = car["speed_mps"] - (1.2 if gap > 8.0 else 0.0)
                v_des = min(v_des, max(6.0, follow))

        err = v_des - speed
        if err > 0.3:
            # Traction-limited launch: be gentle below 50 km/h.
            grip = min(1.0, 0.30 + 0.022 * speed)
            throttle = min(1.0, err * 0.55) * grip
            brake = 0.0
        elif err < -0.3:
            throttle = 0.0
            brake = min(1.0, 0.35 + (-err) * 0.30)
        else:
            throttle = max(0.0, err * 0.5)
            brake = 0.0

        # ---------- ERS ----------
        charge = float(me.get("battery_fraction", 1.0))
        deploy = 0.0
        harvest = 0.0
        straight = bool(modes.get("straight_mode"))
        overtake = bool(modes.get("overtake"))
        if speed > 15.0:
            if straight or overtake:
                deploy = 1.0 if charge > 0.08 else 0.0
            elif charge > 0.30:
                deploy = 0.30
            if charge < 0.06 and not straight and not overtake:
                harvest = 0.5

        # ---------- pit: no-stop plan by default ----------
        pit = None

        return Command(
            steering=steering,
            throttle=throttle,
            brake=brake,
            ers_deploy=deploy,
            ers_harvest=harvest,
            pit=pit,
        )

    return drive


if __name__ == "__main__":
    serve(create_driver, starting_compound="medium")
