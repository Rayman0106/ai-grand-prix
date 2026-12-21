"""Team-08 driver: offline racing line + speed profile, live curvature-feedback control."""

from __future__ import annotations

import math

import numpy as np

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

# TireSlipCurve constants (kit source)
_SHAPE = 2.0 - 2.0 / math.pi * math.asin(0.7)
_STIFF = math.tan(math.pi / (2.0 * _SHAPE)) / 0.13962634
_PEAK_SLIP = 0.13962634

_MASS = 768.0
_DF = 3.15          # downforce per v^2 (N)
_DRAG = 0.83        # drag per v^2 (N)
_ROLL = 0.18
_BASE_POWER = 400000.0
_ERS_POWER = 350000.0 * 0.92
_G = 9.81

# Strategy knobs
_START_COMPOUND = "medium"
_PIT_LAP = None          # lap number to pit (None = no stop)
_PIT_COMPOUND = "hard"
_PLAN_GRIP = 0.78        # planning margin on lateral grip
_BRAKE_PLAN = 22.0       # m/s^2 used in backward pass
_VMAX = 93.0


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def _inv_slip(share, scale=1.0):
    share = _clamp(share, -0.995, 0.995)
    return scale * math.tan(math.asin(share) / _SHAPE) / _STIFF


def _angle_for(k, st, v):
    """Reimplementation of SteeringEstimate.AngleFor using live observation fields."""
    wb = st["wheel_base_meters"]
    fa = st["front_arm_meters"]
    ra = st["rear_arm_meters"]
    fg = max(st["front_grip_accel"], 1e-4)
    rg = max(st["rear_grip_accel"], 1e-4)
    holdable = 0.9 * min(fg * wb / ra, rg * wb / fa)
    corner = _clamp(st["curvature_demand_scale"] * v * v * k + st["road_lateral_demand"],
                    -holdable, holdable)
    fs = ra / wb * corner
    rs = fa / wb * corner
    slip = _inv_slip(fs / fg, st["front_peak_slip_angle_ratio"]) - _inv_slip(rs / rg)
    loaded = 0.35 * (fg + rg)
    lat_load = _clamp(abs(st["actual_lateral_accel"]) / loaded, 0.0, 1.0)
    kin = math.atan(wb * k)
    fb = 0.5 * st["curvature_feedback_gain"] * wb * (k - st["actual_curvature"])
    return _clamp(kin + slip * lat_load + fb, -st["max_steer_angle_radians"],
                  st["max_steer_angle_radians"])


def _lat_grip(v):
    """Estimated total lateral accel capacity at speed v (static grip 19.73 m/s^2)."""
    load = 1.0 + _DF * v * v / (_MASS * _G)
    return 19.73 * load ** 0.7


def _build_line(track: Track):
    n = int(track.length_meters)
    s = track.samples
    cx = np.array([p.x for p in s])
    cy = np.array([p.y for p in s])
    nx = np.array([p.normal_x for p in s])
    ny = np.array([p.normal_y for p in s])
    half = np.array([p.width_meters for p in s]) * 0.5
    bound = half - 1.25  # keep car body on the racing surface

    # Minimum-curvature line: L-BFGS-B on sum |second difference|^2 with lateral bounds
    from scipy.optimize import minimize

    def fun(d):
        px = cx + d * nx
        py = cy + d * ny
        ax = np.roll(px, -1) - 2 * px + np.roll(px, 1)
        ay = np.roll(py, -1) - 2 * py + np.roll(py, 1)
        f = float(np.sum(ax * ax + ay * ay))
        gx = 2 * (np.roll(ax, 1) - 2 * ax + np.roll(ax, -1))
        gy = 2 * (np.roll(ay, 1) - 2 * ay + np.roll(ay, -1))
        return f, gx * nx + gy * ny

    res = minimize(fun, np.zeros(n), jac=True, method="L-BFGS-B",
                   bounds=list(zip(-bound, bound)),
                   options={"maxiter": 500, "ftol": 1e-13, "gtol": 1e-9, "maxcor": 25})
    d = res.x

    px = cx + d * nx
    py = cy + d * ny
    # discrete signed curvature (CCW positive)
    tx = np.roll(px, -1) - np.roll(px, 1)
    ty = np.roll(py, -1) - np.roll(py, 1)
    ax = np.roll(px, -1) - 2 * px + np.roll(px, 1)
    ay = np.roll(py, -1) - 2 * py + np.roll(py, 1)
    cross = tx * ay - ty * ax
    seg = np.hypot(np.roll(px, -1) - px, np.roll(py, -1) - py)
    seg2 = np.hypot(px - np.roll(px, 1), py - np.roll(py, 1))
    denom = np.maximum(seg * seg2 * (seg + seg2), 1e-6)
    kappa = cross / denom
    # smooth curvature slightly
    kappa = (np.roll(kappa, 1) + 2 * kappa + np.roll(kappa, -1)) * 0.25
    line_heading = np.arctan2(np.roll(py, -1) - np.roll(py, 1),
                              np.roll(px, -1) - np.roll(px, 1))
    return d, kappa, half, px, py, nx, ny, line_heading


def _build_profile(kappa):
    n = len(kappa)
    ak = np.abs(kappa)
    v = np.full(n, _VMAX)
    for _ in range(6):
        cap = np.sqrt(_lat_grip(v) * _PLAN_GRIP / np.maximum(ak, 1e-5))
        v = np.minimum(v, np.minimum(cap, _VMAX))
    # chicane / rapid curvature sign-flip: keep speed low through the whole
    # transition so the car can actually reverse lateral load in time
    flip = np.zeros(n, dtype=bool)
    for i in range(n):
        a = kappa[(i - 22) % n]
        b = kappa[(i + 22) % n]
        if a * b < 0.0 and abs(a) > 0.012 and abs(b) > 0.012:
            flip[i] = True
    if flip.any():
        mask = flip.copy()
        for sh in range(1, 56):
            mask |= np.roll(flip, sh) | np.roll(flip, -sh)
        v[mask] = np.minimum(v[mask], 21.0)
    # backward pass (braking), two wraps for periodicity
    for _ in range(2):
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            v[i] = min(v[i], math.sqrt(v[j] * v[j] + 2 * _BRAKE_PLAN))
    # forward pass (acceleration)
    for _ in range(2):
        for i in range(n):
            j = (i + 1) % n
            a = min(10.5, (_BASE_POWER + _ERS_POWER) / (_MASS * max(v[i], 8.0))
                    - _DRAG * v[i] * v[i] / _MASS - _ROLL)
            a = max(a, 1.0)
            v[j] = min(v[j], math.sqrt(v[i] * v[i] + 2 * a))
    return v


class _Controller:
    def __init__(self, car_id: str, track: Track):
        self.car_id = car_id
        self.track = track
        self.n = int(track.length_meters)
        (self.line_d, self.kappa, self.half, self.px, self.py,
         self.nx, self.ny, self.line_heading) = _build_line(track)
        self.profile = _build_profile(self.kappa)
        self.start_s = track.starting_line_s
        self.pass_offset = 0.0
        self.pass_target = 0.0
        self.last_tick = -1
        self.pit_done = False
        self.pit_requested = False

    def _wrap(self, i):
        return i % self.n

    def drive(self, obs: Observation) -> Command:
        me = obs["self"]
        st = me["steering"]
        v = me["speed_mps"]
        s = me["track_s"]
        d_self = me["track_d"]
        i = int(s) % self.n
        heading = me["heading_radians"]
        battery = me["battery_fraction"]
        modes = obs.get("race_modes") or {}
        pit_phase = obs.get("pit_phase", "racing")

        # Host controls the car inside the pit lane phases.
        if pit_phase in ("entry", "lane", "service", "exit"):
            return Command(0.0, 0.0, 0.0)

        laps_done = obs.get("completed_laps", 0)
        race_laps = obs.get("race_laps", 1)

        # ---- pit request logic ----
        offset_line = (s - self.start_s) % self.n
        if offset_line > self.n * 0.5:
            offset_line -= self.n
        if (_PIT_LAP is not None and not self.pit_done and laps_done >= _PIT_LAP - 1
                and laps_done < race_laps - 1 and -330 <= offset_line < -200
                and not self.pit_requested):
            self.pit_requested = True
            return Command(0.0, 0.0, 0.35, pit=_PIT_COMPOUND)
        if pit_phase == "requested":
            # drive toward pit lane offset (+4.25) and slow to entry envelope
            aim_d = 4.25
            la = max(6.0, v * 0.4)
            j = self._wrap(i + int(la))
            aim_x = self.px[j] + (aim_d - self.line_d[j]) * self.nx[j]
            aim_y = self.py[j] + (aim_d - self.line_d[j]) * self.ny[j]
            dx, dy = aim_x - me["x"], aim_y - me["y"]
            left = -math.sin(heading) * dx + math.cos(heading) * dy
            k = 2.0 * left / max(dx * dx + dy * dy, 1.0)
            ang = _angle_for(k, st, v)
            vt = 30.0
            br = _clamp((v - vt) * 0.1, 0.0, 1.0)
            th = 0.0 if br > 0 else 0.3
            return Command(ang / st["max_steer_angle_radians"], th, br)
        if self.pit_requested and pit_phase == "racing" and offset_line > 0:
            self.pit_done = True
            self.pit_requested = False

        # ---- traffic ----
        my_dist = me["race_distance_meters"]
        ahead = None
        ahead_gap = 1e9
        for c in obs.get("cars", []):
            if c["id"] == self.car_id or c.get("pit_phase", "racing") != "racing":
                continue
            gap = c["race_distance_meters"] - my_dist
            if 0 < gap < ahead_gap:
                ahead_gap = gap
                ahead = c
        behind_close = False
        for c in obs.get("cars", []):
            if c["id"] == self.car_id:
                continue
            gap = c["race_distance_meters"] - my_dist
            if -18 < gap < -3 and c["speed_mps"] > v + 2.5:
                behind_close = True

        # corner awareness: hold the racing line through corners (lateral shifts
        # there exceed grip and spin the car); only attempt passes on straights
        k_now = abs(float(self.kappa[i]))
        k_ahead_max = max(abs(float(self.kappa[self._wrap(i + dd)]))
                          for dd in range(0, int(v * 0.4 + 6)))
        in_corner = k_now > 0.006 or k_ahead_max > 0.010

        self.pass_target = 0.0
        speed_cap = _VMAX
        if ahead is not None and ahead_gap < 32.0:
            ad = ahead["track_d"]
            av = ahead["speed_mps"]
            room_l = self.half[i] - 1.4
            if ahead_gap < 26.0 and av < v + 1.5 and not in_corner:
                # choose the side with more room, opposite the leader's offset
                side = -1.0 if ad >= 0 else 1.0
                want = ad + side * 3.1
                want = _clamp(want, -room_l, room_l)
                if abs(want - ad) >= 2.3:
                    self.pass_target = want - self.line_d[i]
            if ahead_gap < 11.0:
                if abs(d_self - ad) < 2.4:
                    # alongside / directly behind: do not accelerate into them
                    speed_cap = av + 0.4
                    self.pass_target = 0.0
                elif ahead_gap < 7.0:
                    speed_cap = min(speed_cap, av + 1.0)
            if ahead_gap < 5.5 and abs(d_self - ad) < 2.4:
                speed_cap = min(speed_cap, max(av - 0.5, 5.0))
        if behind_close and ahead is None:
            # ease off slightly so a much faster car can pass without contact
            speed_cap = min(speed_cap, v + 0.2)

        # ease the passing offset
        rate = 2.2 * obs.get("delta_seconds", 1 / 60)
        self.pass_offset += _clamp(self.pass_target - self.pass_offset, -rate, rate)
        if abs(self.pass_target) < 0.05:
            self.pass_offset *= 0.97

        # ---- steering: line-curvature feedforward + gentle PD ----
        k_ff = float(self.kappa[i])
        d_err = d_self - (float(self.line_d[i]) + self.pass_offset)
        h_err = heading - float(self.line_heading[i])
        h_err = math.atan2(math.sin(h_err), math.cos(h_err))
        k_des = k_ff + 0.02 * d_err - 0.4 * h_err
        grip_now = st["front_grip_accel"] + st["rear_grip_accel"]
        k_max = max(grip_now, 1.0) * 0.92 / max(v * v, 1.0)
        k_des = _clamp(k_des, -k_max, k_max)
        ang = _angle_for(k_des, st, v)
        steer = ang / st["max_steer_angle_radians"]

        # ---- speed target ----
        jt = self._wrap(i + int(v * 0.30 + 3))
        vt = float(self.profile[jt])
        # real-time cornering cap from live axle grip (includes downforce, temp, wear)
        grip_now = st["front_grip_accel"] + st["rear_grip_accel"]
        k_ahead = max(abs(float(self.kappa[jt])), abs(float(self.kappa[i])), 1e-5)
        v_lat = math.sqrt(max(grip_now, 1.0) * 0.82 / k_ahead)
        vt = min(vt, v_lat, speed_cap)

        err = v - vt
        if err > 0.3:
            brake = _clamp(err * 0.09, 0.0, 1.0)
            throttle = 0.0
        else:
            brake = 0.0
            drag = _DRAG * v * v / _MASS + _ROLL
            if modes.get("straight_mode"):
                drag *= 0.65
            throttle = _clamp((drag + (vt - v) * 1.5) / 12.0, 0.0, 1.0)
            if v < vt - 1.0:
                throttle = 1.0

        # ---- ERS ----
        deploy = 0.0
        if throttle > 0.25 and brake == 0.0 and battery > 0.12:
            if abs(self.kappa[i]) < 0.012 or battery > 0.55:
                deploy = 1.0
        if modes.get("power_limited") and battery < 0.35:
            deploy = 0.0

        return Command(_clamp(steer, -1.0, 1.0), throttle, brake, deploy)


def create_driver(car_id: str, track: Track) -> Driver:
    ctrl = _Controller(car_id, track)
    return ctrl.drive


if __name__ == "__main__":
    serve(create_driver, starting_compound=_START_COMPOUND)