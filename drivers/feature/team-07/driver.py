"""Team 07 - AI Grand Prix Silverstone controller.

Pure-pursuit path tracking with a precomputed speed profile, simple traffic
avoidance, ERS deploy when on throttle, no pit stop.
"""

import math

import numpy as np

from ai_grand_prix_sdk import Command, serve

STEER_SIGN = 1.0
MAX_STEER = 0.8
G0 = 18.0            # lateral grip at zero speed, m/s^2 (front + rear)
KD = 0.004           # downforce grip growth per (m/s)^2
F_LAT = 0.78         # lateral safety factor on grip
V_TOP = 95.0
A_BR_C, A_BR_V = (18.0, 0.35)   # braking decel model a = c + b*v
BRAKE_DECEL_PER_UNIT = 38.0     # assumed decel per unit brake command
DRAG_K = 0.0016
D_LIMIT = 3.6        # max lateral offset from centreline
K_STEER_FB = 0.15
EARLY_MOVE = 70.0   # start moving aside for a faster car this many metres behind (0 = off)
TIGHT = 0.93        # speed factor when off the centreline on a gentle part of the track
TIGHT_TIGHT = 0.93  # same, in a tight corner
OFFSIDE = 3.4       # lateral room given to a car alongside
B_ACC = 0.035        # brake gain on positive speed error (1 / (m/s))


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def _wrap(ds, length):
    return ds % length


class _Driver:
    def __init__(self, car_id, track):
        self.car_id = car_id
        self.track = track
        self.n = int(round(track.length_meters))
        self.length = float(track.length_meters)
        self.x = np.array([s.x for s in track.samples])
        self.y = np.array([s.y for s in track.samples])
        self.nx = np.array([s.normal_x for s in track.samples])
        self.ny = np.array([s.normal_y for s in track.samples])
        k = np.array([s.curvature for s in track.samples])
        w = 7
        ker = np.ones(w) / w
        kp = np.concatenate([k[-w:], k, k[:w]])
        self.kappa = np.maximum(np.abs(np.convolve(kp, ker, mode="same")[w:w + self.n]), np.abs(k))
        self.kd = KD
        self.kp3 = np.concatenate([self.kappa, self.kappa, self.kappa])
        self.grip_scale = 1.0
        self.vp = self._profile(1.0, KD)
        self.last_build = -10.0
        self.d_target = None
        self.wheel_base = 3.1
        self.max_steer = MAX_STEER
        self.v_ahead = None
        self.slow = 0

    def _profile(self, grip_scale, kd):
        n = self.n
        g0 = G0 * grip_scale
        denom = self.kappa - kd * F_LAT * grip_scale
        v2 = np.where(denom > 1e-5, g0 * F_LAT / np.maximum(denom, 1e-5), V_TOP * V_TOP)
        v = np.sqrt(np.minimum(v2, V_TOP * V_TOP))
        v2 = np.concatenate([v, v])
        v = np.concatenate([v, v])
        # backward pass over two loops
        for i in range(2 * n - 2, -1, -1):
            vn = v[i + 1]
            vb = A_BR_C + A_BR_V * vn
            usage = min(1.0, vn * vn * self.kappa[i % n] / max(g0 + kd * vn * vn, 1.0))
            vb *= max(0.12, 1.0 - 1.25 * usage)
            lim = math.sqrt(v[i + 1] ** 2 + 2.0 * vb)
            if v[i] > lim:
                v[i] = lim
        # forward pass
        for i in range(1, 2 * n):
            va = max(1.5, 12.0 - DRAG_K * v[i - 1] ** 2 - 0.18)
            lim = math.sqrt(v[i - 1] ** 2 + 2.0 * va)
            if v[i] > lim:
                v[i] = lim
        return np.concatenate([v[n:], v[n:], v[:n]])  # index s+n for any s in [0, 2n)

    def _target_point(self, s, d):
        i = int(s) % self.n
        j = (i + 1) % self.n
        f = s - math.floor(s)
        x = self.x[i] + (self.x[j] - self.x[i]) * f + self.nx[i] * d
        y = self.y[i] + (self.y[j] - self.y[i]) * f + self.ny[i] * d
        return x, y

    def __call__(self, obs):
        self_state = obs["self"]
        s = float(self_state["track_s"]) % self.length
        d = float(self_state["track_d"])
        v = float(self_state["speed_mps"])
        h = float(self_state["heading_radians"])
        st = self_state.get("steering", {})
        self.wheel_base = float(st.get("wheel_base_meters", 3.1))
        self.max_steer = float(st.get("max_steer_angle_radians", MAX_STEER))
        k_actual = float(st.get("actual_curvature", 0.0))
        t = float(obs.get("time_seconds", 0.0))

        # live grip: rescale the profile when grip changes by > 4 %
        grip = float(st.get("front_grip_accel", 9.0)) + float(st.get("rear_grip_accel", 11.0))
        if v > 25.0 and t - self.last_build > 2.0:
            kd_live = max(0.0, (grip - G0) / (v * v))
            kd_live = _clamp(kd_live, 0.002, 0.02)
            if abs(kd_live - self.kd) > 0.04 * self.kd:
                self.kd = 0.7 * self.kd + 0.3 * kd_live
                self.vp = self._profile(self.grip_scale, self.kd)
                self.last_build = t

        # --- traffic ---
        d_target = 0.0
        v_cap = 1e9
        self.brake_min = 0.0
        cars = obs.get("cars", [])
        best = None
        wake = False
        # hold the grid line at low speed instead of swerving to the centreline
        if v < 25.0 and self.d_target is None:
            self.d_target = d
        if v < 25.0:
            d_target = d
        for c in cars:
            if c.get("id") == self.car_id:
                continue
            gap = (float(c["track_s"]) - s) % self.length
            if gap > 60.0 or gap <= 0.0:
                continue
            lat = float(c["track_d"]) - d
            if gap < 25.0 and abs(lat) < 4.0:
                wake = True
            if abs(lat) > 2.4:
                continue
            if best is None or gap < best[0]:
                best = (gap, lat, float(c["speed_mps"]), float(c["track_d"]))
        if best is not None:
            gap, lat, vo, do = best
            safe = 6.0 + 0.45 * v
            closing = max(0.0, v - vo)
            g_star = 5.0 + 0.7 * v + 0.6 * closing
            if gap < g_star:
                # hold a speed that keeps a time gap to the car ahead
                v_cap = vo + (gap - 5.0 - 0.6 * closing) / 0.7
                if closing > 1.0 and gap > 3.0:
                    self.brake_min = _clamp(closing * closing / (2.0 * (gap - 3.0)) / 50.0, 0.0, 1.0)
            if gap < safe and v >= 25.0:
                # choose the side with more room
                d_target = do + 3.0 if do <= 0.0 else do - 3.0
                d_target = _clamp(d_target, -D_LIMIT, D_LIMIT)
        # give room to a car alongside (ahead or behind)
        for c in cars:
            if c.get("id") == self.car_id:
                continue
            gap = (float(c["track_s"]) - s) % self.length
            lat = float(c["track_d"]) - d
            behind = self.length - gap if gap > self.length - 90.0 else 0.0
            fast = behind > 0.5 and float(c["speed_mps"]) - v > 3.0
            # a clearly faster car closing from up to 70 m behind: move aside early and hold that side
            near = gap < 14.0 or gap > self.length - 14.0 or (fast and behind < EARLY_MOVE)
            if near and abs(lat) < 3.6 and v >= 25.0:
                side = 1.0 if lat >= 0.0 else -1.0
                if abs(lat) < 0.3:
                    side = 1.0 if d <= 0.0 else -1.0
                want = d - side * OFFSIDE
                want = _clamp(want, -4.6, 4.6)
                if abs(want - d) < abs(d_target - d) + 2.0 or best is not None:
                    d_target = want
        # smooth lateral target
        if self.d_target is None:
            self.d_target = d
        self.d_target += _clamp(d_target - self.d_target, -0.04, 0.04)

        # --- speed target ---
        idx = int(s)
        lb = int(0.2 * v + 6.0)
        v_t = float(np.min(self.vp[idx:idx + lb + 1]))
        # tighten through corners when off line
        # dirty air costs grip: keep a margin behind another car
        if wake:
            v_t *= 0.95
        if abs(d) > 2.5:
            v_t *= TIGHT if self.kappa[idx] < 0.015 else TIGHT_TIGHT
        if v_cap < v_t:
            v_t = v_cap
        err = v - v_t
        brake = 0.0
        throttle = 0.0
        usage_lat = self.kappa[idx] * v * v / max(grip, 1.0)
        if err > 0.3:
            a_req = (v * v - v_t * v_t) / (2.0 * max(lb, 1.0))
            brake = _clamp(max(a_req / 50.0, err * 0.02) * _clamp(1.2 - 1.5 * usage_lat, 0.0, 1.0), 0.0, 1.0)
            throttle = 0.0
        else:
            throttle = _clamp(0.5 + (v_t - v) * 0.08, 0.0, 1.0)
            if abs(err) < 0.4 and v > 5.0:
                throttle = _clamp(0.35 + (v_t - v) * 0.3, 0.0, 1.0)
        if v_t < 3.0:
            throttle, brake = 0.0, 0.5
        if self.brake_min > 0.0:
            brake = max(brake, self.brake_min)
            throttle = 0.0
        # slide protection: lift when the car is rotating faster than the road asks
        yaw = float(self_state.get("yaw_rate_radians_per_second", 0.0))
        excess = abs(yaw) - abs(self.kappa[idx]) * v
        usage = usage_lat
        if v > 25.0:
            throttle = min(throttle, _clamp(1.4 - 1.4 * usage, 0.3, 1.0))
            if excess > 0.9:
                throttle = min(throttle, 0.3)

        # --- steering (pure pursuit) ---
        L = _clamp(3.0 + 0.25 * v, 5.0, 28.0)
        a = self.n + idx + 3
        k_ahead = float(np.max(self.kp3[a:a + int(L) + 2]))
        if k_ahead > 1e-3:
            L = min(L, max(5.0, 0.45 / k_ahead))
        tx, ty = self._target_point(s + L, self.d_target)
        dx = tx - float(self_state["x"])
        dy = ty - float(self_state["y"])
        cos_h, sin_h = math.cos(h), math.sin(h)
        lon = dx * cos_h + dy * sin_h
        lat_e = -dx * sin_h + dy * cos_h
        alpha = math.atan2(lat_e, max(lon, 0.5))
        delta = math.atan2(2.0 * self.wheel_base * math.sin(alpha), L)
        k_des = math.tan(delta) / self.wheel_base
        delta = delta + K_STEER_FB * self.wheel_base * (k_des - k_actual)
        steering = STEER_SIGN * _clamp(delta / self.max_steer, -1.0, 1.0)

        # --- ERS ---
        battery = float(self_state.get("battery_fraction", 1.0))
        modes = obs.get("race_modes", {})
        deploy = 1.0 if (brake == 0.0 and throttle > 0.08 and battery > 0.10) else 0.0
        harvest = 0.0
        return Command(steering, throttle, brake, deploy, None, harvest)


def create_driver(car_id, track):
    return _Driver(car_id, track)


if __name__ == "__main__":
    serve(create_driver, starting_compound="medium")
