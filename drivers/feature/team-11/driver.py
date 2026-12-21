"""Team 11 driver: racing-line tracker with online grip model, ERS and traffic logic."""
import json
import math
import os
import base64
import zlib
import struct

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

_DATA_DIR = os.path.dirname(os.path.abspath(__file__))
_LINE_PATH = os.path.join(_DATA_DIR, "line_data.json")

GRAV = 9.80665


def _unpack(encoded, count):
    raw = zlib.decompress(base64.b64decode(encoded))
    return list(struct.unpack("<%dh" % count, raw))


class LineData:
    def __init__(self, path):
        with open(path) as f:
            data = json.load(f)
        n = data["n"]
        self.n = n
        self.off = [v / 100.0 for v in _unpack(data["off"], n)]
        self.vmax0 = [v / 100.0 for v in _unpack(data["vmax"], n)]
        self.hw = [v / 100.0 for v in _unpack(data["hw"], n)]
        self.lk = [v / 10000.0 for v in _unpack(data["lk"], n)]
        self.cscale = [v / 10000.0 for v in _unpack(data["cscale"], n)]
        self.rlat = [v / 100.0 for v in _unpack(data["rlat"], n)]


_SHAPE = 2.0 - 2.0 / math.pi * math.asin(0.7)
_STIFF = math.tan(math.pi / (2.0 * _SHAPE)) / 0.13962634


def _inv_slip(share, peak_scale):
    s = max(-0.995, min(0.995, share))
    return peak_scale * math.tan(math.asin(s) / _SHAPE) / _STIFF


class GripModel:
    """Fits ay(v) = a + b*v^2 from live front+rear grip readings."""

    def __init__(self):
        self.a = 9.81
        self.b = 0.0073
        self.n = 0
        self.sx = self.sy = self.sxx = self.sxy = 0.0
        self.dirty = False

    def add(self, v2, grip):
        self.n += 1
        self.sx += v2
        self.sy += grip
        self.sxx += v2 * v2
        self.sxy += v2 * grip
        self.dirty = True

    def refit(self):
        if self.n < 200:
            return
        den = self.n * self.sxx - self.sx * self.sx
        if den <= 1e-9:
            return
        b = (self.n * self.sxy - self.sx * self.sy) / den
        a = (self.sy - b * self.sx) / self.n
        # sanity clamps
        if 0.0 < b < 0.02 and 5.0 < a < 30.0:
            self.a = a
            self.b = b
        self.n = 0
        self.sx = self.sy = self.sxx = self.sxy = 0.0
        self.dirty = False

    def grip(self, v):
        return self.a + self.b * v * v


class Controller:
    SAFETY = 0.62

    def __init__(self, car_id, track, line):
        self.car_id = car_id
        self.track = track
        self.line = line
        self.n = line.n
        self.length = track.length_meters
        self.grip = GripModel()
        self.vmax = list(line.vmax0)
        self.last_profile_t = -1.0
        self.started = False
        self.lap_vmax = {}

    def line_point(self, s):
        i = int(s) % self.n
        frac = s - int(s)
        j = (i + 1) % self.n
        a = self.track.sample(i)
        b = self.track.sample(j)
        oa = self.line.off[i]
        ob = self.line.off[j]
        o = oa + (ob - oa) * frac
        x = a.x + (b.x - a.x) * frac + o * (a.normal_x + (b.normal_x - a.normal_x) * frac)
        y = a.y + (b.y - a.y) * frac + o * (a.normal_y + (b.normal_y - a.normal_y) * frac)
        return x, y, o

    def build_profile(self):
        lk = self.line.lk
        cs = self.line.cscale
        rl = self.line.rlat
        vmax = [0.0] * self.n
        for i in range(self.n):
            k = abs(lk[i])
            if k < 1e-6:
                vmax[i] = 105.0
                continue
            v = 30.0
            for _ in range(25):
                g = self.SAFETY * self.grip.grip(v) - abs(rl[i])
                vn = math.sqrt(max(g / (cs[i] * k), 4.0))
                if abs(vn - v) < 0.05:
                    v = vn
                    break
                v = 0.5 * v + 0.5 * vn
            vmax[i] = min(v, 105.0)
        # backward pass (braking)
        brake = 18.0
        for _ in range(2):
            for i in range(self.n - 2, -1, -1):
                vmax[i] = min(vmax[i], math.sqrt(vmax[i + 1] * vmax[i + 1] + 2 * brake))
            vmax[self.n - 1] = min(vmax[self.n - 1], math.sqrt(vmax[0] * vmax[0] + 2 * brake))
            for i in range(self.n - 1, 0, -1):
                vmax[i] = min(vmax[i], math.sqrt(vmax[i - 1] * vmax[i - 1] + 2 * brake))
        # forward pass (acceleration), power limited
        accel = 11.0
        for i in range(1, self.n):
            vmax[i] = min(vmax[i], math.sqrt(vmax[i - 1] * vmax[i - 1] + 2 * accel))
        vmax[0] = min(vmax[0], math.sqrt(2 * accel))
        self.vmax = vmax

    def steering_cmd(self, obs, speed, avoid=0.0, hold=1.0):
        st = obs["self"]
        x = st["x"]; y = st["y"]
        heading = st["heading_radians"]
        s = st["track_s"]
        d = st["track_d"]
        steer_info = st["steering"]
        max_ang = steer_info["max_steer_angle_radians"]

        # pure pursuit on the racing line
        look = max(14.0, min(0.45 * speed + 8.0, 34.0))
        lx, ly, lo = self.line_point(s + look)
        e = d - lo
        look += min(8.0, 0.45 * abs(e))
        lx, ly, lo = self.line_point(s + look)
        e = d - lo
        pull = max(-1.2, min(1.2, hold * (-0.55 * e) + avoid))
        a = self.track.sample(int(s + look) % self.n)
        lx += pull * a.normal_x
        ly += pull * a.normal_y

        dx = lx - x
        dy = ly - y
        fx = math.cos(heading); fy = math.sin(heading)
        rx = -math.sin(heading); ry = math.cos(heading)
        fwd = dx * fx + dy * fy
        lat = dx * rx + dy * ry
        dist = math.hypot(dx, dy)
        if dist < 1.0:
            return 0.0
        alpha = math.atan2(lat, max(fwd, 0.1))
        curvature = 2.0 * math.sin(alpha) / dist

        # clamp the demand to a fraction of the live lateral capacity
        grip_tot2 = steer_info["front_grip_accel"] + steer_info["rear_grip_accel"]
        k_cap = max(0.004, 0.78 * grip_tot2 / max(steer_info["curvature_demand_scale"] * speed * speed, 1.0))
        curvature = max(-k_cap, min(k_cap, curvature))
        self.dbg_lo = lo
        self.dbg_k = curvature

        k = curvature
        wb = steer_info["wheel_base_meters"]
        fa = steer_info["front_arm_meters"]
        ra = steer_info["rear_arm_meters"]
        fg = steer_info["front_grip_accel"]
        rg = steer_info["rear_grip_accel"]
        fps = steer_info["front_peak_slip_angle_ratio"]
        gain = steer_info["curvature_feedback_gain"]
        act_curv = steer_info["actual_curvature"]
        act_lat = steer_info["actual_lateral_accel"]
        scale = steer_info["curvature_demand_scale"]
        road_lat = steer_info["road_lateral_demand"]
        self.dbg_dbg = (fg, rg, fps, gain, act_curv, act_lat, scale, road_lat, wb, fa, ra, max_ang)

        holdable = 0.9 * min(fg * wb / ra, rg * wb / fa)
        demand = scale * speed * speed * k + road_lat
        corner = max(-holdable, min(holdable, demand))
        front_share = ra / wb * corner
        rear_share = fa / wb * corner
        slip_comp = _inv_slip(front_share / fg, fps) - _inv_slip(rear_share / rg, fps)
        loaded = 0.35 * max(fg + rg, 1e-4)
        lateral_load = max(0.0, min(1.0, abs(act_lat) / loaded))
        # direct bicycle-model steering with curvature feedback and yaw damping
        yaw = obs["self"].get("yaw_rate_radians_per_second", 0.0)
        kinematic = math.atan(wb * k)
        feedback = 0.8 * gain * wb * (k - act_curv)
        yaw_damp = -0.35 * (yaw - k * speed)
        angle = max(-max_ang, min(max_ang, kinematic + feedback + yaw_damp))
        return max(-1.0, min(1.0, angle / max_ang))

    def speed_target(self, obs, speed):
        s = obs["self"]["track_s"]
        vmax = self.vmax
        v_t = 1e9
        brake = 25.0
        span = int(min(self.n - 1, speed * speed / (2 * brake) + 60.0))
        for j in range(0, span, 2):
            vj = vmax[(int(s) + j) % self.n]
            allow = math.sqrt(vj * vj + 2 * brake * j)
            if allow < v_t:
                v_t = allow
        v_t = min(v_t, vmax[int(s) % self.n])
        return v_t

    def traffic_adjust(self, obs, speed, v_t):
        self_s = obs["self"]["race_distance_meters"]
        self_d = obs["self"]["track_d"]
        others = [c for c in obs["cars"] if c["id"] != self.car_id]
        gap_ahead = None
        car_ahead = None
        avoid = 0.0
        hold = 1.0
        yield_lift = 1.0
        for c in others:
            if c.get("pit_phase", "racing") != "racing":
                continue
            dgap = c["race_distance_meters"] - self_s
            if dgap > self.length * 0.5:
                dgap -= self.length
            if dgap < -self.length * 0.5:
                dgap += self.length
            dd = c["track_d"] - self_d
            if 0.0 < dgap < 40.0 and (gap_ahead is None or dgap < gap_ahead):
                gap_ahead = dgap
                car_ahead = c
            # lateral avoidance for a car overlapping just ahead
            if -2.0 < dgap < 9.0 and abs(dd) < 2.6:
                avoid += (1.5 if dd > 0 else -1.5) * (1.0 - min(1.0, abs(dd) / 2.6))
            # being overtaken: hold position instead of cutting back to the line
            if -38.0 < dgap <= -2.0 and speed - c["speed_mps"] < -4.0:
                hold = min(hold, 0.35)
        v_adj = v_t
        attack = False
        if car_ahead is not None and gap_ahead is not None:
            cs = car_ahead["speed_mps"]
            closing = speed - cs
            if closing > 0.8 and gap_ahead < 95.0:
                # brake early enough to arrive at the follower gap
                safe_gap = 14.0 + 0.45 * closing * closing / 25.0
                v_adj = min(v_adj, cs + max(0.0, gap_ahead - safe_gap) * 0.30)
            elif gap_ahead < 15.0:
                v_adj = min(v_adj, cs * (0.80 + 0.20 * min(1.0, gap_ahead / 15.0)))
            # passing bias: aim to the side with room when closing on a slower car
            if closing > 1.0 and gap_ahead < 38.0:
                dd0 = car_ahead["track_d"] - self_d
                if abs(dd0) > 0.8:
                    avoid = max(-2.0, min(2.0, avoid - 1.5 * (1.0 if dd0 > 0 else -1.0)))
                else:
                    avoid = max(-2.0, min(2.0, avoid + (-1.5 if self_d > 0 else 1.5)))
            if 2.0 < gap_ahead < 45.0 and speed > cs + 2.0:
                attack = True
        return v_adj, attack, max(-2.0, min(2.0, avoid)), hold, yield_lift

    def ers_cmd(self, obs, throttle, brake, attack, lat):
        battery = obs["self"]["battery_fraction"]
        grip_tot = obs["self"]["steering"]["front_grip_accel"] + obs["self"]["steering"]["rear_grip_accel"]
        if brake > 0.05:
            return 0.0, 0.0
        # deploy only with lateral headroom: power on the rear axle mid-corner spins
        if lat > 0.45 * grip_tot:
            return 0.0, 0.0
        if throttle > 0.25 and (battery > 0.10 or (attack and battery > 0.02)):
            return 1.0, 0.0
        if throttle < 0.9 and battery < 0.75:
            return 0.0, 0.6
        return 0.0, 0.0

    def pit_cmd(self, obs):
        s = obs["self"]["track_s"]
        lap = obs["completed_laps"]
        total = obs.get("race_laps") or 5
        wear = max(t["wear"] for t in obs["self"]["tires"])
        if total >= 20 and lap >= max(8, total - 13) and wear > 0.34 and 5659.0 <= s < 5819.0:
            return "hard"
        return None


def create_driver(car_id: str, track: Track) -> Driver:
    line = LineData(_LINE_PATH)
    ctrl = Controller(car_id, track, line)

    def drive(observation: Observation) -> Command:
        obs = observation
        self = obs["self"]
        speed = self["speed_mps"]
        s0 = self["track_s"]
        st = self["steering"]

        # --- online grip fit ---
        if speed > 8.0 and abs(st["actual_lateral_accel"]) > 2.0:
            ctrl.grip.add(speed * speed, st["front_grip_accel"] + st["rear_grip_accel"])
        t = obs["time_seconds"]
        if t - ctrl.last_profile_t > 1.0:
            ctrl.grip.refit()
            ctrl.build_profile()
            ctrl.last_profile_t = t

        v_t = ctrl.speed_target(obs, speed)
        v_t, attack, avoid, hold, yield_lift = ctrl.traffic_adjust(obs, speed, v_t)
        steer = ctrl.steering_cmd(obs, speed, avoid, hold)

        err = v_t - speed
        brake = 0.0
        throttle = 0.0
        if err < -0.6:
            brake = max(0.0, min(1.0, -err * 0.12))
        else:
            throttle = max(0.0, min(1.0, 0.25 + err * 0.45))
            if err < 0.0:
                throttle *= max(0.0, 1.0 + err * 1.2)

        # do not brake hard while turning: the combined-grip limiter takes
        # the lateral share the corner needs
        if abs(steer) > 0.30:
            brake = min(brake, 0.35)
        if abs(steer) > 0.55:
            brake = min(brake, 0.12)

        if not ctrl.started and speed < 3.0 and self["race_distance_meters"] <= 5.0:
            throttle = 1.0
            brake = 0.0
        if speed > 3.0:
            ctrl.started = True

        # lateral safety feedback and friction-circle management
        lat = abs(st["actual_lateral_accel"])
        grip_tot = st["front_grip_accel"] + st["rear_grip_accel"]
        budget = 0.92 * grip_tot
        if lat > budget and brake < 0.05:
            throttle *= max(0.0, 1.0 - (lat - budget) / max(budget * 0.25, 1.0))
        if lat > budget * 1.12:
            brake = max(brake, min(0.5, (lat - budget) / max(budget * 0.3, 1.0)))
            throttle = 0.0
        # keep the combined request inside the friction circle
        long_room = math.sqrt(max(0.0, (0.88 * grip_tot) ** 2 - lat * lat))
        max_brake = max(20.0, self["maximum_brake_deceleration_mps2"])
        throttle = min(throttle, long_room / 12.0)
        brake = min(brake, long_room / max_brake)
        # ease off the power if the car is rotating faster than the corner needs
        yaw = self.get("yaw_rate_radians_per_second", 0.0)
        if abs(yaw) > 1.05 * abs(ctrl.dbg_k * speed):
            throttle *= 0.45
        lat_now = lat

        deploy, harvest = ctrl.ers_cmd(obs, throttle, brake, attack, lat_now)
        pit = ctrl.pit_cmd(obs)

        return Command(
            steering=steer,
            throttle=throttle,
            brake=brake,
            ers_deploy=deploy,
            pit=pit,
            ers_harvest=harvest,
        )

    return drive


if __name__ == "__main__":
    serve(create_driver, starting_compound="medium")
