"""Team 10 driver: Silverstone 2026-spec controller.

Strategy summary:
- Racing line: elastic-band minimum-curvature line precomputed at init inside
  the racing surface, with a curvature-limited speed profile (traction circle,
  backward braking pass, forward power-limited pass).
- Steering replicates the published SteeringEstimate "perfect driver" model
  from the kit physics source (geometry + slip compensation + curvature
  feedback), fed with pure-pursuit curvature toward the planned line.
- Longitudinal: P-control on planned speed, traction-circle aware.
- Traffic: gap-based speed capping to avoid contact, commit-and-offset
  overtaking on the side with more room.
- ERS: deploy whenever accelerating usefully; gentle engine harvest only in
  the over-speed coast band; brake recovery is automatic in physics.
- Tyres: starting compound soft; optional one-stop in the 25-lap feature.
"""

from __future__ import annotations

import math

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

# ------------------------------- tunables -------------------------------
# Grip model: lateral capacity = G0 + G2 * v^2 (static tyre grip + aero).
G0 = 27.0               # static lateral grip [m/s^2]
G2 = 0.0030             # aero lateral gain [1/s^2]
GRIP_MARGIN = 0.92      # plan against this share of the grip model (on v^2)
TIGHT_DERATE = 0.92     # extra speed derate on very tight corners
TIGHT_KAPPA = 0.030
BRAKE_GAIN = 28.0       # static braking capacity [m/s^2]
BRAKE_AERO = 0.0030     # aero braking gain
BRAKE_FACTOR = 0.90     # planning margin on braking
A_BRAKE_MIN = 6.0       # braking budget floor at high lateral load
BASE_POWER = 722_000.0  # total wheel power with full ERS [W]
DRAG_K = 0.00130        # drag accel = DRAG_K * v^2
ROLL = 0.18             # rolling resistance [m/s^2]
V_MAX = 96.0
KP = 3.0                # speed-error gain [1/s]
BAND_ITERS = 450
EDGE_MARGIN = 0.9       # keep this far from the track edge [m]
LOOKAHEAD_BASE = 6.0
LOOKAHEAD_GAIN = 0.42
LOOKAHEAD_MIN = 10.0
LOOKAHEAD_MAX = 45.0
D_BIAS_MAX = 2.4        # max overtaking offset from the line [m]
MAX_CURVATURE = 0.32

STARTING_COMPOUND = "soft"
PIT_COMPOUND = "medium"  # used only if the feature-stop rule triggers

# Tire slip curve constants (TireSlipCurve.cs).
_SLIP_PEAK = 0.13962634
_SLIP_TAIL = 0.7
_SLIP_SHAPE = 2.0 - 2.0 / math.pi * math.asin(_SLIP_TAIL)
_SLIP_STIFF = math.tan(math.pi / (2.0 * _SLIP_SHAPE)) / _SLIP_PEAK


def _inverse_evaluate(share: float, peak_scale: float = 1.0) -> float:
    scale = max(peak_scale, 0.05)
    share = max(-0.995, min(0.995, share))
    return scale * math.tan(math.asin(share) / _SLIP_SHAPE) / _SLIP_STIFF


def _angle_for(kappa: float, st: dict) -> float:
    """SteeringEstimate.AngleFor(kappa) from the kit source, as steering in [-1, 1]."""
    wb = st["wheel_base_meters"]
    fa = st["front_arm_meters"]
    ra = st["rear_arm_meters"]
    fc = st["front_grip_accel"]
    rc = st["rear_grip_accel"]
    peak = st["front_peak_slip_angle_ratio"]
    gain = st["curvature_feedback_gain"]
    max_steer = max(st["max_steer_angle_radians"], 1e-3)
    speed = st["speed_meters_per_second"]
    scale = st["curvature_demand_scale"]
    rld = st["road_lateral_demand"]
    holdable = 0.9 * min(fc * wb / ra, rc * wb / fa)
    demand = scale * speed * speed * kappa + rld
    corner = max(-holdable, min(holdable, demand))
    front_share = ra / wb * corner
    rear_share = fa / wb * corner
    slip_comp = _inverse_evaluate(front_share / fc, peak) - _inverse_evaluate(rear_share / rc)
    loaded = 0.35 * max(fc + rc, 1e-4)
    lat_load = abs(st["actual_lateral_accel"]) / loaded
    lat_load = max(0.0, min(1.0, lat_load))
    kinematic = math.atan(wb * kappa)
    feedforward = kinematic + slip_comp * lat_load
    feedback = gain * wb * (kappa - st["actual_curvature"])
    angle = max(-max_steer, min(max_steer, feedforward + feedback))
    return angle / max_steer


class Planner:
    """Precomputed racing line and speed profile for one track."""

    def __init__(self, track: Track) -> None:
        n = len(track.samples)
        self.n = n
        self.length = track.length_meters
        self.start_s = track.starting_line_s
        xs = [p.x for p in track.samples]
        ys = [p.y for p in track.samples]
        nxs = [p.normal_x for p in track.samples]
        nys = [p.normal_y for p in track.samples]
        half = [p.width_meters * 0.5 for p in track.samples]
        curv_c = [p.curvature for p in track.samples]
        self.xs, self.ys, self.nxs, self.nys = xs, ys, nxs, nys
        self.straight_zones = track.straight_mode_zones

        lo = [-(h - EDGE_MARGIN) for h in half]
        hi = [h - EDGE_MARGIN for h in half]

        # --- elastic band: minimise line curvature within the surface ---
        d = [0.0] * n
        alpha = 0.25
        for _ in range(BAND_ITERS):
            px = [xs[i] + d[i] * nxs[i] for i in range(n)]
            py = [ys[i] + d[i] * nys[i] for i in range(n)]
            for i in range(n):
                im = (i - 1) % n
                ip = (i + 1) % n
                ddx = px[im] + px[ip] - 2.0 * px[i]
                ddy = py[im] + py[ip] - 2.0 * py[i]
                nd = d[i] + alpha * (ddx * nxs[i] + ddy * nys[i])
                d[i] = max(lo[i], min(hi[i], nd))
        self.d_line = d

        # --- smooth the band output to remove metre-scale zig-zag ---
        smooth_d = [0.0] * n
        w = 25
        inv = 1.0 / (2 * w + 1)
        for i in range(n):
            acc = 0.0
            for j in range(i - w, i + w + 1):
                acc += d[j % n]
            smooth_d[i] = acc * inv
        self.d_line = smooth_d

        # --- stay on the centreline through very tight corners (kills S-kinks) ---
        gated = [0.0] * n
        for i in range(n):
            k = abs(curv_c[i])
            w2 = max(0.0, min(1.0, (0.032 - k) / 0.012))
            gated[i] = smooth_d[i] * w2
        for i in range(n):
            acc = 0.0
            for j in range(i - w, i + w + 1):
                acc += gated[j % n]
            smooth_d[i] = acc * inv

        # --- path curvature: centreline field + lateral offset correction ---
        kappa = [0.0] * n
        for i in range(n):
            im = (i - 1) % n
            ip = (i + 1) % n
            d_second = smooth_d[im] - 2.0 * smooth_d[i] + smooth_d[ip]
            k_c = curv_c[i]
            denom = max(0.2, 1.0 - k_c * smooth_d[i])
            kappa[i] = (k_c + d_second) / denom
        self.kappa = kappa
        self.lo, self.hi = lo, hi

        # --- speed profile from the grip model: v^2 = margin*(G0+G2 v^2)/|k| ---
        v = [0.0] * n
        for i in range(n):
            k = abs(kappa[i]) * GRIP_MARGIN
            denom = k - G2 * GRIP_MARGIN
            v[i] = V_MAX if denom <= 1e-5 else min(V_MAX, math.sqrt(G0 * GRIP_MARGIN / denom))
            if abs(kappa[i]) > TIGHT_KAPPA:
                v[i] *= TIGHT_DERATE
        # backward pass: braking (run twice around for the closed loop)
        for _ in range(2):
            for i in range(n - 1, -1, -1):
                j = (i + 1) % n
                lat = v[i] * v[i] * abs(kappa[i])
                cap = BRAKE_GAIN + BRAKE_AERO * v[i] * v[i]
                a_br = BRAKE_FACTOR * math.sqrt(max(A_BRAKE_MIN * A_BRAKE_MIN, cap * cap - lat * lat))
                limit = math.sqrt(v[j] * v[j] + 2.0 * a_br)
                if limit < v[i]:
                    v[i] = limit
        # forward pass: power / traction limited acceleration
        for _ in range(2):
            for i in range(n):
                j = (i - 1) % n
                vj = max(v[j], 8.0)
                a_ac = min(12.0, BASE_POWER / (768.0 * vj) - DRAG_K * v[j] * v[j] - ROLL)
                lat = v[j] * v[j] * abs(kappa[j])
                grip = G0 + G2 * v[j] * v[j]
                trac = 1.0 - 0.8 * min(1.0, lat / grip)
                a_ac = max(1.2, a_ac * trac)
                limit = math.sqrt(v[j] * v[j] + 2.0 * a_ac)
                if limit < v[i]:
                    v[i] = limit
        self.v_plan = v

        # helper: trailing-edge curvature magnitude for the braking controller
        self.v_max = V_MAX

    # ---- lookups ----
    def sample_at(self, s: float) -> tuple[float, float, float, float, float]:
        """Return (x, y, nx, ny, d_line) at station s."""
        w = s % self.length
        i = int(w)
        f = w - i
        j = (i + 1) % self.n
        return (
            self.xs[i] + (self.xs[j] - self.xs[i]) * f,
            self.ys[i] + (self.ys[j] - self.ys[i]) * f,
            self.nxs[i] + (self.nxs[j] - self.nxs[i]) * f,
            self.nys[i] + (self.nys[j] - self.nys[i]) * f,
            self.d_line[i] + (self.d_line[j] - self.d_line[i]) * f,
        )

    def v_at(self, s: float) -> float:
        w = s % self.length
        i = int(w)
        f = w - i
        j = (i + 1) % self.n
        return self.v_plan[i] + (self.v_plan[j] - self.v_plan[i]) * f

    def kappa_at(self, s: float) -> float:
        w = s % self.length
        i = int(w)
        return self.kappa[i]

    def in_straight_zone(self, s: float) -> bool:
        for a, b in self.straight_zones:
            if a < b:
                if a <= s < b:
                    return True
            elif s >= a or s < b:
                return True
        return False


def create_driver(car_id: str, track: Track) -> Driver:
    plan = Planner(track)
    state = {"d_bias": 0.0, "passing": False, "pit_done": False}

    def drive(obs: Observation) -> Command:
        self_state = obs["self"]
        speed = self_state["speed_mps"]
        s = self_state["track_s"]
        my_d = self_state["track_d"]
        my_rd = self_state["race_distance_meters"]
        lap = obs["completed_laps"]
        race_laps = obs["race_laps"]
        pit_phase = obs.get("pit_phase", "racing")

        if pit_phase not in ("racing", "requested"):
            # Host is driving the car through the pit lane.
            return Command(steering=0.0, throttle=0.0, brake=0.0)

        modes = obs.get("race_modes") or {}
        battery = self_state.get("battery_fraction", 0.0)
        st = self_state["steering"]
        idx = int(s) % plan.n

        # ---------------- slide detection (spin prevention) ----------------
        prev = state.get("prev")
        state["prev"] = (self_state["x"], self_state["y"], self_state["heading_radians"])
        sliding = False
        if prev is not None:
            vx = (self_state["x"] - prev[0]) * 60.0
            vy = (self_state["y"] - prev[1]) * 60.0
            vpath = math.hypot(vx, vy)
            if vpath > 8.0:
                slip = math.atan2(vy, vx) - self_state["heading_radians"]
                slip = (slip + math.pi) % (2.0 * math.pi) - math.pi
                if abs(slip) > 0.30:
                    sliding = True
            dyaw = self_state["heading_radians"] - prev[2]
            dyaw = (dyaw + math.pi) % (2.0 * math.pi) - math.pi
            if abs(dyaw) > 0.030:
                sliding = True
        if sliding:
            state["recover"] = 1.6
        if state.get("recover", 0.0) > 0.0:
            state["recover"] -= 1.0 / 60.0

        # ---------------- traffic analysis ----------------
        v_cmd = plan.v_at(s)
        lead_gap = None
        lead_speed = None
        lead_d = None
        rear_gap = None
        rear_speed = None
        for car in obs.get("cars", ()): 
            if car["id"] == car_id:
                continue
            gap = car["race_distance_meters"] - my_rd
            if -20.0 < gap < 90.0:
                if gap > 0.0 and (lead_gap is None or gap < lead_gap):
                    lead_gap = gap
                    lead_speed = car["speed_mps"]
                    lead_d = car["track_d"]
                elif gap <= 0.0 and gap > -50.0:
                    if rear_gap is None or gap > rear_gap:
                        rear_gap = gap
                        rear_speed = car["speed_mps"]
        pressured = (rear_gap is not None and rear_speed is not None
                     and -rear_gap < 28.0 and rear_speed > speed + 1.0)

        # ---------------- overtaking decision ----------------
        d_bias_target = 0.0
        committed = False
        if lead_gap is not None and lead_speed is not None:
            faster = (v_cmd > lead_speed + 0.8) or (speed > lead_speed + 0.8)
            if faster and lead_gap < 55.0:
                committed = True
                lined = plan.d_line[idx]
                if lead_d is not None:
                    if lead_d - lined > 0.8:
                        side = -1.0
                    elif lined - lead_d > 0.8:
                        side = 1.0
                    else:
                        room_pos = plan.hi[idx] - lined
                        room_neg = lined - plan.lo[idx]
                        side = 1.0 if room_pos >= room_neg else -1.0
                else:
                    side = 1.0
                room = (plan.hi[idx] - plan.d_line[idx]) if side > 0 else (plan.d_line[idx] - plan.lo[idx])
                d_bias_target = side * max(0.5, min(D_BIAS_MAX, room * 0.8))
            elif lead_gap < 45.0:
                # following in wake: sit slightly off the lead car's line
                wake_def = self_state.get("wake_velocity_deficit_fraction", 0.0) or 0.0
                if wake_def > 0.04 and lead_d is not None:
                    lined = plan.d_line[idx]
                    side = -1.0 if lead_d >= lined else 1.0
                    room = (plan.hi[idx] - lined) if side > 0 else (lined - plan.lo[idx])
                    d_bias_target = side * max(0.3, min(1.6, room * 0.5))
            safe_gap = 2.5 if committed else (3.5 if pressured else 5.5)
            v_cap = lead_speed + 0.65 * max(0.0, lead_gap - safe_gap)
            if committed:
                v_cap += 1.2
            elif pressured:
                v_cap += 1.0
            if lead_gap < 7.0 and speed > lead_speed + 1.5 and not committed:
                v_cap = min(v_cap, lead_speed - 0.5)
            v_cmd = min(v_cmd, max(v_cap, lead_speed - 2.0))
        state["passing"] = committed

        # ---------------- tyres / race phase ----------------
        tires = self_state.get("tires", ())
        wear = 0.0
        if tires:
            wear = sum(t.get("wear", 0.0) for t in tires) / len(tires)
        # Feature race: one stop if the tyres are clearly degrading late on.
        pit_cmd = None
        if race_laps >= 20 and not state["pit_done"]:
            dist_before_line = (plan.start_s - s) % plan.length
            if 10 <= lap <= race_laps - 8 and wear > 0.55 and 175.0 <= dist_before_line <= 325.0:
                pit_cmd = PIT_COMPOUND
                state["pit_done"] = True

        # ---------------- steering ----------------
        lookahead = max(LOOKAHEAD_MIN, min(LOOKAHEAD_MAX, LOOKAHEAD_BASE + LOOKAHEAD_GAIN * speed))
        if committed and lead_gap is not None:
            lookahead = max(6.0, min(lookahead, lead_gap * 0.9 + 5.0))
        tx, ty, nx, ny, d_target = plan.sample_at(s + lookahead)
        d_target = max(plan.lo[int((s + lookahead) % plan.n)], min(plan.hi[int((s + lookahead) % plan.n)],
                       d_target + state["d_bias"]))
        px = tx + d_target * nx
        py = ty + d_target * ny
        dx = px - self_state["x"]
        dy = py - self_state["y"]
        dist = math.hypot(dx, dy)
        alpha = math.atan2(dy, dx) - self_state["heading_radians"]
        alpha = (alpha + math.pi) % (2.0 * math.pi) - math.pi
        kappa = 2.0 * math.sin(alpha) / max(dist, 2.5)
        grip_now = G0 + G2 * speed * speed
        kappa_cap = min(MAX_CURVATURE, 1.15 * grip_now / max(speed * speed, 25.0))
        kappa = max(-kappa_cap, min(kappa_cap, kappa))
        steering = _angle_for(kappa, st)

        # smooth the lateral offset target
        state["d_bias"] += (d_bias_target - state["d_bias"]) * 0.06

        # ---------------- longitudinal ----------------
        if pit_cmd is not None:
            # Slow down smoothly before the pit window; host takes over at entry.
            v_cmd = min(v_cmd, 25.0)
        # anticipate the plan: target the minimum over the next ~1 s of running
        # braking envelope: never exceed a speed from which the plan is
        # reachable within ~1 s at reference deceleration
        xv = max(12.0, speed)
        v_env = math.sqrt(plan.v_at(s + xv) ** 2 + 2.0 * 24.0 * xv)
        v_cmd = min(v_cmd, v_env)
        v_err = v_cmd - speed
        # feedforward from the plan's LOCAL slope (no phantom braking before
        # the plan's own braking point)
        v_p1 = plan.v_at(s + 8.0)
        v_p0 = plan.v_at(s - 8.0)
        a_ff = (v_p1 * v_p1 - v_p0 * v_p0) / 32.0
        a_des = a_ff + KP * v_err
        # traction circle: limit pedals by remaining grip
        lat_now = speed * speed * abs(plan.kappa_at(s))
        grip = G0 + G2 * speed * speed
        cap = BRAKE_GAIN + BRAKE_AERO * speed * speed
        brake_avail = math.sqrt(max(40.0, cap * cap - lat_now * lat_now))
        if a_des > 0.0:
            trac = max(0.0, 1.0 - 1.05 * max(0.0, lat_now / grip - 0.55) / 0.45)
            a_des = min(12.0, a_des * trac)
        else:
            a_des = max(-brake_avail, a_des)

        throttle = 0.0
        brake = 0.0
        harvest = 0.0
        if a_des > 0.15:
            avail = max(self_state["capabilities"]["available_drive_acceleration"], 1e-3)
            throttle = max(0.0, min(1.0, a_des / avail))
        elif a_des < -1.2:
            max_brake = max(self_state.get("maximum_brake_deceleration_mps2", 57.0), 1e-3)
            brake = max(0.0, min(1.0, -a_des / max_brake))
        else:
            # over-speed coast band: engine harvest instead of drag
            if v_err < -0.8 and speed > 18.0 and battery < 0.92:
                remaining = modes.get("recharge_remaining_joules", 0.0)
                if remaining > 50_000.0:
                    harvest = 0.6

        # slide / recovery: cut the throttle, ease steering, no hard pedals
        if sliding:
            throttle = min(throttle, 0.12)
            brake = min(brake, 0.10)
            steering *= 0.75
        elif state.get("recover", 0.0) > 0.0:
            throttle = min(throttle, 0.55)
            steering *= 0.9

        # ---------------- ERS ----------------
        deploy = 0.0
        if throttle > 0.15 and brake == 0.0 and harvest == 0.0 and battery > 0.015:
            if race_laps <= 5 or v_err > -1.0 or plan.in_straight_zone(s) or speed < 32.0:
                deploy = 1.0

        return Command(
            steering=steering,
            throttle=throttle,
            brake=brake,
            ers_deploy=deploy,
            pit=pit_cmd,
            ers_harvest=harvest,
        )

    return drive


if __name__ == "__main__":
    serve(create_driver, starting_compound=STARTING_COMPOUND)
