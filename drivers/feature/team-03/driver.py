"""Team-03 controller: min-curvature line, grip-limited speed profile, pure pursuit, traffic offsets."""

import json
import math
import os

import numpy as np

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

HERE = os.path.dirname(os.path.abspath(__file__))
COMPOUND = os.environ.get("T03_COMPOUND", "soft")
LOG = os.environ.get("T03_LOG")

# Tunables
P = {
    "mu": 0.98,      # share of modelled grip used for cornering speed
    "brake_mu": 0.85,  # share of modelled grip used for braking planning
    "A": 19.0,         # lateral grip at zero speed (m/s^2)
    "B": 0.0042,       # downforce growth (m/s^2 per (m/s)^2)
    "trac": 0.95,      # friction-circle share allowed when combining drive with cornering
    "Blat": 0.0055,    # downforce growth used for cornering limit
    "ksm": 11,         # curvature smoothing window (m)
    "bff": 1.0,        # brake feedforward gain
    "bkp": 0.15,       # brake proportional gain per m/s
    "btrac": 1.0,      # friction-circle share for braking while cornering
    "bmin": 0.10,
    "bb": 0.60,        # fixed front brake share for all turns
    "slip_t": 0.06,
    "slip_b": 0.05,
    "line": "line_m10.json",
    "host_steer": 0,
    "segmu": "segmu_b2.json",
    "ers_mode": 1,
    "h_part": 0.9,
    "h_top": 0.0,
    "v_harv": 99.0,
    "v_dep": 95.0,
    "side_gap": 3.0,
    "pass_gap": 3.2,
    "push_max": 3.0,
    "push_k": 1.5,
    "push_rate": 5.0,
    "dirty_k": 0.97,
    "wake_a": 0.24,
    "wake_l": 14.0,
    "off_line_k": 0.97,
    "follow_k": 0.6,
    "follow_gap": 13.0,
    "launch_m": 160.0,
    "lat_pred": 0.6,
    "overlap": 2.6,
    "traffic_v2": 1,
    "overlap_e": 3.6,
    "lat_pred_e": 1.0,
    "follow_ab": 14.0,
    "pass_desire": 2.5,
    "trackout_m": 40.0,
    "tlim": 2.0,
    "corner_pass": 0,
    "side_hard": 1,
    "fresh_mode": 1,
    "fresh_wear": 0.09,
    "emerg_ds": 7.5,
    "headway": 0.22,
    "emerg_b": 0.45,
    "use_offsets": 1,
    "offsets": [-10.0, -6.0, -3.0, 0.0, 3.0, 6.0, 10.0],
    "max_shift": 9.0,
    "shift_rate": 3.0,
    "look_k": 0.28,
    "look_min": 9.0,
}


P["quali_mode"] = 1
# Qualifying (solo, 2 laps): slightly more grip used than in races.
QUALI = {"A": 20.5, "segmu": "segmu_q2.json", "line": "line_m05.json"}
# Qualifying runtime controls (applied once the session is recognised as qualifying).
QRT = {"slip_t": 0.09, "trac": 1.0, "edge": 0.7}
P["edge"] = 1.2

if os.environ.get("T03_P"):
    P.update(json.loads(os.environ["T03_P"]))
if os.environ.get("T03_Q"):
    QUALI.update(json.loads(os.environ["T03_Q"]))
if os.environ.get("T03_QR"):
    QRT.update(json.loads(os.environ["T03_QR"]))


def _load_line(n):
    try:
        with open(os.path.join(HERE, P["line"])) as f:
            d = np.array(json.load(f)["d"], dtype=float)
        if len(d) == n:
            return d
    except Exception:
        pass
    return np.zeros(n)


_TAIL = 0.7
_SHAPE = 2.0 - 2.0 / math.pi * math.asin(_TAIL)
_PEAK = 0.13962634
_STIFF = math.tan(math.pi / (2.0 * _SHAPE)) / _PEAK


def _inv_slip(share, scale=1.0):
    scale = max(scale, 0.05)
    share = max(-0.995, min(0.995, share))
    return scale * math.tan(math.asin(share) / _SHAPE) / _STIFF


def angle_for(st, curvature):
    """Port of the host's SteeringEstimate.AngleFor."""
    eps = 1e-4
    wb = max(st["wheel_base_meters"], eps)
    fa = max(st["front_arm_meters"], eps)
    ra = max(st["rear_arm_meters"], eps)
    fc = max(st["front_grip_accel"], eps)
    rc = max(st["rear_grip_accel"], eps)
    v = st["speed_meters_per_second"]
    holdable = 0.9 * min(fc * wb / ra, rc * wb / fa)
    demand = st["curvature_demand_scale"] * v * v * curvature + st["road_lateral_demand"]
    corner = max(-holdable, min(holdable, demand))
    fs = ra / wb * corner
    rs = fa / wb * corner
    comp = _inv_slip(fs / fc, st["front_peak_slip_angle_ratio"]) - _inv_slip(rs / rc)
    loaded = 0.35 * max(st["front_grip_accel"] + st["rear_grip_accel"], eps)
    lat_load = max(0.0, min(1.0, abs(st["actual_lateral_accel"]) / loaded))
    ff = math.atan(wb * curvature) + comp * lat_load
    fb = st["curvature_feedback_gain"] * wb * (curvature - st["actual_curvature"])
    m = max(st["max_steer_angle_radians"], 0.0)
    return max(-m, min(m, ff + fb))


def _smooth(a, w):
    if w <= 1:
        return a
    k = np.ones(w) / w
    pad = w
    ext = np.concatenate([a[-pad:], a, a[:pad]])
    return np.convolve(ext, k, mode="same")[pad:-pad]


class Brain:
    def __init__(self, car_id: str, track: Track):
        self.id = car_id
        self.track = track
        S = track.samples
        n = len(S)
        self.n = n
        self.L = float(track.length_meters)
        cx = np.array([s.x for s in S]); cy = np.array([s.y for s in S])
        nx = np.array([s.normal_x for s in S]); ny = np.array([s.normal_y for s in S])
        self.hw = np.array([s.width_meters for s in S]) / 2.0
        self.cx, self.cy, self.nx, self.ny = cx, cy, nx, ny
        self.ld = _load_line(n)
        base = dict(P)
        base_ld = self.ld
        P.update(QUALI)
        self.ld_q = None
        if QUALI.get("line") and QUALI["line"] != base["line"]:
            self.ld_q = _load_line(n)
            self.ld = self.ld_q
        self.build_profile()
        self.vprof_q = self.vprof
        self.ld = base_ld
        P.clear(); P.update(base)
        self.off_profs = None
        if P["use_offsets"]:
            self.build_offsets()
            self.off_profs = np.minimum(self.off_profs * 1.0, 95.0)
        self.build_profile()
        self.vprof_r = self.vprof
        self.mode = None
        self.fresh = False
        self.prev_t = None
        self.log = open(LOG, "w") if LOG else None
        self.side_bias = 0.0
        self.shift = 0.0
        self.dirty = False
        self.wake = 0.0
        self.start_d = None
        self.prev_d = {}
        self.emerg = False
        self.side = {}
        self.th = np.array([smp.heading_radians for smp in track.samples])

    def line_xy(self, i, d):
        i = i % self.n
        return self.cx[i] + d * self.nx[i], self.cy[i] + d * self.ny[i]

    def build_offsets(self):
        """Speed profiles for the line shifted laterally by fixed offsets (clipped to the road)."""
        base_ld = self.ld
        self.off_vals = np.array(P["offsets"], dtype=float)
        profs = []
        for o in self.off_vals:
            lim = self.hw - 0.9
            self.ld = np.clip(_smooth(np.clip(base_ld + o, -lim, lim), 15), -lim, lim)
            self.build_profile()
            profs.append(self.vprof.copy())
        self.ld = base_ld
        self.off_profs = np.array(profs)

    def vprof_at(self, idx, shift):
        if abs(shift) < 0.3 or self.off_profs is None:
            return float(self.vprof[idx])
        o = self.off_vals
        sh = max(o[0], min(o[-1], shift))
        k = int(np.searchsorted(o, sh))
        k = max(1, min(len(o) - 1, k))
        f = (sh - o[k - 1]) / (o[k] - o[k - 1])
        v = (1 - f) * self.off_profs[k - 1, idx] + f * self.off_profs[k, idx]
        return float(min(v, self.vprof[idx] * 1.02 + 0.0))

    def build_profile(self):
        n = self.n
        lx = self.cx + self.ld * self.nx
        ly = self.cy + self.ld * self.ny
        dx = np.roll(lx, -1) - lx
        dy = np.roll(ly, -1) - ly
        ds = np.hypot(dx, dy)
        dh = np.angle(np.exp(1j * (np.roll(np.arctan2(dy, dx), -1) - np.arctan2(dy, dx))))
        k = _smooth(_smooth(dh / np.maximum(ds, 1e-3), int(P["ksm"])), 5)
        self.lk = k
        self.ds = ds
        A, B, mu = P["A"], P["Blat"], P["mu"]
        if P.get("segmu"):
            try:
                with open(os.path.join(HERE, P["segmu"])) as f:
                    mult = np.array(json.load(f)["mult"], dtype=float)
                mu = mu * np.repeat(mult, 50)[:n]
                if len(mu) < n:
                    mu = np.concatenate([mu, np.full(n - len(mu), mu[-1])])
            except Exception:
                pass
        ak = np.abs(k)
        denom = np.maximum(ak - mu * B, 1e-6)
        v2 = np.where(ak > mu * B + 1e-6, mu * A / denom, 95.0 ** 2)
        v2 = np.minimum(v2, 95.0 ** 2)
        # backward pass (braking), twice around for wrap
        bm = P["brake_mu"]
        B = P["B"]
        vv = v2.copy()
        for _ in range(2):
            for j in range(n - 1, -1, -1):
                jn = (j + 1) % n
                vn2 = vv[jn]
                atot = bm * (A + B * vn2) + 0.0006 * vn2  # include some drag
                alat = vn2 * ak[jn]
                along = math.sqrt(max(atot * atot - min(alat, atot) ** 2, 0.0)) + 0.0006 * vn2
                lim = vn2 + 2.0 * along * ds[j]
                if lim < vv[j]:
                    vv[j] = lim
        self.vprof = np.sqrt(vv)

    def drive(self, obs: Observation) -> Command:
        me = obs["self"]
        v = me["speed_mps"]
        s = me["track_s"]
        x, y, h = me["x"], me["y"], me["heading_radians"]
        st = me["steering"]
        n = self.n
        i = int(s) % n

        if self.mode is None:
            solo = len(obs.get("cars", ())) <= 1
            laps = obs.get("race_laps") or 99
            self.mode = "q" if (solo and laps <= 2 and P["quali_mode"]) else "r"
            self.vprof = self.vprof_q if self.mode == "q" else self.vprof_r
            if self.mode == "q":
                P.update(QRT)
                if self.ld_q is not None:
                    self.ld = self.ld_q
            elif P["fresh_mode"]:
                # race on fresh tyres: qualifying-level profile until rear wear passes the threshold
                self.race_rt = {k: P[k] for k in QRT}
                self.ld_r = self.ld
                self.fresh = True
                P.update(QRT)
                self.vprof = self.vprof_q
                if self.ld_q is not None:
                    self.ld = self.ld_q
        if self.fresh:
            tw = me.get("tires") or []
            rw = max((t.get("wear", 0.0) for t in tw[2:4]), default=0.0) if len(tw) >= 4 else 1.0
            if rw >= P["fresh_wear"]:
                self.fresh = False
                P.update(self.race_rt)
                self.vprof = self.vprof_r
                self.ld = self.ld_r

        if obs.get("pit_phase", "racing") not in ("racing", "requested"):
            return Command(0.0, 0.0, 0.0)

        # --- traffic: choose lateral target offset ---
        dtarget_shift, vcap = self.traffic(obs, me, s, v)

        # --- steering: pure pursuit on (line + shift) ---
        Ld = max(P["look_min"], P["look_k"] * v + 4.0)
        j = int(s + Ld) % n
        dj = self.ld[j] + dtarget_shift
        lim = self.hw[j] - P["edge"]
        dj = max(-lim, min(lim, dj))
        tx, ty = self.line_xy(j, dj)
        ax, ay = tx - x, ty - y
        left = -math.sin(h) * ax + math.cos(h) * ay
        dist2 = max(ax * ax + ay * ay, 1.0)
        kappa = 2.0 * left / dist2
        wb = st["wheel_base_meters"]
        if P["host_steer"]:
            ang = angle_for(st, kappa)
        else:
            ang = math.atan(wb * kappa) + st["curvature_feedback_gain"] * wb * (kappa - st["actual_curvature"])
        steer = max(-1.0, min(1.0, ang / st["max_steer_angle_radians"]))

        # --- speed ---
        la = int(s + 2.0 + v * 0.10) % n
        vt = self.vprof_at(la, self.shift) if self.mode == "r" else float(self.vprof[la])
        if self.dirty:
            vt *= P["dirty_k"]
        if self.wake > 0.0:
            gA = P["A"]
            gB = P["Blat"] * vt * vt
            vt *= math.sqrt((gA + gB * (1.0 - self.wake)) / (gA + gB))
        if abs(self.shift) > 1.0:
            vt *= P["off_line_k"]
        if vcap is not None:
            vt = min(vt, vcap)
        err = vt - v
        if err >= 0:
            throttle = min(1.0, 0.35 + 0.6 * err)
            brake = 0.0
        elif err > -0.6:
            throttle = max(0.0, 0.35 + 0.5 * err)
            brake = 0.0
        else:
            throttle = 0.0
            i5 = (la + 6) % n
            v0 = float(self.vprof[la]); v1 = float(self.vprof[i5])
            aff = max(0.0, (v0 * v0 - v1 * v1) / 12.0)
            brake = min(1.0, P["bff"] * aff / 57.0 + P["bkp"] * (-err))

        # traction circle: limit drive while cornering hard, cut it on a slide
        fa, ra = st["front_arm_meters"], st["rear_arm_meters"]
        hold = min(st["front_grip_accel"] * wb / max(ra, 1e-3), st["rear_grip_accel"] * wb / max(fa, 1e-3))
        alat = max(abs(st["actual_lateral_accel"]), abs(v * v * kappa))
        lim_a = P["trac"] * hold
        room = math.sqrt(max(lim_a * lim_a - alat * alat, 0.0))
        tcap = max(0.12, min(1.0, room / 12.0 + 0.1))
        slip = abs(me.get("sideslip_angle_radians", 0.0))
        if slip > P["slip_t"] and v > 12:
            tcap = min(tcap, 0.15)
        throttle = min(throttle, tcap)
        if brake > 0.0:
            broom = math.sqrt(max((P["btrac"] * hold) ** 2 - alat * alat, 0.0))
            bcap = max(P["bmin"], broom / 57.0)
            if slip > P["slip_b"] and v > 12:
                bcap = min(bcap, P["bmin"])
            if self.emerg:
                bcap = max(bcap, P["emerg_b"])
            brake = min(brake, bcap)

        ers, harvest = self.energy(obs, me, v, throttle, brake)
        if self.log is not None and obs["tick"] % 6 == 0:
            self.log.write(f"{obs['time_seconds']:.2f},{s:.1f},{me['track_d']:.2f},{v:.2f},{vt:.2f},{st['front_grip_accel']:.3f},{st['rear_grip_accel']:.3f},{st['actual_lateral_accel']:.3f},{me['battery_fraction']:.3f},{throttle:.2f},{brake:.2f},{slip:.3f},{steer:.3f},{sum(t['surface_grip'] for t in me['tires'])/4:.4f}\n")
        return Command(steer, throttle, brake, ers_deploy=ers, ers_harvest=harvest)

    def energy(self, obs, me, v, throttle, brake):
        if brake > 0.0 or P["ers_mode"] == 0:
            return (1.0 if throttle >= 0.99 and brake == 0.0 else 0.0), 0.0
        rm = obs.get("race_modes") or {}
        remaining = rm.get("recharge_remaining_joules", 0.0) or 0.0
        bat = me.get("battery_fraction", 0.0)
        mass = me["capabilities"].get("mass_kg", 768.0)
        if throttle < 0.97:
            if remaining > 2e5 and bat < 0.98 and v > 14:
                need = throttle * 12.0 * mass * max(v, 8.0)
                spare = max(0.0, 400_000.0 - need) * 0.85 * P["h_part"]
                return 0.0, max(0.0, min(1.0, spare / 350_000.0))
            return 0.0, 0.0
        # full throttle
        if v > P["v_harv"] and remaining > 2e5 and bat < 0.98:
            return 0.0, P["h_top"]
        if v < P["v_dep"] and bat > 0.0:
            return 1.0, 0.0
        return 0.0, 0.0

    def traffic(self, obs, me, s, v):
        L = self.L
        n = self.n
        md = me["track_d"]
        if self.start_d is None:
            self.start_d = md
            self.shift = md - self.ld[int(s + P["look_min"]) % n]
        if P["traffic_v2"]:
            return self.traffic2(obs, me, s, v)
        best_shift = None
        vcap = None
        push = 0.0
        wake = 0.0
        self.emerg = False
        for c in obs.get("cars", ()):
            if c["id"] == self.id:
                continue
            # cars in the pit phases still occupy the start/finish straight: keep avoiding them
            ds = (c["track_s"] - s + L / 2.0) % L - L / 2.0
            cd0 = c["track_d"]
            prev = self.prev_d.get(c["id"])
            self.prev_d[c["id"]] = cd0
            latv = 0.0 if prev is None else max(-8.0, min(8.0, (cd0 - prev) * 60.0))
            cd = cd0 + latv * P["lat_pred"] if 0.0 < ds < 25.0 else cd0
            cv = c["speed_mps"]
            closing = v - cv
            if -7.0 < ds < 7.0 or (-11.0 < ds <= -7.0 and cv > v - 1.0):
                # alongside (or about to be): keep lateral clearance
                gap = md - cd0
                if abs(gap) < P["side_gap"]:
                    push += (1.0 if gap >= 0 else -1.0) * (P["side_gap"] - abs(gap))
                continue
            if 0.0 < ds < 45.0 and abs(cd - md) < 3.2:
                g = max(ds - 4.8, 0.0)
                wake = max(wake, P["wake_a"] * math.exp(-(g / P["wake_l"]) ** 2))
            horizon = max(20.0, closing * 3.0 + 18.0)
            if not (0.0 < ds < horizon):
                continue
            j = int(s + ds) % n
            plan = self.ld[j] + self.shift
            if abs(cd - plan) > P["pass_gap"] and closing < 8:
                continue
            lim = self.hw[j] - 1.2
            room_left = (cd - P["pass_gap"]) - (-lim)   # going to smaller d
            room_right = lim - (cd + P["pass_gap"])
            if closing > 0.3 and max(room_left, room_right) > 0:
                if room_left >= room_right:
                    tgt = cd - P["pass_gap"]
                else:
                    tgt = cd + P["pass_gap"]
                sh = tgt - self.ld[j]
                if best_shift is None or ds < best_shift[0]:
                    best_shift = (ds, sh)
            # always protect against running into it
            og = P["overlap"]
            if abs(cd - md) < og or abs(cd - plan) < og + 0.2 or abs(cd0 - md) < og:
                cap = cv + P["follow_k"] * (ds - P["follow_gap"] - P["headway"] * v)
                if ds < 10.0 and (abs(cd - md) < og or abs(cd0 - md) < og):
                    cap = min(cap, cv - 4.0)
                    if ds < P["emerg_ds"] and closing > 0.5:
                        self.emerg = True
                vcap = cap if vcap is None else min(vcap, cap)
        want = 0.0 if best_shift is None else best_shift[1]
        # no passing offsets into a braking zone / corner: rejoin the line
        span = int(max(40.0, v * 2.2))
        i0 = int(s)
        idx = np.arange(i0, i0 + span, 4) % n
        vmin_ahead = float(self.vprof[idx].min())
        corner = vmin_ahead < v - 4.0 or float(np.abs(self.lk[idx[:6]]).max()) > 0.004
        if corner:
            want = 0.0
        if push != 0.0:
            # hold the current lateral position relative to the line, then add clearance
            want = (md - self.ld[int(s) % n]) if abs(push) > 0.3 else want
        want += max(-P["push_max"], min(P["push_max"], push * P["push_k"]))
        # launch: hold the grid lane, then blend onto the line
        rdist = me.get("race_distance_meters", 0.0)
        if self.start_d is not None and rdist < P["launch_m"]:
            jj = int(s + max(P["look_min"], P["look_k"] * v + 4.0)) % n
            hold = self.start_d - self.ld[jj]
            if not corner:
                want = hold + max(-P["push_max"], min(P["push_max"], push * P["push_k"]))
        want = max(-P["max_shift"], min(P["max_shift"], want))
        self.dirty = vcap is not None
        self.wake = wake
        # rate-limit lateral shift (m per tick)
        step = (P["shift_rate"] if push == 0.0 else P["push_rate"]) / 60.0
        self.shift += max(-step, min(step, want - self.shift))
        if vcap is not None:
            vcap = max(vcap, 5.0)
        return self.shift, vcap

    def traffic2(self, obs, me, s, v):
        """Side-committed passing with hard lateral constraints and stopping-distance following."""
        L = self.L
        n = self.n
        md = me["track_d"]
        i0 = int(s) % n
        vcap = None
        push = 0.0
        wake = 0.0
        self.emerg = False
        lo_sh, hi_sh = -P["max_shift"], P["max_shift"]
        # upcoming braking zone / corner
        span = int(max(40.0, v * 2.2))
        idx = np.arange(int(s), int(s) + span, 4) % n
        vmin_ahead = float(self.vprof[idx].min())
        corner = vmin_ahead < v - 4.0 or float(np.abs(self.lk[idx[:6]]).max()) > 0.004
        alongside_any = False
        seen = set()
        for c in obs.get("cars", ()):
            cid = c["id"]
            if cid == self.id:
                continue
            seen.add(cid)
            ds = (c["track_s"] - s + L / 2.0) % L - L / 2.0
            cd0 = c["track_d"]
            prev = self.prev_d.get(cid)
            self.prev_d[cid] = cd0
            latv = 0.0 if prev is None else max(-10.0, min(10.0, (cd0 - prev) * 60.0))
            cv = c["speed_mps"]
            closing = v - cv
            jc = int(c["track_s"]) % n
            # erratic: sideways, off the surface, crawling or moving sideways fast
            hdev = abs(math.atan2(math.sin(c["heading_radians"] - self.th[jc]), math.cos(c["heading_radians"] - self.th[jc])))
            erratic = hdev > 0.35 or abs(cd0) > self.hw[jc] + 0.3 or cv < 10.0 or abs(latv) > 4.0
            og = P["overlap_e"] if erratic else P["overlap"]
            tpred = P["lat_pred_e"] if erratic else P["lat_pred"]
            cd = cd0 + latv * tpred if ds > -2.0 else cd0
            # wake (only straight-behind followers)
            if 0.0 < ds < 45.0 and abs(cd0 - md) < 3.2:
                g = max(ds - 4.8, 0.0)
                wake = max(wake, P["wake_a"] * math.exp(-(g / P["wake_l"]) ** 2))
            # alongside: keep clearance using the predicted position
            if -7.0 < ds < 7.0 or (-12.0 < ds <= -7.0 and cv > v - 1.0):
                alongside_any = alongside_any or abs(ds) < 7.0
                edge_c = self.hw[jc] - 0.9
                cpred = max(-edge_c, min(edge_c, cd0 + latv * 0.4))
                near = cpred if abs(md - cpred) < abs(md - cd0) else cd0
                sg = P["side_gap"] + (0.8 if erratic else 0.0)
                gap = md - near
                if abs(gap) < sg:
                    push += (1.0 if md >= cd0 else -1.0) * (sg - abs(gap))
                if P["side_hard"] and abs(ds) < 7.0:
                    if md >= cd0:
                        lo_sh = max(lo_sh, near + sg - self.ld[i0])
                    else:
                        hi_sh = min(hi_sh, near - sg - self.ld[i0])
                side = self.side.get(cid)
                if side is not None and -7.0 < ds < 7.0:
                    # still passing: keep the committed side
                    j = i0
                    if side > 0:
                        lo_sh = max(lo_sh, cd + P["pass_gap"] - 0.4 - self.ld[j])
                    else:
                        hi_sh = min(hi_sh, cd - P["pass_gap"] + 0.4 - self.ld[j])
                continue
            if ds <= -7.0:
                if ds < -9.0:
                    self.side.pop(cid, None)
                continue
            horizon = max(30.0, closing * 3.5 + 25.0)
            if ds > horizon:
                self.side.pop(cid, None)
                continue
            j = int(s + ds) % n
            lim = self.hw[j] - P["tlim"]
            plan = self.ld[j] + self.shift
            side = self.side.get(cid)
            pg = P["pass_gap"] + (0.8 if erratic else 0.0)
            desire = max(closing, float(self.vprof[j]) - cv)
            # a car near the racing line will follow its drift (track-out) over the next metres
            fut = 0.0
            if abs(cd0 - self.ld[j]) < 3.0:
                fut = float(self.ld[(j + int(P["trackout_m"])) % n] - self.ld[j])
            cd_hi = max(cd, cd + fut)
            cd_lo = min(cd, cd + fut)
            if side is None:
                if abs(plan - cd) >= og + 0.3 and abs(md - cd) >= og and abs(plan - (cd + fut)) >= og:
                    pass  # our path already clears it
                elif desire > P["pass_desire"] and (not corner or (P["corner_pass"] and (ds < 6.0 or abs(md - cd) >= pg - 1.0))):
                    room_l = (cd_lo - pg) - (-lim)
                    room_r = lim - (cd_hi + pg)
                    # prefer the side we are already on
                    pref = 1 if md >= cd else -1
                    if pref > 0 and room_r > 0:
                        side = 1
                    elif pref < 0 and room_l > 0:
                        side = -1
                    elif max(room_l, room_r) > 0.5 and ds > 12.0:
                        side = 1 if room_r > room_l else -1
                    if side is not None:
                        self.side[cid] = side
            if side is not None:
                tgt_lo = cd_hi + pg - self.ld[j] if side > 0 else -1e9
                tgt_hi = cd_lo - pg - self.ld[j] if side < 0 else 1e9
                feasible = (side > 0 and cd_hi + pg <= lim) or (side < 0 and cd_lo - pg >= -lim)
                if not feasible:
                    self.side.pop(cid, None)
                    side = None
                else:
                    lo_sh = max(lo_sh, tgt_lo)
                    hi_sh = min(hi_sh, tgt_hi)
            # speed protection for anything in (or entering) our corridor
            if side is None:
                lo_c = min(md, plan, self.ld[j]) - og
                hi_c = max(md, plan, self.ld[j]) + og
                in_path = lo_c < cd < hi_c or lo_c < cd0 < hi_c
            else:
                in_path = abs(cd - plan) < og or abs(cd0 - md) < og
            if in_path and ds > 0.0:
                gap0 = P["follow_gap"] + P["headway"] * v + (4.0 if erratic else 0.0)
                room = ds - gap0
                ab = P["follow_ab"]
                cap = math.sqrt(max(cv, 0.0) ** 2 + 2.0 * ab * room) if room > 0 else max(0.0, cv - 3.0 + 0.5 * room)
                if ds < P["emerg_ds"] + (3.0 if erratic else 0.0) and closing > 0.5:
                    self.emerg = True
                vcap = cap if vcap is None else min(vcap, cap)
        for k in list(self.side):
            if k not in seen:
                self.side.pop(k, None)
        want = 0.0
        rdist = me.get("race_distance_meters", 0.0)
        if self.start_d is not None and rdist < P["launch_m"] and not corner:
            jj = int(s + max(P["look_min"], P["look_k"] * v + 4.0)) % n
            want = self.start_d - self.ld[jj]
        if lo_sh <= hi_sh:
            want = max(lo_sh, min(hi_sh, want))
        else:
            # conflicting constraints: hold position and brake behind the nearest car
            want = md - self.ld[i0]
        if push != 0.0:
            want = max(want, md - self.ld[i0]) if push > 0 else min(want, md - self.ld[i0])
            want += max(-P["push_max"], min(P["push_max"], push * P["push_k"]))
        want = max(-P["max_shift"], min(P["max_shift"], want))
        self.dirty = vcap is not None
        self.wake = wake
        step = (P["shift_rate"] if push == 0.0 else P["push_rate"]) / 60.0
        self.shift += max(-step, min(step, want - self.shift))
        if vcap is not None:
            vcap = max(vcap, 3.0)
        return self.shift, vcap


def create_driver(car_id: str, track: Track) -> Driver:
    brain = Brain(car_id, track)
    try:
        import gc
        gc.collect()
        gc.freeze()
        gc.set_threshold(50000, 50, 100)
    except Exception:
        pass
    return brain.drive


if __name__ == "__main__":
    serve(create_driver, starting_compound=COMPOUND, brake_balance=tuple([float(P["bb"])] * 18))
