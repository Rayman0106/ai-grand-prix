"""Team-04 driver v3: racing line (full-width) + curvature-based speed profile + feedforward steering."""

from __future__ import annotations

import math
from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

# ---- Speed profile tunables ------------------------------------------------
LAT_ACCEL = 14.5        # cornering lateral accel target (m/s^2)
BRAKE_PROFILE = 34.0    # decel assumed in backward pass (m/s^2)
ACCEL_PROFILE = 11.0    # accel assumed in forward pass (m/s^2)
V_MAX = 92.0            # straight-line cap (m/s)
SPEED_MARGIN = 0.935    # multiply corner target speeds by this

# ---- Racing line tunables --------------------------------------------------
LINE_GAIN = 70.0        # raw apex bias = -curvature * LINE_GAIN (m)
LINE_SMOOTH = 45        # moving-average half-window (m) for the line
LINE_MARGIN = 1.3       # keep this far from the track edge (m)
FF_GAIN = 0.55          # curvature feedforward weight on steering

# ---- Controller tunables --------------------------------------------------
KP_SPEED = 1.2          # speed error -> desired accel
BRAKE_CMD_SCALE = 30.0  # m/s^2 per unit brake command
LOOKAHEAD_MIN = 6.0
LOOKAHEAD_SPEED = 0.60
STEER_FILTER = 0.78     # raw steering weight in low-pass (1=none)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def _build_line_and_profile(track: Track):
    n = int(track.length_meters)
    k = [track.curvature_at(float(s)) for s in range(n)]
    width = [track.sample(float(s)).width_meters for s in range(n)]

    # --- racing line: apex bias (toward inside), smoothed, clamped to width ---
    raw = [-k[s] * LINE_GAIN for s in range(n)]
    w = LINE_SMOOTH
    line = [0.0] * n
    for s in range(n):
        acc = 0.0
        for j in range(-w, w + 1):
            acc += raw[(s + j) % n]
        line[s] = acc / (2 * w + 1)
    for s in range(n):
        half = max(width[s] * 0.5 - LINE_MARGIN, 1.5)
        line[s] = _clamp(line[s], -half, half)

    # effective curvature of the offset (parallel) curve
    k_eff = [k[s] / max(1.0 - line[s] * k[s], 0.25) for s in range(n)]

    # --- speed profile on the effective curvature ---
    k_floor = LAT_ACCEL / (V_MAX * V_MAX)
    v = [min(V_MAX, math.sqrt(LAT_ACCEL / max(abs(k_eff[s]), k_floor))) for s in range(n)]
    v = [x * SPEED_MARGIN for x in v]
    for i in range(n - 1, -1, -1):
        j = 0 if i == n - 1 else i + 1
        v[i] = min(v[i], math.sqrt(v[j] * v[j] + 2.0 * BRAKE_PROFILE))
    for i in range(n):
        j = n - 1 if i == 0 else i - 1
        v[i] = min(v[i], math.sqrt(v[j] * v[j] + 2.0 * ACCEL_PROFILE))
    halfw = [max(width[s] * 0.5, 1.0) for s in range(n)]
    return line, k_eff, v, halfw


def _forward_min(v: list[float], s: float, window: int) -> float:
    n = len(v)
    lo = int(s) % n
    best = v[lo]
    for kk in range(1, window + 1):
        val = v[(lo + kk) % n]
        if val < best:
            best = val
    return best


def create_driver(car_id: str, track: Track) -> Driver:
    n = int(track.length_meters)
    line, k_eff, v_profile, halfw = _build_line_and_profile(track)
    steer_state = [0.0]
    stuck_ticks = [0]

    def drive(obs: Observation) -> Command:
        me = obs["self"]
        speed = float(me["speed_mps"])
        s = float(me["track_s"]) % n
        hd = float(me["heading_radians"])
        my_x, my_y = float(me["x"]), float(me["y"])

        # ---- target speed --------------------------------------------------
        v_target = _forward_min(v_profile, s, 55)
        tyres = me.get("tires") or []
        if tyres:
            grip_f = sum(float(t.get("surface_grip", 1.0)) for t in tyres) / len(tyres)
            if grip_f < 1.0:
                v_target *= math.sqrt(max(grip_f, 0.5))
        # dirty air: lose downforce -> carry less speed
        wake = float(me.get("wake_downforce_loss", 0.0))
        if wake > 0.0:
            v_target *= max(0.55, 1.0 - 0.7 * wake)
        a_des = (v_target - speed) * KP_SPEED
        throttle = 0.0
        brake = 0.0
        if a_des >= 0.0:
            throttle = _clamp(a_des / max(ACCEL_PROFILE, 1.0), 0.0, 1.0)
        else:
            brake = _clamp(-a_des / BRAKE_CMD_SCALE, 0.0, 1.0)

        # ---- steering: pure pursuit to racing line + curvature feedforward --
        steer_info = me["steering"]
        wheel_base = float(steer_info["wheel_base_meters"])
        max_steer = float(me["capabilities"]["max_steer_angle_radians"])
        lookahead = max(LOOKAHEAD_MIN, speed * LOOKAHEAD_SPEED)
        la_s = s + lookahead
        samp = track.sample(la_s)
        d_target = line[int(la_s) % n]
        tx = samp.x + d_target * samp.normal_x
        ty = samp.y + d_target * samp.normal_y
        alpha = _wrap(math.atan2(ty - float(me["y"]), tx - float(me["x"]))
                      - float(me["heading_radians"]))
        k_pp = 2.0 * math.sin(alpha) / lookahead
        k_ff = FF_GAIN * k_eff[int(s) % n]
        k_cmd = _clamp(k_pp + k_ff, -0.32, 0.32)
        steering = _clamp(k_cmd * wheel_base / max_steer, -1.0, 1.0)
        steering = STEER_FILTER * steering + (1.0 - STEER_FILTER) * steer_state[0]
        steer_state[0] = steering
        ss = float(me.get("sideslip_angle_radians", 0.0))
        if abs(ss) > 0.10:
            throttle *= 0.25

        # ---- track-edge guard + off-track/stuck recovery (avoid DNF) --------
        d_now = float(me["track_d"])
        half_now = halfw[int(s) % n]
        edge_margin = half_now - abs(d_now)
        if speed < 2.0:
            stuck_ticks[0] += 1
        else:
            stuck_ticks[0] = 0
        if edge_margin < 0.7:
            back = -1.0 if d_now > 0 else 1.0
            if edge_margin <= 0.0:
                # fully off-track: aim at centreline ahead and drive back on
                rs = track.sample(s + 6.0)
                ralpha = _wrap(math.atan2(rs.y - float(me["y"]), rs.x - float(me["x"]))
                               - float(me["heading_radians"]))
                steering = _clamp(2.0 * math.sin(ralpha) / 6.0, -1.0, 1.0)
                throttle = max(throttle, 0.85)
                brake = 0.0
            else:
                # near the edge: nudge back to centre and lift
                steering = 0.75 * back + 0.25 * steering
                throttle = min(throttle, 0.45)
                brake = max(brake, 0.15)
        elif stuck_ticks[0] > 12:
            steering = 1.0 if d_now < 0 else -1.0
            throttle = 1.0
            brake = 0.0

        # ---- ERS ------------------------------------------------------------
        modes = obs.get("race_modes", {})
        battery = float(me.get("battery_fraction", 1.0))
        straight = bool(modes.get("straight_mode"))
        overtake = bool(modes.get("overtake"))
        recharge = float(modes.get("recharge_remaining_joules", 0.0))
        deploy = 0.0
        harvest = 0.0
        if (straight or overtake) and battery > 0.15 and throttle > 0.5 and abs(ss) < 0.09:
            deploy = 1.0
        if brake < 0.05 and throttle < 0.15 and recharge > 0 and speed > 16:
            harvest = 0.9

        return Command(
            steering=steering,
            throttle=throttle,
            brake=brake,
            ers_deploy=deploy,
            ers_harvest=harvest,
        )

    return drive


if __name__ == "__main__":
    serve(create_driver, starting_compound="medium")
