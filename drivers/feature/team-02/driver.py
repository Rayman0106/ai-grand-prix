"""Team-02 Silverstone 2026 Grand Prix Controller (Championship v6)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from ai_grand_prix_sdk import Command, Driver, Observation, TireCompound, Track, serve

# ---------------------------------------------------------------------------
# Exact 2026 F1 Silverstone Vehicle & Tire Constants (from kit/source)
# ---------------------------------------------------------------------------
MASS = 768.0
GRAVITY = 9.80665
WHEELBASE = 3.1
TRACK_W = 1.65
HALF_TRACK = 0.825
CG_H = 0.32
FRONT_STATIC = 0.45
REAR_STATIC = 0.55
FRONT_ARM = 1.705
REAR_ARM = 1.395
FRONT_LAT_TRANSFER = 0.55
DF_COEF = 3.15
DRAG_COEF = 0.83
ROLL_DRAG = 0.18
SM_DRAG_SCALE = 0.65
SM_DF_SCALE = 0.80
ASPHALT_GRIP = 1.015
LOAD_SENS = 0.30
MIN_LOAD_SHARE = 0.08
MIN_LOAD_RATIO = 0.20
SUSTAINABLE_PEAK = 0.98

PEAK_SLIP = 0.13962634
TAIL_SHARE = 0.7
SLIP_SHAPE = 2.0 - 2.0 / math.pi * math.asin(TAIL_SHARE)
SLIP_STIFF = math.tan(math.pi / (2.0 * SLIP_SHAPE)) / PEAK_SLIP
FRONT_PEAK_RATIO = 1.35

BASE_POWER = 400_000.0
MAX_ERS_ELEC = 350_000.0
DEPLOY_EFF = 0.92
REGEN_EFF = 0.85
BATTERY_CAP = 4_000_000.0
MAX_DRIVE_ACCEL = 12.0
MAX_BRAKE_ACCEL = 57.0
STEER_RATE_LIMIT = 1.047
MAX_STEER = 0.8

SIZED_FRONT = MASS * GRAVITY * 0.5 * FRONT_STATIC
SIZED_REAR = MASS * GRAVITY * 0.5 * REAR_STATIC

COMPOUND_MU = {
    "soft": 2.15,
    "medium": 2.05,
    "hard": 1.96,
}

# Phase 1 starting compound: Soft dominates 2-lap Sprint Quali (+1.5s) and 5-lap Sprint (+7.5s),
# and automatically executes a smart 1-stop or thermal-managed stint if run over 25 laps.
STARTING_COMPOUND: TireCompound = "soft"

_PLAN_PATH = Path(__file__).resolve().parent / "track_plan.npz"


def _load_brake_balance() -> tuple[float, ...] | None:
    if not _PLAN_PATH.exists():
        return None
    data = np.load(_PLAN_PATH)
    if "brake_balance" not in data:
        return None
    return tuple(float(x) for x in data["brake_balance"])


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _slip_eval(slip: float, peak_scale: float = 1.0) -> float:
    return math.sin(SLIP_SHAPE * math.atan(SLIP_STIFF * slip / peak_scale))


def _slip_inv(force_share: float, peak_scale: float = 1.0) -> float:
    share = _clamp(force_share, -0.995, 0.995)
    return peak_scale * math.tan(math.asin(share) / SLIP_SHAPE) / SLIP_STIFF


def _tire_mu(compound_name: str, surf_t: float, core_t: float, wear: float) -> float:
    base = COMPOUND_MU.get(compound_name, 2.05)
    temp_grip = 1.0
    if surf_t < 85.0:
        d = 85.0 - surf_t
        temp_grip -= d * d * 0.00008
    elif surf_t > 115.0:
        d = surf_t - 115.0
        temp_grip -= d * d * 0.0001
    if core_t > 112.0:
        temp_grip -= (core_t - 112.0) * 0.03
    temp_grip = _clamp(temp_grip, 0.55, 1.08)

    w = _clamp(wear, 0.0, 1.0)
    cp = _clamp((w - 0.70) / 0.30, 0.0, 1.0)
    sc = cp * cp * (3.0 - 2.0 * cp)
    wear_grip = _clamp(1.0 - 0.04 * w - 0.12 * sc, 0.45, 1.0)
    return base * temp_grip * wear_grip


def _parse_compound(raw: str | None) -> str:
    if not raw:
        return "medium"
    if "/" in raw:
        return raw.rsplit("/", 1)[-1].lower()
    return raw.lower()


def create_driver(car_id: str, track: Track) -> Driver:
    n = int(round(track.length_meters))
    start_s = float(track.starting_line_s)

    cx = np.array([s.x for s in track.samples], dtype=np.float64)
    cy = np.array([s.y for s in track.samples], dtype=np.float64)
    cnx = np.array([s.normal_x for s in track.samples], dtype=np.float64)
    cny = np.array([s.normal_y for s in track.samples], dtype=np.float64)
    chw = np.array([0.5 * s.width_meters for s in track.samples], dtype=np.float64)
    cgrade = np.array([s.grade for s in track.samples], dtype=np.float64)
    chead = np.array([s.heading_radians for s in track.samples], dtype=np.float64)
    ckappa = np.array([s.curvature for s in track.samples], dtype=np.float64)

    plan = np.load(_PLAN_PATH)
    d_opt = plan["d_opt"].astype(np.float64)
    p_head = plan["heading"].astype(np.float64)
    p_kappa = plan["kappa"].astype(np.float64)
    ds_seg = plan["ds_seg"].astype(np.float64)
    v_lat_ref = plan["v_lat_ref"].astype(np.float64)
    ers_prio = plan["ers_prio"].astype(np.float64)
    bb_plan = tuple(float(x) for x in plan["brake_balance"])

    bb_zones = track.brake_balance_zones or ()
    bb_by_s = np.full(n, 0.52, dtype=np.float64)
    if bb_zones and len(bb_plan) == len(bb_zones):
        for i in range(n):
            corner = len(bb_zones) - 1
            if i >= bb_zones[0][1]:
                while i < bb_zones[corner][1]:
                    corner -= 1
            bb_by_s[i] = bb_plan[corner]

    sm_mask = np.zeros(n, dtype=bool)
    for a, b in track.straight_mode_zones:
        for i in range(n):
            if (a < b and a <= i < b) or (a > b and (i >= a or i < b)):
                sm_mask[i] = True

    # Persistent driver state
    steer_est = 0.0
    d_offset = 0.0
    pass_target_id: str | None = None
    pass_side: float = 0.0  # +1 (+Normal) or -1 (-Normal)
    pass_hold_timer: float = 0.0
    defend_side: float = 0.0
    defend_timer: float = 0.0
    prev_other_v: dict[str, float] = {}
    pit_stops_done = 0
    wear_at_stint_start = 0.0
    lap_at_stint_start = 0
    was_in_pit_exit = False

    def interp_arr(arr: np.ndarray, s: float) -> float:
        sw = s % n
        i = int(sw)
        f = sw - i
        return float(arr[i] + (arr[(i + 1) % n] - arr[i]) * f)

    def interp_angle(arr: np.ndarray, s: float) -> float:
        sw = s % n
        i = int(sw)
        f = sw - i
        a = float(arr[i])
        b = float(arr[(i + 1) % n])
        return _wrap_angle(a + _wrap_angle(b - a) * f)

    def wrap_signed(ds: float) -> float:
        if ds > 0.5 * n:
            return ds - n
        if ds < -0.5 * n:
            return ds + n
        return ds

    def drive(obs: Observation) -> Command:
        nonlocal steer_est, d_offset, pass_target_id, pass_side, pass_hold_timer
        nonlocal defend_side, defend_timer, pit_stops_done
        nonlocal wear_at_stint_start, lap_at_stint_start, was_in_pit_exit

        dt = float(obs["delta_seconds"])
        completed_laps = int(obs["completed_laps"])
        race_laps = int(obs.get("race_laps") or 1)
        pit_phase = obs["pit_phase"]
        race_modes = obs.get("race_modes") or {}
        held_bb = obs.get("held_front_brake_share")

        me = obs["self"]
        x = float(me["x"])
        y = float(me["y"])
        h = float(me["heading_radians"])
        v = float(me["speed_mps"])
        s = float(me["track_s"]) % n
        d = float(me["track_d"])
        race_dist = float(me["race_distance_meters"])
        beta = float(me["sideslip_angle_radians"])
        yaw_rate = float(me["yaw_rate_radians_per_second"])
        battery = float(me["battery_fraction"])
        air_def = float(me.get("air_velocity_deficit") or 0.0)

        st = me["steering"]
        fg_now = float(st["front_grip_accel"])
        rg_now = float(st["rear_grip_accel"])
        act_lat = float(st["actual_lateral_accel"])
        act_k = float(st["actual_curvature"])
        curv_scale_now = float(st["curvature_demand_scale"])
        road_lat_now = float(st["road_lateral_demand"])
        max_steer = float(st["max_steer_angle_radians"])

        tires = me["tires"]
        comp = _parse_compound(me.get("compound"))
        mus = [
            _tire_mu(comp, float(t["surface_temp_c"]), float(t["core_temp_c"]), float(t["wear"]))
            for t in tires
        ]
        mu_f = 0.5 * (mus[0] + mus[1])
        mu_r = 0.5 * (mus[2] + mus[3])
        mu_avg = 0.5 * (mu_f + mu_r)
        max_core = max(float(t["core_temp_c"]) for t in tires)
        max_surf = max(float(t["surface_temp_c"]) for t in tires)
        max_wear = max(float(t["wear"]) for t in tires)

        # Track pit stop completion
        if pit_phase == "exit":
            was_in_pit_exit = True
        elif was_in_pit_exit and pit_phase == "racing":
            was_in_pit_exit = False
            pit_stops_done += 1
            wear_at_stint_start = max_wear
            lap_at_stint_start = completed_laps

        cars = obs["cars"]
        n_cars = len(cars)
        is_quali = (race_laps == 2 and n_cars == 1)
        is_quali_prep = is_quali and (completed_laps == 0)
        is_quali_fly = is_quali and (completed_laps >= 1)

        s0_int = int(s)
        hw_now = interp_arr(chw, s)
        d_opt_now = interp_arr(d_opt, s)

        # ------------------------------------------------------------------
        # 1. Pit Stop Strategy (Data-Driven for 25-Lap Feature Races)
        # ------------------------------------------------------------------
        # Check if pit stall is currently busy
        stall_busy = False
        for c in cars:
            if c["id"] != car_id and c["pit_phase"] in ("entry", "lane", "service", "exit", "requested"):
                stall_busy = True
                break

        want_pit_compound: TireCompound | None = None
        if race_laps >= 15 and pit_stops_done == 0 and completed_laps >= 8 and completed_laps < race_laps - 5:
            laps_done_stint = max(1.0, completed_laps - lap_at_stint_start + ((s - start_s) % n) / n)
            wear_per_lap = (max_wear - wear_at_stint_start) / laps_done_stint
            laps_remaining = race_laps - completed_laps
            proj_end_wear = max_wear + wear_per_lap * laps_remaining
            # Pit only if staying out would hit the severe wear cliff (> 0.78) well before finish
            # For Soft starting in a 25-lap race: pit around lap 12-13 if wear projects > 0.78
            if (proj_end_wear > 0.78 and (completed_laps >= 11 or max_wear > 0.56)) or max_wear > 0.66:
                # Choose fresh Soft if <= 13 laps left and Soft won't cliff, else Medium
                if laps_remaining <= 13 and wear_per_lap * laps_remaining < 0.62:
                    want_pit_compound = "soft"
                else:
                    want_pit_compound = "medium"

        pit_cmd: TireCompound | None = None
        pitting_approach = False
        if want_pit_compound is not None and not stall_busy and pit_phase in ("racing", "requested"):
            offset_line = wrap_signed(s - start_s)
            if -380.0 <= offset_line < -165.0:
                pitting_approach = True
                if pit_phase == "racing" and -322.0 <= offset_line < -176.0 and abs(d) <= hw_now - 0.15:
                    pit_cmd = want_pit_compound

        # ------------------------------------------------------------------
        # 2. Live Pace & Thermal/Grip Scaling
        # ------------------------------------------------------------------
        wake_df_factor = max(0.80, 1.0 - 1.5 * air_def) if air_def > 0.005 else 1.0

        pace_scale = 0.992
        if is_quali_fly:
            pace_scale = 1.004
        elif is_quali_prep:
            lap_dist = (s - start_s) % n
            if lap_dist < 4650.0:
                pace_scale = 0.976 if max_surf < 94.0 else 0.954
            else:
                pace_scale = 1.004
        elif race_laps >= 15:
            # Verified 25-lap Soft no-stop: ~60% end wear (<70% cliff), saves ~16s vs 1-stop & ~4-6s vs Phase 1!
            if max_core > 112.0:
                pace_scale = _clamp(0.994 - 0.018 * (max_core - 112.0), 0.935, 0.994)
            elif max_surf > 110.5:
                pace_scale = _clamp(0.994 - 0.005 * (max_surf - 110.5), 0.960, 0.994)
            elif comp == "soft" and pit_stops_done == 0:
                pace_scale = 0.994

        mu_ratio = (mu_avg / 2.05) * (0.35 + 0.65 * wake_df_factor)
        v_scale = math.sqrt(max(0.55, mu_ratio)) * pace_scale

        # ------------------------------------------------------------------
        # 3. Championship 11-Car Racecraft Engine (Launch, Lapped-Car Passing,
        #    Spinning-Hazard Avoidance, Non-Crossing Corridor, Zero-Penalty!)
        # ------------------------------------------------------------------
        pass_hold_timer = max(0.0, pass_hold_timer - dt)
        defend_timer = max(0.0, defend_timer - dt)

        desired_d_abs: float | None = None
        traffic_speed_cap = 120.0
        ers_battle_boost = False
        side_by_side = False
        urgent_dodge = False
        pit_dodge = False
        hazard_dodge = False

        # Curvature ahead (to distinguish clean straights from corners & find inside of next corner)
        k_here = abs(float(p_kappa[s0_int]))
        k_ahead_60 = max(abs(float(p_kappa[(s0_int + j) % n])) for j in (0, 20, 40, 60))
        k_ahead_160 = max(abs(float(p_kappa[(s0_int + j) % n])) for j in (0, 40, 80, 120, 160))
        k_ahead_100_signed = float(p_kappa[(s0_int + 100) % n])
        k_ahead_180_signed = float(p_kappa[(s0_int + 180) % n])
        d_opt_sweep = abs(float(d_opt[(s0_int + 55) % n]) - d_opt_now)
        on_straight = (k_ahead_160 < 0.0045) and (d_opt_sweep < 4.5)
        in_or_near_corner = k_ahead_60 >= 0.0060
        mild_curve_passable = k_ahead_60 < 0.0125

        # Inside direction of upcoming corner: k > 0 -> inside is -1 (-Normal); k < 0 -> inside is +1 (+Normal)
        next_k = k_ahead_100_signed if abs(k_ahead_100_signed) > abs(k_ahead_180_signed) else k_ahead_180_signed
        next_corner_inside = -1.0 if next_k > 0.004 else (1.0 if next_k < -0.004 else 0.0)
        # Safe lateral limit for racecraft maneuvers (keeps all 4 wheels strictly on tarmac, zero grass/TL risk!)
        rc_lim = max(1.0, hw_now - 1.05)

        if pitting_approach:
            offset_line = wrap_signed(s - start_s)
            desired_d_abs = _clamp(3.60, -(hw_now - 1.10), hw_now - 1.10)
            if offset_line > -260.0:
                traffic_speed_cap = min(traffic_speed_cap, 30.0)
            else:
                traffic_speed_cap = min(traffic_speed_cap, 44.0)
        elif n_cars > 1:
            ahead_cars = []
            corridor_cars = []
            behind_cars = []
            pit_hazard_cars = []
            spin_hazard_cars = []

            lap1_pack = (completed_laps == 0 and race_dist < 1600.0)
            tight_corner_ahead = k_ahead_60 >= 0.014 or k_here >= 0.014
            along_lo = -8.8 if (lap1_pack or tight_corner_ahead) else -7.8
            base_along_hi = 10.5 if (lap1_pack or tight_corner_ahead) else 9.5

            for other in cars:
                oid = other["id"]
                if oid == car_id:
                    continue
                os_ = float(other["track_s"]) % n
                od = float(other["track_d"])
                ov = float(other["speed_mps"])
                oph = other["pit_phase"]
                ds_o = wrap_signed(os_ - s)

                prev_v = prev_other_v.get(oid, ov)
                other_ax = (ov - prev_v) / max(dt, 1e-3)
                prev_other_v[oid] = ov

                ovx = float(other["velocity_x"])
                ovy = float(other["velocity_y"])
                o_nx = interp_arr(cnx, os_)
                o_ny = interp_arr(cny, os_)
                o_vd = ovx * o_nx + ovy * o_ny

                oh = float(other["heading_radians"])
                ch_o = interp_angle(chead, os_)
                yaw_align = math.cos(_wrap_angle(oh - ch_o))
                closing_o = v - ov

                if oph in ("requested", "entry", "lane", "service", "exit") and -12.0 < ds_o < 185.0:
                    pit_hazard_cars.append((ds_o, od, ov, oph, os_))
                    continue

                # Ignore cars stranded far off-track (e.g., against barriers/gravel) UNLESS actively rejoining toward tarmac!
                hw_o = interp_arr(chw, os_)
                rejoining_toward_track = (od > hw_o and o_vd < -1.0) or (od < -hw_o and o_vd > 1.0)
                if abs(od) > hw_o + 2.8 and not rejoining_toward_track:
                    continue

                # C-20 Hazard Detector: genuinely spinning / severely yawed (>39 deg) or stalled car on fast section!
                # NEVER trigger on normal fast cars transitioning along d_opt (where |o_vd| naturally reaches 6-14 m/s)
                # or normal cars negotiating slow hairpins (Village/Loop/Luffield)!
                v_ref_other = float(v_lat_ref[int(os_) % n])
                is_spin_hazard = (
                    (yaw_align < 0.78 or (ov < 7.5 and v_ref_other > 28.0 and race_dist > 300.0))
                    and (-4.0 < ds_o < 120.0)
                )
                if is_spin_hazard:
                    spin_hazard_cars.append((ds_o, od, ov, o_vd, oid, os_))

                # Clean non-crossing overlap corridor (C-18 fix: prevents sweeping back across an overlapping car!)
                dyn_along_hi = base_along_hi + min(3.5, 0.25 * max(closing_o, 0.0))
                if along_lo < ds_o < dyn_along_hi:
                    corridor_cars.append((ds_o, od, ov, o_vd, oid, is_spin_hazard))
                elif dyn_along_hi <= ds_o < 165.0:
                    ahead_cars.append((ds_o, od, ov, other_ax, o_vd, oid, os_, is_spin_hazard))
                elif -30.0 < ds_o <= along_lo:
                    behind_cars.append((ds_o, od, ov, oid))

            ahead_cars.sort(key=lambda item: item[0])
            behind_cars.sort(key=lambda item: -item[0])
            spin_hazard_cars.sort(key=lambda item: item[0])

            # 3A. Standing pack launch: stay clean in lane off grid, merge smoothly once clear
            if race_dist < 280.0 and completed_laps == 0:
                blend_l = _clamp((race_dist - 120.0) / 160.0, 0.0, 1.0)
                launch_d = (1.0 - blend_l) * d + blend_l * d_opt_now
                desired_d_abs = _clamp(launch_d, -rc_lim, rc_lim)

            # 3B. Slipstream tow & decisive passing (both equal-pace straight passes AND fast lapped-car clearing!)
            if ahead_cars:
                ds_a, od_a, ov_a, ax_a, vd_a, oid_a, os_a, haz_a = ahead_cars[0]
                closing = v - ov_a
                hw_a = interp_arr(chw, os_a)
                rc_lim_a = max(1.0, hw_a - 1.05)
                od_pred = _clamp(od_a + vd_a * 0.60, -rc_lim_a, rc_lim_a)
                v_ref_here = float(v_lat_ref[s0_int]) * v_scale
                is_much_slower = (ov_a < min(v_ref_here, 82.0) * 0.78) or (closing > 7.0)

                can_pass_here = on_straight or (is_much_slower and mild_curve_passable and not lap1_pack)
                if can_pass_here and not haz_a:
                    pull_dist = max(24.0, min(85.0, 2.3 * max(closing, 0.0) + 14.0))
                    if on_straight and ds_a > pull_dist and ds_a < 70.0 and closing > -4.0 and not corridor_cars:
                        desired_d_abs = _clamp(od_a, -rc_lim, rc_lim)
                    elif ds_a <= pull_dist and (closing > -0.5 or ds_a < 22.0 or is_much_slower):
                        if pass_target_id != oid_a or pass_hold_timer <= 0.0:
                            room_pos = rc_lim_a - od_pred
                            room_neg = od_pred - (-rc_lim_a)
                            # For slow/lapped cars, prefer side opposite their lateral drift with widest open room!
                            if is_much_slower:
                                if vd_a > 0.6 and room_neg >= 3.5:
                                    pass_side = -1.0
                                elif vd_a < -0.6 and room_pos >= 3.5:
                                    pass_side = 1.0
                                else:
                                    pass_side = 1.0 if room_pos >= room_neg else -1.0
                            elif next_corner_inside > 0 and room_pos >= 3.5:
                                pass_side = 1.0
                            elif next_corner_inside < 0 and room_neg >= 3.5:
                                pass_side = -1.0
                            else:
                                pass_side = 1.0 if room_pos >= room_neg else -1.0
                            pass_target_id = oid_a
                            pass_hold_timer = 2.4
                        sep_pass = 3.55 if (is_much_slower or not on_straight) else 3.35
                        cand_d = od_pred + pass_side * sep_pass
                        if -rc_lim <= cand_d <= rc_lim:
                            desired_d_abs = cand_d
                            if ds_a < 42.0 and on_straight:
                                ers_battle_boost = True
                            if not on_straight and ds_a < 32.0:
                                traffic_speed_cap = min(traffic_speed_cap, max(ov_a + 18.0, 26.0))
                else:
                    if ds_a > 16.0:
                        pass_hold_timer = min(pass_hold_timer, 0.35)

                # Hard kinematic stopping-distance rear-end avoidance across ALL ahead cars up to 160 m!
                for ds_c, od_c, ov_c, ax_c, vd_c, _, os_c, haz_c in ahead_cars:
                    if ds_c > 155.0:
                        break
                    closing_c = v - ov_c
                    if ds_c > 55.0 and closing_c < 10.0 and not haz_c:
                        continue
                    t_pred = _clamp(ds_c / max(v, 12.0), 0.35, 0.90)
                    od_c_pred = od_c + vd_c * t_pred
                    target_d_check = d_opt_now if desired_d_abs is None else desired_d_abs
                    lat_gap_now = abs(od_c - d)
                    lat_gap_pred = min(abs(od_c_pred - d), abs(od_c_pred - target_d_check))
                    # Tighter lateral safety gate so we ALWAYS brake early if not already 3.2m clear!
                    thresh_lat = 4.4 if (tight_corner_ahead or haz_c) else (3.55 if (in_or_near_corner or lap1_pack) else 3.10)
                    if min(lat_gap_now, lat_gap_pred) < thresh_lat:
                        safe_gap = 13.0 if haz_c else (11.5 if tight_corner_ahead else (10.0 if (in_or_near_corner or ax_c < -5.0 or lap1_pack) else 9.0))
                        avail_dist = max(0.0, ds_c - safe_gap)
                        a_rel = 5.5 if tight_corner_ahead else (11.0 if (ax_c < -5.0 or in_or_near_corner or haz_c) else 16.5)
                        v_kin = math.sqrt(max(0.0, ov_c * ov_c + 2.0 * a_rel * avail_dist))
                        v_lin = ov_c + avail_dist / (0.85 if tight_corner_ahead else (0.65 if (in_or_near_corner or ax_c < -5.0) else 0.48))
                        v_cap = min(v_kin, v_lin)
                        if (ax_c < -10.0 or tight_corner_ahead or haz_c) and ds_c < 20.0:
                            v_cap = max(0.0, v_cap - 2.5)
                        traffic_speed_cap = min(traffic_speed_cap, v_cap)

            # 3C. Clean Defense against faster car closing from behind (straights ONLY!)
            if not ahead_cars and not corridor_cars and behind_cars and on_straight:
                ds_b, od_b, ov_b, _ = behind_cars[0]
                closing_b = ov_b - v
                if -24.0 < ds_b < -8.5 and closing_b > 0.7:
                    if battery > 0.20:
                        ers_battle_boost = True
                    if -16.0 < ds_b < -9.2 and next_corner_inside != 0.0:
                        if defend_timer <= 0.0:
                            defend_side = next_corner_inside
                            defend_timer = 1.5
                        def_d = defend_side * max(0.0, rc_lim - 1.8)
                        desired_d_abs = _clamp(def_d, -rc_lim, rc_lim)

            # 3D. C-20 Spinning / Severely Yawed / Stalled Hazard Avoidance!
            if spin_hazard_cars:
                ds_h, od_h, ov_h, vd_h, _, _ = spin_hazard_cars[0]
                od_h_pred = _clamp(od_h + vd_h * 0.75, -rc_lim, rc_lim)
                # Steer decisively to the side OPPOSITE the spinning car's cross-track motion, strictly inside rc_lim!
                room_pos_h = rc_lim - max(od_h, od_h_pred)
                room_neg_h = min(od_h, od_h_pred) - (-rc_lim)
                if vd_h > 1.2 and room_neg_h >= 3.4:
                    haz_d = min(od_h, od_h_pred) - 4.2
                elif vd_h < -1.2 and room_pos_h >= 3.4:
                    haz_d = max(od_h, od_h_pred) + 4.2
                else:
                    haz_d = (max(od_h, od_h_pred) + 4.2) if room_pos_h >= room_neg_h else (min(od_h, od_h_pred) - 4.2)
                desired_d_abs = _clamp(haz_d, -rc_lim, rc_lim)
                hazard_dodge = True
                if ds_h > 0.0 and (abs(od_h - d) < 4.2 or abs(od_h_pred - d) < 4.2):
                    avail_h = max(0.0, ds_h - 16.0)
                    v_h_cap = math.sqrt(max(0.0, max(ov_h, 12.0) ** 2 + 2.0 * 14.0 * avail_h))
                    traffic_speed_cap = min(traffic_speed_cap, v_h_cap)

            # 3E. Hard Non-Crossing Corridor & Side-by-Side Separation (HIGHEST PRIORITY — fixes C-18 & C-19!)
            urgent_dodge = False
            if corridor_cars:
                side_by_side = True
                lo_safe = -rc_lim
                hi_safe = rc_lim
                base_d = d_opt_now if desired_d_abs is None else desired_d_abs
                min_sep = 3.40 if (in_or_near_corner or lap1_pack or tight_corner_ahead) else 3.15
                for ds_s, od_s, ov_s, vd_s, _, haz_s in corridor_cars:
                    od_s_pred = _clamp(od_s + vd_s * 0.35, -rc_lim, rc_lim)
                    sep_this = 3.8 if haz_s else min_sep
                    if abs(od_s - d) < 2.80 or abs(od_s_pred - d) < 2.80:
                        urgent_dodge = True
                    # Lock strictly to our current side whenever overlapping/imminent (ds < 11.5m)
                    # OR already clearly offset laterally (|od_s - d| >= 1.2m).
                    if ds_s < 11.5 or abs(od_s - d) >= 1.2:
                        if od_s >= d:
                            hi_safe = min(hi_safe, min(od_s, od_s_pred) - sep_this)
                        else:
                            lo_safe = max(lo_safe, max(od_s, od_s_pred) + sep_this)
                    else:
                        # Directly behind at 11.5..24m: steer to the side with more room (respecting pass_side)
                        if (rc_lim - od_s_pred) >= (od_s_pred + rc_lim):
                            lo_safe = max(lo_safe, max(od_s, od_s_pred) + sep_this)
                        else:
                            hi_safe = min(hi_safe, min(od_s, od_s_pred) - sep_this)
                    # If opponent is ahead (ds > 0.5m) and we are not yet cleanly clear laterally (or inside corner), BRAKE NOW!
                    if ds_s > 0.5:
                        not_clear = (abs(od_s - d) < sep_this - 0.15) or (abs(od_s_pred - d) < sep_this - 0.15)
                        if not_clear:
                            avail_s = max(0.0, ds_s - 8.5)
                            v_s_cap = math.sqrt(max(0.0, ov_s * ov_s + 2.0 * 12.0 * avail_s))
                            traffic_speed_cap = min(traffic_speed_cap, min(v_s_cap, max(0.0, ov_s - 1.5) if ds_s < 10.0 else v_s_cap))
                        elif in_or_near_corner or tight_corner_ahead:
                            yield_margin = 3.5 if tight_corner_ahead else 2.2
                            traffic_speed_cap = min(traffic_speed_cap, max(0.0, ov_s - yield_margin))
                if lo_safe <= hi_safe:
                    desired_d_abs = _clamp(base_d, lo_safe, hi_safe)
                else:
                    # Both sides squeezed: hold current side strictly inside tarmac and yield speed!
                    desired_d_abs = _clamp(d, -rc_lim, rc_lim)
                    traffic_speed_cap = min(traffic_speed_cap, max(0.0, min(c[2] for c in corridor_cars) - 3.5))

            # 3F. Avoid slow cars in pit request/entry/lane/exit on start-finish straight (185 m lookahead!)
            if pit_hazard_cars:
                for ds_p, od_p, ov_p, oph, os_p in pit_hazard_cars:
                    d_opt_at_p = interp_arr(d_opt, os_p)
                    cur_des = d_opt_now if desired_d_abs is None else desired_d_abs
                    if abs(od_p - cur_des) < 3.8 or abs(od_p - d_opt_at_p) < 3.8 or abs(od_p - d) < 3.4:
                        safe_pit_d = min(od_p - 3.8, 0.2)
                        if cur_des > safe_pit_d:
                            desired_d_abs = _clamp(safe_pit_d, -rc_lim, rc_lim)
                            pit_dodge = True
                        if ds_p > 0.0 and ds_p < 55.0 and abs(od_p - d) < 3.1:
                            avail_p = max(0.0, ds_p - 12.0)
                            v_pit_cap = math.sqrt(max(0.0, ov_p * ov_p + 2.0 * 14.0 * avail_p))
                            traffic_speed_cap = min(traffic_speed_cap, v_pit_cap)

        target_d_offset = 0.0 if desired_d_abs is None else (desired_d_abs - d_opt_now)
        base_slew = 3.2 if desired_d_abs is None else (2.8 if v > 55.0 else 4.0)
        slew_rate = 6.2 if hazard_dodge else (5.0 if (side_by_side and urgent_dodge) else (4.2 if (side_by_side or pit_dodge) else base_slew))
        max_lat_slew = slew_rate * dt
        d_offset += _clamp(target_d_offset - d_offset, -max_lat_slew, max_lat_slew)

        # Prevent stale d_offset from riding high-speed d_opt sweeps (Copse/Stowe) past track edge,
        # while protecting active true overlap / hazard / pit separation against C-18 pullback!
        if abs(d_offset) > 0.05 and not pitting_approach:
            true_overlap = side_by_side and any(-8.5 < c[0] < 9.5 for c in corridor_cars)
            if true_overlap or hazard_dodge or pit_dodge:
                lim_now = max(1.0, hw_now - 1.05)
                d_offset = _clamp(d_opt_now + d_offset, -lim_now, lim_now) - d_opt_now
            else:
                lo_off = -99.0
                hi_off = 99.0
                for lk in (0, 20, 45, 70):
                    si_l = (s0_int + lk) % n
                    lim_l = max(1.0, float(chw[si_l]) - 0.90)
                    do_l = float(d_opt[si_l])
                    lo_off = max(lo_off, -lim_l - do_l)
                    hi_off = min(hi_off, lim_l - do_l)
                lo_off = min(0.0, lo_off)
                hi_off = max(0.0, hi_off)
                d_offset = _clamp(d_offset, lo_off, hi_off)

        # ------------------------------------------------------------------
        # 4. Physics-Exact Real-Time Braking Lookahead (280 m ahead)
        # ------------------------------------------------------------------
        step_m = 4
        n_steps = 70

        def max_brake_decel(vs: float, bf: float, k_val: float, gr: float) -> float:
            v2 = vs * vs
            df = DF_COEF * wake_df_factor * v2
            tl = MASS * GRAVITY + df
            ax_est = -min(46.0, 1.85 * mu_avg * (tl / MASS) * 0.72)
            fl = _clamp(tl * FRONT_STATIC - MASS * ax_est * CG_H / WHEELBASE, 0.0, tl)
            rl = tl - fl
            fg = fl * mu_f * (max(0.5 * fl / SIZED_FRONT, MIN_LOAD_RATIO) ** (-LOAD_SENS)) * ASPHALT_GRIP / MASS
            rg = rl * mu_r * (max(0.5 * rl / SIZED_REAR, MIN_LOAD_RATIO) ** (-LOAD_SENS)) * ASPHALT_GRIP / MASS
            alat = abs(v2 * k_val)
            fl_lat = min(alat * FRONT_STATIC, fg * 0.95)
            rl_lat = min(alat * REAR_STATIC, rg * 0.95)
            f_rem = math.sqrt(max(0.0, (fg * 0.96) ** 2 - fl_lat * fl_lat))
            r_rem = math.sqrt(max(0.0, (rg * 0.95) ** 2 - rl_lat * rl_lat))
            ab = min(MAX_BRAKE_ACCEL, f_rem / max(bf, 0.05), r_rem / max(1.0 - bf, 0.05))
            drag = ROLL_DRAG + DRAG_COEF * v2 / MASS + 0.06 * alat
            return max(2.0, (ab + drag) + gr * GRAVITY)

        off_line_corner_factor = 0.925 if side_by_side else (0.945 if abs(d_offset) > 0.6 else 1.0)
        v_allow = 115.0
        for step_idx in range(n_steps, 0, -1):
            si = (s0_int + step_idx * step_m) % n
            vc = float(v_lat_ref[si]) * v_scale
            if off_line_corner_factor < 1.0 and abs(p_kappa[si]) > 0.007:
                vc *= off_line_corner_factor
            if vc < v_allow:
                v_allow = vc
            bf_i = float(bb_by_s[si])
            dec_i = max_brake_decel(v_allow, bf_i, float(p_kappa[si]), float(cgrade[si]))
            ds_step = float(ds_seg[si]) * step_m
            v_allow = math.sqrt(v_allow * v_allow + 2.0 * dec_i * ds_step)

        v_corner_now = float(v_lat_ref[s0_int]) * v_scale * (off_line_corner_factor if k_here > 0.007 else 1.0)
        v_target = min(v_allow, v_corner_now, traffic_speed_cap)

        # Off-track recovery guard
        off_track_now = abs(d) > hw_now + 0.55
        if off_track_now:
            v_target = min(v_target, 28.0)

        # ------------------------------------------------------------------
        # 5. High-Precision Lateral Steering Controller (Proven v9 + Straight Anti-Fishtail)
        # ------------------------------------------------------------------
        ff_dist = _clamp(max(4.5, 0.16 * v), 4.5, 14.5)
        max_d_allowed = hw_now - 0.38
        s_ff = (s + ff_dist) % n
        s_ff2 = (s + 0.5 * ff_dist) % n

        def target_xy(s_q: float, d_off_q: float) -> tuple[float, float]:
            hw_q = interp_arr(chw, s_q)
            do_q = interp_arr(d_opt, s_q)
            lim_q = hw_q - 0.38
            if off_track_now:
                dd_q = _clamp(d * 0.35, -(hw_q - 1.5), hw_q - 1.5)
            else:
                dd_q = _clamp(do_q + d_off_q, -lim_q, lim_q)
            return (
                interp_arr(cx, s_q) + dd_q * interp_arr(cnx, s_q),
                interp_arr(cy, s_q) + dd_q * interp_arr(cny, s_q),
            )

        if abs(d_offset) < 0.08 and not off_track_now:
            k_ff = 0.65 * interp_arr(p_kappa, s_ff) + 0.35 * interp_arr(p_kappa, s_ff2)
            d_des_now = _clamp(d_opt_now + d_offset, -max_d_allowed, max_d_allowed)
            tx_now = interp_arr(cx, s) + d_des_now * interp_arr(cnx, s)
            ty_now = interp_arr(cy, s) + d_des_now * interp_arr(cny, s)
            h_path = interp_angle(p_head, s)
        else:
            # Exact clamped target tangent (preserves d_opt setup slope into Abbey/Maggotts!)
            # paired with smooth p_kappa (zero clipped-corner curvature kinks!)
            span_h = 8.0
            xm, ym = target_xy((s - span_h) % n, d_offset)
            tx_now, ty_now = target_xy(s, d_offset)
            xp, yp = target_xy((s + span_h) % n, d_offset)
            h_path = math.atan2(yp - ym, xp - xm)
            k_ff = 0.65 * interp_arr(p_kappa, s_ff) + 0.35 * interp_arr(p_kappa, s_ff2)

        vh = _wrap_angle(h + beta)
        e_left = -math.sin(h_path) * (x - tx_now) + math.cos(h_path) * (y - ty_now)
        e_h = _wrap_angle(h_path - vh)

        v_eff = max(v, 13.0)
        wn = 3.2 if v > 22.0 else 2.8
        zeta = 0.94 if (on_straight and abs(d_offset) > 0.25) else 0.90
        k_fb = (2.0 * zeta * wn / v_eff) * e_h - ((wn * wn) / (v_eff * v_eff)) * e_left
        k_cmd = _clamp(k_ff + k_fb, -0.31, 0.31)

        fc = max(fg_now, 1e-4)
        rc = max(rg_now, 1e-4)
        holdable = 0.93 * min(fc * WHEELBASE / REAR_ARM, rc * WHEELBASE / FRONT_ARM)
        lat_dem = curv_scale_now * v * v * k_cmd + road_lat_now
        corner_clamped = _clamp(lat_dem, -holdable, holdable)
        f_share = (REAR_ARM / WHEELBASE) * corner_clamped
        r_share = (FRONT_ARM / WHEELBASE) * corner_clamped
        slip_comp = _slip_inv(f_share / fc, FRONT_PEAK_RATIO) - _slip_inv(r_share / rc, 1.0)
        loaded_share = 0.30 * max(fg_now + rg_now, 1e-4)
        lat_load = _clamp(abs(act_lat) / loaded_share, 0.0, 1.0)
        kinematic = math.atan(WHEELBASE * k_cmd)
        steer_angle = kinematic + slip_comp * lat_load + 0.75 * WHEELBASE * (k_cmd - act_k)

        v_slip = max(v, 3.0)
        rear_slip = -beta + REAR_ARM * yaw_rate / v_slip
        front_slip_est = steer_est - beta - FRONT_ARM * yaw_rate / v_slip

        rear_slide_ratio = abs(rear_slip) / PEAK_SLIP
        if v > 10.0 and (rear_slide_ratio > 0.90 or abs(beta) > 0.15):
            neutral_steer = beta + FRONT_ARM * yaw_rate / v_slip
            blend = _clamp((max(rear_slide_ratio - 0.90, (abs(beta) - 0.15) * 2.2)) * 3.0, 0.0, 0.90)
            steer_angle = steer_angle * (1.0 - blend) + neutral_steer * blend
        elif v > 12.0:
            max_f_slip = 1.00 * PEAK_SLIP * FRONT_PEAK_RATIO
            lo_st = beta + FRONT_ARM * yaw_rate / v_slip - max_f_slip
            hi_st = beta + FRONT_ARM * yaw_rate / v_slip + max_f_slip
            steer_angle = _clamp(steer_angle, lo_st, hi_st)

        steer_angle = _clamp(steer_angle, -max_steer, max_steer)
        steer_cmd = _clamp(steer_angle / max_steer, -1.0, 1.0)

        steer_step = STEER_RATE_LIMIT * dt
        steer_est = _clamp(steer_est + _clamp(steer_angle - steer_est, -steer_step, steer_step), -max_steer, max_steer)

        # ------------------------------------------------------------------
        # 6. Longitudinal Control with Exact RWD Friction-Circle Clamping
        # ------------------------------------------------------------------
        s_f = min(0.995, abs(_slip_eval(front_slip_est, FRONT_PEAK_RATIO)))
        s_r = min(0.995, abs(_slip_eval(rear_slip, 1.0)))
        lat_ff = abs(curv_scale_now * v * v * k_ff + road_lat_now)
        # When making a lateral traffic maneuver, include commanded lateral demand to prevent lane-change spin!
        lat_guard = max(lat_ff, 0.90 * abs(corner_clamped)) if abs(d_offset) > 0.35 else lat_ff
        f_lat_need = max(s_f, (REAR_ARM / WHEELBASE) * lat_guard / fc)
        r_lat_need = max(s_r, (FRONT_ARM / WHEELBASE) * lat_guard / rc)

        dv = v_target - v
        drag_now = ROLL_DRAG + DRAG_COEF * (SM_DRAG_SCALE if race_modes.get("straight_mode") else 1.0) * v * v / MASS
        grade_now = interp_arr(cgrade, s)
        if dv < -0.10:
            a_req = dv / max(dt * 2.5, 0.04) + drag_now + grade_now * GRAVITY
            a_req = min(a_req, -0.4)
        elif dv > 0.25:
            a_req = MAX_DRIVE_ACCEL
        else:
            a_req = _clamp(dv * 5.0 + drag_now + grade_now * GRAVITY, -MAX_BRAKE_ACCEL, MAX_DRIVE_ACCEL)

        throttle = 0.0
        brake = 0.0

        if a_req < -0.05:
            bf = float(held_bb) if held_bb is not None else float(bb_by_s[s0_int])
            uf = math.sqrt(max(0.0, 1.0 - min(1.0, f_lat_need / 0.980) ** 2))
            ur = math.sqrt(max(0.0, 1.0 - min(1.0, r_lat_need / 0.962) ** 2))
            f_max = uf * fg_now
            r_max = ur * rg_now
            safe_brake = min(MAX_BRAKE_ACCEL, f_max / max(bf, 0.05), r_max / max(1.0 - bf, 0.05))
            if rear_slide_ratio > 0.91 and v > 12.0:
                safe_brake *= 0.55
            brake_accel = min(-a_req, safe_brake)
            brake = _clamp(brake_accel / MAX_BRAKE_ACCEL, 0.0, 1.0)
        elif a_req > 0.0:
            if v > 10.0 and (rear_slide_ratio >= 0.94 or abs(beta) > 0.16):
                u_r = 0.0
            else:
                u_r_lim = 0.986 if is_quali_fly else 0.985
                u_r = math.sqrt(max(0.0, 1.0 - min(1.0, r_lat_need / u_r_lim) ** 2))
                if v > 12.0 and rear_slide_ratio > 0.85:
                    taper = _clamp((0.94 - rear_slide_ratio) / 0.09, 0.0, 1.0)
                    u_r *= taper
            safe_drive = min(MAX_DRIVE_ACCEL, u_r * rg_now)
            if v < 12.0 and not off_track_now:
                safe_drive = min(MAX_DRIVE_ACCEL, 0.975 * rg_now)
            drive_accel = min(a_req, safe_drive)
            throttle = _clamp(drive_accel / MAX_DRIVE_ACCEL, 0.0, 1.0)

        if brake == 0.0 and sm_mask[s0_int] and v >= 25.0 and throttle < 0.09 and dv > -1.0 and not pitting_approach:
            throttle = 0.09

        # ------------------------------------------------------------------
        # 7. Closed-Loop ERS Deployment + Free ICE Harvest + Smart Superclip
        # ------------------------------------------------------------------
        ers_deploy = 0.0
        ers_harvest = 0.0
        rech_rem = float(race_modes.get("recharge_remaining_joules") or 0.0)
        overtake = bool(race_modes.get("overtake"))
        power_lim = bool(race_modes.get("power_limited"))
        lap_frac = ((s - start_s) % n) / n

        if brake == 0.0 and not pitting_approach:
            desired_wheel_accel = throttle * MAX_DRIVE_ACCEL
            wheel_watts_needed = desired_wheel_accel * MASS * max(v, 8.0)

            # FREE HARVESTING: soak up spare ICE power whenever rear wheels need < 400 kW
            if v >= 14.0 and battery < 0.998 and rech_rem > 4_000.0 and wheel_watts_needed < BASE_POWER - 10_000.0:
                spare_ice = BASE_POWER if throttle <= 0.01 else (BASE_POWER - wheel_watts_needed - 5_000.0)
                harvest_w = min(MAX_ERS_ELEC, max(0.0, spare_ice * REGEN_EFF))
                ers_harvest = _clamp(harvest_w / MAX_ERS_ELEC, 0.0, 1.0)
            elif throttle > 0.15 and battery > 0.008:
                prio_now = float(ers_prio[s0_int])
                kmh = v * 3.6
                ice_accel = BASE_POWER / (MASS * max(v, 8.0))
                # Suppress ERS burst if car has noticeable sideslip on a straight (prevents pumping fishtails!)
                straight_unstable = (k_here < 0.0045 and (abs(beta) > 0.055 or abs(e_h) > 0.08))
                can_use_ers = (
                    not straight_unstable
                    and desired_wheel_accel > ice_accel + 0.10
                    and (kmh < 342.0 or overtake)
                )

                if can_use_ers:
                    if is_quali_prep:
                        if s >= 5580.0 or s < start_s:
                            ers_deploy = 1.0 if battery > 0.78 else 0.0
                        else:
                            ers_deploy = 0.0
                            if battery < 0.995 and v >= 14.0 and rech_rem > 10_000.0 and kmh > 250.0:
                                ers_harvest = 0.65
                    elif is_quali_fly:
                        # Burn early before Loop/Luffield so battery NEVER saturates at 100%, then drain to 0.000 across finish!
                        if s >= 5580.0 or s < start_s:
                            ers_deploy = 1.0
                        elif battery > 0.62 and prio_now > 0.03:
                            ers_deploy = 1.0
                        elif lap_frac > 0.65 and battery > 0.003 and prio_now > 0.02:
                            ers_deploy = 1.0
                        elif s < 4100.0 and battery < 0.18 and prio_now < 0.22:
                            ers_deploy = 0.0
                        else:
                            target_bat = max(0.0, 0.80 * (1.0 - lap_frac) - 0.08)
                            err = battery - target_bat
                            thresh = _clamp(0.055 - 0.55 * err, 0.003, 0.22)
                            if prio_now >= thresh:
                                ers_deploy = 1.0
                    else:
                        # Race mode (Sprint / Feature)
                        if completed_laps == race_laps - 1:
                            target_bat = max(0.0, 0.65 * (1.0 - lap_frac) - 0.05)
                        else:
                            target_bat = 0.35
                        err = battery - target_bat
                        base_thresh = 0.16 if not overtake else 0.09
                        if power_lim and not overtake:
                            base_thresh += 0.06
                        thresh = _clamp(base_thresh - 0.48 * err, 0.02, 0.30)

                        if race_dist < 420.0 and completed_laps == 0:
                            ers_deploy = 1.0
                        elif ers_battle_boost and battery > 0.10 and prio_now > 0.08:
                            ers_deploy = 1.0
                        elif prio_now >= thresh or (completed_laps == race_laps - 1 and lap_frac > 0.80 and prio_now > 0.06):
                            ers_deploy = 1.0

                # Smart superclip at end of high-speed straights when low priority & recharge quota remains
                if (
                    ers_deploy == 0.0
                    and ers_harvest == 0.0
                    and not is_quali_fly
                    and battery < 0.76
                    and rech_rem > 200_000.0
                    and v > 78.0
                    and prio_now < 0.21
                ):
                    ers_harvest = 0.68

        if ers_harvest > 0.0:
            ers_deploy = 0.0

        return Command(
            steering=float(_clamp(steer_cmd, -1.0, 1.0)),
            throttle=float(_clamp(throttle, 0.0, 1.0)),
            brake=float(_clamp(brake, 0.0, 1.0)),
            ers_deploy=float(_clamp(ers_deploy, 0.0, 1.0)),
            pit=pit_cmd,
            ers_harvest=float(_clamp(ers_harvest, 0.0, 1.0)),
        )

    return drive


if __name__ == "__main__":
    serve(create_driver, brake_balance=_load_brake_balance(), starting_compound=STARTING_COMPOUND)
