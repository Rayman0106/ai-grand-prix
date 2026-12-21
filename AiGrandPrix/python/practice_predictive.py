"""Rolling-horizon overtaking and racecraft for the Silverstone practice driver."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import TextIO

from ai_grand_prix_sdk import Observation, Track, serve
from practice import (
    Corridor, LapPlan, PassingLines, PracticeDriver, SILVERSTONE_BRAKE_BALANCE,
    Traffic, TrafficCar, available_grip, clamp, drag,
)


_DT = 0.1
_DUEL_STEPS = 30
_QUEUE_STEPS = 46
_DELAY_STEPS = 6
_GRID_SETTLE_SECONDS = 12.0
_CAPACITY_J = 4_000_000.0
_MASS_KG = 768.0


class PredictiveTraffic(Traffic):
    """Compare following, delayed attacks and clear corridors with pace-aware rollouts."""

    def __init__(self, track: Track, passing_lines: PassingLines) -> None:
        super().__init__(track, passing_lines)
        self.log: TextIO | None = None
        self.replan_after = -math.inf
        self.deferred_leader: str | None = None
        self.rival_pace: dict[str, float] = {}
        self._grip = 0.92
        self._time = 0.0
        self._neighbors: list[TrafficCar] = []
        self._car_s = 0.0
        self._car_d = 0.0
        self._pass_start_gap = 0.0
        self._tracked_pass_car: str | None = None

    def update(self, observation: Observation, line: LapPlan, reference: float,
               grip: float) -> tuple[float, float, float]:
        car = observation["self"]
        self._grip = grip
        self._time = observation["time_seconds"]
        self._car_s = car["track_s"]
        self._car_d = car["track_d"]
        return super().update(observation, line, reference, grip)

    def opponents(self, observation: Observation, line: LapPlan) -> list[TrafficCar]:
        neighbors = super().opponents(observation, line)
        self._neighbors = neighbors
        car = observation["self"]
        s, d, speed = car["track_s"], car["track_d"], car["speed_mps"]
        dt = observation["delta_seconds"]
        now = observation["time_seconds"]
        grip = self._grip

        # Estimate each rival's unobstructed pace ratio relative to the racing line.
        for rival in neighbors:
            station = (s + rival.gap) % line.length
            ref_speed = line.speed(station, grip)
            if ref_speed < 15.0:
                continue
            blocked = any(
                other is not rival
                and 0.0 < (other.gap - rival.gap) < 32.0
                and abs(other.offset - rival.offset) < 3.2
                for other in neighbors
            )
            if blocked:
                continue
            prev = self.rival_pace.get(rival.car_id, 0.95)
            obs_ratio = clamp(rival.forward_speed / ref_speed, 0.30, 1.08)
            if rival.acceleration > 2.2:
                # Accelerating out of a corner or traffic: never downgrade pace.
                target_ratio = max(prev, obs_ratio, 0.94 if rival.acceleration > 3.5 else prev)
                rate = min(1.0, 2.0 * dt)
            elif obs_ratio > prev:
                target_ratio = obs_ratio
                rate = min(1.0, 2.5 * dt)
            elif rival.acceleration < 1.5:
                # Cruising or early-braking well below racing speed indicates a slower pace.
                target_ratio = obs_ratio
                rate = min(1.0, 2.2 * dt)
            else:
                continue
            self.rival_pace[rival.car_id] = prev + rate * (target_ratio - prev)

        # Track pass progress for early abort of hopeless attacks and corridor upgrades.
        if self.pass_car != self._tracked_pass_car:
            self._tracked_pass_car = self.pass_car
            if self.pass_car is not None:
                target = next((r for r in neighbors if r.car_id == self.pass_car), None)
                self._pass_start_gap = target.gap if target is not None else 0.0

        if now >= _GRID_SETTLE_SECONDS and self.pass_car is not None and self.corridor is not None:
            passed = next((r for r in neighbors if r.car_id == self.pass_car), None)
            if passed is not None:
                elapsed = now - self.pass_started
                pulling_away = (
                    elapsed > 0.95 and passed.gap > 9.0 and passed.forward_speed > speed + 1.2
                )
                losing_ground = (
                    elapsed > 1.4 and passed.gap > max(16.0, self._pass_start_gap + 4.5)
                    and passed.forward_speed > speed - 0.5
                )
                if pulling_away or losing_ground:
                    self.pass_car = None

        return neighbors

    def next_leader(self, s: float, speed: float, line: LapPlan,
                    neighbors: list[TrafficCar], passed: TrafficCar) -> TrafficCar | None:
        """Continue past a queue even where the racing line temporarily swings away."""
        ahead = []
        max_gap = max(45.0, 1.0 * speed)
        for other in neighbors:
            if other is passed or not (0.0 < other.gap < max_gap):
                continue
            if other.forward_speed >= speed + 2.0:
                continue
            s_now = s + other.gap
            blocks_now = abs(other.offset - line.reference(s_now)[0]) < 4.0
            t_catch = clamp(other.gap / max(speed - other.forward_speed, 5.0), 0.0, 2.0)
            s_catch = s_now + other.forward_speed * t_catch
            d_catch = self.predicted_path(other, line, s_catch, t_catch)
            blocks_at_catch = abs(d_catch - line.reference(s_catch)[0]) < 4.0
            if blocks_now or blocks_at_catch:
                ahead.append(other)
        return min(ahead, key=lambda other: other.gap) if ahead else None

    def _rejoin_clear_of_traffic(self, s: float, d: float, speed: float, line: LapPlan,
                                 neighbors: list[TrafficCar]) -> bool:
        for other in neighbors:
            if not -16.0 < other.gap < max(26.0, 0.75 * speed):
                continue
            for t in (0.0, 0.45, 0.9):
                gap_t = other.gap + (other.forward_speed - speed) * t
                if not -10.5 < gap_t < 15.0:
                    continue
                line_t = line.reference(s + speed * t)[0]
                own_t = d + (line_t - d) * min(1.0, t / 0.9)
                other_t = self.predicted_path(other, line, s + other.gap + other.forward_speed * t, t)
                lo, hi = (d, own_t) if d <= own_t else (own_t, d)
                if abs(own_t - other_t) < 4.0 or (lo - 3.3 < other_t < hi + 3.3):
                    return False
        return True

    def _can_release_open_track(self, s: float, speed: float, line: LapPlan,
                                corridor: Corridor, grip: float, vertical_rate: float) -> bool:
        stations = (s, s + 0.35 * max(speed, 10.0))
        if max(abs(corridor.offset(x) - line.reference(x)[0]) for x in stations) < 1.4:
            return True
        if speed > 55.0:
            stations = (s, s + 0.35 * speed, s + 0.75 * speed)
            limit = 0.32
        elif speed > 38.0:
            limit = 0.50
        else:
            limit = 0.65
        near_curve = max(
            max(abs(line.reference(x)[2]), abs(corridor.plan.reference(x)[2]))
            for x in stations
        )
        avail = available_grip(speed * speed, grip, vertical_rate)
        return speed * speed * near_curve < limit * avail

    def release_ready(self, s: float, speed: float, line: LapPlan, grip: float,
                      vertical_rate: float) -> bool:
        if super().release_ready(s, speed, line, grip, vertical_rate):
            return True
        if self._time < _GRID_SETTLE_SECONDS or self.corridor is None:
            return False
        if not self._rejoin_clear_of_traffic(s, self._car_d, speed, line, self._neighbors):
            return False
        return self._can_release_open_track(s, speed, line, self.corridor, grip, vertical_rate)

    def _best_corridor_in_family(self, s: float, d: float, speed: float, leader: TrafficCar,
                                 line: LapPlan, neighbors: list[TrafficCar],
                                 side: int, family: str | None = None) -> Corridor | None:
        closing = max(speed - leader.forward_speed, 2.5)
        horizon = clamp((leader.gap + 16.0) / closing, 1.2, 4.5)
        end = s + leader.gap + leader.forward_speed * horizon + 25.0
        best, best_cost = None, math.inf
        for corridor in self.passing_lines.corridors:
            if side and corridor.side != side:
                continue
            if family is not None and corridor.family != family:
                continue
            if not self.corridor_clear(corridor, s, d, speed, line, leader, neighbors, horizon):
                continue
            cost = corridor.transit(s, end) + 0.05 * abs(corridor.offset(s + 0.8 * speed) - d)
            if cost < best_cost:
                best, best_cost = corridor, cost
        return best

    def _rival_is_fast(self, rival: TrafficCar, s_rival: float, line: LapPlan, grip: float) -> bool:
        if rival.acceleration > 2.5:
            return True
        ref_v = max(line.speed(s_rival, grip), 10.0)
        now_ratio = rival.forward_speed / ref_v
        if now_ratio < 0.72:
            return False
        pace = self.rival_pace.get(rival.car_id, 0.95)
        return pace >= 0.85 or rival.follows_line

    def forecast(self, s: float, line: LapPlan, grip: float,
                 neighbors: list[TrafficCar], steps: int,
                 earlier_braking: bool,
                 defensive_leader_id: str | None = None) -> list[list[tuple[float, float, float]]]:
        n = len(neighbors)
        frames: list[list[tuple[float, float, float]]] = [[(0.0, 0.0, 0.0)] * n for _ in range(steps)]
        if n == 0:
            return frames
        preview = 0.55 if earlier_braking else 0.16
        # Advance front-to-back so trailing rivals in a queue respect the car ahead.
        order = sorted(range(n), key=lambda idx: neighbors[idx].gap, reverse=True)
        stations = [s + rival.gap for rival in neighbors]
        speeds = [max(0.0, rival.forward_speed) for rival in neighbors]
        fast_flags = [self._rival_is_fast(rival, stations[i], line, grip) for i, rival in enumerate(neighbors)]
        paces = [
            max(self.rival_pace.get(rival.car_id, 0.95), 0.92) if fast_flags[i]
            else min(self.rival_pace.get(rival.car_id, 0.80),
                     max(0.35, speeds[i] / max(line.speed(stations[i], grip), 10.0)))
            for i, rival in enumerate(neighbors)
        ]
        free_speeds = [
            max(0.0, speeds[i] + clamp(1.5 * neighbors[i].acceleration, -14.0, 12.0))
            for i in range(n)
        ]

        for step in range(steps):
            t = (step + 1) * _DT
            frame = frames[step]
            updated: list[tuple[float, float, float]] = []
            for idx in order:
                rival = neighbors[idx]
                station = stations[idx]
                speed = speeds[idx]
                is_fast = fast_flags[idx]
                road_v = line.speed(station + speed * preview, grip)
                if is_fast:
                    pace_scale = (0.94 if earlier_braking else 1.0) * max(paces[idx], 0.92)
                    target = min(road_v, pace_scale * road_v)
                else:
                    target = min(road_v, max(free_speeds[idx], paces[idx] * road_v))

                lat_est = self.predicted_path(rival, line, station, t)
                if defensive_leader_id is not None and rival.car_id == defensive_leader_id:
                    curve_ahead = self.track.curvature_at(station + speed * 1.0)
                    if abs(curve_ahead) > 0.005:
                        road = self.track.samples[int(station % line.length)]
                        margin = road.width_meters / 2 - 1.6
                        inside = -math.copysign(1.0, curve_ahead)
                        lat_est = clamp(lat_est + inside * min(1.4, 1.8 * t), -margin, margin)

                # Respect already-updated rivals directly ahead in the same lane.
                for ahead_s, ahead_d, ahead_v in updated:
                    gap_r = ahead_s - station
                    if 0.0 < gap_r < 32.0 and abs(ahead_d - lat_est) < 3.0:
                        target = min(target, max(0.0, ahead_v + 0.8 * (gap_r - 9.0)))

                inherited = rival.acceleration * max(0.0, 1.0 - t / 0.65)
                if is_fast:
                    road = self.track.samples[int(station % line.length)]
                    grip_accel = available_grip(speed * speed, grip, road.vertical_rate)
                    power_drive = 560_000.0 / (_MASS_KG * max(speed, 15.0)) - drag(speed * speed) - 9.81 * road.grade
                    max_drive = clamp(min(0.65 * grip_accel, power_drive), 1.5, 9.5)
                    desired_accel = 2.8 * (target - speed)
                    accel = desired_accel if desired_accel < 0.0 else max(inherited, desired_accel)
                    accel = clamp(accel, -18.0, max_drive)
                else:
                    accel = min(inherited + 0.8 * (target - speed), 2.8 * (target - speed))
                    accel = clamp(accel, -18.0, 7.0)

                next_speed = max(0.0, speed + _DT * accel)
                next_station = station + 0.5 * _DT * (speed + next_speed)
                stations[idx] = next_station
                speeds[idx] = next_speed

                lat = self.predicted_path(rival, line, next_station, t)
                if defensive_leader_id is not None and rival.car_id == defensive_leader_id:
                    curve_ahead = self.track.curvature_at(next_station + next_speed * 1.0)
                    if abs(curve_ahead) > 0.005:
                        road = self.track.samples[int(next_station % line.length)]
                        margin = road.width_meters / 2 - 1.6
                        inside = -math.copysign(1.0, curve_ahead)
                        lat = clamp(lat + inside * min(1.4, 1.8 * t), -margin, margin)

                entry = (next_station, lat, next_speed)
                frame[idx] = entry
                updated.append(entry)
        return frames

    def rollout(self, car: dict, line: LapPlan, grip: float, corridor: Corridor | None,
                rivals: list[list[tuple[float, float, float]]], recharge_room: float,
                pass_grip_scale: float = 0.88, delay_steps: int = 0,
                leader_idx: int = 0) -> float:
        station, lateral, speed = car["track_s"], car["track_d"], car["speed_mps"]
        energy = car["battery_fraction"] * _CAPACITY_J
        risk = 0.0
        lane_weight = self.lane_weight
        active_corridor: Corridor | None = corridor if (corridor is not None and delay_steps == 0) else None
        returning_corridor: Corridor | None = None

        for step_idx, frame in enumerate(rivals):
            if corridor is not None and delay_steps > 0 and step_idx == delay_steps:
                active_corridor = corridor
                returning_corridor = None

            road = self.track.samples[int(station % line.length)]
            if active_corridor is not None:
                # Check if leader (and any close blocking queue car) is cleared and we can rejoin.
                leader_cleared = (not frame) or (station > frame[leader_idx][0] + 14.0)
                if leader_cleared:
                    blocked_or_near = False
                    for os, od, ov in frame:
                        gap_s = os - station
                        if -11.0 < gap_s < 14.0:
                            blocked_or_near = True
                            break
                        if 0.0 < gap_s < 32.0 and ov < speed + 2.0 and abs(od - line.reference(os)[0]) < 3.5:
                            blocked_or_near = True
                            break
                    if not blocked_or_near and self._can_release_open_track(
                            station, speed, line, active_corridor, grip, road.vertical_rate):
                        returning_corridor = active_corridor
                        active_corridor = None

            dest_weight = 1.0 if active_corridor is not None else 0.0
            lane_weight = clamp(lane_weight + clamp(dest_weight - lane_weight, -1.6 * _DT, 1.6 * _DT), 0.0, 1.0)
            if active_corridor is None and lane_weight < 0.02:
                returning_corridor = None

            lookahead = station + 0.14 * speed
            line_d, _, line_k = line.reference(lookahead)
            path_corridor = active_corridor or returning_corridor
            if path_corridor is not None and lane_weight > 0.01:
                corr_d, _, corr_k = path_corridor.plan.reference(lookahead)
                aim = line_d + lane_weight * (corr_d - line_d)
                curvature = line_k + lane_weight * (corr_k - line_k)
            else:
                aim, curvature = line_d, line_k

            offset = clamp(aim, 1.5 - road.width_meters / 2, road.width_meters / 2 - 1.5)
            lateral += clamp(offset - lateral, -3.4 * _DT, 3.4 * _DT)

            # Match PracticeDriver.corner_speed grip scaling closely.
            planning_grip = grip * (1.0 - 0.17 * lane_weight)
            target = line.speed(lookahead, planning_grip)
            if path_corridor is not None and lane_weight > 0.01:
                alternate = path_corridor.plan.speed(lookahead, planning_grip * pass_grip_scale)
                share = max(0.65, lane_weight) if active_corridor is not None else min(1.0, 3.0 * lane_weight)
                target += share * min(0.0, alternate - target)

            for other_s, other_d, other_v in frame:
                gap = other_s - station
                if 0.0 < gap < 65.0 and abs(lateral - other_d) < 3.25:
                    clearance = max(0.0, gap - 8.5)
                    safe_stop = math.sqrt(other_v * other_v + 2.0 * 9.0 * clearance)
                    follow_v = max(0.0, other_v + (clearance - 0.25 * speed) * 1.5)
                    target = min(target, safe_stop, follow_v)

            grip_accel = available_grip(speed * speed, grip, road.vertical_rate)
            longitudinal = math.sqrt(max(0.0, grip_accel**2 - (curvature * speed * speed)**2))
            deploy = min(energy / _DT, 350_000.0 * clamp((96 - speed) / 16, 0.0, 1.0))
            if active_corridor is None or target < speed + 2.0:
                deploy *= 0.35
            drive = min(0.65 * longitudinal, (400_000.0 + deploy) / (_MASS_KG * max(speed, 15.0)))
            resistance = drag(speed * speed) + 9.81 * road.grade
            effort = clamp(5.5 * (target - speed) + resistance, -0.95 * longitudinal, drive)
            if effort > 0.0:
                power = effort * _MASS_KG * speed
                energy -= min(deploy, max(0.0, power - 400_000.0)) * _DT
            else:
                retained = min(recharge_room, _CAPACITY_J - energy, 350_000 * _DT,
                               -effort * _MASS_KG * speed * 0.35 * _DT)
                energy += retained
                recharge_room -= retained

            next_speed = max(0.0, speed + _DT * (effort - resistance))
            station += 0.5 * _DT * (speed + next_speed)
            speed = next_speed

            for other_s, other_d, other_v in frame:
                gap_signed = other_s - station
                gap, clearance = abs(gap_signed), abs(other_d - lateral)
                if gap < 5.5 and clearance < 2.55:
                    if active_corridor is None and lane_weight < 0.05 and gap_signed > 0.0 and speed <= other_v + 3.0:
                        station = min(station, other_s - 6.0)
                        speed = min(speed, other_v)
                        risk += 1.5
                    else:
                        return -math.inf
                elif gap < 10.0 and clearance < 3.6:
                    risk += _DT * (3.6 - clearance) * (10.0 - gap)

        score = station + 0.45 * speed + 2.5 * (energy / 1_000_000.0) - risk
        if rivals and rivals[-1]:
            final_leader_s = rivals[-1][leader_idx][0]
            if active_corridor is not None and station < final_leader_s + 4.0:
                # Penalize finishing the horizon still off-line and unable to clear the leader.
                line_end_d = line.reference(station)[0]
                score -= 1.8 * abs(lateral - line_end_d)
        return score

    def plan_attack(self, observation: Observation, line: LapPlan, grip: float,
                    leader: TrafficCar, neighbors: list[TrafficCar]) -> Corridor | None:
        now = observation["time_seconds"]
        if now < _GRID_SETTLE_SECONDS:
            return super().plan_attack(observation, line, grip, leader, neighbors)
        if leader.car_id == self.deferred_leader and now < self.replan_after:
            return None
        car = observation["self"]
        s, d, speed = car["track_s"], car["track_d"], car["speed_mps"]

        # Evaluate best clear absolute and relative corridor on each side.
        passes: list[Corridor] = []
        seen_keys: set[tuple[str, int, float]] = set()
        best_per_side: dict[int, Corridor] = {}
        for side in (-1, 1):
            side_best = self.passing_corridor(s, d, speed, leader, line, neighbors, side)
            if side_best is not None:
                best_per_side[side] = side_best
            for family in ("abs", "rel"):
                cand = self._best_corridor_in_family(s, d, speed, leader, line, neighbors, side, family)
                if cand is not None:
                    key = (cand.family, cand.side, cand.bound)
                    if key not in seen_keys:
                        seen_keys.add(key)
                        passes.append(cand)
        if not passes:
            return None

        nearby = [rival for rival in neighbors
                  if abs(rival.gap) < 65.0 + 3.0 * abs(rival.forward_speed - speed)]
        if leader not in nearby:
            nearby.insert(0, leader)
        leader_idx = nearby.index(leader)
        queue = any(rival is not leader and leader.gap < rival.gap < leader.gap + 55.0
                    and rival.forward_speed < speed + 2.0 for rival in nearby)
        steps = _QUEUE_STEPS if queue else _DUEL_STEPS
        futures = [
            self.forecast(s, line, grip, nearby, steps, earlier_braking)
            for earlier_braking in (False, True)
        ]
        if self._rival_is_fast(leader, s + leader.gap, line, grip) and leader.gap < 30.0:
            futures.append(
                self.forecast(s, line, grip, nearby, steps, False, defensive_leader_id=leader.car_id)
            )

        room = (observation.get("race_modes") or {}).get("recharge_remaining_joules", 0.0)
        pass_grip_scale = 0.86 if speed - leader.forward_speed > 4.0 else 0.92

        def score_option(cand: Corridor | None, delay: int = 0) -> float:
            vals = [
                self.rollout(car, line, grip, cand, future, room, pass_grip_scale, delay, leader_idx)
                for future in futures
            ]
            worst = min(vals)
            if not math.isfinite(worst):
                return -math.inf
            mean = sum(vals) / len(vals)
            return 0.65 * worst + 0.35 * mean

        follow_score = score_option(None, 0)
        pass_scores = [score_option(corridor, 0) for corridor in passes]

        # Retain a gentle full-corridor transit prior when comparing opposite sides.
        horizon = clamp((leader.gap + 16.0) / max(speed - leader.forward_speed, 2.5), 1.2, 4.5)
        end = s + leader.gap + leader.forward_speed * horizon + 25.0
        times = [corridor.transit(s, end) + 0.05 * abs(corridor.offset(s + 0.8 * speed) - d)
                 for corridor in passes]
        quickest = min(times)
        for index, transit_time in enumerate(times):
            pass_scores[index] -= 0.5 * max(25.0, speed) * (transit_time - quickest)

        best_idx = max(range(len(passes)), key=pass_scores.__getitem__)
        best_pass_score = pass_scores[best_idx]

        # Only defer for a delayed pass when there is breathing room and waiting
        # meaningfully beats attacking now (avoiding horizon procrastination).
        delayed_best = -math.inf
        can_defer_for_delay = (
            math.isfinite(follow_score)
            and leader.gap > max(22.0, 1.15 * max(0.0, speed - leader.forward_speed))
        )
        if can_defer_for_delay and best_per_side:
            delayed_best = max(score_option(corridor, _DELAY_STEPS) for corridor in best_per_side.values())
        wait_threshold = max(follow_score + 1.5, delayed_best - 5.0 if can_defer_for_delay else -math.inf)

        chosen_corridor = passes[best_idx] if best_pass_score > wait_threshold else None
        if chosen_corridor is None:
            self.deferred_leader, self.replan_after = leader.car_id, now + 0.15

        if self.log is not None:
            all_scores = [follow_score, *pass_scores]
            self.log.write(json.dumps({
                "time_s": now, "track_s": s, "leader": leader.car_id,
                "leader_fast": self._rival_is_fast(leader, s + leader.gap, line, grip),
                "leader_pace": round(self.rival_pace.get(leader.car_id, 0.95), 2),
                "sides": [0, *[c.side for c in passes]],
                "corridors": [(c.family, c.side, c.bound) for c in passes],
                "forecast_steps": steps,
                "scores_m": [round(sc - s, 2) if math.isfinite(sc) else None for sc in all_scores],
                "delayed_m": round(delayed_best - s, 2) if math.isfinite(delayed_best) else None,
                "chosen_side": chosen_corridor.side if chosen_corridor else 0,
                "chosen_corridor": (
                    [chosen_corridor.family, chosen_corridor.side, chosen_corridor.bound]
                    if chosen_corridor else None
                ),
            }) + "\n")
            self.log.flush()
        return chosen_corridor


def create_driver(car_id: str, track: Track) -> PracticeDriver:
    driver = PracticeDriver(track)
    traffic = PredictiveTraffic(track, driver.passing_lines)
    if directory := os.environ.get("AGP_PREDICT_TRACE_DIR"):
        traffic.log = (Path(directory) / f"{car_id}-predict.jsonl").open("w", encoding="utf-8")
    driver.traffic = traffic
    return driver


if __name__ == "__main__":
    serve(create_driver, brake_balance=SILVERSTONE_BRAKE_BALANCE)
