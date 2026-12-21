"""Silverstone driver using a periodic racing line and live tyre and traffic state."""

from math import asin, atan, cos, pi, sin, sqrt, tan
from pathlib import Path

import numpy as np

from ai_grand_prix_sdk import Command, Driver, Observation, Track, serve

COMPOUND = "soft"
PLAN = "silverstone.npz"
BRAKE_BALANCE = (0.57,) * 18
ERS_HIGH_SPEED = 85.0
ERS_HANGAR_RESERVE = .13
ERS_FINISH_RESERVE = .04
ERS_CHARGE_LIMIT = .93
ERS_HARVEST_LIMIT = .92
QUALI_TIMED_SCALE = 1.0
LATERAL_GAIN = 1.85
HEADING_GAIN = 2.50
SHAPE = 2 - 2 / pi * asin(.7)
STIFFNESS = tan(pi / (2 * SHAPE)) / .13962634
TAU = 2 * pi


def clip(value, low, high):
    return min(high, max(low, value))


def angle(value):
    return (value + pi) % TAU - pi


def inverse_slip(force):
    return tan(asin(clip(force, -.94, .94)) / SHAPE) / STIFFNESS


def compound_grip(tires, compound):
    base = {"soft": 2.15, "medium": 2.05, "hard": 1.96}.get(compound, 2.05) / 2.05
    grip = []
    for tire in tires:
        window = tire["window"]
        surface = tire["surface_temp_c"]
        cold = max(0., window["ideal_surface_low_c"] - surface)
        hot = max(0., surface - window["ideal_surface_high_c"])
        core = max(0., tire["core_temp_c"] - window["core_overheat_c"])
        thermal = max(.55, 1. - .00008 * cold**2 - .00010 * hot**2 - .03 * core)
        wear = tire["wear"]
        cliff = clip((wear - .70) / .30, 0., 1.)
        wear_factor = 1. - .04 * wear - .12 * cliff**2 * (3. - 2. * cliff)
        grip.append(thermal * wear_factor)
    return base * .5 * min(grip[0] + grip[1], grip[2] + grip[3])


class Controller:
    def __init__(self, car_id: str, track: Track):
        self.car_id = car_id
        self.length = len(track.samples)
        with np.load(Path(__file__).with_name(PLAN)) as plan:
            race_curve = plan["race_line"]
            qualifying_curve = plan["qualifying_line"]
            # Reduce rear load and preserve stability in the high-load sections.
            station = np.arange(self.length)
            load = np.zeros(self.length)
            for center, plateau in ((2110., 150.), (2690., 205.), (4030., 150.)):
                fade = np.clip((np.abs(station - center) - plateau) / 150., 0., 1.)
                load = np.maximum(load, 1. - fade**2 * (3. - 2. * fade))
            mix = 0.82 - (0.82 - 0.19) * load
            weight = mix[:, None]
            race_line = (race_curve + weight * (qualifying_curve - race_curve)).astype(float).T.tolist()
            race_speed = plan["race_speeds"]
            self.speeds = (race_speed + mix * (plan["qualifying_speeds"] - race_speed)).tolist()
            self.grips = plan["grips"].tolist()
            self.qualifying_line = plan["qualifying_line"].astype(float).T.tolist()
            self.qualifying_speeds = (plan["qualifying_speeds"].astype(float) * 1.086).tolist()
            self.traffic_plans = plan["traffic_speeds"].astype(float).tolist()
        self.heading = [p.heading_radians for p in track.samples]
        self.set_line(race_line)
        self.grip = 1.
        self.pass_id = None
        self.pass_lane = 0.
        self.pass_side = 0
        self.pass_until = 0.
        self.lane_mix = 0.
        self.lane = None
        self.grid_lane = None
        self.overlap = None
        self.recover_until = 0.

    def set_line(self, line):
        self.center_d, self.curvature, self.heading_offset, self.edge, self.center_k, _, _, self.grade = line

    def sample(self, values, s):
        index = int(s)
        return values[index] + (values[(index + 1) % self.length] - values[index]) * (s - index)

    def speed_at(self, s, grip, speeds=None):
        if speeds is None:
            speeds = self.speeds
        step = self.grips[1] - self.grips[0]
        position = clip((grip - self.grips[0]) / step, 0., len(self.grips) - 1.00001)
        i = int(position)
        a = self.sample(speeds[i], s)
        return a + (self.sample(speeds[i + 1], s) - a) * (position - i)

    def traffic_speed_at(self, s, grip, d):
        position = clip(d / 4.8 + 1., 0., 1.99999)
        i = int(position)
        a = self.speed_at(s, grip, self.traffic_plans[i])
        b = self.speed_at(s, grip, self.traffic_plans[i + 1])
        return a + (b - a) * (position - i)

    def nearby(self, obs, s, d):
        others = []
        for car in obs["cars"]:
            # Pit traffic can occupy the racing surface during service or exit.
            if car["id"] == self.car_id:
                continue
            gap = (car["track_s"] - s + self.length * .5) % self.length - self.length * .5
            if not -35. < gap < 165.:
                continue
            head = self.heading[int(car["track_s"]) % self.length]
            vx, vy = car["velocity_x"], car["velocity_y"]
            longitudinal = vx * cos(head) + vy * sin(head)
            lateral = vx * sin(head) - vy * cos(head)
            others.append((gap, car["track_d"], longitudinal, lateral, car["id"]))
        return others

    def traffic(self, obs, s, d, v, target_d, limit, recovering):
        if recovering:
            # Release the old passing commitment after a slide or an excursion.
            self.pass_id = None
            self.overlap = None
        neighbors = self.nearby(obs, s, d)
        time = obs["time_seconds"]
        state = obs["self"]
        axis = self.heading[int(s)]
        velocity_heading = state["heading_radians"] + state["sideslip_angle_radians"]
        own_lateral = v * sin(axis - velocity_heading)
        tight_pack = len(obs["cars"]) >= 6 and time < 38.
        side_clearance = 3.1 if tight_pack else 2.85
        if self.grid_lane is None:
            self.grid_lane = d
        dt = obs["delta_seconds"]
        passing_car = next((car for car in neighbors if car[4] == self.pass_id), None)
        if (passing_car is None or passing_car[0] < -8.5
                or (time > self.pass_until and passing_car[0] > 6.0)):
            self.pass_id = None

        pack_start = len(obs["cars"]) > 1 and time < 5.8 and s < 239.
        lane = d if recovering else self.grid_lane if pack_start else target_d
        use_lane = pack_start or recovering
        attack = False
        current_k = abs(self.sample(self.center_k, s))
        future_k = max(abs(self.sample(self.center_k, (s + distance) % self.length))
                       for distance in (22., 47., 75.))
        passing_zone = current_k < .0048 and future_k < .0060 and time > 4.0
        cornering = max(current_k, future_k) > .0075
        if self.pass_id is not None and not passing_zone and passing_car[0] > 8.5:
            self.pass_id = None
        if not recovering and not pack_start and self.pass_id is None and passing_zone:
            candidates = [other for other in neighbors
                          if 9. < other[0] < max(31., 1.32 * v)
                          and abs(other[1] - d) < 3.0
                          and v - other[2] > 2.0]
            lead = min(candidates, default=None, key=lambda car: car[0])
            if lead:
                edge = min(self.edge[int((s + ahead) % self.length)] for ahead in (0., 24., 56., 85.)) - 1.4
                for side in sorted((-1, 1), key=lambda side: abs(lead[1] + 3.0 * side - d)):
                    pass_lane = lead[1] + 3.0 * side + clip(lead[3] * .22, -.4, .4)
                    free = all(abs(other[1] + other[3] * .35 - pass_lane) > 2.4
                               or (other[0] > lead[0] + 14. and abs(other[2] - v) < 4.0)
                               for other in neighbors if other[4] != lead[4]
                               and -10. < other[0] < lead[0] + 28.)
                    if -edge < pass_lane < edge and free:
                        self.pass_id = lead[4]
                        self.pass_lane = pass_lane
                        self.pass_side = side
                        self.pass_until = time + 4.5
                        passing_car = lead
                        break

        if self.pass_id is not None and passing_car is not None:
            # Maintain a corridor through overlap. Ease back toward the racing
            # line after clearing the other car longitudinally.
            gap, other_d, _, other_lat, _ = passing_car
            if -8.5 < gap < 20.:
                minimum = other_d + self.pass_side * 2.65 + clip(other_lat * .30, -.5, .5)
                if self.pass_side < 0:
                    self.pass_lane = min(self.pass_lane, minimum)
                else:
                    self.pass_lane = max(self.pass_lane, minimum)
            lane = self.pass_lane
            use_lane = True
            attack = True

        # Protect the current side through overlap, with allowance for lateral momentum.
        protect_side = False
        yielding = False
        overlap_horizon = .48
        if not pack_start:
            for gap, other_d, other_v, other_lat, _ in neighbors:
                closing = other_v - v
                predicted_gap = gap + .52 * closing
                if not ((-8.5 < gap < 9.0) or (-7.5 < predicted_gap < 7.5)):
                    continue
                other_future_d = other_d + clip(other_lat * overlap_horizon, -2.4, 2.4)
                separation = d - other_d
                projected_separation = separation + clip((own_lateral - other_lat) * overlap_horizon, -3., 3.)
                if (time < 38. and -2.0 < gap < 8. and v > 25. and other_v > v - 2.
                        and abs(d) > self.edge[int(s)] - 2.8):
                    signed_closing = (other_lat - own_lateral) * (1. if separation > 0. else -1.)
                    if signed_closing > 3.2:
                        side_time = max(0., (abs(separation) - side_clearance) / signed_closing)
                        gain = gap + side_time * (other_v - v)
                        if side_time < .82 and -.5 < gain < 7.0:
                            # The edge leaves no room to evade a faster car converging alongside.
                            cap = max(0., other_v - max(2.8, (6.3 - gap) / max(.55, side_time)))
                            if cap < limit:
                                limit = cap
                                yielding = True
                # Predict relative motion directly when both cars are crossing the track.
                if (cornering and -1.2 < gap < 12. and v > other_v - .3
                        and abs(projected_separation) < side_clearance + .15
                        and abs(separation) < side_clearance + 2.):
                    cap = max(0., other_v + .70 * (gap - 5.0))
                    if cap < limit:
                        limit = cap
                        yielding = True
                if abs(separation) < 1.10 or abs(separation) > 10.4:
                    continue
                close_speed = max(0., (other_lat - own_lateral) * (1. if separation > 0. else -1.))
                buffer = side_clearance + min(.95, close_speed * .23)
                safe_line = other_future_d + (buffer if separation > 0. else -buffer)
                adjusted = max(lane, safe_line) if d > other_d else min(lane, safe_line)
                future_path = self.sample(self.center_d, (s + max(8., .62 * v)) % self.length)
                side = 1. if separation > 0. else -1.
                crossing = (
                    future_k > .0075 and side * (future_path - safe_line) < .45
                    and min(abs(gap), abs(predicted_gap)) < 8.5
                )
                if abs(adjusted - lane) > .05 or crossing:
                    lane = adjusted
                    use_lane = True
                    protect_side = True

        if self.overlap is not None:
            overlap_id, _, _ = self.overlap
            other = next((other for other in neighbors if other[4] == overlap_id), None)
            if other is None or not -10.0 < other[0] < 8.:
                self.overlap = None
        if self.overlap is None and future_k > .009 and not pack_start and not recovering:
            threatened = [other for other in neighbors
                          if -8.8 < other[0] < -.10 and other[2] > v - 3.0
                          and 1.75 < abs(other[1] - d) < 7.8]
            other = max(threatened, key=lambda car: car[0], default=None)
            if other is not None:
                side = 1. if d > other[1] else -1.
                self.overlap = (other[4], side, d)
        if self.overlap is not None:
            overlap_id, side, hold_d = self.overlap
            clear_own_side = all(other[4] == overlap_id or not -6.5 < other[0] < 6.5
                                 or side * (other[1] - d) < .8 or abs(other[1] - d) > 4.2
                                 for other in neighbors)
            if clear_own_side:
                lane = max(lane, hold_d) if side > 0. else min(lane, hold_d)
                protect_side = use_lane = True

        edge = min(self.edge[int(s)], self.edge[int((s + 18.) % self.length)]) - 1.25
        lane = clip(lane, -edge, edge)
        if self.lane is None:
            self.lane = d
        amount = min(1., dt * (5.2 if protect_side else 3.6 if use_lane else 2.25))
        self.lane_mix += (float(use_lane) - self.lane_mix) * amount
        if use_lane:
            rate = 9.5 if protect_side else 3.4
            self.lane += clip(lane - self.lane, -dt * rate, dt * rate)
        elif self.lane_mix < .07:
            self.lane = d
        target_d += self.lane_mix * (self.lane - target_d)

        caution = yielding
        for gap, other_d, other_v, other_lat, _ in neighbors:
            if not 0.7 < gap < 120.:
                continue
            relative = max(0., v - other_v)
            horizon = clip((gap - 4.) / max(relative, 2.), .05, .72)
            projected = other_d + clip(other_lat * horizon, -1.35, 1.35)
            self_projected = d + own_lateral * min(.30, horizon)
            self_projected += clip(target_d - self_projected, -2.7 * horizon, 2.7 * horizon)
            separation = abs(projected - self_projected)
            # Keep braking reserve when a leading car is still moving across a corner entry.
            corner_entry = cornering and gap < 34. and abs(other_d - d) < 3.35 and relative > 4.
            if separation > side_clearance and (gap > 10. or abs(other_d - d) > 2.3) and not corner_entry:
                continue
            headway = 5.6 + clip(.14 * v, 0., 9.) + .34 * relative
            if corner_entry:
                headway += 1.4 + .08 * relative
            if tight_pack:
                headway += .7
            # At launch the same lane is spaced by two grid rows.
            if pack_start:
                headway = 5.5 + .09 * v + .20 * relative
            cap = sqrt(max(0., max(0., other_v)**2 + 2. * 14. * (gap - headway)))
            cap = min(cap, max(0., other_v + (gap - headway) * 1.65))
            if cap < limit:
                limit = cap
                caution = True

        # The projection along the road is imperfect through tight bends.
        # Use short-horizon checks in the car's velocity frame for close traffic.
        c, sn = cos(velocity_heading), sin(velocity_heading)
        for car in obs["cars"]:
            if car["id"] == self.car_id:
                continue
            dx = car["x"] - state["x"]
            dy = car["y"] - state["y"]
            if abs(dx) > 29. or abs(dy) > 29.:
                continue
            forward = dx * c + dy * sn
            if not 1.0 < forward < 26.:
                continue
            lateral = dx * sn - dy * c
            ov = car["velocity_x"] * c + car["velocity_y"] * sn
            closing = v - ov
            if closing < -.5 or abs(lateral) > 7.2:
                continue
            lateral_rate = car["velocity_x"] * sn - car["velocity_y"] * c
            horizon = clip((forward - 5.8) / max(3.0, closing), .0, .65)
            future_lat = lateral + lateral_rate * horizon
            projected_gap = forward - closing * horizon
            if abs(future_lat) < 2.75 and projected_gap < 11.0:
                bound = max(0., ov + (forward - 6.2) * 1.70)
                if bound < limit:
                    limit = bound
                    caution = True
        closing_behind = passing_zone and not caution and not recovering and any(
            -32. < gap < -6. and other_v > v + 1.7 and abs(other_d - d) < 3.2
            for gap, other_d, other_v, _, _ in neighbors
        )
        return target_d, limit, caution, attack or closing_behind

    def drive(self, obs: Observation) -> Command:
        state = obs["self"]
        v = state["speed_mps"]
        qualifying = obs["race_laps"] == 2 and len(obs["cars"]) == 1
        if obs["tick"] == 0 and qualifying:
            self.set_line(self.qualifying_line)
            self.speeds = self.qualifying_speeds
        v2 = v * v
        s = state["track_s"] % self.length
        d = state["track_d"]
        steering = state["steering"]
        race = obs["race_modes"]
        i = int(s)
        j = (i + 1) % self.length
        road_heading = self.heading[i] + (s - i) * angle(self.heading[j] - self.heading[i])
        beta = state["sideslip_angle_radians"]
        velocity_error = angle(road_heading - state["heading_radians"] - beta)
        outside = abs(d) - self.edge[i]
        if outside > .15 or abs(beta) > .20 or (v > 14. and abs(velocity_error) > .44):
            self.recover_until = obs["time_seconds"] + .9
        recovering = obs["time_seconds"] < self.recover_until
        slip_catch = clip((abs(beta) - .11) / .18, 0., 1.)
        bend = self.sample(self.curvature, s)
        upcoming = (s + .145 * v) % self.length
        if obs["tick"] % 8 == 0:
            estimate = compound_grip(state["tires"], state["compound"].split("/")[-1])
            self.grip += .26 * (estimate - self.grip)
        grip = self.grip * (1. - .72 * state["air_velocity_deficit"])

        lookahead = 5.7 + .43 * v
        target_d = self.sample(self.center_d, s)
        speed_s = (s + (.128 if qualifying else .135) * v) % self.length
        normal_plan = v_plan = self.speed_at(speed_s, grip)
        target_d, v_plan, following, attacking = self.traffic(
            obs, s, d, v, target_d, v_plan, recovering)
        if outside > 0.:
            v_plan = min(v_plan, 19.)
        off_line = abs(d - self.sample(self.center_d, s))
        aux_weight = max(self.lane_mix, clip((off_line - 1.15) / 2.4, 0., 1.))
        traffic_plan = normal_plan
        if aux_weight > .055:
            alternate = self.traffic_speed_at(speed_s, grip, d)
            traffic_plan = normal_plan + aux_weight * min(0., alternate - normal_plan)
            v_plan = min(v_plan, traffic_plan)
        if len(obs["cars"]) == 1 and obs["time_seconds"] < 1.45:
            start_weight = (1. - obs["time_seconds"] / 1.45)**2
            target_d += start_weight * (self.grid_lane - target_d)

        path_heading = road_heading + self.sample(self.heading_offset, s) * (1. - self.lane_mix)
        heading_error = angle(path_heading - state["heading_radians"] - beta)
        k_center = self.sample(self.center_k, upcoming)
        k = self.sample(self.curvature, upcoming) * (1. - self.lane_mix)
        k += self.lane_mix * k_center / max(.82, 1. + d * k_center)
        k_asked = (k + HEADING_GAIN * heading_error / lookahead
                   - LATERAL_GAIN * (target_d - d) / lookahead**2)

        front = max(1., steering["front_grip_accel"])
        rear = max(1., steering["rear_grip_accel"])
        lateral_bias = steering["road_lateral_demand"]
        lateral_scale = steering["curvature_demand_scale"]
        axle_limit = min(front / .45, rear / .55)
        local_lat = max(abs(v2 * bend * lateral_scale + lateral_bias),
                        abs(steering["actual_lateral_accel"]) * .98)
        ratio = local_lat / max(1., axle_limit)
        ahead_s = (speed_s + max(3., v * .10)) % self.length
        next_v = self.speed_at(ahead_s, grip)
        if aux_weight > .055:
            alternate = self.traffic_speed_at(ahead_s, grip, d)
            next_v += aux_weight * min(0., alternate - next_v)
        feed = min(0., (next_v**2 - traffic_plan**2) / (2. * max(3., v * .10)))
        if following:
            feed = min(0., (v_plan - v) * .15)
        net = 3.1 * (v_plan - v) + .82 * feed
        loss = v2 * (0.83 * (.65 if race["straight_mode"] else 1.)) / 768
        loss *= (1. - state["air_velocity_deficit"])**2
        loss += .18 + 9.81 * self.sample(self.grade, s)
        pedal = net + loss

        excursion = abs(d - target_d)
        if (ratio > .94 and v > 25.) or (excursion > 2.5 and max(abs(bend), abs(k)) > .006 and v > 24.):
            pedal = min(pedal, max(0., (1.01 - ratio) * 20.) - max(0., excursion - 2.5) * 1.7)
        if abs(heading_error) > .26 and v > 22.:
            pedal = min(pedal, -10. * abs(heading_error))
        if abs(d) > self.edge[i] - .25:
            pedal = min(pedal, 1.0 if v < 30. else -5.)
        if slip_catch > 0.:
            # Remove rear drive load as the body starts rotating out of the velocity vector.
            pedal = min(pedal, 4. - 8. * slip_catch)
            if not following:
                pedal = max(pedal, -7.)
        lat_plan = clip(lateral_scale * v2 * k_asked + lateral_bias,
                        -.94 * axle_limit, .94 * axle_limit)
        requested_yaw = v * k_asked
        if slip_catch > 0.:
            # Bring body yaw back toward the direction of travel before chasing the line.
            catch_yaw = clip(v * k + 2.4 * beta + .45 * heading_error, -1.3, 1.3)
            requested_yaw += slip_catch * (catch_yaw - requested_yaw)
            catch_lat = clip(v * catch_yaw, -.62 * axle_limit, .62 * axle_limit)
            lat_plan += slip_catch * (catch_lat - lat_plan)
        front_target, rear_target = .45 * lat_plan, .55 * lat_plan
        if pedal < -.15:
            # Leave both axles enough lateral capacity to rotate the car while braking.
            brake_cap_f = sqrt(max(.14 * front**2, (.94 * front)**2 - front_target**2)) / .57
            brake_cap_r = sqrt(max(.14 * rear**2, (.94 * rear)**2 - rear_target**2)) / .43
            pedal = -min(-pedal, brake_cap_f, brake_cap_r)
        else:
            drive_cap = sqrt(max(.08 * rear**2, (.94 * rear)**2 - rear_target**2))
            pedal = min(pedal, drive_cap)
        f_long = max(0., -pedal) * .57
        r_long = max(0., -pedal) * .43 + max(0., min(pedal, 650_000. / (768. * max(v, 8.))))
        f_lat = sqrt(max(.07 * front**2, front**2 - f_long**2))
        r_lat = sqrt(max(.07 * rear**2, rear**2 - r_long**2))
        yaw = state["yaw_rate_radians_per_second"]
        rear_slip_now = -beta + 1.395 * yaw / max(v, 3.)
        rear_current = r_lat * sin(SHAPE * atan(STIFFNESS * rear_slip_now))
        front_target += 3.50 * (requested_yaw - yaw) + .16 * (rear_target - rear_current)
        command_slip = steering["front_peak_slip_angle_ratio"] * inverse_slip(front_target / f_lat)
        dynamic_angle = beta + 1.705 * yaw / max(v, 3.) + command_slip
        weight = clip((v - 5.) / 5., 0., 1.)
        steer_angle = weight * dynamic_angle + (1. - weight) * atan(3.1 * k_asked)
        steer = clip(steer_angle / steering["max_steer_angle_radians"], -1., 1.)
        if pedal < -.15:
            return Command(steer, 0., clip(-pedal / 57., 0., 1.))

        throttle = clip(pedal / 12., 0., 1.)
        charge = state["battery_fraction"]
        deploy = 0.
        harvest = 0.
        base_accel = 400_000. / (768. * max(8., v))
        warmup = qualifying and obs["completed_laps"] == 0
        if pedal > base_accel * 1.01 and v > 36. and not recovering:
            high_speed_scale = clip((ERS_HIGH_SPEED + 10. - v) / 10., 0., 1.)
            scale = high_speed_scale
            reserve = .035
            if 2550. < s < 4220.:
                reserve += ERS_HANGAR_RESERVE * clip((s - 2550.) / 280., 0., 1.)
            if 5060. < s < 5390.:
                reserve += ERS_FINISH_RESERVE
            if 0. <= s < 320.:
                reserve += .03
            if charge > .78:
                scale = max(scale, clip((charge - .78) / .19, 0., 1.) * high_speed_scale)
            if warmup:
                run_to_line = (s > 5760. or s < 98.) and state["race_distance_meters"] > 5000.
                scale = min(scale, .94 if run_to_line else 0.)
            if qualifying and not warmup:
                reserve *= .45
                scale = max(scale, QUALI_TIMED_SCALE * high_speed_scale)
            if not qualifying and obs["completed_laps"] >= obs["race_laps"] - 1 and 5440. < s < 5800.:
                reserve = .008
                scale = 1.0
            if attacking or race["overtake"]:
                reserve = min(reserve, .022)
                scale = max(scale, .96) if v < 91. else scale
            lateral_limit = clip((1.00 - ratio) / .21, 0., 1.)
            deploy = min(1., scale) * clip((charge - reserve) / .10, 0., 1.) * lateral_limit
        elif charge < ERS_CHARGE_LIMIT and 15. < v < 90. and race["recharge_remaining_joules"] > 12_000.:
            spare = max(0., 400_000. - max(0., pedal) * 768. * v)
            if spare > 10_000.:
                harvest = min(ERS_HARVEST_LIMIT, spare * .85 / 350_000.)
        return Command(steer, throttle, 0., deploy, None, harvest)


def create_driver(car_id: str, track: Track) -> Driver:
    return Controller(car_id, track).drive


if __name__ == "__main__":
    serve(create_driver, starting_compound=COMPOUND, brake_balance=BRAKE_BALANCE)

