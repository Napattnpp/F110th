#!/usr/bin/env python3

import logging

import numpy as np
from steering_lookup.lookup_steer_angle import LookupSteerAngle


class MAP_Controller:
    """This class implements a MAP controller for autonomous driving.
    Input and output topics are managed by the controller manager
    """

    def __init__(self, 
                t_clip_min,
                t_clip_max,
                m_l1,
                q_l1,
                speed_lookahead,
                lat_err_coeff,
                acc_scaler_for_steer,
                dec_scaler_for_steer,
                start_scale_speed,
                end_scale_speed,
                downscale_factor,
                speed_lookahead_for_steer,

                prioritize_dyn,
                trailing_gap,
                trailing_p_gain,
                trailing_i_gain,
                trailing_d_gain,
                blind_trailing_speed,

                loop_rate,
                LUT_name,
                
                logger_info = logging.info,
                logger_warn = logging.warn
            ):
        # Parameters from manager
        self.t_clip_min = t_clip_min
        self.t_clip_max = t_clip_max
        self.m_l1 = m_l1
        self.q_l1 = q_l1
        self.speed_lookahead = speed_lookahead
        self.lat_err_coeff = lat_err_coeff
        self.acc_scaler_for_steer = acc_scaler_for_steer
        self.dec_scaler_for_steer = dec_scaler_for_steer
        self.start_scale_speed = start_scale_speed
        self.end_scale_speed = end_scale_speed
        self.downscale_factor = downscale_factor
        self.speed_lookahead_for_steer = speed_lookahead_for_steer

        self.prioritize_dyn = prioritize_dyn
        self.trailing_gap = trailing_gap
        self.trailing_p_gain = trailing_p_gain
        self.trailing_i_gain = trailing_i_gain
        self.trailing_d_gain = trailing_d_gain
        self.blind_trailing_speed = blind_trailing_speed

        self.loop_rate = loop_rate
        self.LUT_name = LUT_name

        # Parameters in the controller
        self.lateral_error_list = [] # list of squared lateral error 
        self.curr_steering_angle = 0
        self.idx_nearest_waypoint = None # index of nearest waypoint to car
        self.track_length = None

        self.gap = None
        self.gap_should = None
        self.gap_error = None
        self.gap_actual = None
        self.v_diff = None
        self.i_gap = 0
        self.trailing_command = 2
        self.speed_command = None
        self.curvature_waypoints = 0
        self.d_vs = np.zeros(10)
        self.acceleration_command = 0
                
        self.logger_info = logger_info
        self.logger_warn = logger_warn

        self.steer_lookup = LookupSteerAngle(self.LUT_name, logger_info)
    # main loop    
    def main_loop(self, state, position_in_map, waypoint_array_in_map, speed_now, opponent, position_in_map_frenet, acc_now, track_length):
        # Updating parameters from manager
        self.state = state
        self.position_in_map = position_in_map
        self.waypoint_array_in_map = waypoint_array_in_map
        if self.waypoint_array_in_map is None or len(self.waypoint_array_in_map) == 0:
            self.logger_warn("[MAP Controller] Received empty waypoint array!")
            return 0.0, 0.0, 0.0, 0.0, np.array([0.0, 0.0]), 0.0, 0
        self.speed_now = speed_now
        self.opponent = opponent
        self.position_in_map_frenet = position_in_map_frenet
        self.acc_now = acc_now
        self.track_length = track_length
        ## PREPROCESS ##
        # speed vector
        yaw = self.position_in_map[0, 2]
        v = [np.cos(yaw)*self.speed_now, np.sin(yaw)*self.speed_now] 

        # calculate lateral error and lateral error norm (lateral_error, self.lateral_error_list, self.lat_e_norm)
        lat_e_norm, lateral_error = self.calc_lateral_error_norm()

        ### LONGITUDINAL CONTROL ###
        self.speed_command = self.calc_speed_command(v, lat_e_norm)
        
        # POSTPROCESS for acceleration/speed decision
        if self.speed_command is not None:
            speed = np.max(self.speed_command, 0)
            acceleration = 0
            jerk = 0
        else:
            speed = 0
            jerk = 0
            acceleration = 0                
            self.logger_warn("[Controller] speed was none")

        ### LATERAL CONTROL ###
        steering_angle = None
        L1_point, L1_distance = self.calc_L1_point(lateral_error)
        
        if L1_point.any() is not None: 
            steering_angle = self.calc_steering_angle(L1_point, L1_distance, yaw, lat_e_norm, v)
        else: 
            raise Exception("L1_point is None")
        
        return speed, acceleration, jerk, steering_angle, L1_point, L1_distance, self.idx_nearest_waypoint
    
    def calc_steering_angle(self, L1_point, L1_distance, yaw, lat_e_norm, v):
        """ 
        The purpose of this function is to calculate the steering angle based on the L1 point, desired lateral acceleration and velocity

        Inputs:
            L1_point: point in frenet coordinates at L1 distance in front of the car
            L1_distance: distance of the L1 point to the car
            yaw: yaw angle of the car
            lat_e_norm: normed lateral error
            v : speed vector

        Returns:
            steering_angle: calculated steering angle

        
        """
        # lookahead for steer (steering delay incorporation by propagating position)
        if self.state in ("TRAILING", "StateType.TRAILING") and (self.opponent is not None):
            speed_la_for_lu = self.speed_now
        else:
            adv_ts_st = self.speed_lookahead_for_steer
            la_position_steer = [self.position_in_map[0, 0] + v[0]*adv_ts_st, self.position_in_map[0, 1] + v[1]*adv_ts_st]
            idx_la_steer = self.nearest_waypoint(la_position_steer, self.waypoint_array_in_map[:, :2])
            speed_la_for_lu = self.waypoint_array_in_map[idx_la_steer, 2]
        speed_for_lu = self.speed_adjust_lat_err(speed_la_for_lu, lat_e_norm)

        L1_vector = np.array([L1_point[0] - self.position_in_map[0, 0], L1_point[1] - self.position_in_map[0, 1]])
        L1_norm = np.linalg.norm(L1_vector)
        if L1_norm == 0:
            self.logger_warn("[Controller] norm of L1 vector was 0, eta is set to 0")
            eta = 0
        else:
            val = np.dot([-np.sin(yaw), np.cos(yaw)], L1_vector) / L1_norm
            eta = np.arcsin(np.clip(val, -1.0, 1.0))
        
        if L1_distance == 0 or np.sin(eta) == 0:
            lat_acc = 0
            self.logger_warn("[Controller] L1 * np.sin(eta), lat_acc is set to 0")
        else:
            lat_acc = 2*speed_for_lu**2 / L1_distance * np.sin(eta)

        steering_angle = self.steer_lookup.lookup_steer_angle(lat_acc, speed_for_lu)

        # modifying steer based on acceleration
        steering_angle = self.acc_scaling(steering_angle)
        # modifying steer based on speed
        steering_angle = self.speed_steer_scaling(steering_angle, speed_for_lu)

        # modifying steer based on velocity (disabled to prevent oversteering)
        # steering_angle *= np.clip(1 + (self.speed_now/10), 1, 1.25)
        
        # limit change of steering angle
        threshold = 16.0 / self.loop_rate
        if abs(steering_angle - self.curr_steering_angle) > threshold:
            self.logger_info(f"[MAP Controller] steering angle clipped")
        steering_angle = np.clip(steering_angle, self.curr_steering_angle - threshold, self.curr_steering_angle + threshold) 
        self.curr_steering_angle = steering_angle
        return steering_angle

    def calc_L1_point(self, lateral_error):
        """
        The purpose of this function is to calculate the L1 point and distance
        
        Inputs:
            lateral_error: frenet d distance from car's position to nearest waypoint
        Returns:
            L1_point: point in frenet coordinates at L1 distance in front of the car
            L1_distance: distance of the L1 point to the car
        """
        
        self.idx_nearest_waypoint = self.nearest_waypoint(self.position_in_map[0, :2], self.waypoint_array_in_map[:, :2]) 
        
        # if all waypoints are equal set self.idx_nearest_waypoint to 0
        if np.isnan(self.idx_nearest_waypoint): 
            self.idx_nearest_waypoint = 0
        
        if len(self.waypoint_array_in_map[self.idx_nearest_waypoint:]) > 2:
            # calculate curvature of global optimizer waypoints
            self.curvature_waypoints = np.mean(abs(self.waypoint_array_in_map[self.idx_nearest_waypoint:,5]))

        # calculate L1 guidance
        L1_distance = self.q_l1 + self.speed_now *self.m_l1

        # clip lower bound to avoid ultraswerve when far away from mincurv
        lower_bound = max(self.t_clip_min, np.sqrt(2)*lateral_error)
        L1_distance = np.clip(L1_distance, lower_bound, self.t_clip_max)

        L1_point = self.waypoint_at_distance_before_car(L1_distance, self.waypoint_array_in_map[:,:2], self.idx_nearest_waypoint)
        return L1_point, L1_distance
    
    
    def calc_speed_command(self, v, lat_e_norm):
        """
        The purpose of this function is to isolate the speed calculation from the main control_loop
        
        Inputs:
            v: speed vector
            lat_e_norm: normed lateral error
            curvature_waypoints: -
        Returns:
            speed_command: calculated and adjusted speed, which can be sent to mux
        """
        
        # lookahead for speed (speed delay incorporation by propagating position)
        adv_ts_sp = self.speed_lookahead
        la_position = [self.position_in_map[0, 0] + v[0]*adv_ts_sp, self.position_in_map[0, 1] + v[1]*adv_ts_sp]
        idx_la_position = self.nearest_waypoint(la_position, self.waypoint_array_in_map[:, :2])
        global_speed = self.waypoint_array_in_map[idx_la_position, 2]
        local_curv = abs(self.waypoint_array_in_map[idx_la_position, 5]) if self.waypoint_array_in_map.shape[1] > 5 else 0.0
        if self.state in ("TRAILING", "StateType.TRAILING"):
            if self.opponent is not None:
                speed_command = self.trailing_controller(global_speed, local_curv)
            else:
                blind_speed = getattr(self, 'blind_trailing_speed', 2.0)
                speed_command = min(global_speed, blind_speed)
        else:
            self.trailing_speed = global_speed
            self.i_gap = 0
            speed_command = global_speed

        speed_command = self.speed_adjust_lat_err(speed_command, lat_e_norm)

        return speed_command
    
    def trailing_controller(self, global_speed, local_curv=0.0):
        """
        Adjust the speed of the ego car to trail the opponent at an adaptive distance,
        implementing UNICORN-style slipstream drafting acceleration on straightaways.
        Inputs:
            global_speed: velocity of global raceline
            local_curv: raceline curvature at speed lookahead point
        Returns:
            trailing_command: reference velocity for trailing
        """
        half_track = (self.track_length / 2.0) if self.track_length else 500.0
        self.gap = (self.opponent[0] - self.position_in_map_frenet[0] + half_track) % self.track_length - half_track # gap to opponent
        self.gap_actual = self.gap
        
        # Adaptive slipstream gap and tactical momentum surge (Pillar 3, UNICORN SRC-125):
        # On straightaways (curvature < 0.08 rad/m), close down to 1.50m and surge closing speed
        # to arrive in the passing window with strong forward momentum (Delta v >= +0.8 m/s).
        opp_speed = float(self.opponent[2])
        if opp_speed > 0.5:
            if local_curv < 0.08:
                target_gap = max(1.50, self.trailing_gap - 0.50)
                if self.gap_actual > 2.50:
                    # Tactical Slipstream Surge: allow ego to carry closing delta only when far back
                    surge_speed = min(global_speed, max(opp_speed + 0.80, opp_speed * 1.15))
                else:
                    surge_speed = min(global_speed, opp_speed + 0.20)
            else:
                # In corners and chicanes, maintain conservative 2.0m buffer with zero surge
                target_gap = self.trailing_gap
                surge_speed = min(global_speed, opp_speed)
        else:
            # Stationary obstacle: safe approach crawl speed (never full raceline speed 8.5m/s!)
            target_gap = self.trailing_gap
            surge_speed = min(global_speed, 2.0)

        self.gap_should = target_gap
        self.gap_error = self.gap_should - self.gap_actual
        self.v_diff = self.position_in_map_frenet[2] - opp_speed
        self.i_gap = np.clip(self.i_gap + self.gap_error / self.loop_rate, -10, 10)
    
        p_value = self.gap_error * self.trailing_p_gain
        d_value = self.v_diff * self.trailing_d_gain
        i_value = self.i_gap * self.trailing_i_gain

        raw_cmd = opp_speed - p_value - i_value - d_value

        # Static Obstacle Continuous Momentum & Stand-off Safety:
        # Stationary obstacles require approach momentum to smoothly initiate and execute evasion corridors.
        # However, if ego closes within unsafe standoff buffer (gap <= 1.40m), ego must halt to avoid collision.
        is_opp_static = bool(self.opponent[3]) or (opp_speed < 0.5)
        if is_opp_static:
            if self.gap_actual <= 1.40 or (self.gap_actual - 1.40) < 1e-4:
                # Stand-off emergency halt: Never ram a stationary obstacle
                self.trailing_command = 0.0
            elif self.gap_actual <= 2.20:
                # Controlled taper down to stop buffer (smooth deceleration: 0.0 at 1.40m -> 0.50 m/s at 2.20m)
                taper = (self.gap_actual - 1.40) / (2.20 - 1.40)
                min_crawl = float(0.50 * taper)
                self.trailing_command = float(np.clip(raw_cmd, min_crawl, surge_speed))
            else:
                # Adequate clearance: maintain forward approach momentum (0.60 - 1.40 m/s)
                min_crawl = float(np.clip(0.60 + 0.35 * (self.gap_actual - 2.20), 0.60, 1.40))
                self.trailing_command = float(np.clip(raw_cmd, min_crawl, surge_speed))
        else:
            # Dynamic Opponent Kinematic Braking Envelope:
            # Physical collision occurs at gap ~0.87m (wheelbase 0.33m + front overhang 0.25m + opp rear 0.29m).
            # Enforce 1.20m safe buffer (>= 0.33m physical bumper clearance) so ego never rear-ends opponent.
            # Kinematic braking cap: guarantees vehicle never rear-ends opponent regardless of approach speed:
            # v_safe = sqrt(v_opp^2 + 2 * a_brake * max(0, gap - d_safe))
            if opp_speed > 0.0:
                d_safe = 1.20
                a_brake = 3.5
                if self.gap_actual <= d_safe:
                    speed_cap = 0.0
                else:
                    speed_cap = float(np.sqrt(opp_speed**2 + 2.0 * a_brake * (self.gap_actual - d_safe)))
                raw_cmd = min(raw_cmd, speed_cap)
            self.trailing_command = float(np.clip(raw_cmd, 0.0, surge_speed))

        # If the opponent is lost/not visible and we are beyond target gap, cruise at blind trailing speed
        if (not self.opponent[4] and self.gap_actual > self.gap_should):
            self.trailing_command = max(self.blind_trailing_speed, self.trailing_command)
            
        return self.trailing_command
    

    def distance(self, point1, point2):
        return np.linalg.norm(point2 - point1)

    def acc_scaling(self, steer):
        """
        Steer scaling based on acceleration
        increase steer when accelerating
        decrease steer when decelerating

        Returns:
            steer: scaled steering angle based on acceleration
        """
        if np.mean(self.acc_now) >= 1:
            steer *= self.acc_scaler_for_steer
        elif np.mean(self.acc_now) <= -1:
            steer *= self.dec_scaler_for_steer
        return steer

    def speed_steer_scaling(self, steer, speed):
        """
        Steer scaling based on speed
        decrease steer when driving fast

        Returns:
            steer: scaled steering angle based on speed
        """
        speed_diff = max(0.1,self.end_scale_speed-self.start_scale_speed) # to prevent division by zero
        factor = 1 - np.clip((speed - self.start_scale_speed)/(speed_diff), 0.0, 1.0) * self.downscale_factor
        steer *= factor
        return steer

    def calc_lateral_error_norm(self):
        """
        Calculates lateral error

        Returns:
            lat_e_norm: normalization of the lateral error
            lateral_error: distance from car's position to nearest waypoint
        """
        if self.state in ("OVERTAKE", "StateType.OVERTAKE") and self.waypoint_array_in_map is not None and len(self.waypoint_array_in_map) > 0:
            # Measure tracking error relative to the active avoidance path
            # Recompute this index first: on the first OVERTAKE control tick it
            # is still None, and NumPy treats arr[None, :2] as a new dimension.
            self.idx_nearest_waypoint = self.nearest_waypoint(
                self.position_in_map[0, :2], self.waypoint_array_in_map[:, :2]
            )
            closest_pt = self.waypoint_array_in_map[self.idx_nearest_waypoint, :2]
            lateral_error = float(np.linalg.norm(self.position_in_map[0, :2] - closest_pt))
        else:
            lateral_error = abs(self.position_in_map_frenet[1]) # frenet coordinates d

        max_lat_e = 0.5
        min_lat_e = 0.
        lat_e_clip = np.clip(lateral_error, a_min=min_lat_e, a_max=max_lat_e)
        lat_e_norm = 0.5 * ((lat_e_clip - min_lat_e) / (max_lat_e - min_lat_e))
        return lat_e_norm, lateral_error

    def speed_adjust_lat_err(self, global_speed, lat_e_norm):
        """
        Reduce speed from the global_speed based on the lateral error 
        and curvature of the track. lat_e_coeff scales the speed reduction:
        lat_e_coeff = 0: no account for lateral error
        lat_e_coaff = 1: maximum accounting

        Returns:
            global_speed: the speed we want to follow
        """
        # scaling down global speed with lateral error and curvature
        lat_e_coeff = self.lat_err_coeff # must be in [0, 1]
        lat_e_norm *= 2 
        curv = np.clip(2*(np.mean(self.curvature_waypoints)/0.8) - 2, a_min = 0, a_max = 1) # 0.8 ca. max curvature mean
        
        global_speed *= (1 - lat_e_coeff + lat_e_coeff*np.exp(-lat_e_norm*curv))
        return global_speed
    
    def speed_adjust_heading(self, speed_command):
        """
        Reduce speed from the global_speed based on the heading error.
        If the difference between the map heading and the actual heading
        is larger than 20 degrees, the speed gets scaled down linearly up to 0.5x
        
        Returns:
            global_speed: the speed we want to follow
        """

        heading = self.position_in_map[0,2]
        map_heading = self.waypoint_array_in_map[self.idx_nearest_waypoint, 6]
        if abs(heading - map_heading) > np.pi: # resolves wrapping issues
            heading_error = 2*np.pi - abs(heading- map_heading)
        else:
            heading_error = abs(heading - map_heading)

        if heading_error < np.pi/9: # 20 degrees error is okay
            return speed_command
        elif heading_error < np.pi/2: 
            scaler = 1 - 0.5* heading_error/(np.pi/2) # scale linearly to 0.5x
        else:
            scaler = 0.5
        self.logger_info(f"[MAP Controller] heading error decreasing velocity by {scaler}")
        return speed_command * scaler
        
    def nearest_waypoint(self, position, waypoints):
        """
        Calculates index of nearest waypoint to the car

        Returns:
            index of nearest waypoint to the car
        """        
        position_array = np.array([position]*len(waypoints))
        distances_to_position = np.linalg.norm(abs(position_array - waypoints), axis=1)
        return np.argmin(distances_to_position)

    def waypoint_at_distance_before_car(self, distance, waypoints, idx_waypoint_behind_car):
        """
        Calculates the waypoint at a certain distance in front of the car along the local waypoints path,
        using true cumulative Euclidean distance along the path segments with linear interpolation.
        Operates on open local waypoint paths without circular wrapping to index 0 (which points backwards).
        If the requested distance extends beyond the local window, projects forward along the tangent
        of the final segment.
        """
        if distance is None:
            distance = self.t_clip_min
            
        n_waypoints = len(waypoints)
        if n_waypoints == 0:
            return np.zeros(2)
        if n_waypoints == 1:
            return np.array(waypoints[0])

        accumulated_dist = 0.0
        curr_idx = max(0, min(idx_waypoint_behind_car, n_waypoints - 2))

        # Traverse segments linearly forward along the path WITHOUT circular wrapping
        for i in range(curr_idx, n_waypoints - 1):
            p1 = waypoints[i]
            p2 = waypoints[i + 1]
            segment_dist = np.linalg.norm(p2 - p1)
            
            if accumulated_dist + segment_dist >= distance:
                # Target is on this segment! Interpolate to find the exact point
                rem_dist = distance - accumulated_dist
                t = rem_dist / segment_dist if segment_dist > 1e-6 else 0.0
                return p1 + t * (p2 - p1)

            accumulated_dist += segment_dist

        # If requested distance extends beyond the end of the local window,
        # extrapolate along the tangent of the final segment (p[-1] - p[-2])
        p_last = waypoints[-1]
        p_prev = waypoints[-2]
        final_dir = p_last - p_prev
        final_dist = np.linalg.norm(final_dir)
        if final_dist > 1e-6:
            rem_dist = distance - accumulated_dist
            return p_last + (rem_dist / final_dist) * final_dir
        return np.array(p_last)
