#!/usr/bin/env python3

"""
2D Controller Class to be used for the CARLA waypoint follower demo.
"""

import cutils
import numpy as np

# Speed controller (PID)
KP = 0.40
KI = 0.05
KD = 0.10
INTEGRAL_LIMIT = 20.0      # 1 / KI, so the I term alone can reach full throttle
D_TIME_CONSTANT = 0.13     # s, low-pass filter on the D term

# Steering controller (Stanley)
FRONT_AXLE_OFFSET = 1.5    # m, from the center of the car to the front axle
K_STANLEY = 2.5
K_SOFT = 1.0               # m/s, limits the cross-track term at low speed
MAX_STEER = 1.22           # rad
MAX_STEER_RATE = 3.0       # rad/s

class Controller2D(object):
    def __init__(self, waypoints):
        self.vars                = cutils.CUtils()
        self._current_x          = 0
        self._current_y          = 0
        self._current_yaw        = 0
        self._current_speed      = 0
        self._desired_speed      = 0
        self._current_frame      = 0
        self._current_timestamp  = 0
        self._start_control_loop = False
        self._set_throttle       = 0
        self._set_brake          = 0
        self._set_steer          = 0
        self._waypoints          = np.asarray(waypoints, dtype=float)
        self._conv_rad_to_steer  = 180.0 / 70.0 / np.pi
        self._pi                 = np.pi
        self._2pi                = 2.0 * np.pi

    def update_values(self, x, y, yaw, speed, timestamp, frame):
        # Ignore a measurement that is not a number. One NaN would otherwise
        # stay in the stored integral and steering angle for good.
        if not np.all(np.isfinite([x, y, yaw, speed, timestamp])):
            return
        self._current_x         = x
        self._current_y         = y
        self._current_yaw       = yaw
        self._current_speed     = speed
        self._current_timestamp = timestamp
        self._current_frame     = frame
        if self._current_frame:
            self._start_control_loop = True

    def update_desired_speed(self):
        # Target speed of the waypoint closest to the car
        dx = self._waypoints[:, 0] - self._current_x
        dy = self._waypoints[:, 1] - self._current_y
        self._desired_speed = self._waypoints[np.argmin(dx**2 + dy**2), 2]

    def update_waypoints(self, new_waypoints):
        self._waypoints = np.asarray(new_waypoints, dtype=float)

    def get_commands(self):
        return self._set_throttle, self._set_steer, self._set_brake

    def set_throttle(self, input_throttle):
        # Clamp the throttle command to valid bounds
        throttle           = np.fmax(np.fmin(input_throttle, 1.0), 0.0)
        self._set_throttle = throttle

    def set_steer(self, input_steer_in_rad):
        # Covnert radians to [-1, 1]
        input_steer = self._conv_rad_to_steer * input_steer_in_rad

        # Clamp the steering command to valid bounds
        steer           = np.fmax(np.fmin(input_steer, 1.0), -1.0)
        self._set_steer = steer

    def set_brake(self, input_brake):
        # Clamp the steering command to valid bounds
        brake           = np.fmax(np.fmin(input_brake, 1.0), 0.0)
        self._set_brake = brake

    def update_controls(self):
        ######################################################
        # RETRIEVE SIMULATOR FEEDBACK
        ######################################################
        x               = self._current_x
        y               = self._current_y
        yaw             = self._current_yaw
        v               = self._current_speed
        self.update_desired_speed()
        v_desired       = self._desired_speed
        t               = self._current_timestamp
        waypoints       = self._waypoints
        throttle_output = 0
        steer_output    = 0
        brake_output    = 0

        ######################################################
        ######################################################
        # MODULE 7: DECLARE USAGE VARIABLES HERE
        ######################################################
        ######################################################
        """
            Use 'self.vars.create_var(<variable name>, <default value>)'
            to create a persistent variable (not destroyed at each iteration).
            This means that the value can be stored for use in the next
            iteration of the control loop.

            Example: Creation of 'v_previous', default value to be 0
            self.vars.create_var('v_previous', 0.0)

            Example: Setting 'v_previous' to be 1.0
            self.vars.v_previous = 1.0

            Example: Accessing the value from 'v_previous' to be used
            throttle_output = 0.5 * self.vars.v_previous
        """
        self.vars.create_var('v_previous', 0.0)
        self.vars.create_var('t_previous', 0.0)
        self.vars.create_var('speed_error_previous', v_desired - v)
        self.vars.create_var('speed_error_integral', 0.0)
        self.vars.create_var('speed_error_rate', 0.0)
        self.vars.create_var('steer_previous', 0.0)

        # Skip the first frame to store previous values properly
        if self._start_control_loop:
            """
                Controller iteration code block.

                Controller Feedback Variables:
                    x               : Current X position (meters)
                    y               : Current Y position (meters)
                    yaw             : Current yaw pose (radians)
                    v               : Current forward speed (meters per second)
                    t               : Current time (seconds)
                    v_desired       : Current desired speed (meters per second)
                                      (Computed as the speed to track at the
                                      closest waypoint to the vehicle.)
                    waypoints       : Current waypoints to track
                                      (Includes speed to track at each x,y
                                      location.)
                                      Format: [[x0, y0, v0],
                                               [x1, y1, v1],
                                               ...
                                               [xn, yn, vn]]
                                      Example:
                                          waypoints[2][1]: 
                                          Returns the 3rd waypoint's y position

                                          waypoints[5]:
                                          Returns [x5, y5, v5] (6th waypoint)
                
                Controller Output Variables:
                    throttle_output : Throttle output (0 to 1)
                    steer_output    : Steer output (-1.22 rad to 1.22 rad)
                    brake_output    : Brake output (0 to 1)
            """

            ######################################################
            ######################################################
            # MODULE 7: IMPLEMENTATION OF LONGITUDINAL CONTROLLER HERE
            ######################################################
            ######################################################
            """
                Implement a longitudinal controller here. Remember that you can
                access the persistent variables declared above here. For
                example, can treat self.vars.v_previous like a "global variable".
            """
            dt = t - self.vars.t_previous
            if dt <= 0.0:
                # No new time step: keep the last commands and stored values
                self.vars.t_previous = t
                return

            speed_error = v_desired - v
            self.vars.speed_error_integral += speed_error * dt
            self.vars.speed_error_integral = np.clip(
                self.vars.speed_error_integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT
            )
            raw_rate = (speed_error - self.vars.speed_error_previous) / dt
            self.vars.speed_error_rate += (
                dt / (D_TIME_CONSTANT + dt)
                * (raw_rate - self.vars.speed_error_rate)
            )

            accel_command = (
                KP * speed_error
                + KI * self.vars.speed_error_integral
                + KD * self.vars.speed_error_rate
            )

            if v_desired < 0.1:
                throttle_output = 0.0
                brake_output = 1.0 if v < 0.5 else 0.3
            elif accel_command >= 0.0:
                throttle_output = np.clip(accel_command, 0.0, 1.0)
                brake_output = 0.0
            else:
                throttle_output = 0.0
                brake_output = np.clip(-0.3 * accel_command, 0.0, 1.0)

            ######################################################
            ######################################################
            # MODULE 7: IMPLEMENTATION OF LATERAL CONTROLLER HERE
            ######################################################
            ######################################################
            """
                Implement a lateral controller here. Remember that you can
                access the persistent variables declared above here. For
                example, can treat self.vars.v_previous like a "global variable".
            """
            if len(waypoints) >= 2:
                waypoints_np = np.array(waypoints)

                # Track the path using the front axle to reduce steady-state
                # cross-track error in the steering controller.
                front_x = x + FRONT_AXLE_OFFSET * np.cos(yaw)
                front_y = y + FRONT_AXLE_OFFSET * np.sin(yaw)

                dx = waypoints_np[:, 0] - front_x
                dy = waypoints_np[:, 1] - front_y
                closest_index = int(np.argmin(np.hypot(dx, dy)))

                if closest_index < waypoints_np.shape[0] - 1:
                    path_dx = (
                        waypoints_np[closest_index + 1, 0]
                        - waypoints_np[closest_index, 0]
                    )
                    path_dy = (
                        waypoints_np[closest_index + 1, 1]
                        - waypoints_np[closest_index, 1]
                    )
                else:
                    path_dx = (
                        waypoints_np[closest_index, 0]
                        - waypoints_np[closest_index - 1, 0]
                    )
                    path_dy = (
                        waypoints_np[closest_index, 1]
                        - waypoints_np[closest_index - 1, 1]
                    )

                path_heading = np.arctan2(path_dy, path_dx)
                heading_error = np.arctan2(
                    np.sin(path_heading - yaw), np.cos(path_heading - yaw)
                )

                error_dx = waypoints_np[closest_index, 0] - front_x
                error_dy = waypoints_np[closest_index, 1] - front_y
                segment_norm = np.hypot(path_dx, path_dy)
                if segment_norm < 1e-6:
                    segment_norm = 1e-6
                cross_track_error = (
                    path_dx * error_dy - path_dy * error_dx
                ) / segment_norm

                cross_track_term = np.arctan2(
                    K_STANLEY * cross_track_error, v + K_SOFT
                )

                steer_command = heading_error + cross_track_term
                steer_command = np.clip(steer_command, -MAX_STEER, MAX_STEER)

                max_steer_step = MAX_STEER_RATE * dt
                steer_delta = steer_command - self.vars.steer_previous
                steer_delta = np.clip(steer_delta, -max_steer_step, max_steer_step)
                steer_output = self.vars.steer_previous + steer_delta
            else:
                steer_output = 0.0

            ######################################################
            # SET CONTROLS OUTPUT
            ######################################################
            self.set_throttle(throttle_output)  # in percent (0 to 1)
            self.set_steer(steer_output)        # in rad (-1.22 to 1.22)
            self.set_brake(brake_output)        # in percent (0 to 1)

        ######################################################
        ######################################################
        # MODULE 7: STORE OLD VALUES HERE (ADD MORE IF NECESSARY)
        ######################################################
        ######################################################
        """
            Use this block to store old values (for example, we can store the
            current x, y, and yaw values here using persistent variables for use
            in the next iteration)
        """
        self.vars.v_previous = v  # Store forward speed to be used in next step
        self.vars.t_previous = t
        self.vars.speed_error_previous = self._desired_speed - v
        self.vars.steer_previous = steer_output
