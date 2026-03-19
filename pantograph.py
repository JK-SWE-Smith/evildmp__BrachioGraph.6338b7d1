# coding=utf-8

from time import sleep
from collections import namedtuple
import readchar
from math import *
import numpy
import json
import pigpio
from plotter import Plotter, Pen


def hypotenuse(side1, side2):
    return sqrt(side1**2 + side2**2)


class PantoGraph(Plotter):
    """A drawing robot with a pantograph design."""

    def __init__(
        self,
        #  ----------------- geometry of the plotter -----------------
        driver=8,  # the lengths of the arms
        follower=8,  # the lengths of the arms
        # The angles are relative to each motor, so we need to know where each motor actually is.
        motor_1_pos=-1.5,  # position of motor 1 on the x axis
        motor_2_pos=1.5,  # position of motor 2 on the x axis
        bounds=(-3, 3, 3, 6),  # the maximum rectangular drawing area
        angle_multiplier=1,  # set to -1 if necessary to reverse directions
        correction_1=0,
        correction_2=0,
        centre_1=1500,
        multiplier_1=425 / 45,
        centre_2=1500,
        multiplier_2=415 / 45,
        #  ----------------- naive calculation values -----------------
        servo_1_parked_pw=1500,  # pulse-widths when parked
        servo_2_parked_pw=1500,
        servo_1_degree_ms=-10,  # milliseconds pulse-width per degree
        servo_2_degree_ms=10,  # reversed for the mounting of the shoulder servo
        servo_1_parked_angle=-45,  # the arm angle in the parked position
        servo_2_parked_angle=45,
        #  ----------------- hysteresis -----------------
        hysteresis_correction_1=0,  # hardware error compensation
        hysteresis_correction_2=0,
        #  ----------------- servo angles and pulse-widths in lists -----------------
        servo_1_angle_pws=[],  # pulse-widths for various angles
        servo_2_angle_pws=[],
        #  ----------------- servo angles and pulse-widths in lists (bi-directional) ------
        servo_1_angle_pws_bidi=[],  # bi-directional pulse-widths for various angles
        servo_2_angle_pws_bidi=[],
        #  ----------------- the pen -----------------
        pw_up=1500,  # pulse-widths for pen up/down
        pw_down=1100,
        #  ----------------- misc -----------------
        wait: float = None,  # default wait time between operations
        resolution: float = None,  # default resolution of the plotter in cm
        virtual=False,  # run in virtual mode
        turtle=False,
    ):

        # set the pantograph geometry
        self.driver = driver
        self.follower = follower
        self.motor_1_pos, self.motor_2_pos = motor_1_pos, motor_2_pos

        self.angle_multiplier = angle_multiplier

        self.correction_1 = correction_1
        self.correction_2 = correction_2

        self.centre_1, self.centre_2 = centre_1, centre_2
        self.multiplier_1, self.multiplier_2 = multiplier_1, multiplier_2

        super().__init__(
            bounds=bounds,
            servo_1_parked_pw=servo_1_parked_pw,
            servo_2_parked_pw=servo_1_parked_pw,
            servo_1_degree_ms=servo_1_degree_ms,
            servo_2_degree_ms=servo_2_degree_ms,
            servo_1_parked_angle=servo_1_parked_angle,
            servo_2_parked_angle=servo_2_parked_angle,
            hysteresis_correction_1=hysteresis_correction_1,
            hysteresis_correction_2=hysteresis_correction_2,
            servo_1_angle_pws=servo_1_angle_pws,
            servo_2_angle_pws=servo_2_angle_pws,
            servo_1_angle_pws_bidi=servo_1_angle_pws_bidi,
            servo_2_angle_pws_bidi=servo_2_angle_pws_bidi,
            pw_up=pw_up,
            pw_down=pw_down,
            wait=wait,
            resolution=resolution,
            virtual=virtual,
            turtle=turtle,
        )

        self.set_angles(0, 0)
        self.x, self.y = self.angles_to_xy(0, 0)
        self.quiet()

    # ----------------- trigonometric methods -----------------

    @property
    def furthest_reach(self):
        return self.driver + sqrt(
            self.follower**2 - (self.motor_2_pos - self.motor_1_pos) / 2
        )

    def xy_to_angles(self, x=0, y=None):
        """Takes a pair of x/y co-ordinates, and returns the angle required of each arm."""

        if y is None:
            y = self.furthest_reach

        # calculate the x value relative to each motor
        x_relative_to_motor_1 = self.motor_1_pos - x
        x_relative_to_motor_2 = self.motor_2_pos - x

        # calculate the distance from each motor to the x/y point
        d1 = hypotenuse(x_relative_to_motor_1, y)
        d2 = hypotenuse(x_relative_to_motor_2, y)

        # calculate the angle between the d line and driver arm
        inner_angle_1 = acos(
            (self.driver**2 + d1**2 - self.follower**2) / (2 * self.driver * d1)
        )
        inner_angle_2 = acos(
            (self.driver**2 + d2**2 - self.follower**2) / (2 * self.driver * d2)
        )

        # calculate the angle between the d line and the vertical
        outer_angle_1 = -asin(x_relative_to_motor_1 / d1)
        outer_angle_2 = -asin(x_relative_to_motor_2 / d1)

        # calculate the sum of the angles in degrees
        angle1 = degrees(outer_angle_1 - inner_angle_1)
        angle2 = degrees(inner_angle_2 + outer_angle_2)

        return (angle1 * self.angle_multiplier, angle2 * self.angle_multiplier)

    def angles_to_xy(self, angle1, angle2):
        """Given the angle of each arm, return the x/y co-ordinates."""
        # Initial guess: midpoint between motors at a reasonable height
        x = (self.motor_1_pos + self.motor_2_pos) / 2
        y = self.driver
    
        for _ in range(100):
            computed_angle1, computed_angle2 = self.xy_to_angles(x, y)
            error1 = computed_angle1 - angle1
            error2 = computed_angle2 - angle2
        
            if abs(error1) < 0.001 and abs(error2) < 0.001:
                break
        
            # Compute partial derivatives numerically
            h = 0.01
        
            # Partial derivatives of angle1 with respect to x and y
            angle1_at_x_plus_h, _ = self.xy_to_angles(x + h, y)
            _, angle1_at_y_plus_h = self.xy_to_angles(x, y + h)
            da1_dx = (angle1_at_x_plus_h - computed_angle1) / h
            da1_dy = (angle1_at_y_plus_h - computed_angle1) / h
        
            # Partial derivatives of angle2 with respect to x and y
            _, angle2_at_x_plus_h = self.xy_to_angles(x + h, y)
            angle2_at_y_plus_h, _ = self.xy_to_angles(x, y + h)
            da2_dx = (angle2_at_x_plus_h - computed_angle2) / h
            da2_dy = (angle2_at_y_plus_h - computed_angle2) / h
        
            # Solve 2x2 linear system using Cramer's rule
            # [da1_dx, da1_dy] [delta_x]   [error1]
            # [da2_dx, da2_dy] [delta_y] = [error2]
            det = da1_dx * da2_dy - da1_dy * da2_dx
            if abs(det) < 1e-10:
                break
        
            delta_x = (-error1 * da2_dy + error2 * da1_dy) / det
            delta_y = (-error2 * da1_dx + error1 * da2_dx) / det
        
            x -= delta_x
            y -= delta_y
    
        return x, y

    def setup_turtle(self):

        from turtle_plotter import PantoGraphTurtle
        
        self.turtle = PantoGraphTurtle(
            driver=self.driver,
            follower=self.follower,
            motor_1_pos=self.motor_1_pos,
            motor_2_pos=self.motor_2_pos,
            window_size=800,
            speed=5,
            machine=self,
            coarseness=self.turtle_coarseness,
        )

        self.turtle.draw_grid()
