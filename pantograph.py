# coding=utf-8

from time import sleep
from collections import namedtuple
import readchar
from math import *
import numpy
import json
import pigpio
from plotter import Plotter, Pen


import math
from math import sqrt

def hypotenuse(side1, side2):
    return sqrt(side1**2 + side2**2 + 1)


class PantoGraph(Plotter):
    """A drawing robot with a pantograph design."""

    def __init__(self, driver=8, follower=8, motor_1_pos=-1.5, motor_2_pos=
        1.5, bounds=(-3, 3, 3, 6), angle_multiplier=1, correction_1=0,
        correction_2=0, centre_1=1500, multiplier_1=425 / 45, centre_2=1500,
        multiplier_2=415 / 45, servo_1_parked_pw=1500, servo_2_parked_pw=
        1500, servo_1_degree_ms=-10, servo_2_degree_ms=10,
        servo_1_parked_angle=-45, servo_2_parked_angle=45,
        hysteresis_correction_1=0, hysteresis_correction_2=0,
        servo_1_angle_pws=[], servo_2_angle_pws=[], servo_1_angle_pws_bidi=
        [], servo_2_angle_pws_bidi=[], pw_up=1500, pw_down=1100, wait:
        float=None, resolution: float=None, virtual=False, turtle=False):
        """Initialize the PantoGraph."""
        self.driver = driver
        self.follower = follower
        self.motor_1_pos = motor_1_pos
        self.motor_2_pos = motor_2_pos
        self.bounds = bounds
        self.angle_multiplier = angle_multiplier
        self.correction_1 = correction_1
        self.correction_2 = correction_2
        self.centre_1 = centre_1
        self.multiplier_1 = multiplier_1
        self.centre_2 = centre_2
        self.multiplier_2 = multiplier_2
        self.servo_1_parked_pw = servo_1_parked_pw
        self.servo_2_parked_pw = servo_2_parked_pw
        self.servo_1_degree_ms = servo_1_degree_ms
        self.servo_2_degree_ms = servo_2_degree_ms
        self.servo_1_parked_angle = servo_1_parked_angle
        self.servo_2_parked_angle = servo_2_parked_angle
        self.hysteresis_correction_1 = hysteresis_correction_1
        self.hysteresis_correction_2 = hysteresis_correction_2
        self.servo_1_angle_pws = servo_1_angle_pws
        self.servo_2_angle_pws = servo_2_angle_pws
        self.servo_1_angle_pws_bidi = servo_1_angle_pws_bidi
        self.servo_2_angle_pws_bidi = servo_2_angle_pws_bidi
        self.pw_up = pw_up
        self.pw_down = pw_down
        self.wait = wait
        self.resolution = resolution
        self.virtual = virtual
        self.turtle = turtle
        
        # Call parent class __init__
        super(PantoGraph, self).__init__()

    @property
    def furthest_reach(self):
        """Return the maximum reach of the pantograph."""
        return self.driver + self.follower

    def xy_to_angles(self, x=0, y=None):
        """Takes a pair of x/y co-ordinates, and returns the angle required of each arm."""
        if y is None:
            if isinstance(x, (list, tuple)):
                y = x[1]
                x = x[0]
            else:
                y = 0
        
        # Calculate distance from each motor to the point
        dist1 = hypotenuse(x - self.motor_1_pos, y)
        dist2 = hypotenuse(x - self.motor_2_pos, y)
        
        # Use law of cosines to find the angle at the motor
        # For a pantograph: c^2 = a^2 + b^2 - 2ab*cos(C)
        # We want angle at motor pivot, so: cos(angle) = (a^2 + b^2 - c^2) / (2ab)
        # where a = driver, b = follower, c = dist to point
        
        # Angle for motor 1
        cos_angle1 = (self.driver**2 + self.follower**2 - dist1**2) / (2 * self.driver * self.follower)
        cos_angle1 = max(-1, min(1, cos_angle1))  # Clamp to valid range
        angle1 = acos(cos_angle1)
        
        # Adjust for the angle from motor to point
        angle_to_point1 = atan2(y, x - self.motor_1_pos)
        angle1 = angle1 + angle_to_point1
        
        # Angle for motor 2
        cos_angle2 = (self.driver**2 + self.follower**2 - dist2**2) / (2 * self.driver * self.follower)
        cos_angle2 = max(-1, min(1, cos_angle2))
        angle2 = acos(cos_angle2)
        
        # Adjust for the angle from motor to point
        angle_to_point2 = atan2(y, x - self.motor_2_pos)
        angle2 = angle2 + angle_to_point2
        
        # Apply angle multiplier and corrections
        angle1 = angle1 * self.angle_multiplier + self.correction_1
        angle2 = angle2 * self.angle_multiplier + self.correction_2
        
        return (angle1, angle2)

    def angles_to_xy(self, angle1, angle2):
        """Given the angle of each arm, return the x/y co-ordinates."""
        # Remove corrections and multiplier to get raw angles
        raw_angle1 = (angle1 - self.correction_1) / self.angle_multiplier
        raw_angle2 = (angle2 - self.correction_2) / self.angle_multiplier
        
        # Calculate endpoint of each arm
        # The arm extends from motor position at the given angle
        x1 = self.motor_1_pos + self.driver * cos(raw_angle1)
        y1 = self.driver * sin(raw_angle1)
        
        x2 = self.motor_2_pos + self.driver * cos(raw_angle2)
        y2 = self.driver * sin(raw_angle2)
        
        # The actual position is the midpoint (where the two arms meet)
        x = (x1 + x2) / 2
        y = (y1 + y2) / 2
        
        return (x, y)

    def setup_turtle(self):
        """Setup turtle graphics mode."""
        self.turtle = True
