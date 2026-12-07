"""Bounded yaw tracking; changes commands only, never physics or pose."""
import math
def damped_heading(yaw, lateral_error, speed, yaw_rate):
    desired=math.atan2(-4.0*lateral_error,max(speed,.5))
    error=math.atan2(math.sin(desired-yaw),math.cos(desired-yaw))
    return max(-1.,min(1.,4.*error-.6*yaw_rate))
