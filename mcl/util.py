# Copyright 2021 Debby Nirwan
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Common functions used by the other modules."""

from math import asin, atan2, cos, exp, floor, pi, sin, sqrt
from typing import TYPE_CHECKING

from geometry_msgs.msg import Quaternion

if TYPE_CHECKING:  # sensor_model imports this module
    from mcl.sensor_model import Map


def yaw_from_quaternion(orientation: Quaternion):
    _, _, yaw = euler_from_quaternion(orientation.x,
                                      orientation.y,
                                      orientation.z,
                                      orientation.w)
    return yaw


def location_to_map_location(x: float, y: float, grid_map: 'Map') -> tuple:
    map_x = floor((x - grid_map.origin[0]) / grid_map.resolution)
    map_y = floor((y - grid_map.origin[1]) / grid_map.resolution)
    return (map_x, map_y)


def map_location_to_location(map_x: float, map_y: float, grid_map: 'Map') -> tuple:
    x = float(map_x * grid_map.resolution + grid_map.origin[0])
    y = float(map_y * grid_map.resolution + grid_map.origin[1])
    return (x, y)


def location_in_map_meter(x: float, y: float, grid_map: 'Map') -> tuple:
    map_x = x - grid_map.origin[0]
    map_y = y - grid_map.origin[1]
    return (map_x, map_y)


def euler_from_quaternion(x, y, z, w):
    """
    Convert a quaternion into euler angles (roll, pitch, yaw).

    roll is rotation around x in radians (counterclockwise)
    pitch is rotation around y in radians (counterclockwise)
    yaw is rotation around z in radians (counterclockwise)
    https://automaticaddison.com/how-to-convert-a-quaternion-into-euler-angles-in-python/
    """
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch_y = asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = atan2(t3, t4)

    return roll_x, pitch_y, yaw_z  # in radians


def euler_to_quaternion(yaw, pitch, roll) -> Quaternion:
    # https://stackoverflow.com/questions/53033620
    cr, sr = cos(roll / 2), sin(roll / 2)
    cp, sp = cos(pitch / 2), sin(pitch / 2)
    cy, sy = cos(yaw / 2), sin(yaw / 2)

    return Quaternion(x=sr * cp * cy - cr * sp * sy,
                      y=cr * sp * cy + sr * cp * sy,
                      z=cr * cp * sy - sr * sp * cy,
                      w=cr * cp * cy + sr * sp * sy)


def angle_diff(angle1: float, angle2: float) -> float:
    """Return angle1 - angle2 wrapped to [-pi, pi]."""
    diff = angle1 - angle2
    return atan2(sin(diff), cos(diff))


def gaussian_pdf(error: float, std_dev: float) -> float:
    """Return the density of a zero-mean normal distribution at error."""
    if std_dev <= 0.0:
        return 1.0 if error == 0.0 else 0.0
    return exp(-0.5 * (error / std_dev) ** 2) / (std_dev * sqrt(2.0 * pi))
