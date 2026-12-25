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
"""Map representation and the sensor models: beam model and likelihood fields."""

from math import cos, exp, floor, hypot, isclose, pi, sin
import os

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Pose
from mcl import util
import numpy as np
from sensor_msgs.msg import LaserScan
import yaml


ROBOT_DIAMETER = 0.07
ROBOT_RADIUS = ROBOT_DIAMETER / 2.0
# webots_ros2_epuck reports anything beyond these as no detection
INFRARED_MAX = 0.04
TOF_MAX = 1.00
MIN_READING = 0.0

# Weights of the "random reading" component, the rest is for "measured the
# expected object". It keeps one outlier from zeroing the weight of a good particle.
LIKELIHOOD_Z_RAND = 0.05
BEAM_Z_RAND = 0.2

# Error of the object positions in the map, in meter
MAP_STD_DEV = 0.02

INFRARED_READING = [
    0.000,
    0.005,
    0.010,
    0.015,
    0.020,
    0.030,
    0.040,
    0.050,
    0.060,
    0.070
]

INFRARED_STD_DEV = [
    0.0,
    0.003 * 0.005,
    0.007 * 0.010,
    0.0406 * 0.015,
    0.01472 * 0.020,
    0.0241 * 0.030,
    0.0287 * 0.040,
    0.04225 * 0.050,
    0.03065 * 0.060,
    0.04897 * 0.070
]

TOF_READING = [
    0.00,
    0.05,
    0.10,
    0.20,
    0.50,
    1.00,
    1.70,
    2.00
]

TOF_STD_DEV = [
    0.0,
    0.032 * 0.05,
    0.019 * 0.10,
    0.009 * 0.20,
    0.007 * 0.50,
    0.010 * 1.00,
    0.013 * 1.70,
    0.0
]


INFRARED_SENSOR_ANGLE = [
    -15 * pi / 180,   # ps0
    -45 * pi / 180,   # ps1
    -90 * pi / 180,   # ps2
    -150 * pi / 180,  # ps3
    150 * pi / 180,   # ps4
    90 * pi / 180,    # ps5
    45 * pi / 180,    # ps6
    15 * pi / 180,    # ps7
]


DISTANCE_SENSOR_TABLE = {
    0.0: ROBOT_RADIUS + TOF_MAX,   # tof
    -15 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps0
    -45 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps1
    -90 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps2
    -150 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps3
    150 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps4
    90 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps5
    45 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps6
    15 * pi / 180: ROBOT_RADIUS + INFRARED_MAX,  # ps7
}


class Map:

    def __init__(self, cfg_file, logger):
        package_dir = get_package_share_directory('mcl')
        self._map_cfg = None
        with open(os.path.join(package_dir, cfg_file)) as cfg:
            self._map_cfg = yaml.load(cfg, Loader=yaml.FullLoader)
        if self._map_cfg is None:
            raise RuntimeError(f'{cfg_file} not found')
        self.image_name = self._map_cfg['image']
        self.mode = self._map_cfg['mode']
        self.resolution = self._map_cfg['resolution']
        self.origin = self._map_cfg['origin']
        self.negate = self._map_cfg['negate']
        self.occupied_thresh = self._map_cfg['occupied_thresh']
        self.free_thresh = self._map_cfg['free_thresh']
        image_path = os.path.join(package_dir, 'resource/' + self.image_name)
        image_data = cv2.imread(image_path, -1)
        if image_data is None:
            raise RuntimeError(f'{image_path} not found')
        # The first image row is the top of the map (max y), whereas the first
        # row of an occupancy grid is the bottom (min y).
        flipped = np.flipud(image_data)
        occupancy = flipped / 255.0
        if not self.negate:
            occupancy = 1.0 - occupancy
        self.data = occupancy.flatten().tolist()
        self.height, self.width = flipped.shape
        logger.debug(f'height:{self.height}, width:{self.width}, origin:{self.origin}')

    def to_occupancy_grid_data(self) -> list:
        """Return cells as 100 (occupied), 0 (free) or -1 (unknown)."""
        return [100 if cell >= self.occupied_thresh else
                0 if cell <= self.free_thresh else -1 for cell in self.data]


class SimplePose:

    def __init__(self, x, y, yaw):
        self.x = x
        self.y = y
        self.yaw = yaw


def _map_pose(pose: Pose, grid_map: Map) -> SimplePose:
    map_x, map_y = util.location_in_map_meter(pose.position.x, pose.position.y, grid_map)
    return SimplePose(map_x, map_y, util.yaw_from_quaternion(pose.orientation))


class BeamModel:

    def __init__(self, grid_map: Map):
        self._map = grid_map

    def update(self, scan: LaserScan, pose: Pose) -> float:
        if scan is None:
            return 1.0

        prob = 1.0
        pose_in_map = _map_pose(pose, self._map)

        for angle, max_range in DISTANCE_SENSOR_TABLE.items():
            real_reading = self._get_measurement_at(angle, scan)
            if real_reading is None:
                continue
            range_angle = pose_in_map.yaw + angle
            range_x = pose_in_map.x + max_range * cos(range_angle)
            range_y = pose_in_map.y + max_range * sin(range_angle)

            expected = self._bresenham_line(floor(pose_in_map.x / self._map.resolution),
                                            floor(range_x / self._map.resolution),
                                            floor(pose_in_map.y / self._map.resolution),
                                            floor(range_y / self._map.resolution))
            std_dev = self._get_std_dev(expected - ROBOT_RADIUS, angle == 0.0)
            prob *= self._get_prob(expected, real_reading, std_dev)

        return prob

    def _get_measurement_at(self, angle: float, scan: LaserScan):
        scan_angle = scan.angle_min
        for reading in scan.ranges:
            if isclose(scan_angle, angle, abs_tol=0.001):
                return reading
            scan_angle += scan.angle_increment
        return None

    def _bresenham_line(self, x0, x1, y0, y1) -> float:
        """
        Return the distance from (x0, y0) to the first object towards (x1, y1).

        If there is none, ROBOT_RADIUS is returned, because that's what
        webots_ros2_epuck publishes when a sensor doesn't detect anything.
        """
        # (https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm)
        start_x = x0
        start_y = y0
        dx = abs(x1 - x0)
        sx = 1 if x0 < x1 else -1
        dy = -abs(y1 - y0)
        sy = 1 if y0 < y1 else -1
        err = dx + dy
        while 0 <= x0 < self._map.width and 0 <= y0 < self._map.height:
            if self._map.data[y0 * self._map.width + x0] >= self._map.occupied_thresh:
                return hypot(x0 - start_x, y0 - start_y) * self._map.resolution
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x0 += sx
            if e2 <= dx:
                err += dx
                y0 += sy
        return ROBOT_RADIUS

    def _get_std_dev(self, reading: float, tof: bool) -> float:
        if tof:
            reading = min(max(reading, MIN_READING), TOF_MAX)
            sensor_std_dev = np.interp(reading, TOF_READING, TOF_STD_DEV)
        else:
            reading = min(max(reading, MIN_READING), INFRARED_MAX)
            sensor_std_dev = np.interp(reading, INFRARED_READING, INFRARED_STD_DEV)

        # The expected reading can't be more accurate than the map
        return hypot(sensor_std_dev, MAP_STD_DEV)

    def _get_prob(self, mean: float, reading: float, std_dev: float) -> float:
        hit = exp(-0.5 * ((reading - mean) / std_dev) ** 2)
        return (1.0 - BEAM_Z_RAND) * hit + BEAM_Z_RAND


class LikelihoodFields:

    def __init__(self, grid_map: Map):
        self._map = grid_map
        package_dir = get_package_share_directory('mcl')
        self._sensor_cfg = None
        with open(os.path.join(package_dir, 'resource/sensor_model.yaml')) as cfg:
            self._sensor_cfg = yaml.load(cfg, Loader=yaml.FullLoader)
        if self._sensor_cfg is None:
            raise RuntimeError('resource/sensor_model.yaml not found')
        self._std_dev = self._sensor_cfg['likelihood_std_dev']
        self._field = self._compute_field()

    def _compute_field(self) -> list:
        """Precompute the likelihood of a beam ending in each cell of the map."""
        occupancy = np.array(self._map.data).reshape(self._map.height, self._map.width)
        not_occupied = (occupancy < self._map.occupied_thresh).astype(np.uint8)
        distance = cv2.distanceTransform(not_occupied, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        distance = distance.astype(float) * self._map.resolution
        hit = np.exp(-0.5 * (distance / self._std_dev) ** 2)
        return ((1.0 - LIKELIHOOD_Z_RAND) * hit + LIKELIHOOD_Z_RAND).tolist()

    def update(self, scan: LaserScan, pose: Pose) -> float:
        if scan is None:
            return 1.0

        prob = 1.0
        pose_in_map = _map_pose(pose, self._map)

        sensor_angle = scan.angle_min
        for laser_range in scan.ranges:
            if laser_range < scan.range_max and laser_range > scan.range_min:
                range_angle = pose_in_map.yaw + sensor_angle
                range_x = pose_in_map.x + laser_range * cos(range_angle)
                range_y = pose_in_map.y + laser_range * sin(range_angle)
                prob *= self._get_prob(floor(range_x / self._map.resolution),
                                       floor(range_y / self._map.resolution))
            sensor_angle += scan.angle_increment

        return prob

    def _get_prob(self, x: int, y: int) -> float:
        if 0 <= x < self._map.width and 0 <= y < self._map.height:
            return self._field[y][x]
        return LIKELIHOOD_Z_RAND
