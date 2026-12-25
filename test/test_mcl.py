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
"""Unit tests of the motion model, sensor models and particle filter."""

from math import cos, pi, radians, sin
import os
import subprocess
import sys

from geometry_msgs.msg import Point, Pose
from mcl import motion_model, sensor_model, util
from mcl.monte_carlo_localizer import MonteCarloLocalizer, Particle
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NO_NOISE = {'alpha1': 0.0, 'alpha2': 0.0, 'alpha3': 0.0, 'alpha4': 0.0}
NOISE = {'alpha1': 0.001, 'alpha2': 0.001, 'alpha3': 0.01, 'alpha4': 0.001}
RADIUS = sensor_model.ROBOT_RADIUS

# Start position and boxes in webots_ros2_epuck/worlds/epuck_world.wbt. The
# robot starts facing -x, so the map is rotated by pi relative to the world.
START = (0.0530459, 0.00806403)
BOXES = [(-0.265062, 0.13), (-0.115895, -0.36), (0.44, 0.12), (0.29726, -0.29),
         (-0.158467, 0.26)]


class Logger:

    def debug(self, _):
        pass


def make_pose(x, y, yaw):
    return Pose(position=Point(x=float(x), y=float(y), z=0.0),
                orientation=util.euler_to_quaternion(yaw, 0.0, 0.0))


def as_tuple(pose):
    return (pose.position.x, pose.position.y, util.yaw_from_quaternion(pose.orientation))


def make_scan(ranges_by_angle):
    scan = LaserScan(angle_min=radians(-150), angle_max=radians(150),
                     angle_increment=radians(15), range_min=RADIUS + 0.009,
                     range_max=RADIUS + 1.0)
    ranges = [0.0] * 21
    for angle in (-150, -90, -45, -15, 0, 15, 45, 90, 150):
        ranges[(angle + 150) // 15] = ranges_by_angle.get(angle, RADIUS)
    scan.ranges = ranges
    return scan


@pytest.fixture(autouse=True)
def share_directory(monkeypatch):
    monkeypatch.setattr(sensor_model, 'get_package_share_directory', lambda _: REPO)


@pytest.fixture
def epuck_map():
    return sensor_model.Map('resource/epuck_world_map.yaml', Logger())


@pytest.fixture
def wall_map(epuck_map):
    """Replace the map by one with a single wall, 0.5 m in front of the origin."""
    grid = np.zeros((epuck_map.height, epuck_map.width))
    grid[:, 200] = 1.0
    epuck_map.data = grid.flatten().tolist()
    return epuck_map


@pytest.mark.parametrize('module', ['util', 'motion_model', 'sensor_model'])
def test_modules_import_on_their_own(module):
    subprocess.run([sys.executable, '-c', f'import mcl.{module}'], check=True)


@pytest.mark.parametrize('angle1, angle2, expected', [
    (0.5, 0.2, 0.3), (3.1, -3.1, 6.2 - 2 * pi), (-3.1, 3.1, 2 * pi - 6.2),
    (10.0, 0.0, 10.0 - 4 * pi)])
def test_angle_diff(angle1, angle2, expected):
    assert util.angle_diff(angle1, angle2) == pytest.approx(expected)


def test_map_location_roundtrip(epuck_map):
    assert util.location_to_map_location(0.005, -0.995, epuck_map) == (150, 50)
    assert util.map_location_to_location(150, 50, epuck_map) == pytest.approx((0.0, -1.0))


@pytest.mark.parametrize('yaw', [0.0, 2.0, -3.0])
def test_motion_model_without_noise_follows_odometry(yaw):
    prev_odom, odom = make_pose(1.0, 1.0, 0.5), make_pose(1.1, 1.2, 0.9)
    moved = motion_model.sample_odom_motion_model(make_pose(0.0, 0.0, yaw), odom,
                                                  prev_odom, NO_NOISE)
    turn = yaw - 0.5
    x, y, new_yaw = as_tuple(moved)
    assert x == pytest.approx(0.1 * cos(turn) - 0.2 * sin(turn))
    assert y == pytest.approx(0.1 * sin(turn) + 0.2 * cos(turn))
    assert util.angle_diff(new_yaw, yaw + 0.4) == pytest.approx(0.0, abs=1e-9)


def test_motion_model_probability_peaks_at_odometry():
    start, odom = make_pose(0.0, 0.0, 0.0), make_pose(0.1, 0.0, 0.1)

    def prob(x):
        return motion_model.odom_motion_model(make_pose(x, 0.0, 0.1), start, odom, start, NOISE)
    assert prob(0.1) > prob(0.12) > prob(0.15)


def test_map_matches_the_webots_world(epuck_map):
    """The map must not be mirrored or rotated."""
    grid = np.array(epuck_map.data).reshape(epuck_map.height, epuck_map.width)
    y, x = np.nonzero(grid >= epuck_map.occupied_thresh)
    x = START[0] - (epuck_map.origin[0] + (x + 0.5) * epuck_map.resolution)
    y = START[1] - (epuck_map.origin[1] + (y + 0.5) * epuck_map.resolution)
    distance = np.abs(0.75 - np.maximum(np.abs(x), np.abs(y)))
    for box_x, box_y in BOXES:
        outside = np.maximum(np.abs(x - box_x), np.abs(y - box_y)) - 0.05
        distance = np.minimum(distance, np.abs(outside))
    assert np.mean(distance < 0.02) > 0.8


def test_occupancy_grid_data(epuck_map):
    data = epuck_map.to_occupancy_grid_data()
    assert len(data) == epuck_map.width * epuck_map.height
    assert set(data) == {-1, 0, 100}


@pytest.mark.parametrize('model', [sensor_model.BeamModel, sensor_model.LikelihoodFields])
def test_sensor_model_prefers_the_true_pose(wall_map, model):
    sensor = model(wall_map)
    scan = make_scan({0: 0.5})
    probs = [sensor.update(scan, make_pose(x, 0.0, 0.0)) for x in (0.0, 0.05, 0.3)]
    assert probs[0] > probs[1] >= probs[2] > 0.0


@pytest.mark.parametrize('model', [sensor_model.BeamModel, sensor_model.LikelihoodFields])
@pytest.mark.parametrize('position', [(-1.6, 0.0), (0.0, -5.0), (5.0, 5.0), (1.49, 1.49)])
def test_sensor_model_handles_poses_outside_the_map(wall_map, model, position):
    prob = model(wall_map).update(make_scan({0: 0.5, 90: 0.06}), make_pose(*position, 0.3))
    assert 0.0 < prob <= 1.0


def test_beam_model_expected_range(wall_map):
    beam = sensor_model.BeamModel(wall_map)
    assert beam._bresenham_line(150, 290, 150, 150) == pytest.approx(0.5)
    assert beam._bresenham_line(150, 190, 150, 150) == RADIUS


def test_pose_estimate_across_pi():
    particles = [Particle(make_pose(0.0, 0.0, yaw), 0.5) for yaw in (pi - 0.1, -pi + 0.1)]
    yaw = as_tuple(MonteCarloLocalizer._pose_estimate(particles))[2]
    assert abs(yaw) == pytest.approx(pi)


def test_normalize_keeps_tiny_weights():
    particles = [Particle(None, 1e-20), Particle(None, 3e-20)]
    weights = [p.weight for p in MonteCarloLocalizer._normalize_particles(particles)]
    assert weights == pytest.approx([0.25, 0.75])


def test_sample_poses_follows_weights():
    particles = [Particle('a', 0.0), Particle('b', 0.8), Particle('c', 0.2)]
    np.random.seed(0)
    poses = MonteCarloLocalizer._sample_poses(particles, 5000)
    assert len(poses) == 5000
    assert 'a' not in poses
    assert poses.count('b') / 5000 == pytest.approx(0.8, abs=0.03)


def test_config_files_are_valid():
    for name in ('mcl', 'motion_model', 'random_bounce', 'sensor_model'):
        with open(os.path.join(REPO, 'resource', name + '.yaml')) as cfg:
            assert yaml.safe_load(cfg)
