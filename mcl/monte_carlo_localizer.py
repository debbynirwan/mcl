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
"""Localize the robot in the given map with a particle filter."""

from math import atan2, cos, degrees, floor, hypot, sin
import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (Point, Pose, PoseArray, PoseStamped, Quaternion,
                               TransformStamped)
from mcl import motion_model, util
from mcl.sensor_model import BeamModel, LikelihoodFields, Map
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster
import yaml

MILLISECONDS = 0.001
# Movements needed before updating the particles. Updating over and over at almost
# the same place would treat repeated readings as independent evidence.
MIN_TRANSLATION = 0.02  # in meter
MIN_ROTATION = 0.05  # in radian


class Particle:

    def __init__(self, pose: Pose, weight: float):
        self.pose: Pose = pose
        self.weight: float = weight


class MonteCarloLocalizer(Node):

    def __init__(self):
        super().__init__('monte_carlo_localizer')
        self.create_subscription(Odometry, '/odom',
                                 self.odometry_callback, 1)
        self.create_subscription(LaserScan, '/scan',
                                 self.scan_callback, 1)
        self._mcl_path = Path()
        self._odom_path = Path()
        self._mcl_path_pub = self.create_publisher(Path, '/mcl_path', 10)
        self._odom_path_pub = self.create_publisher(Path, '/odom_path', 10)
        self._particle_pub = self.create_publisher(PoseArray, '/particlecloud', 10)
        self.create_timer(100 * MILLISECONDS, self.timer_callback)
        self._particles: List[Particle] = []

        self._last_used_odom: Pose = None
        self._last_odom: Pose = None
        self._current_pose: Pose = None
        self._motion_model_cfg = None
        self._mcl_cfg = None
        self._last_scan: LaserScan = None

        package_dir = get_package_share_directory('mcl')
        motion_model_cfg_file = 'resource/motion_model.yaml'
        with open(os.path.join(package_dir, motion_model_cfg_file)) as cfg_file:
            self._motion_model_cfg = yaml.load(cfg_file, Loader=yaml.FullLoader)
        if self._motion_model_cfg is None:
            raise RuntimeError(f'{motion_model_cfg_file} not found')

        mcl_cfg_file = 'resource/mcl.yaml'
        with open(os.path.join(package_dir, mcl_cfg_file)) as cfg_file:
            self._mcl_cfg = yaml.load(cfg_file, Loader=yaml.FullLoader)
        if self._mcl_cfg is None:
            raise RuntimeError(f'{mcl_cfg_file} not found')

        self._map = Map('resource/epuck_world_map.yaml', self.get_logger())
        if self._mcl_cfg['likelihood_model']:
            self._sensor_model = LikelihoodFields(self._map)
        else:
            self._sensor_model = BeamModel(self._map)
        self._map_publisher = self.create_publisher(
            OccupancyGrid,
            '/map',
            qos_profile=QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
            )
        )

        self._initialize_pose()
        self._initialize_particles_gaussian()

        self._tf_publisher = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        tf.transform.translation.x = 0.0
        tf.transform.translation.y = 0.0
        tf.transform.translation.z = 0.0
        self._tf_publisher.sendTransform(tf)
        self._publish_map()

    def timer_callback(self):
        if self._has_moved():
            if self._mcl_cfg['adaptive']:
                self._update_adaptive()
            else:
                self._update()
            self._last_used_odom = self._last_odom
        self._publish_particles()

    def _has_moved(self) -> bool:
        translation = hypot(self._last_odom.position.x - self._last_used_odom.position.x,
                            self._last_odom.position.y - self._last_used_odom.position.y)
        rotation = util.angle_diff(util.yaw_from_quaternion(self._last_odom.orientation),
                                   util.yaw_from_quaternion(self._last_used_odom.orientation))
        return translation > MIN_TRANSLATION or abs(rotation) > MIN_ROTATION

    def odometry_callback(self, msg: Odometry):
        self._last_odom = msg.pose.pose

    def scan_callback(self, msg: LaserScan):
        self._last_scan = msg

    def _initialize_pose(self):
        position = Point(x=0.0,
                         y=0.0,
                         z=0.0)
        orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        self._current_pose = Pose(position=position,
                                  orientation=orientation)
        self._last_used_odom = self._current_pose
        self._last_odom = self._current_pose

    def _initialize_particles_gaussian(self, pose: Pose = None, scale: float = 0.05):
        if pose is None:
            pose = self._current_pose

        size = self._mcl_cfg['num_of_particles'] - 1
        x_list = np.random.normal(loc=pose.position.x, scale=scale, size=size).tolist()
        y_list = np.random.normal(loc=pose.position.y, scale=scale, size=size).tolist()
        current_yaw = util.yaw_from_quaternion(pose.orientation)
        yaw_list = np.random.normal(loc=current_yaw, scale=0.01, size=size).tolist()

        initial_weight = 1.0 / float(self._mcl_cfg['num_of_particles'])

        for x, y, yaw in zip(x_list, y_list, yaw_list):
            position = Point(x=x, y=y, z=0.0)
            orientation = util.euler_to_quaternion(yaw, 0.0, 0.0)
            temp_pose = Pose(position=position, orientation=orientation)
            self._particles.append(Particle(temp_pose, initial_weight))

        self._particles.append(Particle(pose, initial_weight))

    @staticmethod
    def _normalize_particles(particles: List[Particle]):
        sum_of_weights = sum(particle.weight for particle in particles)
        if sum_of_weights <= 0.0:
            return [Particle(particle.pose, 1.0 / len(particles)) for particle in particles]
        return [Particle(particle.pose, particle.weight / sum_of_weights)
                for particle in particles]

    @staticmethod
    def _sample_poses(particles: List[Particle], size: int) -> List[Pose]:
        """Draw poses, with replacement, in proportion to the particle weights."""
        cum_sums = np.cumsum([particle.weight for particle in particles])
        indices = np.searchsorted(cum_sums, np.random.uniform(0.0, cum_sums[-1], size),
                                  side='right')
        return [particles[min(index, len(particles) - 1)].pose for index in indices]

    def _resample(self, particles: List[Particle]):
        size = self._mcl_cfg['num_of_particles']
        return [Particle(pose, 1.0 / size) for pose in self._sample_poses(particles, size)]

    @staticmethod
    def _best_particle(particles: List[Particle]):
        weight = 0.0
        pose = None
        for particle in particles:
            if particle.weight > weight:
                weight = particle.weight
                pose = particle.pose
        return pose, weight

    @staticmethod
    def _pose_estimate(particles: List[Particle]):
        x = 0.0
        y = 0.0
        # Average yaw as unit vectors, it isn't continuous at +-pi
        yaw_cos = 0.0
        yaw_sin = 0.0
        for particle in particles:
            x += particle.pose.position.x * particle.weight
            y += particle.pose.position.y * particle.weight
            yaw = util.yaw_from_quaternion(particle.pose.orientation)
            yaw_cos += cos(yaw) * particle.weight
            yaw_sin += sin(yaw) * particle.weight
        yaw = atan2(yaw_sin, yaw_cos)
        position = Point(x=x, y=y, z=0.0)
        orientation = util.euler_to_quaternion(yaw=yaw, pitch=0.0, roll=0.0)
        return Pose(position=position, orientation=orientation)

    @staticmethod
    def _should_resample(particles: List[Particle], resampling_threshold):
        sum_weights_squared = 0
        for particle in particles:
            sum_weights_squared += particle.weight ** 2

        return 1.0 / sum_weights_squared < resampling_threshold

    @staticmethod
    def _compute_required_number_of_particles_kld(k, epsilon, upper_quantile):
        """
        Compute the number of samples needed when k histogram bins contain samples.

        Use Wilson-Hilferty transformation to approximate the quantiles of the
        chi-squared distribution as proposed by Fox (2003).

        :param epsilon: Maximum allowed distance (error) between true and estimated distribution.
        :param upper_quantile: Upper standard normal distribution quantile for (1-delta) where
        delta is the probability that the error on the estimated distribution will be less than
        epsilon.
        :param k: Number of bins containing samples.
        :return: Number of required particles.
        """
        # Helper variable (part between curly brackets in (7) in Fox paper
        x = 1.0 - 2.0 / (9.0 * (k - 1)) + np.sqrt(2.0 / (9.0 * (k - 1))) * upper_quantile
        return np.ceil((k - 1) / (2.0 * epsilon) * x * x * x)

    def _publish_particles(self):
        if len(self._particles) == 0:
            return
        msg = PoseArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for particle in self._particles:
            msg.poses.append(particle.pose)
        self._particle_pub.publish(msg)

    def _publish_map(self):
        stamp = self.get_clock().now().to_msg()
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.info.resolution = self._map.resolution
        msg.info.width = self._map.width
        msg.info.height = self._map.height
        msg.info.origin.position.x = float(self._map.origin[0])
        msg.info.origin.position.y = float(self._map.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = self._map.to_occupancy_grid_data()
        self._map_publisher.publish(msg)

    def _publish_mcl_path(self, published_pose: Pose):
        stamp = self.get_clock().now().to_msg()
        self._mcl_path.header.frame_id = 'map'
        self._mcl_path.header.stamp = stamp
        pose = PoseStamped()
        pose.header.frame_id = self._mcl_path.header.frame_id
        pose.header.stamp = stamp
        pose.pose = published_pose
        self._mcl_path.poses.append(pose)
        self._mcl_path_pub.publish(self._mcl_path)

    def _publish_odom_path(self, odom_pose: Pose):
        stamp = self.get_clock().now().to_msg()
        self._odom_path.header.frame_id = 'odom'
        self._odom_path.header.stamp = stamp
        pose = PoseStamped()
        pose.header.frame_id = self._odom_path.header.frame_id
        pose.header.stamp = stamp
        pose.pose = odom_pose
        self._odom_path.poses.append(pose)
        self._odom_path_pub.publish(self._odom_path)

    def _update_adaptive(self):
        new_particles = []
        bins_with_support = set()
        number_of_required_particles = self._mcl_cfg['min_number_of_particles']

        candidates = self._sample_poses(self._particles, self._mcl_cfg['max_number_of_particles'])

        while len(new_particles) < number_of_required_particles:

            current_pose = candidates[len(new_particles)]
            predicted_pose = motion_model.sample_odom_motion_model(current_pose,
                                                                   self._last_odom,
                                                                   self._last_used_odom,
                                                                   self._motion_model_cfg)
            importance_weight = self._sensor_model.update(self._last_scan, predicted_pose)

            new_particle = Particle(predicted_pose, importance_weight)
            new_particles.append(new_particle)

            x = floor(predicted_pose.position.x / self._map.resolution)
            y = floor(predicted_pose.position.y / self._map.resolution)
            yaw = floor(degrees(util.yaw_from_quaternion(predicted_pose.orientation)))
            bins_with_support.add((x, y, yaw))

            if len(bins_with_support) > 1:
                number_of_required_particles = self._compute_required_number_of_particles_kld(
                    len(bins_with_support),
                    self._mcl_cfg['epsilon'],
                    self._mcl_cfg['upper_quantile'])
            number_of_required_particles = max(number_of_required_particles,
                                               self._mcl_cfg['min_number_of_particles'])
            number_of_required_particles = min(number_of_required_particles,
                                               self._mcl_cfg['max_number_of_particles'])

        self._particles = self._normalize_particles(new_particles)
        self._current_pose = self._pose_estimate(self._particles)
        self._publish_mcl_path(self._current_pose)
        self._publish_odom_path(self._last_odom)

    def _update(self):
        new_particles = []

        for particle in self._particles:
            current_pose = particle.pose
            predicted_pose = motion_model.sample_odom_motion_model(current_pose,
                                                                   self._last_odom,
                                                                   self._last_used_odom,
                                                                   self._motion_model_cfg)
            prob = self._sensor_model.update(self._last_scan, predicted_pose)
            new_particles.append(Particle(predicted_pose, particle.weight * prob))

        self._particles = self._normalize_particles(new_particles)
        self._current_pose = self._pose_estimate(self._particles)
        self._publish_mcl_path(self._current_pose)
        self._publish_odom_path(self._last_odom)

        if self._should_resample(self._particles, self._mcl_cfg['num_of_particles'] / 5.0):
            self._particles = self._resample(self._particles)


def main(args=None):
    rclpy.init(args=args)
    monte_carlo_localizer = MonteCarloLocalizer()
    try:
        rclpy.spin(monte_carlo_localizer)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        monte_carlo_localizer.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
