#!/usr/bin/env python3
# Copyright (c) 2026, Southwest Research Institute® (SwRI®)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
# DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""
Simulates a car driving a loop on Culebra Road, outside SwRI in San Antonio.

It publishes what a real car's drivers and localization would:

- /tf_static and /tf: map -> odom -> base_link -> gps and lidar
- /fix (sensor_msgs/NavSatFix): the GPS antenna's latitude and longitude
- /lidar/points (sensor_msgs/PointCloud2): what the lidar sees, in its own frame

It drives once something publishes /local_xy_origin, which says where on Earth
the map frame is.
"""

import math

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
from mapviz_example.lidar import plant_trees
from mapviz_example.lidar import scan
from mapviz_example.loop import CULEBRA_ROAD
from mapviz_example.loop import Loop
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import NavSatStatus
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from swri_transform_util.wgs84_transformer import Wgs84Transformer
from tf2_ros import StaticTransformBroadcaster
from tf2_ros import TransformBroadcaster

# Where the sensors are on the car, as (x, y, z) from base_link in meters.
# base_link is on the ground below the rear axle, x points forward, y points
# left, and z points up.
GPS_POSITION = (0.5, 0.0, 1.6)
LIDAR_POSITION = (1.2, 0.0, 1.9)


def make_transform(stamp, parent, child, position, yaw=0.0):
    """Return where the child frame is in the parent frame."""
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = float(position[0])
    transform.transform.translation.y = float(position[1])
    transform.transform.translation.z = float(position[2])
    transform.transform.rotation.z = math.sin(yaw / 2.0)
    transform.transform.rotation.w = math.cos(yaw / 2.0)
    return transform


def offset_position(pose, offset):
    """Return the (x, y) of something mounted at an offset from a pose."""
    x, y, yaw = pose
    return (x + math.cos(yaw) * offset[0] - math.sin(yaw) * offset[1],
            y + math.sin(yaw) * offset[0] + math.cos(yaw) * offset[1])


class SimulatedCar(Node):
    """Drives the loop and publishes the car's frames and sensors."""

    def __init__(self):
        """Wait for the origin."""
        super().__init__('simulated_car')
        self.speed = self.declare_parameter('speed', 13.4).value
        if not math.isfinite(self.speed) or self.speed <= 0.0:
            raise ValueError(f'speed is {self.speed}, but it must be a number above 0')

        self.transformer = None
        self.loop = None
        self.trees = None
        self.start_pose = None
        self.start_time = None

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self.fix_publisher = self.create_publisher(NavSatFix, 'fix', 10)
        # Lidar drivers usually publish as best effort.
        self.points_publisher = self.create_publisher(
            PointCloud2, 'lidar/points', qos_profile_sensor_data)
        # The origin is published once, and kept for nodes that start later.
        self.origin_subscription = self.create_subscription(
            PoseStamped, '/local_xy_origin', self.handle_origin,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = None
        self.get_logger().info('Waiting for /local_xy_origin')

    def handle_origin(self, origin):
        """Place the loop in the map frame, and set off."""
        # The map frame is in meters from the origin, but the road is where it
        # is on Earth, so the car stays on it wherever the origin is.
        self.map_frame = origin.header.frame_id
        self.altitude = origin.pose.position.z
        self.transformer = Wgs84Transformer(origin)
        self.loop = Loop(self.transformer.wgs84_to_local_xy(CULEBRA_ROAD), self.speed)
        self.trees = plant_trees(self.loop.road)
        self.start_pose = self.loop.pose(0.0)
        self.start_time = self.get_clock().now()

        stamp = self.start_time.to_msg()
        x, y, yaw = self.start_pose
        self.static_tf_broadcaster.sendTransform([
            # odom starts wherever the car does.  On a real car, odometry drifts,
            # so localization keeps updating this one.  Here it never changes.
            make_transform(stamp, self.map_frame, 'odom', (x, y, 0.0), yaw),
            # The sensors are bolted on.  These usually come from the URDF.
            make_transform(stamp, 'base_link', 'gps', GPS_POSITION),
            make_transform(stamp, 'base_link', 'lidar', LIDAR_POSITION),
        ])
        if self.timer is None:
            self.timer = self.create_timer(0.05, self.publish)
        self.get_logger().info(
            f'Driving on Culebra Road, {self.loop.duration:.0f} seconds per loop')

    def publish(self):
        """Publish where the car is now, and what its sensors see from there."""
        now = self.get_clock().now()
        pose = self.loop.pose((now - self.start_time).nanoseconds * 1e-9)
        stamp = now.to_msg()
        self.publish_transform(stamp, pose)
        self.publish_fix(stamp, pose)
        self.publish_points(stamp, pose)

    def publish_transform(self, stamp, pose):
        """Publish where the car is relative to where it started."""
        start_x, start_y, start_yaw = self.start_pose
        east, north = pose[0] - start_x, pose[1] - start_y
        x = math.cos(start_yaw) * east + math.sin(start_yaw) * north
        y = -math.sin(start_yaw) * east + math.cos(start_yaw) * north
        self.tf_broadcaster.sendTransform(
            make_transform(stamp, 'odom', 'base_link', (x, y, 0.0), pose[2] - start_yaw))

    def publish_fix(self, stamp, pose):
        """Publish the GPS antenna's latitude and longitude."""
        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = 'gps'
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        antenna = offset_position(pose, GPS_POSITION)
        latitude, longitude = self.transformer.local_xy_to_wgs84([antenna])[0]
        fix.latitude = float(latitude)
        fix.longitude = float(longitude)
        fix.altitude = self.altitude + GPS_POSITION[2]
        self.fix_publisher.publish(fix)

    def publish_points(self, stamp, pose):
        """Publish the lidar's points in the lidar's own frame."""
        x, y = offset_position(pose, LIDAR_POSITION)
        points = scan(self.trees, x, y, pose[2], LIDAR_POSITION[2])
        header = Header(stamp=stamp, frame_id='lidar')
        self.points_publisher.publish(point_cloud2.create_cloud_xyz32(header, points))


def main():
    """Run the node until it is interrupted."""
    rclpy.init()
    try:
        rclpy.spin(SimulatedCar())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
