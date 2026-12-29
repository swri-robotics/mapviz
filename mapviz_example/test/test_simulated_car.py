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

"""Tests what the simulated car publishes."""

import time

from geometry_msgs.msg import PoseStamped
from mapviz_example.lidar import MAX_RANGE
from mapviz_example.simulated_car import GPS_POSITION
from mapviz_example.simulated_car import LIDAR_POSITION
from mapviz_example.simulated_car import SimulatedCar
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from swri_transform_util.wgs84_transformer import Wgs84Transformer
from tf2_ros import Buffer
from tf2_ros import TransformListener


@pytest.fixture
def nodes():
    """Run a car and a node to listen to it."""
    rclpy.init()
    car = SimulatedCar()
    listener = rclpy.create_node('listener')
    executor = SingleThreadedExecutor()
    executor.add_node(car)
    executor.add_node(listener)
    yield car, listener, executor
    executor.shutdown()
    car.destroy_node()
    listener.destroy_node()
    rclpy.shutdown()


def spin_until(executor, condition):
    """Run the nodes until a condition is true."""
    deadline = time.monotonic() + 20.0
    while not condition():
        assert time.monotonic() < deadline, 'Timed out'
        executor.spin_once(timeout_sec=0.1)


def test_frames_and_sensors_agree(nodes):
    """The GPS fix and the point cloud are where TF says the sensors are."""
    car, listener, executor = nodes
    fixes = []
    clouds = []
    buffer = Buffer()
    # Kept, because it stops listening once it is destroyed.
    tf_listener = TransformListener(buffer, listener)
    assert tf_listener is not None
    listener.create_subscription(NavSatFix, 'fix', fixes.append, 10)
    listener.create_subscription(
        PointCloud2, 'lidar/points', clouds.append, qos_profile_sensor_data)

    # Not the launch file's origin or map frame, since the car has to follow
    # whatever it is given.
    origin = PoseStamped()
    origin.header.frame_id = 'my_map'
    origin.pose.position.x = -98.62
    origin.pose.position.y = 29.45
    origin.pose.position.z = 200.0
    origin.pose.orientation.w = 1.0
    publisher = listener.create_publisher(
        PoseStamped, '/local_xy_origin',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher.publish(origin)

    spin_until(executor, lambda: fixes and clouds and buffer.can_transform(
        'my_map', 'gps', Time.from_msg(fixes[-1].header.stamp)))

    fix = fixes[-1]
    gps = buffer.lookup_transform('my_map', 'gps', Time.from_msg(fix.header.stamp))
    x, y = Wgs84Transformer(origin).wgs84_to_local_xy([(fix.latitude, fix.longitude)])[0]
    assert (x, y) == pytest.approx(
        (gps.transform.translation.x, gps.transform.translation.y), abs=0.001)
    assert fix.altitude == pytest.approx(200.0 + GPS_POSITION[2])
    # On Culebra Road.
    assert 29.4513 < fix.latitude < 29.4528
    assert -98.6178 < fix.longitude < -98.6101

    cloud = clouds[-1]
    assert cloud.header.frame_id == 'lidar'
    points = list(point_cloud2.read_points(cloud, field_names=('x', 'y', 'z')))
    assert len(points) > 1000
    assert min(point[2] for point in points) == pytest.approx(-LIDAR_POSITION[2], abs=0.001)
    assert max(abs(point[0]) for point in points) < MAX_RANGE
    lidar = buffer.lookup_transform('base_link', 'lidar', Time())
    assert lidar.transform.translation.z == pytest.approx(LIDAR_POSITION[2])


def test_waits_for_the_origin(nodes):
    """Nothing is published until the car knows where the map frame is."""
    car, listener, executor = nodes
    fixes = []
    listener.create_subscription(NavSatFix, 'fix', fixes.append, 10)
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)
    assert not fixes
