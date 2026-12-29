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

"""Tests for the made-up lidar."""

from mapviz_example.lidar import MAX_RANGE
from mapviz_example.lidar import plant_trees
from mapviz_example.lidar import scan
import numpy as np
import pytest

HEIGHT = 1.9


def to_map(points, x, y, yaw):
    """Do what TF does: put a scan's points in the map frame."""
    return np.column_stack((
        x + np.cos(yaw) * points[:, 0] - np.sin(yaw) * points[:, 1],
        y + np.sin(yaw) * points[:, 0] + np.cos(yaw) * points[:, 1],
        points[:, 2] + HEIGHT))


def test_sees_flat_ground():
    """With nothing around, there are only rings on the ground."""
    points = scan(np.empty((0, 4)), 10.0, 20.0, 0.5, HEIGHT)
    assert len(points) > 0
    assert points[:, 2] == pytest.approx(-HEIGHT, abs=1e-5)
    assert np.hypot(points[:, 0], points[:, 1]).max() < MAX_RANGE


def test_sees_a_tree_in_front():
    """A tree is in front of the lidar, where the lidar is facing."""
    # The lidar faces north, toward a tree 10 m away.
    points = scan(np.array([(0.0, 10.0, 1.0, 5.0)]), 0.0, 0.0, np.pi / 2.0, HEIGHT)
    tree = points[points[:, 2] > -HEIGHT + 0.01]
    assert len(tree) > 0
    assert tree[:, 0].min() == pytest.approx(9.0, abs=0.01)
    assert np.abs(tree[:, 1]).max() < 1.0


def test_sees_over_short_trees():
    """A tall tree shows above a short one in front of it."""
    trees = np.array([(10.0, 0.0, 1.0, 1.0), (20.0, 0.0, 1.0, 6.0)])
    points = scan(trees, 0.0, 0.0, 0.0, HEIGHT)
    ahead = points[(np.abs(points[:, 1]) < 0.5) & (points[:, 2] > -HEIGHT + 0.01)]
    assert set(np.round(ahead[ahead[:, 1] == 0.0][:, 0])) == {9.0, 19.0}
    assert (ahead[ahead[:, 0] < 15.0][:, 2] + HEIGHT).max() <= 1.0


def test_never_sees_behind_a_beam():
    """A tree around the lidar doesn't put points on the wrong side of it."""
    trees = np.array([(0.5, 0.0, 1.0, 5.0)])
    around = scan(trees, 0.0, 0.0, 0.0, HEIGHT)
    assert around == pytest.approx(scan(np.empty((0, 4)), 0.0, 0.0, 0.0, HEIGHT))


def test_trees_stay_put_as_the_lidar_moves():
    """In the map frame, every scan has the trees in the same places."""
    road = np.column_stack((np.arange(100.0), np.zeros(100)))
    trees = plant_trees(road)
    assert len(trees) == 10
    for x, y, yaw in ((20.0, -5.0, 0.0), (60.0, 5.0, 3.0), (80.0, 0.0, -1.2)):
        points = to_map(scan(trees, x, y, yaw, HEIGHT), x, y, yaw)
        standing = points[points[:, 2] > 0.01]
        assert len(standing) > 0
        gaps = np.hypot(standing[:, :1] - trees[:, 0], standing[:, 1:2] - trees[:, 1])
        assert np.abs(gaps - trees[:, 2]).min(axis=1).max() < 0.01
