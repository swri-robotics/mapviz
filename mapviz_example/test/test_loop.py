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

"""Tests for the car's loop."""

from mapviz_example.loop import Loop
import numpy as np
import pytest

ROAD = np.array([(0.0, 0.0), (200.0, 0.0), (400.0, 60.0)])


@pytest.fixture
def loop():
    """Return a loop on a road with a bend."""
    return Loop(ROAD, speed=13.0)


def test_closes(loop):
    """The car comes back to where it started, facing the same way."""
    start = loop.pose(0.0)
    end = loop.pose(loop.duration - 1e-6)
    assert end[:2] == pytest.approx(start[:2], abs=0.01)
    # It has turned left all the way around once.
    assert end[2] - start[2] == pytest.approx(2.0 * np.pi, abs=0.01)
    assert loop.pose(loop.duration + 5.0) == pytest.approx(loop.pose(5.0))


def test_keeps_right(loop):
    """The car drives on the right in both directions."""
    x, y, yaw = loop.pose(8.0)
    assert x < 150.0
    assert (y, np.cos(yaw)) == pytest.approx((-3.5, 1.0), abs=0.01)
    x, y, yaw = loop.pose(loop.duration - 12.0)
    assert x < 150.0
    assert (y, np.cos(yaw)) == pytest.approx((3.5, -1.0), abs=0.01)


def test_moves_smoothly(loop):
    """The car faces where it is going, and never jumps or spins."""
    step = 0.05
    poses = np.array([loop.pose(t) for t in np.arange(0.0, loop.duration, step)])
    moves = np.diff(poses, axis=0)
    speeds = np.hypot(moves[:, 0], moves[:, 1]) / step
    assert speeds.max() < 13.1
    assert speeds.min() > 2.5
    # Over a second, braking and speeding up at 1.5 m/s^2, in small steps.
    assert np.abs(speeds[20:] - speeds[:-20]).max() < 2.0
    assert np.abs(moves[:, 2]).max() / step < 1.2
    facing = np.column_stack((np.cos(poses[:-1, 2]), np.sin(poses[:-1, 2])))
    assert (np.sum(facing * moves[:, :2], axis=1) / (speeds * step)).min() > 0.98
