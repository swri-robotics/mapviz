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

"""Works out where the car is as it drives its loop."""

import numpy as np

# The middle of Culebra Road along the north side of SwRI's campus in San
# Antonio, Texas, from Alamo Downs Parkway east to Tom Slick Avenue, as latitudes
# and longitudes in degrees.
CULEBRA_ROAD = (
    (29.451327, -98.617647),
    (29.451673, -98.616757),
    (29.452330, -98.615097),
    (29.452540, -98.614424),
    (29.452651, -98.613756),
    (29.452714, -98.612527),
    (29.452748, -98.611977),
    (29.452742, -98.611576),
    (29.452697, -98.611168),
    (29.452550, -98.610610),
    (29.452404, -98.610293),
)


def resample(points, spacing):
    """Return points about spacing meters apart along the line through points."""
    distance = np.concatenate(
        ([0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))))
    wanted = np.linspace(0.0, distance[-1], int(distance[-1] / spacing) + 1)
    return np.column_stack([np.interp(wanted, distance, axis) for axis in points.T])


def smooth(points, window):
    """Round off the corners of a line by averaging each window of points."""
    half = window // 2
    padded = np.pad(points, ((half, half), (0, 0)), mode='edge')
    kernel = np.ones(2 * half + 1) / (2 * half + 1)
    return np.column_stack([np.convolve(axis, kernel, mode='valid') for axis in padded.T])


class Loop:
    """
    A loop up one side of a road and back down the other.

    The car keeps to the right, and slows down for a U-turn at each end.
    """

    def __init__(self, road, speed, turn_speed=3.0, acceleration=1.5, lane_offset=3.5):
        """
        Plan the loop.

        :param road: the middle of the road, as an array of (x, y) in meters
        :param speed: how fast to drive between the U-turns, in m/s
        :param turn_speed: how fast to take the U-turns, in m/s
        :param acceleration: how hard to speed up and brake, in m/s^2
        :param lane_offset: how far from the middle of the road to drive, in meters
        """
        # Smoothing moves the points at the ends closer together, so space them
        # evenly again.
        self.road = resample(smooth(resample(np.asarray(road), 1.0), 31), 1.0)
        ahead = np.gradient(self.road, axis=0)
        ahead /= np.linalg.norm(ahead, axis=1, keepdims=True)
        right = lane_offset * np.column_stack((ahead[:, 1], -ahead[:, 0]))

        def u_turn(center, start):
            # Half a circle to the left.
            angle = np.linspace(0.0, np.pi, 16)[1:-1, np.newaxis]
            left = np.array((-start[1], start[0]))
            return center + np.cos(angle) * start + np.sin(angle) * left

        there = self.road + right
        back = (self.road - right)[::-1]
        turn_back = u_turn(self.road[-1], right[-1])
        turn_around = u_turn(self.road[0], -right[0])
        points = np.concatenate((there, turn_back, back, turn_around, there[:1]))

        # The points on the road are 1 m apart, so counting them gives the
        # distance to the nearest U-turn.
        count = np.arange(len(there))
        to_turn = np.minimum(count, count[::-1])
        in_turn = np.zeros(len(turn_back))
        to_turn = np.concatenate((to_turn, in_turn, to_turn, in_turn))
        speeds = np.minimum(speed, np.sqrt(turn_speed ** 2 + 2.0 * acceleration * to_turn))

        steps = np.diff(points, axis=0)
        heading = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
        self._x, self._y = points.T
        self._yaw = np.append(heading, heading[0] + 2.0 * np.pi)
        self._time = np.concatenate(([0.0], np.cumsum(np.hypot(*steps.T) / speeds)))
        #: How long the loop takes, in seconds.
        self.duration = self._time[-1]

    def pose(self, time):
        """Return the car's (x, y, yaw) at a time in seconds since it set off."""
        time = time % self.duration
        return tuple(
            float(np.interp(time, self._time, axis)) for axis in (self._x, self._y, self._yaw))
