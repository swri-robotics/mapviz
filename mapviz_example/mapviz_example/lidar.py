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

"""Makes up what a lidar on the car would see: flat ground, and trees by the road."""

import numpy as np

# 16 beams, from 15 degrees down to 15 degrees up, once per degree around.
ELEVATIONS = np.radians(np.linspace(-15.0, 15.0, 16))
AZIMUTHS = np.radians(np.arange(360.0))
MAX_RANGE = 50.0


def plant_trees(road, spacing=20, distance=13.0):
    """
    Plant trees along both sides of a road.

    :param road: the middle of the road, as an array of (x, y) about 1 m apart
    :param spacing: how far apart the trees on each side are, in meters
    :param distance: how far the trees are from the middle of the road, in meters
    :return: an array with the (x, y, radius, height) of each tree, in meters
    """
    # Seeded, so that the trees are the same every time.
    random = np.random.default_rng(1947)
    trees = []
    for i in range(0, len(road) - 1, spacing // 2):
        ahead = road[i + 1] - road[i]
        ahead = ahead / np.linalg.norm(ahead)
        side = distance if len(trees) % 2 == 0 else -distance
        x, y = road[i] + side * np.array((-ahead[1], ahead[0]))
        trees.append((x, y, random.uniform(1.0, 2.0), random.uniform(4.0, 7.0)))
    return np.array(trees)


def scan(trees, x, y, yaw, height):
    """
    Return the points that a lidar sees.

    :param trees: the trees from plant_trees(), in the map frame
    :param x: the lidar's x in the map frame, in meters
    :param y: the lidar's y in the map frame, in meters
    :param yaw: which way the lidar faces in the map frame, in radians
    :param height: how high the lidar is above the ground, in meters
    :return: an array of (x, y, z) in the lidar's own frame, as a real lidar reports
    """
    # The trees' positions as seen from the lidar.
    east, north = trees[:, 0] - x, trees[:, 1] - y
    tree_x = np.cos(yaw) * east + np.sin(yaw) * north
    tree_y = -np.sin(yaw) * east + np.cos(yaw) * north
    radius, tree_height = trees[:, 2], trees[:, 3]

    # How far out each direction meets each tree, seen from above.  Rows are
    # directions and columns are trees.
    direction = np.column_stack((np.cos(AZIMUTHS), np.sin(AZIMUTHS)))
    along = np.outer(direction[:, 0], tree_x) + np.outer(direction[:, 1], tree_y)
    beside = np.outer(direction[:, 0], tree_y) - np.outer(direction[:, 1], tree_x)
    inside = radius ** 2 - beside ** 2
    to_tree = along - np.sqrt(np.maximum(inside, 0.0))
    to_tree = np.where((inside > 0.0) & (to_tree > 0.0), to_tree, np.inf)

    points = []
    for slope in np.tan(ELEVATIONS):
        # Beams pass over trees that are too short, and end at the nearest thing.
        with np.errstate(invalid='ignore'):
            hits = np.where(height + slope * to_tree <= tree_height, to_tree, np.inf)
        distance = np.min(hits, axis=1, initial=np.inf)
        if slope < 0.0:
            distance = np.minimum(distance, -height / slope)
        seen = distance < MAX_RANGE
        distance = distance[seen]
        points.append(np.column_stack((distance[:, np.newaxis] * direction[seen],
                                       slope * distance)))
    return np.concatenate(points).astype(np.float32)
