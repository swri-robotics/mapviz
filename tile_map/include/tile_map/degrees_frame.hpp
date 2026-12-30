// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

#ifndef TILE_MAP__DEGREES_FRAME_HPP_
#define TILE_MAP__DEGREES_FRAME_HPP_

#include <vector>

#include <tf2/LinearMath/Vector3.hpp>

#include "swri_transform_util/transform.h"

/**
 * Drawing in a frame of longitudes and latitudes, such as wgs84.
 *
 * The layers of the Tile Map work in meters: they choose how much detail to
 * draw from the meters in a pixel, and buildings and trees have heights and
 * widths in meters.  So in such a frame they draw in meters too, on a map
 * whose x and y are the longitude and latitude times MetersPerDegree(), and
 * the result is scaled back to degrees.
 */
namespace tile_map
{
/// The length of a degree of latitude, or of longitude on the equator.
double MetersPerDegree();

/// From WGS84 to the map in meters.  180 degrees west and 180 degrees east
/// are its two ends.
swri_transform_util::Transform DegreesToMeters();

/**
 * Like DegreesToMeters(), but the map continues across 180 degrees: each
 * point goes where it is nearest to `longitude`, which can be past 180.  Only
 * what is within 135 degrees of `longitude` is sure to be on its near side.
 *
 * Longitudes close to each other share a transform, so what has been
 * projected with it can usually be kept while the view moves.
 */
swri_transform_util::Transform DegreesToMetersNear(double longitude);

/// Transforms a point whose longitude can be past 180 or -180 degrees, which
/// some transforms from WGS84 don't take.  In a frame in degrees it is placed
/// past 180 too, so that what crosses the line stays in one piece.
tf2::Vector3 TransformAcross180(
  const swri_transform_util::Transform & transform, double latitude, double longitude);

/// Where to draw copies of the map, which goes from -180 to 180 degrees, to
/// fill the view within `radius` degrees of `longitude`: how many degrees to
/// move each one east.  The map is repeated at most once in each direction.
std::vector<double> MapCopies(double longitude, double radius);
}  // namespace tile_map

#endif  // TILE_MAP__DEGREES_FRAME_HPP_
