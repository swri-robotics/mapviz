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


#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

#include <tf2/LinearMath/Vector3.hpp>
#include <tile_map/degrees_frame.hpp>

#include "swri_transform_util/transform.h"

namespace
{
/// Checks where a transform puts a point, with the result in degrees.
void ExpectAt(
  double x, double y, const swri_transform_util::Transform & transform,
  double longitude, double latitude)
{
  const tf2::Vector3 point = transform * tf2::Vector3(longitude, latitude, 12.0);
  EXPECT_NEAR(x, point.x() / tile_map::MetersPerDegree(), 1e-9) << longitude;
  EXPECT_NEAR(y, point.y() / tile_map::MetersPerDegree(), 1e-9) << latitude;
  EXPECT_DOUBLE_EQ(12.0, point.z());
}
}  // namespace

TEST(DegreesFrame, IsInMeters)
{
  EXPECT_NEAR(111319.5, tile_map::MetersPerDegree(), 0.1);

  // The two ends of the map stay apart.
  const swri_transform_util::Transform transform = tile_map::DegreesToMeters();
  ExpectAt(-98.5, 29.4, transform, -98.5, 29.4);
  ExpectAt(-180.0, -85.0, transform, -180.0, -85.0);
  ExpectAt(180.0, 85.0, transform, 180.0, 85.0);
}

TEST(DegreesFrame, KeepsPointsNearALongitudeTogether)
{
  // On either side of the line, and past it.
  for (const double longitude : {179.9, 180.0, 180.1}) {
    const swri_transform_util::Transform east = tile_map::DegreesToMetersNear(longitude);
    ExpectAt(179.8, 52.0, east, 179.8, 52.0);
    ExpectAt(180.2, 52.0, east, -179.8, 52.0);
    const swri_transform_util::Transform west = tile_map::DegreesToMetersNear(-longitude);
    ExpectAt(-179.8, 52.0, west, -179.8, 52.0);
    ExpectAt(-180.2, 52.0, west, 179.8, 52.0);
  }
  for (double longitude = -720.0; longitude <= 720.0; longitude += 7.5) {
    const swri_transform_util::Transform transform = tile_map::DegreesToMetersNear(longitude);
    for (const double offset : {-134.0, -1.0, 0.0, 1.0, 134.0}) {
      const double x = longitude + offset;
      ExpectAt(x, 10.0, transform, std::remainder(x, 360.0), 10.0);
    }
  }
}

TEST(DegreesFrame, RepeatsTheMapWhereTheViewGoesPastItsEnds)
{
  using Copies = std::vector<double>;
  EXPECT_EQ((Copies{0.0}), tile_map::MapCopies(0.0, 4.0));
  EXPECT_EQ((Copies{0.0}), tile_map::MapCopies(175.0, 4.0));
  EXPECT_EQ((Copies{0.0, 360.0}), tile_map::MapCopies(178.0, 4.0));
  EXPECT_EQ((Copies{0.0, 360.0}), tile_map::MapCopies(182.0, 4.0));
  EXPECT_EQ((Copies{360.0}), tile_map::MapCopies(185.0, 4.0));
  EXPECT_EQ((Copies{-360.0, 0.0}), tile_map::MapCopies(-178.0, 4.0));
  EXPECT_EQ((Copies{0.0, 360.0}), tile_map::MapCopies(100.0, 120.0));

  // However far out the view is, there are only three.
  EXPECT_EQ((Copies{-360.0, 0.0, 360.0}), tile_map::MapCopies(0.0, 1e9));
  EXPECT_EQ((Copies{}), tile_map::MapCopies(std::numeric_limits<double>::quiet_NaN(), 4.0));
}
