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

#include <tile_map/degrees_frame.hpp>

#include <cmath>
#include <initializer_list>
#include <memory>
#include <optional>
#include <vector>

#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/time.hpp>

#include "swri_transform_util/earth_constants.h"
#include "swri_transform_util/transform.h"

namespace tile_map
{
namespace
{
/// Multiplies x and y, after moving x by whole turns to where it is nearest
/// to a longitude, if there is one.
class ScaleTransform : public swri_transform_util::TransformImpl,
  public swri_transform_util::Tf2StampStampInterface
{
public:
  explicit ScaleTransform(double factor, std::optional<double> near = std::nullopt)
  : factor_(factor), near_(near)
  {
    SetStamp(tf2::TimePointZero);
  }

  void Transform(const tf2::Vector3 & v_in, tf2::Vector3 & v_out) const override
  {
    double x = v_in.x();
    if (near_) {
      x += 360.0 * std::round((*near_ - x) / 360.0);
    }
    v_out = tf2::Vector3(x * factor_, v_in.y() * factor_, v_in.z());
  }

  swri_transform_util::TransformImplPtr Inverse() const override
  {
    return std::make_shared<ScaleTransform>(1.0 / factor_);
  }

#ifdef TILE_MAP_HAVE_TRANSFORM_EQUALITY
  bool Equals(const swri_transform_util::TransformImpl & other) const override
  {
    const auto * scale = dynamic_cast<const ScaleTransform *>(&other);
    return scale && scale->factor_ == factor_ && scale->near_ == near_;
  }
#endif

private:
  double factor_;
  std::optional<double> near_;
};
}  // namespace

double MetersPerDegree()
{
  return swri_transform_util::_earth_equator_circumference / 360.0;
}

swri_transform_util::Transform DegreesToMeters()
{
  return swri_transform_util::Transform(std::make_shared<ScaleTransform>(MetersPerDegree()));
}

swri_transform_util::Transform DegreesToMetersNear(double longitude)
{
  return swri_transform_util::Transform(
    std::make_shared<ScaleTransform>(MetersPerDegree(), 90.0 * std::round(longitude / 90.0)));
}

tf2::Vector3 TransformAcross180(
  const swri_transform_util::Transform & transform, double latitude, double longitude)
{
  const double in_range = std::remainder(longitude, 360.0);
  tf2::Vector3 point = transform * tf2::Vector3(in_range, latitude, 0.0);
  const double turns = std::round((longitude - in_range) / 360.0);
  if (turns != 0.0) {
    // The two sides of the line are the same place in most frames, and a
    // whole map apart in a frame in degrees.
    point += turns * (transform * tf2::Vector3(180.0, latitude, 0.0) -
      transform * tf2::Vector3(-180.0, latitude, 0.0));
  }
  return point;
}

std::vector<double> MapCopies(double longitude, double radius)
{
  std::vector<double> copies;
  const double nearest = std::round(longitude / 360.0);
  for (const double i : {-1.0, 0.0, 1.0}) {
    const double east = 360.0 * (nearest + i);
    if (east - 180.0 <= longitude + radius && east + 180.0 >= longitude - radius) {
      copies.push_back(east);
    }
  }
  return copies;
}
}  // namespace tile_map
