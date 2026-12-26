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

#include <mapviz/lean_25d.hpp>

#include <qopengl.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

namespace mapviz
{
namespace
{
std::optional<double> Number(const YAML::Node & node)
{
  if (!node || !node.IsScalar()) {
    return std::nullopt;
  }
  try {
    const double value = node.as<double>();
    if (std::isfinite(value)) {
      return value;
    }
  } catch (const YAML::Exception &) {
  }
  return std::nullopt;
}

std::optional<double> LegacyTileMapLean(const YAML::Node & displays)
{
  if (!displays || !displays.IsSequence()) {
    return std::nullopt;
  }
  for (const YAML::Node & display : displays) {
    if (!display.IsMap() || !display["type"] || !display["type"].IsScalar() ||
      display["type"].Scalar() != "mapviz_plugins/tile_map")
    {
      continue;
    }
    const YAML::Node config = display["config"];
    if (!config || !config.IsMap()) {
      continue;
    }
    const YAML::Node render_25d = config["render_25d"];
    if (!render_25d || !render_25d.IsMap()) {
      continue;
    }
    if (const std::optional<double> lean = Number(render_25d["lean"])) {
      return lean;
    }
  }
  return std::nullopt;
}
}  // namespace

void LeanMatrix(const tf2::Vector3 & up, double lean, double matrix[16])
{
  // Column major: x' = x + up.x * lean * z, y' = y + up.y * lean * z, and
  // z' = DEPTH_PER_METER * z, which mapviz's projection turns into a smaller
  // depth (nearer) the higher the point.
  const double values[16] = {
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    up.x() * lean, up.y() * lean, DEPTH_PER_METER, 0.0,
    0.0, 0.0, 0.0, 1.0};
  std::copy(values, values + 16, matrix);
}

bool ScreenUp(const double projection[16], const double modelview[16], tf2::Vector3 * up)
{
  // A point's screen y is row 1 of projection * modelview applied to it, so
  // up on the screen is along that row's x and y in the drawn frame.  The
  // canvas keeps pixels square, so that is also the direction drawn straight
  // up.
  auto row1 = [&projection, &modelview](int column) {
      double sum = 0.0;
      for (int k = 0; k < 4; ++k) {
        sum += projection[k * 4 + 1] * modelview[column * 4 + k];
      }
      return sum;
    };
  tf2::Vector3 direction(row1(0), row1(1), 0.0);
  if (!(direction.length() >= 1e-9)) {
    return false;
  }
  *up = direction.normalized();
  return true;
}

bool CurrentScreenUp(tf2::Vector3 * up)
{
  GLdouble projection[16];
  GLdouble modelview[16];
  glGetDoublev(GL_PROJECTION_MATRIX, projection);
  glGetDoublev(GL_MODELVIEW_MATRIX, modelview);
  return ScreenUp(projection, modelview, up);
}

double LeanFromConfig(const YAML::Node & doc)
{
  std::optional<double> lean;
  if (doc && doc.IsMap()) {
    lean = Number(doc["lean_25d"]);
    if (!lean && !doc["lean_25d"]) {
      lean = LegacyTileMapLean(doc["displays"]);
    }
  }
  return std::clamp(lean.value_or(DEFAULT_LEAN), 0.0, MAX_LEAN);
}
}  // namespace mapviz
