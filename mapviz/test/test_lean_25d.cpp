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
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <string>

#include <mapviz/lean_25d.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace
{
// Row r, column c of a column-major matrix applied to (x, y, z, 1).
double Apply(const double m[16], double x, double y, double z, int row)
{
  return m[row] * x + m[4 + row] * y + m[8 + row] * z + m[12 + row];
}
}  // namespace

TEST(Lean25d, LeansAndSortsByTheMatrix)
{
  // The matrix moves a vertex lean * z up the screen and gives higher points
  // a smaller depth, so turning the map or changing the lean needs no new
  // triangles.
  double m[16];
  mapviz::LeanMatrix(tf2::Vector3(0.6, 0.8, 0.0), 0.5, m);
  EXPECT_DOUBLE_EQ(3.0 + 0.6 * 0.5 * 10.0, Apply(m, 3.0, 4.0, 10.0, 0));
  EXPECT_DOUBLE_EQ(4.0 + 0.8 * 0.5 * 10.0, Apply(m, 3.0, 4.0, 10.0, 1));
  // mapviz's projection maps larger eye z to smaller (nearer) depth.
  EXPECT_GT(Apply(m, 0.0, 0.0, 20.0, 2), Apply(m, 0.0, 0.0, 10.0, 2));
  // Within mapviz's -0.5..0.5 depth range for heights up to 500 m.
  EXPECT_LT(Apply(m, 0.0, 0.0, 500.0, 2), 0.5);
}

TEST(Lean25d, NoLeanLeavesTheGroundPlaneAlone)
{
  double m[16];
  mapviz::LeanMatrix(tf2::Vector3(0.0, 1.0, 0.0), 0.0, m);
  EXPECT_DOUBLE_EQ(3.0, Apply(m, 3.0, 4.0, 10.0, 0));
  EXPECT_DOUBLE_EQ(4.0, Apply(m, 3.0, 4.0, 10.0, 1));
}

namespace
{
const double kIdentity[16] = {
  1.0, 0.0, 0.0, 0.0,
  0.0, 1.0, 0.0, 0.0,
  0.0, 0.0, 1.0, 0.0,
  0.0, 0.0, 0.0, 1.0};
}  // namespace

TEST(Lean25d, ScreenUpOfAnUnturnedView)
{
  tf2::Vector3 up;
  ASSERT_TRUE(mapviz::ScreenUp(kIdentity, kIdentity, &up));
  EXPECT_NEAR(0.0, up.x(), 1e-12);
  EXPECT_NEAR(1.0, up.y(), 1e-12);
}

TEST(Lean25d, ScreenUpFollowsAScaledTurnedView)
{
  // Turned 90 degrees counterclockwise and scaled by 3: eye y = 3 * x, so up
  // on the screen is +x in the drawn frame, still as a unit vector.
  const double modelview[16] = {
    0.0, 3.0, 0.0, 0.0,
    -3.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    5.0, 7.0, 0.0, 1.0};
  tf2::Vector3 up;
  ASSERT_TRUE(mapviz::ScreenUp(kIdentity, modelview, &up));
  EXPECT_NEAR(1.0, up.x(), 1e-12);
  EXPECT_NEAR(0.0, up.y(), 1e-12);
  EXPECT_DOUBLE_EQ(0.0, up.z());
}

TEST(Lean25d, ScreenUpFollowsAViewTurnedInTheProjection)
{
  // The canvas turns the view in the projection matrix, after glOrtho's
  // scaling, and leaves the modelview alone.  A point's screen y is then
  // sy * (sin(angle) * x + cos(angle) * y), so up is (sin(angle), cos(angle)).
  const double angle = -150.0 * M_PI / 180.0;
  const double sx = 0.02;
  const double sy = 0.03;
  // projection = ortho scale * rotation(angle), column major.
  const double projection[16] = {
    sx * std::cos(angle), sy * std::sin(angle), 0.0, 0.0,
    -sx * std::sin(angle), sy * std::cos(angle), 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0};
  tf2::Vector3 up;
  ASSERT_TRUE(mapviz::ScreenUp(projection, kIdentity, &up));
  EXPECT_NEAR(std::sin(angle), up.x(), 1e-12);
  EXPECT_NEAR(std::cos(angle), up.y(), 1e-12);
  // Ignoring the projection, as before, leaned the other way here.
  tf2::Vector3 modelview_only;
  ASSERT_TRUE(mapviz::ScreenUp(kIdentity, kIdentity, &modelview_only));
  EXPECT_LT(up.dot(modelview_only), 0.0);
}

TEST(Lean25d, ScreenUpRefusesAViewWithNoUp)
{
  const double flat[16] = {
    1.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0};
  tf2::Vector3 up(9.0, 9.0, 9.0);
  EXPECT_FALSE(mapviz::ScreenUp(kIdentity, flat, &up));
  EXPECT_DOUBLE_EQ(9.0, up.x());

  const double broken[16] = {
    1.0, NAN, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0};
  EXPECT_FALSE(mapviz::ScreenUp(kIdentity, broken, &up));
}

TEST(Lean25d, ConfigLeanIsReadAndClamped)
{
  EXPECT_DOUBLE_EQ(1.2, mapviz::LeanFromConfig(YAML::Load("lean_25d: 1.2")));
  EXPECT_DOUBLE_EQ(0.0, mapviz::LeanFromConfig(YAML::Load("lean_25d: 0")));
  EXPECT_DOUBLE_EQ(mapviz::MAX_LEAN, mapviz::LeanFromConfig(YAML::Load("lean_25d: 7")));
  EXPECT_DOUBLE_EQ(0.0, mapviz::LeanFromConfig(YAML::Load("lean_25d: -1")));
}

TEST(Lean25d, ConfigWithoutALeanGetsTheDefault)
{
  EXPECT_DOUBLE_EQ(mapviz::DEFAULT_LEAN, mapviz::LeanFromConfig(YAML::Node()));
  EXPECT_DOUBLE_EQ(mapviz::DEFAULT_LEAN, mapviz::LeanFromConfig(YAML::Load("fixed_frame: map")));
  EXPECT_DOUBLE_EQ(mapviz::DEFAULT_LEAN, mapviz::LeanFromConfig(YAML::Load("[1, 2]")));
}

TEST(Lean25d, BadConfigLeanGetsTheDefault)
{
  // A bad lean_25d doesn't fall back to an old tile_map lean either: the
  // file is from after the lean was shared.
  const char * configs[] = {
    "lean_25d: abc\n"
    "displays:\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: {lean: 1.5}}\n",
    "lean_25d: .nan\n",
    "lean_25d: [1]\n",
  };
  for (const char * config : configs) {
    EXPECT_DOUBLE_EQ(mapviz::DEFAULT_LEAN, mapviz::LeanFromConfig(YAML::Load(config))) << config;
  }
}

TEST(Lean25d, OldConfigsTakeTheLeanFromTheirTileMap)
{
  // Before the lean was shared, it was a tile_map setting.
  const char config[] =
    "displays:\n"
    "  - type: mapviz_plugins/robot_model\n"
    "    config: {render_25d: {lean: 0.1}}\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {source: OpenStreetMap}\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: {enabled: true, lean: 0.9}}\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: {lean: 1.8}}\n";
  EXPECT_DOUBLE_EQ(0.9, mapviz::LeanFromConfig(YAML::Load(config)));
}

TEST(Lean25d, SharedLeanWinsOverAnOldTileMapLean)
{
  const char config[] =
    "lean_25d: 0.3\n"
    "displays:\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: {lean: 0.9}}\n";
  EXPECT_DOUBLE_EQ(0.3, mapviz::LeanFromConfig(YAML::Load(config)));
}

TEST(Lean25d, OddDisplaysAreSkipped)
{
  const char config[] =
    "displays:\n"
    "  - just a string\n"
    "  - type: [mapviz_plugins/tile_map]\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: [1, 2]\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: true}\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: {lean: high}}\n"
    "  - type: mapviz_plugins/tile_map\n"
    "    config: {render_25d: {lean: 1.1}}\n";
  EXPECT_DOUBLE_EQ(1.1, mapviz::LeanFromConfig(YAML::Load(config)));
  EXPECT_DOUBLE_EQ(
    mapviz::DEFAULT_LEAN, mapviz::LeanFromConfig(YAML::Load("displays: {a: 1}")));
}
