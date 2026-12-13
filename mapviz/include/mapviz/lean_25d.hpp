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

#ifndef MAPVIZ__LEAN_25D_HPP_
#define MAPVIZ__LEAN_25D_HPP_

#include <yaml-cpp/yaml.h>

#include <tf2/LinearMath/Vector3.hpp>

/**
 * Drawing in 2.5D: things keep their height in z, and are drawn with their
 * tops moved up the screen by lean * height, however the map is turned.  The
 * ground stays where it is, so every other display still lines up with it.
 * The lean is a single setting shared by every display that draws this way.
 */
namespace mapviz
{
/// The lean when none is set: a point 1 m up is drawn 0.6 m up the screen.
constexpr double DEFAULT_LEAN = 0.6;

/// The largest lean the canvas takes.
constexpr double MAX_LEAN = 2.0;

/// Depth given to each meter of height, so higher points are drawn in front.
/// It keeps heights up to 500 m inside mapviz's -0.5..0.5 depth range.
constexpr double DEPTH_PER_METER = 0.0008;

/**
 * The matrix (column major, for glMultMatrixd) that draws in 2.5D: it moves
 * each vertex lean * z up the screen, along `up` in the frame being drawn,
 * and sets its depth from z so that higher points are in front.  In this
 * view, of two points on the same line of sight the higher one is always the
 * nearer, which is what makes depth alone enough to draw them in order.
 */
void LeanMatrix(const tf2::Vector3 & up, double lean, double matrix[16]);

/**
 * Sets `up` to the direction that is up on the screen, as a unit vector in
 * the frame being drawn, from the current projection and modelview matrices
 * (column major, from glGetDoublev).  Both are needed: the canvas turns the
 * view in the projection matrix.  Returns false, leaving `up` alone, if that
 * view has no up direction.
 */
bool ScreenUp(const double projection[16], const double modelview[16], tf2::Vector3 * up);

/// ScreenUp() for the current GL matrices.  Needs the GL context.
bool CurrentScreenUp(tf2::Vector3 * up);

/**
 * The lean a config file asks for: its `lean_25d`, or else, for configs
 * from before the lean was shared, the `render_25d: lean:` of its first
 * tile_map display, or else DEFAULT_LEAN.  Values that aren't numbers are
 * skipped, and the result is clamped to 0..MAX_LEAN.
 */
double LeanFromConfig(const YAML::Node & doc);
}  // namespace mapviz

#endif  // MAPVIZ__LEAN_25D_HPP_
