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
#include <QApplication>
#include <QObject>

#include <limits>
#include <string>
#include <vector>

#include <mapviz/lean_25d.hpp>
#include <mapviz/map_canvas.hpp>

// The canvas holds the one 2.5D lean that every display drawn in 2.5D uses.

class MapCanvasLeanTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    QObject::connect(
      &canvas_, &mapviz::MapCanvas::LeanChanged,
      [this](double lean) {changes_.push_back(lean);});
  }

  mapviz::MapCanvas canvas_;
  std::vector<double> changes_;
};

TEST_F(MapCanvasLeanTest, StartsAtTheDefault)
{
  EXPECT_DOUBLE_EQ(mapviz::DEFAULT_LEAN, canvas_.Lean());
}

TEST_F(MapCanvasLeanTest, SignalsEachChangeOnce)
{
  canvas_.SetLean(1.2);
  canvas_.SetLean(1.2);
  EXPECT_DOUBLE_EQ(1.2, canvas_.Lean());
  ASSERT_EQ(1u, changes_.size());
  EXPECT_DOUBLE_EQ(1.2, changes_[0]);
}

TEST_F(MapCanvasLeanTest, ClampsToTheRange)
{
  canvas_.SetLean(-0.5);
  EXPECT_DOUBLE_EQ(0.0, canvas_.Lean());
  canvas_.SetLean(9.0);
  EXPECT_DOUBLE_EQ(mapviz::MAX_LEAN, canvas_.Lean());
  EXPECT_EQ(2u, changes_.size());
}

TEST_F(MapCanvasLeanTest, IgnoresValuesThatArentFinite)
{
  canvas_.SetLean(std::numeric_limits<double>::quiet_NaN());
  canvas_.SetLean(std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(mapviz::DEFAULT_LEAN, canvas_.Lean());
  EXPECT_TRUE(changes_.empty());
}

int main(int argc, char ** argv)
{
  // The canvas is a widget, so a QApplication has to exist first.  The test
  // runs headless; see the ENV set on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
