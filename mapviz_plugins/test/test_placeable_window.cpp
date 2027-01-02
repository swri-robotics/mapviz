// *****************************************************************************
//
// Copyright (c) 2027, Southwest Research Institute® (SwRI®)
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
#include <QCursor>
#include <QEvent>
#include <QMouseEvent>
#include <QOpenGLWidget>
#include <QPoint>
#include <QPointF>
#include <QRect>
#include <QSize>
#include <QWidget>
#include <Qt>

#include <cstdlib>
#include <initializer_list>
#include <ostream>
#include <string>
#include <vector>

#include <mapviz_plugins/placeable_window_proxy.hpp>
#include <mapviz_plugins/speedometer_plugin.hpp>

// Dragging and resizing the windows that some displays have on the canvas.  See
// test_override_cursor.cpp for giving the mouse's cursor back.

// So that a failed check says which rectangle it got.
void PrintTo(const QRect & rect, std::ostream * os)
{
  *os << rect.width() << "x" << rect.height() << " at (" << rect.x() << ", " << rect.y() << ")";
}

namespace
{
/// Stands in for the map.  It counts the mouse events that it gets, which are
/// those that the window over it didn't take.
template<typename WidgetT>
class Canvas : public WidgetT
{
public:
  Canvas() {this->resize(400, 300);}

  /// Returns whether the event reached the map.
  bool Send(
    QEvent::Type type, const QPointF & position, Qt::MouseButton button = Qt::LeftButton)
  {
    const int before = count_;
    const bool is_move = type == QEvent::MouseMove;
    QMouseEvent event(
      type, position, position, is_move ? Qt::NoButton : button,
      type == QEvent::MouseButtonRelease ? Qt::NoButton : button, Qt::NoModifier);
    QApplication::sendEvent(this, &event);
    return count_ != before;
  }

  void Drag(const QPointF & from, const QPointF & to)
  {
    Send(QEvent::MouseButtonPress, from);
    Send(QEvent::MouseMove, to);
    Send(QEvent::MouseButtonRelease, to);
  }

protected:
  bool event(QEvent * event) override
  {
    switch (event->type()) {
      case QEvent::MouseButtonPress:
      case QEvent::MouseButtonDblClick:
      case QEvent::MouseButtonRelease:
      case QEvent::MouseMove:
        count_++;
        return true;
      default:
        return WidgetT::event(event);
    }
  }

private:
  int count_ = 0;
};

class PlaceableWindowTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    window_.setContainer(&canvas_);
    window_.setRect(START);
  }

  const QRect START{100, 100, 100, 50};
  Canvas<QWidget> canvas_;
  mapviz_plugins::PlaceableWindowProxy window_;
};

struct Corner
{
  std::string name;
  /// Which way is out of the window.
  QPoint outward;
  Qt::CursorShape cursor;

  /// The corner of @p rect, or the one that is @p pixels inside of it.
  QPoint Of(const QRect & rect, int pixels = 0) const
  {
    return QPoint(
      outward.x() < 0 ? rect.x() + pixels : rect.x() + rect.width() - pixels,
      outward.y() < 0 ? rect.y() + pixels : rect.y() + rect.height() - pixels);
  }

  Corner Opposite() const {return {"", -outward, cursor};}

  /// @p x and @p y out of the window.
  QPoint Out(int x, int y) const {return QPoint(outward.x() * x, outward.y() * y);}
};

void PrintTo(const Corner & corner, std::ostream * os)
{
  *os << corner.name;
}

/// Whether @p a and @p b are within a pixel, as the window's sides are rounded.
bool IsNear(const QPoint & a, const QPoint & b)
{
  return std::abs(a.x() - b.x()) <= 1 && std::abs(a.y() - b.y()) <= 1;
}

class PlaceableWindowCornerTest
  : public PlaceableWindowTest, public ::testing::WithParamInterface<Corner>
{
protected:
  void TearDown() override
  {
    // The other corner never moves.
    const Corner opposite = GetParam().Opposite();
    EXPECT_TRUE(IsNear(opposite.Of(START), opposite.Of(window_.rect()))) <<
      ::testing::PrintToString(window_.rect());
  }
};
}  // namespace

TEST_F(PlaceableWindowTest, DraggingMovesTheWindow)
{
  EXPECT_FALSE(canvas_.Send(QEvent::MouseButtonPress, QPointF(150, 125)));
  EXPECT_FALSE(canvas_.Send(QEvent::MouseMove, QPointF(170, 115)));
  EXPECT_EQ(QRect(120, 90, 100, 50), window_.rect());
  EXPECT_FALSE(canvas_.Send(QEvent::MouseMove, QPointF(50, 25)));
  EXPECT_FALSE(canvas_.Send(QEvent::MouseButtonRelease, QPointF(50, 25)));
  EXPECT_EQ(QRect(0, 0, 100, 50), window_.rect());

  // It stays there afterward.
  canvas_.Send(QEvent::MouseMove, QPointF(300, 200));
  EXPECT_EQ(QRect(0, 0, 100, 50), window_.rect());
}

TEST_F(PlaceableWindowTest, TheRestOfTheCanvasBelongsToTheMap)
{
  EXPECT_TRUE(canvas_.Send(QEvent::MouseMove, QPointF(50, 50)));
  EXPECT_TRUE(canvas_.Send(QEvent::MouseButtonPress, QPointF(50, 50)));
  // Dragging the map across the window doesn't take the window along.
  canvas_.Send(QEvent::MouseMove, QPointF(150, 125));
  EXPECT_TRUE(canvas_.Send(QEvent::MouseButtonRelease, QPointF(150, 125)));
  EXPECT_EQ(START, window_.rect());
}

TEST_F(PlaceableWindowTest, OnlyTheLeftButtonDrags)
{
  // The map mustn't zoom either.
  EXPECT_FALSE(canvas_.Send(QEvent::MouseButtonPress, QPointF(150, 125), Qt::RightButton));
  canvas_.Send(QEvent::MouseMove, QPointF(160, 130), Qt::RightButton);
  canvas_.Send(QEvent::MouseButtonRelease, QPointF(160, 130), Qt::RightButton);
  EXPECT_EQ(START, window_.rect());
}

TEST_F(PlaceableWindowTest, AnotherButtonDoesNotInterruptADrag)
{
  // Shrink the window as far as it goes, so that the mouse isn't over it.
  canvas_.Send(QEvent::MouseButtonPress, QPointF(199, 149));
  canvas_.Send(QEvent::MouseMove, QPointF(50, 50));
  ASSERT_FALSE(window_.rect().contains(50, 50));

  EXPECT_FALSE(canvas_.Send(QEvent::MouseButtonPress, QPointF(50, 50), Qt::RightButton));
  canvas_.Send(QEvent::MouseButtonRelease, QPointF(50, 50), Qt::RightButton);
  canvas_.Send(QEvent::MouseMove, QPointF(199, 149));
  EXPECT_EQ(START, window_.rect());
}

TEST_F(PlaceableWindowTest, DoubleClickingDoesNotReachTheMap)
{
  // The second press of a double click is an event of its own.  The map took it
  // for a press, so moving the mouse then dragged the map from under the window.
  canvas_.Send(QEvent::MouseButtonPress, QPointF(150, 125));
  canvas_.Send(QEvent::MouseButtonRelease, QPointF(150, 125));
  EXPECT_FALSE(canvas_.Send(QEvent::MouseButtonDblClick, QPointF(150, 125)));
  EXPECT_FALSE(canvas_.Send(QEvent::MouseMove, QPointF(160, 130)));
  EXPECT_EQ(QRect(110, 105, 100, 50), window_.rect());
  EXPECT_FALSE(canvas_.Send(QEvent::MouseButtonRelease, QPointF(160, 130)));

  EXPECT_TRUE(canvas_.Send(QEvent::MouseButtonDblClick, QPointF(50, 50)));
}

TEST_F(PlaceableWindowTest, CannotBeLostOutsideTheCanvas)
{
  // Wherever it is dropped, some of it can still be dragged back.
  const std::vector<QPointF> places{
    {-500, 125}, {900, 125}, {150, -500}, {150, 800}, {-500, -500}, {900, 800}};
  for (const QPointF & outside : places) {
    window_.setRect(START);
    canvas_.Drag(QPointF(150, 125), outside);
    EXPECT_TRUE(window_.rect().intersects(canvas_.rect())) <<
      "dropped at " << outside.x() << ", " << outside.y() << ": " <<
      ::testing::PrintToString(window_.rect());
  }
}

TEST_F(PlaceableWindowTest, TheSmallestWindowCanBeMoved)
{
  const int side = mapviz_plugins::PlaceableWindowProxy::kMinSide;
  window_.setRect(QRect(100, 100, side, side));
  canvas_.Drag(QPointF(105, 105), QPointF(205, 155));
  EXPECT_EQ(QRect(200, 150, side, side), window_.rect());

  // Nor are the corners of a thin one all there is at its ends.
  window_.setRect(QRect(100, 100, side, 60));
  canvas_.Drag(QPointF(105, 102), QPointF(205, 152));
  EXPECT_EQ(QRect(200, 150, side, 60), window_.rect());
  window_.setRect(QRect(100, 100, 60, side));
  canvas_.Drag(QPointF(102, 105), QPointF(202, 155));
  EXPECT_EQ(QRect(200, 150, 60, side), window_.rect());
}

TEST_F(PlaceableWindowTest, PlacingItEndsADrag)
{
  // Such as when a config is loaded.
  canvas_.Send(QEvent::MouseButtonPress, QPointF(150, 125));
  window_.setRect(QRect(10, 20, 30, 40));
  canvas_.Send(QEvent::MouseMove, QPointF(160, 130));
  EXPECT_EQ(QRect(10, 20, 30, 40), window_.rect());
}

TEST_F(PlaceableWindowTest, OnlyWatchesItsOwnCanvas)
{
  Canvas<QWidget> other;
  window_.setContainer(&other);
  EXPECT_TRUE(canvas_.Send(QEvent::MouseButtonPress, QPointF(150, 125)));
  other.Drag(QPointF(150, 125), QPointF(160, 130));
  EXPECT_EQ(QRect(110, 105, 100, 50), window_.rect());

  window_.setContainer(nullptr);
  EXPECT_TRUE(other.Send(QEvent::MouseButtonPress, QPointF(160, 130)));
}

TEST_F(PlaceableWindowTest, AHiddenDisplayLeavesTheMouseToTheMap)
{
  Canvas<QOpenGLWidget> canvas;
  mapviz_plugins::SpeedometerPlugin speedometer;
  ASSERT_TRUE(speedometer.Initialize(&canvas));
  const QPointF on_the_dial(100, 100);
  EXPECT_FALSE(canvas.Send(QEvent::MouseMove, on_the_dial));
  speedometer.SetVisible(false);
  EXPECT_TRUE(canvas.Send(QEvent::MouseMove, on_the_dial));
  speedometer.SetVisible(true);
  EXPECT_FALSE(canvas.Send(QEvent::MouseMove, on_the_dial));
  speedometer.Shutdown();
  EXPECT_TRUE(canvas.Send(QEvent::MouseMove, on_the_dial));
}

TEST_P(PlaceableWindowCornerTest, ShowsWhichWayItResizes)
{
  canvas_.Send(QEvent::MouseMove, GetParam().Of(START, 5));
  ASSERT_NE(nullptr, QApplication::overrideCursor());
  EXPECT_EQ(GetParam().cursor, QApplication::overrideCursor()->shape());
  // The rest of the window moves it.
  canvas_.Send(QEvent::MouseMove, GetParam().Of(START, 20));
  EXPECT_EQ(Qt::SizeAllCursor, QApplication::overrideCursor()->shape());
}

TEST_P(PlaceableWindowCornerTest, KeepsItsShape)
{
  const Corner & corner = GetParam();
  const QPoint grip = corner.Of(START, 1);
  canvas_.Drag(grip, grip + corner.Out(50, 25));
  EXPECT_TRUE(IsNear(QPoint(150, 75), QPoint(window_.rect().width(), window_.rect().height()))) <<
    ::testing::PrintToString(window_.rect());

  // Dragging just one way is enough to make it larger, at every corner.
  for (const QPoint & drag : {corner.Out(40, 0), corner.Out(0, 20)}) {
    window_.setRect(START);
    canvas_.Drag(grip, grip + drag);
    EXPECT_TRUE(IsNear(QPoint(140, 70), QPoint(window_.rect().width(), window_.rect().height()))) <<
      ::testing::PrintToString(window_.rect());
  }

  window_.setRect(START);
  canvas_.Drag(grip, grip - corner.Out(50, 25));
  EXPECT_TRUE(IsNear(QPoint(50, 25), QPoint(window_.rect().width(), window_.rect().height()))) <<
    ::testing::PrintToString(window_.rect());
}

TEST_P(PlaceableWindowCornerTest, DoesNotJumpToTheMouse)
{
  // A corner can be dragged from a few pixels away.
  const QPoint grip = GetParam().Of(START, 8);
  canvas_.Drag(grip, grip);
  EXPECT_EQ(START, window_.rect());
}

TEST_P(PlaceableWindowCornerTest, DoesNotGrowAgainPastTheOtherCorner)
{
  const Corner & corner = GetParam();
  const QPoint grip = corner.Of(START, 1);
  canvas_.Drag(grip, grip - corner.Out(190, 140));
  // The smallest that leaves no side shorter than the minimum.
  const int side = mapviz_plugins::PlaceableWindowProxy::kMinSide;
  EXPECT_EQ(QSize(2 * side, side), window_.rect().size());
}

TEST_P(PlaceableWindowCornerTest, AThinWindowDoesNotVanish)
{
  // The height was just scaled along, to less than a pixel.
  const QRect thin(100, 100, 200, 10);
  window_.setRect(thin);
  const QPoint grip = GetParam().Of(thin, 1);
  canvas_.Drag(grip, grip - GetParam().Out(180, 5));
  EXPECT_EQ(thin, window_.rect());
  window_.setRect(START);
}

INSTANTIATE_TEST_SUITE_P(
  Corners, PlaceableWindowCornerTest,
  ::testing::Values(
    Corner{"TopLeft", {-1, -1}, Qt::SizeFDiagCursor},
    Corner{"TopRight", {1, -1}, Qt::SizeBDiagCursor},
    Corner{"BottomLeft", {-1, 1}, Qt::SizeBDiagCursor},
    Corner{"BottomRight", {1, 1}, Qt::SizeFDiagCursor}),
  [](const ::testing::TestParamInfo<Corner> & info) {return info.param.name;});

int main(int argc, char ** argv)
{
  // The test runs headless; see the ENV set on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
