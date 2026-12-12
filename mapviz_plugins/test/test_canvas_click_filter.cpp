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

#include <gtest/gtest.h>
#include <QCoreApplication>
#include <QEvent>
#include <QMouseEvent>
#include <QObject>
#include <QPointF>
#include <Qt>

#include <vector>

#include <mapviz_plugins/canvas_click_filter.hpp>

namespace
{
/// Sends mouse events through a CanvasClickFilter, as the map canvas does, and
/// records the points it reports as clicked.
class ClickFilterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    canvas_.installEventFilter(&filter_);
    QObject::connect(
      &filter_, &mapviz_plugins::CanvasClickFilter::pointClicked,
      [this](const QPointF & point) {clicks_.push_back(point);});
  }

  void Send(QEvent::Type type, Qt::MouseButton button, const QPointF & position)
  {
    // The buttons held after the event: a press adds its button, a release
    // removes it.
    if (type == QEvent::MouseButtonPress) {
      held_ |= button;
    } else {
      held_ &= ~Qt::MouseButtons(button);
    }
    QMouseEvent event(type, position, position, button, held_, Qt::NoModifier);
    QCoreApplication::sendEvent(&canvas_, &event);
  }

  void Click(Qt::MouseButton button, const QPointF & position = QPointF(10, 20))
  {
    Send(QEvent::MouseButtonPress, button, position);
    Send(QEvent::MouseButtonRelease, button, position);
  }

  QObject canvas_;
  mapviz_plugins::CanvasClickFilter filter_;
  Qt::MouseButtons held_ = Qt::NoButton;
  std::vector<QPointF> clicks_;
};
}  // namespace

TEST_F(ClickFilterTest, ReportsALeftClick)
{
  Click(Qt::LeftButton);
  ASSERT_EQ(1u, clicks_.size());
  EXPECT_EQ(QPointF(10, 20), clicks_[0]);
}

TEST_F(ClickFilterTest, IgnoresOtherButtons)
{
  // Right and middle clicks used to publish points (#1021).
  Click(Qt::RightButton);
  Click(Qt::MiddleButton);
  EXPECT_TRUE(clicks_.empty());
}

TEST_F(ClickFilterTest, IgnoresALeftDrag)
{
  // Pressing the left button to pan the map isn't a click.
  Send(QEvent::MouseButtonPress, Qt::LeftButton, QPointF(10, 20));
  Send(QEvent::MouseButtonRelease, Qt::LeftButton, QPointF(60, 20));
  EXPECT_TRUE(clicks_.empty());
}

TEST_F(ClickFilterTest, OtherButtonsDontInterruptALeftClick)
{
  Send(QEvent::MouseButtonPress, Qt::LeftButton, QPointF(10, 20));
  Click(Qt::RightButton);
  Send(QEvent::MouseButtonRelease, Qt::LeftButton, QPointF(10, 20));
  EXPECT_EQ(1u, clicks_.size());
}

TEST_F(ClickFilterTest, IgnoresALeftReleaseAfterAnotherButtonsPress)
{
  // A right press followed by a left release isn't a left click.
  Send(QEvent::MouseButtonPress, Qt::RightButton, QPointF(10, 20));
  Send(QEvent::MouseButtonRelease, Qt::LeftButton, QPointF(10, 20));
  EXPECT_TRUE(clicks_.empty());
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
