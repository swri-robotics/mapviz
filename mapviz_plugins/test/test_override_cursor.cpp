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
#include <QEvent>
#include <QMouseEvent>
#include <QPointF>
#include <QRect>
#include <QWidget>
#include <Qt>

#include <initializer_list>
#include <memory>
#include <string>

#include <mapviz_plugins/placeable_window_proxy.hpp>
#ifdef MAPVIZ_PLUGINS_HAVE_MOVE_BASE
#include <QPushButton>
#include <QString>

#include <mapviz_plugins/move_base_plugin.hpp>
#endif

// Removing a display must give the cursor back, whatever it was doing.

namespace
{
void SendMouse(QWidget & widget, QEvent::Type type, const QPointF & position)
{
  const Qt::MouseButton button = type == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton;
  const Qt::MouseButtons buttons = type == QEvent::MouseButtonRelease ?
    Qt::MouseButtons() : Qt::MouseButtons(Qt::LeftButton);
  QMouseEvent event(type, position, position, button, buttons, Qt::NoModifier);
  QApplication::sendEvent(&widget, &event);
}

void Send(QWidget & widget, QEvent::Type type)
{
  QEvent event(type);
  QApplication::sendEvent(&widget, &event);
}

class OverrideCursorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_EQ(QApplication::overrideCursor(), nullptr);
  }

  void TearDown() override
  {
    // Don't let one test's leftover cursor fail the next.
    while (QApplication::overrideCursor() != nullptr) {
      QApplication::restoreOverrideCursor();
    }
  }
};

class PlaceableWindowCursorTest : public OverrideCursorTest
{
protected:
  void SetUp() override
  {
    OverrideCursorTest::SetUp();
    container_.resize(400, 300);
    proxy_ = std::make_unique<mapviz_plugins::PlaceableWindowProxy>();
    proxy_->setContainer(&container_);
    proxy_->setRect(QRect(100, 100, 100, 100));
  }

  QWidget container_;
  std::unique_ptr<mapviz_plugins::PlaceableWindowProxy> proxy_;
};
}  // namespace

TEST_F(PlaceableWindowCursorTest, HoveringSetsTheCursorAndLeavingRestoresIt)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  EXPECT_NE(QApplication::overrideCursor(), nullptr);
  SendMouse(container_, QEvent::MouseMove, QPointF(10, 10));
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

TEST_F(PlaceableWindowCursorTest, LeavingTheCanvasRestoresTheCursor)
{
  // The canvas gets no mouse move outside the window when the mouse goes
  // straight from there to another widget (#1230).
  for (const QEvent::Type type : {QEvent::Leave, QEvent::Hide}) {
    SCOPED_TRACE(type);
    SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
    ASSERT_NE(QApplication::overrideCursor(), nullptr);
    Send(container_, type);
    EXPECT_EQ(QApplication::overrideCursor(), nullptr);
  }

  // Only its own cursor is restored.
  QApplication::setOverrideCursor(Qt::WaitCursor);
  Send(container_, QEvent::Leave);
  EXPECT_NE(QApplication::overrideCursor(), nullptr);
}

TEST_F(PlaceableWindowCursorTest, DraggingOffTheCanvasKeepsTheCursorUntilTheRelease)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  SendMouse(container_, QEvent::MouseButtonPress, QPointF(150, 150));
  Send(container_, QEvent::Leave);
  EXPECT_NE(QApplication::overrideCursor(), nullptr);
  SendMouse(container_, QEvent::MouseMove, QPointF(450, 150));
  // The window stops with the mouse at the edge of the canvas.
  EXPECT_EQ(QRect(349, 100, 100, 100), proxy_->rect());
  EXPECT_NE(QApplication::overrideCursor(), nullptr);
  SendMouse(container_, QEvent::MouseButtonRelease, QPointF(450, 150));
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

TEST_F(PlaceableWindowCursorTest, DraggingWithinTheCanvasKeepsTheCursorAfterTheRelease)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  SendMouse(container_, QEvent::MouseButtonPress, QPointF(150, 150));
  SendMouse(container_, QEvent::MouseMove, QPointF(160, 160));
  SendMouse(container_, QEvent::MouseButtonRelease, QPointF(160, 160));
  // The mouse is still over the window.
  EXPECT_NE(QApplication::overrideCursor(), nullptr);
}

TEST_F(PlaceableWindowCursorTest, HidingTheCanvasMidDragEndsTheDrag)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  SendMouse(container_, QEvent::MouseButtonPress, QPointF(150, 150));
  Send(container_, QEvent::Hide);
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
  SendMouse(container_, QEvent::MouseMove, QPointF(300, 250));
  EXPECT_EQ(QRect(100, 100, 100, 100), proxy_->rect());
}

TEST_F(PlaceableWindowCursorTest, RemovingTheWindowWhileHoveringRestoresTheCursor)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  ASSERT_NE(QApplication::overrideCursor(), nullptr);
  proxy_.reset();
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

TEST_F(PlaceableWindowCursorTest, RemovingTheWindowMidDragRestoresTheCursor)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  SendMouse(container_, QEvent::MouseButtonPress, QPointF(150, 150));
  SendMouse(container_, QEvent::MouseMove, QPointF(160, 160));
  ASSERT_NE(QApplication::overrideCursor(), nullptr);
  proxy_.reset();
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

TEST_F(PlaceableWindowCursorTest, HidingTheWindowWhileHoveringRestoresTheCursor)
{
  SendMouse(container_, QEvent::MouseMove, QPointF(150, 150));
  ASSERT_NE(QApplication::overrideCursor(), nullptr);
  proxy_->setVisible(false);
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
  proxy_.reset();
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

#ifdef MAPVIZ_PLUGINS_HAVE_MOVE_BASE
namespace
{
class MoveBaseCursorTest : public OverrideCursorTest
{
protected:
  void SetUp() override
  {
    OverrideCursorTest::SetUp();
    plugin_ = std::make_unique<mapviz_plugins::MoveBasePlugin>();
    // The plugin's widget isn't parented until GetConfigWidget(); give it a
    // parent so it outlives the plugin, as it does in mapviz.
    plugin_->GetConfigWidget(&parent_);
    initial_ = parent_.findChild<QPushButton *>(QString("pushButtonInitialPose"));
    goal_ = parent_.findChild<QPushButton *>(QString("pushButtonGoalPose"));
    ASSERT_NE(initial_, nullptr);
    ASSERT_NE(goal_, nullptr);
  }

  QWidget parent_;
  std::unique_ptr<mapviz_plugins::MoveBasePlugin> plugin_;
  QPushButton * initial_ = nullptr;
  QPushButton * goal_ = nullptr;
};
}  // namespace

TEST_F(MoveBaseCursorTest, PlacingAPoseSetsTheCursorUntilTheButtonIsReleased)
{
  goal_->setChecked(true);
  EXPECT_NE(QApplication::overrideCursor(), nullptr);
  goal_->setChecked(false);
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

TEST_F(MoveBaseCursorTest, SwitchingBetweenPosesKeepsOneCursor)
{
  initial_->setChecked(true);
  goal_->setChecked(true);
  EXPECT_FALSE(initial_->isChecked());
  initial_->setChecked(true);
  EXPECT_FALSE(goal_->isChecked());
  initial_->setChecked(false);
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}

TEST_F(MoveBaseCursorTest, RemovingTheDisplayWhilePlacingRestoresTheCursor)
{
  goal_->setChecked(true);
  ASSERT_NE(QApplication::overrideCursor(), nullptr);
  plugin_.reset();
  EXPECT_EQ(QApplication::overrideCursor(), nullptr);
}
#endif

int main(int argc, char ** argv)
{
  // The test runs headless; see the ENV set on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
