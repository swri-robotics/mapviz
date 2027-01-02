// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/placeable_window_proxy.hpp>

#include <QApplication>
#include <QCursor>
#include <QEvent>
#include <QMouseEvent>
#include <QResizeEvent>
#include <QTimerEvent>
#include <QWidget>
#include <Qt>

#include <algorithm>
#include <cmath>

#include <mapviz/qt_mouse_event_compat.hpp>

namespace mapviz_plugins
{
PlaceableWindowProxy::PlaceableWindowProxy()
: QObject()
  , target_(nullptr)
  , visible_(true)
  , has_cursor_(false)
  , state_(INACTIVE)
  , win_resize_timer_(-1)
{
}

PlaceableWindowProxy::~PlaceableWindowProxy()
{
  if (target_) {
    target_->removeEventFilter(this);
  }
  // A display removed mid-drag, or with the mouse over its window, would
  // otherwise leave the cursor changed for the rest of the session.
  restoreCursor();
}

void PlaceableWindowProxy::setContainer(QWidget * target)
{
  if (target_) {
    target_->removeEventFilter(this);
  }

  target_ = target;

  if (target_) {
    target_->installEventFilter(this);
  }
}

QRect PlaceableWindowProxy::rect() const
{
  return rect_.toRect();
}

QRect PlaceableWindowProxy::RectFromConfig(int x, int y, int width, int height)
{
  return QRect(
    std::clamp(x, -kMaxExtent, kMaxExtent),
    std::clamp(y, -kMaxExtent, kMaxExtent),
    std::clamp(width, kMinSide, kMaxExtent),
    std::clamp(height, kMinSide, kMaxExtent));
}

void PlaceableWindowProxy::setRect(const QRect & rect)
{
  rect_ = QRectF(rect);
  state_ = INACTIVE;
}

void PlaceableWindowProxy::setVisible(bool visible)
{
  if (visible == visible_) {
    return;
  }

  visible_ = visible;

  if (!visible_) {
    // The cursor is also set while merely hovering over the window.
    restoreCursor();
    state_ = INACTIVE;
  }
}

void PlaceableWindowProxy::restoreCursor()
{
  if (has_cursor_) {
    QApplication::restoreOverrideCursor();
    has_cursor_ = false;
  }
}

bool PlaceableWindowProxy::eventFilter(QObject *, QEvent * event)
{
  // This should never happen, but doesn't hurt to be defensive.
  if (!target_) {
    return false;
  }

  if (!visible_) {
    return false;
  }

  switch (event->type()) {
    case QEvent::MouseButtonPress:
    // This comes in place of the second press.
    case QEvent::MouseButtonDblClick:
      return handleMousePress(dynamic_cast<QMouseEvent *>(event));
    case QEvent::MouseButtonRelease:
      return handleMouseRelease(dynamic_cast<QMouseEvent *>(event));
    case QEvent::MouseMove:
      return handleMouseMove(dynamic_cast<QMouseEvent *>(event));
    case QEvent::Resize:
      return handleResize(dynamic_cast<QResizeEvent *>(event));
    case QEvent::Leave:
      // No mouse move outside the window follows.  A drag goes on past the
      // edge of the canvas, though, until the button is released.
      if (state_ == INACTIVE) {
        restoreCursor();
      }
      return false;
    case QEvent::Hide:
      restoreCursor();
      state_ = INACTIVE;
      return false;
    default:
      return false;
  }
}

bool PlaceableWindowProxy::handleMousePress(QMouseEvent * event)
{
  if (!visible_) {
    return false;
  }

  if (state_ != INACTIVE) {
    // We're already doing something, so we don't want to enter
    // another state.  But we also don't want someone else to start
    // doing something, so we filter out the press.  The mouse may be
    // outside the rect, if that is as small as it gets.
    return true;
  }

  const QPointF mouse_position = mapviz::MouseEventPosition(event);
  if (!rect_.contains(mouse_position)) {
    // We don't care about anything outside the rect.
    return false;
  }

  if (event->button() == Qt::LeftButton) {
    start_rect_ = rect_;
    start_point_ = mouse_position;
    state_ = getNextState(mouse_position);
    return true;
  }

  // Event if we're not doing anything, we want to present a
  // consistent interface that says "this region is belongs to me", so
  // we filter out events.
  return true;
}

bool PlaceableWindowProxy::handleMouseRelease(QMouseEvent * event)
{
  if (!visible_) {
    return false;
  }

  if (state_ == INACTIVE) {
    return false;
  }

  if (event->button() == Qt::LeftButton) {
    state_ = INACTIVE;
    // The mouse may have left the canvas during the drag.
    if (!target_->rect().contains(mapviz::MouseEventPosition(event).toPoint())) {
      restoreCursor();
    }
    return true;
  }

  return false;
}

bool PlaceableWindowProxy::handleMouseMove(QMouseEvent * event)
{
  if (!visible_) {
    return false;
  }

  if (state_ == INACTIVE) {
    const QPointF mouse_position = mapviz::MouseEventPosition(event);
    if (!rect_.contains(mouse_position)) {
      restoreCursor();
      return false;
    }

    // The mouse cursor is over the rect, so we're going to change the
    // cursor to indicate the state the user would enter by clicking.

    Qt::CursorShape shape;
    switch (getNextState(mouse_position)) {
      case MOVE_TOP_LEFT:
      case MOVE_BOTTOM_RIGHT:
        shape = Qt::SizeFDiagCursor;
        break;
      case MOVE_TOP_RIGHT:
      case MOVE_BOTTOM_LEFT:
        shape = Qt::SizeBDiagCursor;
        break;
      default:
        shape = Qt::SizeAllCursor;
    }

    if (has_cursor_) {
      QApplication::changeOverrideCursor(QCursor(shape));
    } else {
      QApplication::setOverrideCursor(QCursor(shape));
      has_cursor_ = true;
    }

    return true;
  }

  // Keep to the canvas, so that the window can't be dropped where the mouse
  // can't get it back.
  const QPointF mouse_position = mapviz::MouseEventPosition(event);
  const QPointF moved = QPointF(
    std::clamp(mouse_position.x(), 0.0, std::max(0.0, target_->width() - 1.0)),
    std::clamp(mouse_position.y(), 0.0, std::max(0.0, target_->height() - 1.0))) - start_point_;

  switch (state_) {
    case MOVE_ALL:
      rect_ = start_rect_.translated(moved);
      break;
    case MOVE_TOP_LEFT:
      rect_ = resizeHelper(-moved.x(), -moved.y());
      rect_.moveBottomRight(start_rect_.bottomRight());
      break;
    case MOVE_BOTTOM_LEFT:
      rect_ = resizeHelper(-moved.x(), moved.y());
      rect_.moveTopRight(start_rect_.topRight());
      break;
    case MOVE_BOTTOM_RIGHT:
      rect_ = resizeHelper(moved.x(), moved.y());
      rect_.moveTopLeft(start_rect_.topLeft());
      break;
    case MOVE_TOP_RIGHT:
      rect_ = resizeHelper(moved.x(), -moved.y());
      rect_.moveBottomLeft(start_rect_.bottomLeft());
      break;
    default:
      qWarning("Unhandled state in PlaceableWindowProxy: %d", state_);
  }

  return true;
}

QRectF PlaceableWindowProxy::resizeHelper(double dx, double dy) const
{
  // Nothing can be dragged without a width and a height, so neither is zero.
  const double width = start_rect_.width();
  const double height = start_rect_.height();
  // The side that grew the most decides, and the other one follows.  Past the
  // opposite corner this is negative.
  const double scale = std::max(
    {(width + dx) / width, (height + dy) / height, kMinSide / std::min(width, height)});
  return QRectF(0, 0, width * scale, height * scale);
}

bool PlaceableWindowProxy::handleResize([[maybe_unused]] QResizeEvent * event)
{
  // We always want to pass the resize event along to other widgets.
  return false;
}

void PlaceableWindowProxy::timerEvent(QTimerEvent * event)
{
  if (event->timerId() == win_resize_timer_) {
    killTimer(win_resize_timer_);
    win_resize_timer_ = -1;
    if (target_) {
      winResize(target_->size());
    }
  }
}

void PlaceableWindowProxy::rectResize(int /*dx*/, int /*dy*/)
{
}

void PlaceableWindowProxy::winResize(const QSize & /*size*/)
{
}

PlaceableWindowProxy::State PlaceableWindowProxy::getNextState(
  const QPointF & pt) const
{
  if (!rect_.contains(pt)) {
    return INACTIVE;
  }

  // Leave room between the corners of a small window, to move it by.
  const double threshold_x = std::min(10.0, rect_.width() / 3.0);
  const double threshold_y = std::min(10.0, rect_.height() / 3.0);
  bool near_left = std::fabs(pt.x() - rect_.left()) < threshold_x;
  bool near_top = std::fabs(pt.y() - rect_.top()) < threshold_y;
  bool near_right = std::fabs(rect_.right() - pt.x()) < threshold_x;
  bool near_bottom = std::fabs(rect_.bottom() - pt.y()) < threshold_y;

  if (near_top && near_left) {
    return MOVE_TOP_LEFT;
  } else if (near_top && near_right) {
    return MOVE_TOP_RIGHT;
  } else if (near_bottom && near_left) {
    return MOVE_BOTTOM_LEFT;
  } else if (near_bottom && near_right) {
    return MOVE_BOTTOM_RIGHT;
  } else {
    return MOVE_ALL;
  }
}
}  // namespace mapviz_plugins
