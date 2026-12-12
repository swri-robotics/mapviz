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

#include "mapviz_plugins/canvas_click_filter.hpp"

#include <QMouseEvent>
#include <QLineF>
#include <QDateTime>
#include <QEvent>
#include <QPointF>
#include <Qt>

#include <mapviz/qt_mouse_event_compat.hpp>

namespace mapviz_plugins
{
CanvasClickFilter::CanvasClickFilter()
: QObject()
  , is_mouse_down_(false)
  , max_ms_(Q_INT64_C(500))
  , max_distance_(2.0)
{}

void CanvasClickFilter::setMaxClickTime(qint64 max_ms)
{
  max_ms_ = max_ms;
}

void CanvasClickFilter::setMaxClickMovement(qreal max_distance)
{
  max_distance_ = max_distance;
}

bool CanvasClickFilter::eventFilter(QObject * /*object*/, QEvent * event)
{
  // Only the left button clicks; the others pan and zoom the map.
  if (event->type() != QEvent::MouseButtonPress && event->type() != QEvent::MouseButtonRelease) {
    return false;
  }
  QMouseEvent * me = dynamic_cast<QMouseEvent *>(event);
  if (me == nullptr || me->button() != Qt::LeftButton) {
    return false;
  }

  if (event->type() == QEvent::MouseButtonPress) {
    is_mouse_down_ = true;
    mouse_down_pos_ = mapviz::MouseEventPosition(me);
    mouse_down_time_ = QDateTime::currentMSecsSinceEpoch();
  } else {
    if (is_mouse_down_) {
      const QPointF mouse_position = mapviz::MouseEventPosition(me);

      qreal distance = QLineF(mouse_down_pos_, mouse_position).length();
      qint64 msecsDiff = QDateTime::currentMSecsSinceEpoch() - mouse_down_time_;

      // Only fire the event if the mouse has moved less than the maximum distance
      // and was held for shorter than the maximum time..  This prevents click
      // events from being fired if the user is dragging the mouse across the map
      // or just holding the cursor in place.
      if (msecsDiff < max_ms_ && distance <= max_distance_) {
        Q_EMIT pointClicked(mouse_position);
      }
    }
    is_mouse_down_ = false;
  }
  return false;
}
}   // namespace mapviz_plugins
