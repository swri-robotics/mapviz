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
#ifndef MAPVIZ_PLUGINS__PLACEABLE_WINDOW_PROXY_HPP_
#define MAPVIZ_PLUGINS__PLACEABLE_WINDOW_PROXY_HPP_

#include <QObject>
#include <QRect>
#include <QPointF>
#include <QRectF>
#include <QSize>
#include <QWidget>
#include <QtGlobal>
#include <QMouseEvent>
#include <QResizeEvent>

QT_BEGIN_NAMESPACE;
QT_END_NAMESPACE;

/**
 * This object supports moving/resizing a "window" on the canvas.  It
 * should be installed as an event filter on the map canvas and be
 * given an initial rectangle.  It will watch for mouse events that
 * occur within the rectangle and move/resize the rectangle
 * accordingly.  You can listen to signals to determine when the
 * window was moved, or just use the rectangle at the start of every
 * draw.
 *
 * Since this class is designed for moving windows around the canvas,
 * it does everything in terms of pixels.
 *
 * Connect the display's VisibleChanged() signal to setVisible(), so that
 * the window of a hidden display doesn't take the mouse from the map.
 */
namespace mapviz_plugins
{
class PlaceableWindowProxy : public QObject
{
  Q_OBJECT

public:
  PlaceableWindowProxy();
  ~PlaceableWindowProxy() override;

  void setContainer(QWidget *);

  QRect rect() const;

  /// The smallest side a resize leaves the window with, in pixels.
  static constexpr int kMinSide = 10;
  /// The largest side, and the farthest a corner may be from the canvas's
  /// origin, in pixels: past anything a screen shows, and far enough from
  /// INT_MAX that QRect's arithmetic can't overflow.
  static constexpr int kMaxExtent = 1 << 16;

  /**
   * The window's rectangle from a saved place and size, each moved into
   * range: a side to [kMinSide, kMaxExtent], a corner to within kMaxExtent
   * of the origin.  A config can hold any int, and the drawing code negates
   * and divides by the size.
   */
  static QRect RectFromConfig(int x, int y, int width, int height);

Q_SIGNALS:
  void rectChanged(const QRect &);

public Q_SLOTS:
  void setRect(const QRect &);
  void setVisible(bool visible);

protected:
  bool eventFilter(QObject * object, QEvent * event) override;

  bool handleMousePress(QMouseEvent *);
  bool handleMouseRelease(QMouseEvent *);
  bool handleMouseMove(QMouseEvent *);
  bool handleResize(QResizeEvent *);

  void timerEvent(QTimerEvent *) override;

  void rectResize(int dx, int dy);
  void winResize(const QSize &);

  /**
   * The size that dragging a corner gives the window, which keeps its shape.
   *
   * @param[in] dx How far the corner was dragged out of the window horizontally.
   * @param[in] dy How far it was dragged out of the window vertically.
   * @returns A rectangle of that size, to be moved into place.
   */
  QRectF resizeHelper(double dx, double dy) const;

private:
  enum State
  {
    INACTIVE = 0,
    MOVE_ALL,
    MOVE_TOP_LEFT,
    MOVE_BOTTOM_LEFT,
    MOVE_BOTTOM_RIGHT,
    MOVE_TOP_RIGHT
  };

  QWidget * target_;
  bool visible_;

  bool has_cursor_;
  State state_;
  QRectF rect_;

  QRectF start_rect_;
  QPointF start_point_;

  int win_resize_timer_;

  State getNextState(const QPointF & pt) const;

  /// Gives the mouse its normal cursor back, if this changed it.
  void restoreCursor();
};  // class PlaceableWindowProxy
}  // namespace mapviz_plugins
#endif  // MAPVIZ_PLUGINS__PLACEABLE_WINDOW_PROXY_HPP_
