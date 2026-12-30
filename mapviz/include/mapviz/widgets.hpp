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

#ifndef MAPVIZ__WIDGETS_HPP_
#define MAPVIZ__WIDGETS_HPP_

// QT libraries
#include <QApplication>
#include <QFont>
#include <QFontMetrics>
#include <QWidget>
#include <QListWidget>
#include <QListWidgetItem>
#include <QLabel>
#include <QMouseEvent>
#include <QDropEvent>
#include <QPainter>
#include <QPixmap>
#include <QCursor>
#include <QDrag>
#include <QMimeData>
#include <QModelIndexList>
#include <QPersistentModelIndex>
#include <QPoint>
#include <QRect>
#include <QtGlobal>

#include <algorithm>
#include <cmath>
#include <vector>

namespace mapviz
{
class PluginConfigList : public QListWidget
{
  Q_OBJECT

public:
  explicit PluginConfigList(QWidget * parent = nullptr)
  : QListWidget(parent) {}
  PluginConfigList() = default;

  /// Moves @p item to the place given as in an add_mapviz_display request: 1
  /// is first and 2 is second, -1 is last and -2 is second to last, and 0
  /// leaves it where it is.  A place past either end is that end.
  void SetDrawOrder(const QListWidgetItem * item, int draw_order)
  {
    const int from = row(item);
    if (from < 0 || draw_order == 0) {
      return;
    }
    const int to = std::clamp(
      draw_order > 0 ? draw_order - 1 : count() + draw_order, 0, count() - 1);
    if (to != from) {
      // The model takes the row to put it before, while it is still in place.
      model()->moveRow(QModelIndex(), from, QModelIndex(), to > from ? to + 1 : to);
    }
  }

Q_SIGNALS:
  void ItemsMoved();

protected:
  // QListWidget's own drag and drop moves the rows that are selected when the
  // drop lands.  When none are, as after a display is removed or a config is
  // loaded during the drag, it inserts copies of the dragged rows instead, and
  // a copy has no display behind it.  It can also delete the selected rows
  // once the drag ends.  So the list runs the drag itself: the drop moves the
  // rows that were dragged, and nothing is inserted or deleted.
  void startDrag(Qt::DropActions supported_actions) override
  {
    const QModelIndexList indexes = selectedIndexes();
    if (indexes.isEmpty() || !(supported_actions & Qt::MoveAction)) {
      return;
    }
    QMimeData * data = model()->mimeData(indexes);
    if (data == nullptr) {
      return;
    }

    dragged_rows_.assign(indexes.begin(), indexes.end());
    auto * drag = new QDrag(this);
    drag->setMimeData(data);
    const QRect rect = visualRect(indexes.front());
    drag->setPixmap(viewport()->grab(rect));
    drag->setHotSpot(viewport()->mapFromGlobal(QCursor::pos()) - rect.topLeft());
    drag->exec(Qt::MoveAction, Qt::MoveAction);
    dragged_rows_.clear();
  }

  void dropEvent(QDropEvent * event) override
  {
#if QT_VERSION >= 0x060000
    MoveDraggedRows(DropRow(event->position().toPoint()));
#else
    MoveDraggedRows(DropRow(event->pos()));
#endif

    event->setDropAction(Qt::MoveAction);
    event->accept();
    stopAutoScroll();
    setState(NoState);
    viewport()->update();

    Q_EMIT ItemsMoved();
  }

  // The rows being dragged, kept from the start of the drag so that the drop
  // moves them even if the selection changes meanwhile.  A row that is removed
  // during the drag becomes invalid here.
  std::vector<QPersistentModelIndex> dragged_rows_;

private:
  int DropRow(const QPoint & position) const
  {
    const QModelIndex index = indexAt(position);
    if (!index.isValid()) {
      return count();
    }
    const QRect rect = visualRect(index);
    return position.y() < rect.center().y() ? index.row() : index.row() + 1;
  }

  void MoveDraggedRows(int row)
  {
    std::vector<QPersistentModelIndex> rows;
    for (const QPersistentModelIndex & index : dragged_rows_) {
      if (index.isValid() && index.model() == model()) {
        rows.push_back(index);
      }
    }
    std::sort(
      rows.begin(), rows.end(),
      [](const QPersistentModelIndex & a, const QPersistentModelIndex & b) {
        return a.row() < b.row();
      });

    // Keep the moved rows together and in their order.
    row = std::clamp(row, 0, count());
    for (const QPersistentModelIndex & index : rows) {
      if (row != index.row() && row != index.row() + 1) {
        model()->moveRow(QModelIndex(), index.row(), QModelIndex(), row);
      }
      row = index.row() + 1;
    }
  }
};

class SingleClickLabel : public QLabel
{
  Q_OBJECT

public:
  explicit SingleClickLabel(QWidget * parent = 0, Qt::WindowFlags flags = Qt::WindowFlags())
  : QLabel(parent, flags) {}

  ~SingleClickLabel() override = default;

Q_SIGNALS:
  void Clicked();

protected:
  void mousePressEvent(QMouseEvent *) override
  {
    Q_EMIT Clicked();
  }
};

class DoubleClickWidget : public QWidget
{
  Q_OBJECT

public:
  explicit DoubleClickWidget(QWidget * parent = 0, Qt::WindowFlags flags = Qt::WindowFlags())
  : QWidget(parent, flags) {}

  ~DoubleClickWidget() override = default;

Q_SIGNALS:
  void DoubleClicked();
  void RightClicked();

protected:
  void mouseDoubleClickEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::LeftButton) {
      Q_EMIT DoubleClicked();
    }
  }

  void mouseReleaseEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::RightButton) {
      Q_EMIT RightClicked();
    }
  }
};

class IconWidget : public QWidget
{
  Q_OBJECT

public:
  explicit IconWidget(QWidget * parent = nullptr, Qt::WindowFlags flags = Qt::WindowFlags())
  : QWidget(parent, flags)
  {
    pixmap_ = QPixmap(16, 16);
    pixmap_.fill(Qt::transparent);
  }

  ~IconWidget() override = default;

  /// Size, in logical pixels, that header icons are shown at: as tall as the
  /// bold display title beside them, and never smaller than 16.
  static int IconSize()
  {
    QFont font = QApplication::font();
    font.setBold(true);
    return std::max(16, QFontMetrics(font).ascent() + 2);
  }

  /**
   * A transparent canvas for a plugin's header icon.  Plugins draw on it in
   * 16x16 units as they always have; it carries enough device pixels for the
   * result to stay sharp at the display's scale and at IconSize().
   */
  static QPixmap CreatePixmap()
  {
    const qreal ratio = qApp ? qApp->devicePixelRatio() : 1.0;
    const qreal scale = IconSize() / 16.0 * ratio;
    const int side = static_cast<int>(std::ceil(16 * scale));
    QPixmap pixmap(side, side);
    pixmap.setDevicePixelRatio(scale);
    pixmap.fill(Qt::transparent);
    return pixmap;
  }

  void SetPixmap(QPixmap pixmap)
  {
    pixmap_ = pixmap;
    update();
  }

  QSize sizeHint() const override
  {
    const int side = IconSize() + 4;
    return QSize(side, side);
  }

protected:
  void paintEvent(QPaintEvent *) override
  {
    // No background fill: the icon sits on whatever its parent paints.
    QPainter painter(this);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, true);

    // Pixmaps from CreatePixmap() are drawn at IconSize(); a plain one that a
    // plugin made itself is drawn at its own size, as before.
    QSize size = pixmap_.size();
    if (pixmap_.devicePixelRatio() != 1.0) {
      const int side = IconSize();
      size = QSize(side, side);
    }
    const QRect target(
      (width() - size.width()) / 2, (height() - size.height()) / 2,
      size.width(), size.height());
    painter.drawPixmap(target, pixmap_);
  }

  QPixmap pixmap_;
};
}   // namespace mapviz

#endif  // MAPVIZ__WIDGETS_HPP_
