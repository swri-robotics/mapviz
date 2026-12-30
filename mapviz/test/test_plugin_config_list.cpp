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
#include <QAbstractItemModel>
#include <QApplication>
#include <QCoreApplication>
#include <QDropEvent>
#include <QLabel>
#include <QList>
#include <QListWidgetItem>
#include <QMimeData>
#include <QModelIndex>
#include <QModelIndexList>
#include <QPersistentModelIndex>
#include <QPoint>
#include <QPointF>
#include <QRect>
#include <QString>
#include <QStringList>
#include <Qt>

#include <algorithm>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <mapviz/widgets.hpp>

namespace
{
// Drives the display list's drag and drop without a window system: the drag
// starts on one row and drops at a point in the list, with whatever happens
// to the list in between.
class DisplayList : public mapviz::PluginConfigList
{
public:
  DisplayList()
  : mapviz::PluginConfigList(nullptr)
  {
    resize(200, 400);
    show();
    QCoreApplication::processEvents();
  }

  QListWidgetItem * Add(const QString & name)
  {
    auto * item = new QListWidgetItem();
    item->setText(name);
    addItem(item);
    added_.insert(item);
    return item;
  }

  // What a drag of this row carries, and the row it remembers.
  void StartDragging(QListWidgetItem * item)
  {
    setCurrentItem(item);
    const QModelIndex index = indexFromItem(item);
    drag_data_.reset(model()->mimeData(QModelIndexList{index}));
    dragged_rows_ = {QPersistentModelIndex(index)};
  }

  // Drops below the middle of this row, so the dragged row goes after it.
  void DropBelow(QListWidgetItem * item)
  {
    const QRect rect = visualItemRect(item);
    const QPoint at(rect.center().x(), rect.center().y() + rect.height() / 4);
    QDropEvent event(at, Qt::MoveAction, drag_data_.get(), Qt::LeftButton, Qt::NoModifier);
    dropEvent(&event);
  }

  QStringList Names() const
  {
    QStringList names;
    for (int i = 0; i < count(); i++) {
      names << item(i)->text();
    }
    return names;
  }

  // Rows the test did not add itself, as a copy of a row would be.
  int UnknownRows() const
  {
    int unknown = 0;
    for (int i = 0; i < count(); i++) {
      unknown += added_.count(item(i)) == 0 ? 1 : 0;
    }
    return unknown;
  }

  void Forget(QListWidgetItem * item) {added_.erase(item);}

private:
  std::unique_ptr<QMimeData> drag_data_;
  std::set<QListWidgetItem *> added_;
};
}  // namespace

TEST(PluginConfigList, MovesADraggedRowToWhereItIsDropped)
{
  DisplayList list;
  QListWidgetItem * a = list.Add("a");
  list.Add("b");
  list.Add("c");
  QListWidgetItem * d = list.Add("d");

  list.StartDragging(a);
  list.DropBelow(d);

  EXPECT_EQ(list.Names(), QStringList({"b", "c", "d", "a"}));
  EXPECT_EQ(list.UnknownRows(), 0);
}

TEST(PluginConfigList, MovesTheDraggedRowEvenIfTheSelectionChangesDuringTheDrag)
{
  DisplayList list;
  QListWidgetItem * a = list.Add("a");
  QListWidgetItem * b = list.Add("b");
  list.Add("c");
  QListWidgetItem * d = list.Add("d");

  list.StartDragging(a);
  list.clearSelection();
  list.DropBelow(d);

  EXPECT_EQ(list.Names(), QStringList({"b", "c", "d", "a"}));
  EXPECT_EQ(list.UnknownRows(), 0);

  list.StartDragging(d);
  list.setCurrentItem(b);
  list.DropBelow(b);

  EXPECT_EQ(list.Names(), QStringList({"b", "d", "c", "a"}));
  EXPECT_EQ(list.UnknownRows(), 0);
}

TEST(PluginConfigList, AddsNoRowWhenTheDraggedRowIsRemovedDuringTheDrag)
{
  DisplayList list;
  QListWidgetItem * a = list.Add("a");
  list.Add("b");
  list.Add("c");
  QListWidgetItem * d = list.Add("d");

  list.StartDragging(a);
  list.Forget(a);
  delete list.takeItem(list.row(a));
  list.DropBelow(d);

  EXPECT_EQ(list.Names(), QStringList({"b", "c", "d"}));
  EXPECT_EQ(list.UnknownRows(), 0);
}

TEST(PluginConfigList, AddsNoRowWhenTheListIsReplacedDuringTheDrag)
{
  DisplayList list;
  QListWidgetItem * a = list.Add("a");
  list.Add("b");

  list.StartDragging(a);
  while (list.count() > 0) {
    QListWidgetItem * item = list.takeItem(0);
    list.Forget(item);
    delete item;
  }
  list.Add("x");
  QListWidgetItem * y = list.Add("y");
  list.DropBelow(y);

  EXPECT_EQ(list.Names(), QStringList({"x", "y"}));
  EXPECT_EQ(list.UnknownRows(), 0);
}

TEST(PluginConfigList, MovesADisplayToTheDrawOrderGiven)
{
  // The displays were sorted by numbers that were out of date once one had
  // moved, and one could end up a place off even before that (#1245).
  DisplayList list;
  list.Add("a");
  list.Add("b");
  QListWidgetItem * c = list.Add("c");
  QListWidgetItem * d = list.Add("d");
  list.SetDrawOrder(d, 1);
  EXPECT_EQ(list.Names(), QStringList({"d", "a", "b", "c"}));
  list.SetDrawOrder(c, 2);
  EXPECT_EQ(list.Names(), QStringList({"d", "c", "a", "b"}));
  list.SetDrawOrder(c, 0);
  EXPECT_EQ(list.Names(), QStringList({"d", "c", "a", "b"}));
}

TEST(PluginConfigList, MovesEveryDisplayToEveryPlace)
{
  const QStringList names = {"a", "b", "c", "d"};
  const int count = static_cast<int>(names.size());
  for (int from = 0; from < count; from++) {
    // Places past the ends are the ends.
    for (int draw_order = -count - 2; draw_order <= count + 2; draw_order++) {
      SCOPED_TRACE(testing::Message() << "display " << from << " to draw order " << draw_order);
      DisplayList list;
      for (const QString & name : names) {
        list.Add(name);
      }
      QListWidgetItem * moved = list.item(from);
      // What the display is shown with has to move along with it.
      auto * widget = new QLabel(moved->text());
      list.setItemWidget(moved, widget);

      list.SetDrawOrder(moved, draw_order);

      QStringList expected = names;
      if (draw_order != 0) {
        const int place = draw_order > 0 ? draw_order - 1 : count + draw_order;
        expected.move(from, std::clamp(place, 0, count - 1));
      }
      EXPECT_EQ(list.Names(), expected);
      EXPECT_EQ(list.itemWidget(moved), widget);
      EXPECT_EQ(list.UnknownRows(), 0);
    }
  }
}

int main(int argc, char ** argv)
{
  // Widgets need a QApplication.  The test runs headless; see the ENV set on
  // it in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
