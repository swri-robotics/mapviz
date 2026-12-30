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

#include <mapviz_plugins/grid_plugin.hpp>

// QT libraries
#include <QColor>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPushButton>
#include <QSpinBox>
#include <QString>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <functional>
#include <list>
#include <memory>
#include <optional>
#include <string>

#include <mapviz/color_button.hpp>
#include <mapviz/select_frame_dialog.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz/widgets.hpp>
#include <mapviz_plugins/default_colors.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform.h"
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::GridPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
GridPlugin::GridPlugin()
: MapvizPlugin()
  , ui_()
  , config_widget_(new QWidget())
  , alpha_(1.0)
  , top_left_(0, 0, 0)
  , size_(1)
  , rows_(1)
  , columns_(1)
  , transformed_(false)
{
  ui_.setupUi(config_widget_);

  ui_.color->setColor(DefaultGridColor());

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(ui_.select_frame, SIGNAL(clicked()), this, SLOT(SelectFrame()));
  QObject::connect(ui_.frame, SIGNAL(textEdited(const QString&)), this, SLOT(FrameEdited()));
  QObject::connect(ui_.alpha, SIGNAL(valueChanged(double)), this, SLOT(SetAlpha(double)));
  QObject::connect(ui_.x, SIGNAL(valueChanged(double)), this, SLOT(SetX(double)));
  QObject::connect(ui_.y, SIGNAL(valueChanged(double)), this, SLOT(SetY(double)));
  QObject::connect(ui_.size, SIGNAL(valueChanged(double)), this, SLOT(SetSize(double)));
  QObject::connect(ui_.rows, SIGNAL(valueChanged(int)), this, SLOT(SetRows(int)));
  QObject::connect(ui_.columns, SIGNAL(valueChanged(int)), this, SLOT(SetColumns(int)));
  connect(ui_.color, SIGNAL(colorEdited(const QColor&)), this, SLOT(DrawIcon()));
}

void GridPlugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    QPen pen(QColor(ui_.color->color()));

    pen.setWidth(2);
    pen.setCapStyle(Qt::SquareCap);
    painter.setPen(pen);

    painter.drawLine(2, 2, 14, 2);
    painter.drawLine(2, 2, 2, 14);
    painter.drawLine(14, 2, 14, 14);
    painter.drawLine(2, 14, 14, 14);
    painter.drawLine(8, 2, 8, 14);
    painter.drawLine(2, 8, 14, 8);

    icon_->SetPixmap(icon);
  }
}

void GridPlugin::SetAlpha(double alpha)
{
  alpha_ = alpha;
}

void GridPlugin::SetX(double x)
{
  top_left_.setX(x);

  RecalculateGrid();
}

void GridPlugin::SetY(double y)
{
  top_left_.setY(y);

  RecalculateGrid();
}

void GridPlugin::SetSize(double size)
{
  size_ = size;

  RecalculateGrid();
}

void GridPlugin::SetRows(int rows)
{
  rows_ = rows;

  RecalculateGrid();
}

void GridPlugin::SetColumns(int columns)
{
  columns_ = columns;

  RecalculateGrid();
}

void GridPlugin::SelectFrame()
{
  std::string frame = mapviz::SelectFrameDialog::selectFrame(tf_buf_);
  if (!frame.empty()) {
    ui_.frame->setText(QString::fromStdString(frame));
    FrameEdited();
  }
}

void GridPlugin::FrameEdited()
{
  source_frame_ = ui_.frame->text().toStdString();

  initialized_ = true;

  RecalculateGrid();
}

void GridPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void GridPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void GridPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * GridPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool GridPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  DrawIcon();

  return true;
}

void GridPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  if (transformed_) {
    QColor color = ui_.color->color();

    glLineWidth(DevicePixels(3));
    glColor4d(color.redF(), color.greenF(), color.blueF(), alpha_);
    glBegin(GL_LINES);

    auto transformed_left_it = transformed_left_points_.begin();
    auto transformed_right_it = transformed_right_points_.begin();
    for (; transformed_left_it != transformed_left_points_.end(); ++transformed_left_it) {
      glVertex2d(transformed_left_it->getX(), transformed_left_it->getY());
      glVertex2d(transformed_right_it->getX(), transformed_right_it->getY());

      ++transformed_right_it;
    }

    auto transformed_top_it = transformed_top_points_.begin();
    auto transformed_bottom_it = transformed_bottom_points_.begin();
    for (; transformed_top_it != transformed_top_points_.end(); ++transformed_top_it) {
      glVertex2d(transformed_top_it->getX(), transformed_top_it->getY());
      glVertex2d(transformed_bottom_it->getX(), transformed_bottom_it->getY());

      ++transformed_bottom_it;
    }

    glEnd();

    PrintInfo("OK");
  }
}

void GridPlugin::RecalculateGrid()
{
  transformed_ = false;

  left_points_.clear();
  right_points_.clear();
  top_points_.clear();
  bottom_points_.clear();

  transformed_left_points_.clear();
  transformed_right_points_.clear();
  transformed_top_points_.clear();
  transformed_bottom_points_.clear();

  // Set top and bottom
  for (int c = 0; c <= columns_; c++) {
    tf2::Vector3 top_point(top_left_.getX() + c * size_, top_left_.getY(), 0);
    top_points_.push_back(top_point);
    transformed_top_points_.push_back(transform_ * top_point);

    tf2::Vector3 bottom_point(top_left_.getX() + c * size_, top_left_.getY() + size_ * rows_, 0);
    bottom_points_.push_back(bottom_point);
    transformed_bottom_points_.push_back(transform_ * bottom_point);
  }

  // Set left and right
  for (int r = 0; r <= rows_; r++) {
    tf2::Vector3 left_point(top_left_.getX(), top_left_.getY() + r * size_, 0);
    left_points_.push_back(left_point);
    transformed_left_points_.push_back(transform_ * left_point);

    tf2::Vector3 right_point(
      top_left_.getX() + size_ * columns_,
      top_left_.getY() + r * size_,
      0);
    right_points_.push_back(right_point);
    transformed_right_points_.push_back(transform_ * right_point);
  }
}

void GridPlugin::Transform()
{
  transformed_ = false;

  if (GetTransform(rclcpp::Time(), transform_)) {
    Transform(left_points_, transformed_left_points_);
    Transform(right_points_, transformed_right_points_);
    Transform(top_points_, transformed_top_points_);
    Transform(bottom_points_, transformed_bottom_points_);

    transformed_ = true;
  } else if (initialized_) {
    PrintError("No transform between " + source_frame_ + " and " + target_frame_);
  }
}

void GridPlugin::Transform(std::list<tf2::Vector3> & src, std::list<tf2::Vector3> & dst)
{
  auto points_it = src.begin();
  auto transformed_it = dst.begin();
  for (; points_it != src.end() && transformed_it != dst.end(); ++points_it) {
    (*transformed_it) = transform_ * (*points_it);

    ++transformed_it;
  }
}

void GridPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  if (const auto color = ReadSetting<std::string>(node, "color")) {
    ui_.color->setColor(QColor(color->c_str()));
  }

  if (const auto frame = ReadSetting<std::string>(node, "frame")) {
    ui_.frame->setText(QString::fromStdString(*frame));
  }

  if (const auto x = ReadSetting<float>(node, "x")) {
    ui_.x->setValue(*x);
  }

  if (const auto y = ReadSetting<float>(node, "y")) {
    ui_.y->setValue(*y);
  }

  if (const auto value = ReadSetting<double>(node, "alpha")) {
    // The widget clamps a hand-edited value to its range, but only signals
    // when what it shows changes, so take the value back from it.
    ui_.alpha->setValue(*value);
    alpha_ = ui_.alpha->value();
  }

  if (const auto value = ReadSetting<double>(node, "size")) {
    ui_.size->setValue(*value);
    size_ = ui_.size->value();
  }

  if (const auto value = ReadSetting<int>(node, "rows")) {
    ui_.rows->setValue(*value);
    rows_ = ui_.rows->value();
  }

  if (const auto value = ReadSetting<int>(node, "columns")) {
    ui_.columns->setValue(*value);
    columns_ = ui_.columns->value();
  }

  FrameEdited();
}

void GridPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "color" << YAML::Value << ui_.color->color().name().toStdString();

  emitter << YAML::Key << "alpha" << YAML::Value << alpha_;

  std::string frame = ui_.frame->text().toStdString();
  emitter << YAML::Key << "frame" << YAML::Value << frame;

  emitter << YAML::Key << "x" << YAML::Value << top_left_.getX();
  emitter << YAML::Key << "y" << YAML::Value << top_left_.getY();
  emitter << YAML::Key << "size" << YAML::Value << size_;
  emitter << YAML::Key << "rows" << YAML::Value << rows_;
  emitter << YAML::Key << "columns" << YAML::Value << columns_;
}
}   // namespace mapviz_plugins
