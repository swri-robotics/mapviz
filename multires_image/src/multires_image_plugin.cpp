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

#include <multires_image/multires_image_plugin.hpp>

// QT libraries
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QString>
#include <QWidget>

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <initializer_list>
#include <optional>

// ROS libraries
#include <mapviz/canvas_context.hpp>
#include <mapviz/status_label.hpp>
#include <multires_image/multires_view.hpp>
#include <multires_image/tile.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_set_layer.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/georeference.h"
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mapviz_plugins::MultiresImagePlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
MultiresImagePlugin::MultiresImagePlugin()
: MapvizPlugin()
  , loaded_(false)
  , center_x_(0.0)
  , center_y_(0.0)
  , offset_x_(0.0)
  , offset_y_(0.0)
  , tile_set_(nullptr)
  , tile_view_(nullptr)
  , ui_()
  , config_widget_(new QWidget())
  , transformed_(false)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(ui_.browse, SIGNAL(clicked()), this, SLOT(SelectFile()));
  QObject::connect(ui_.path, SIGNAL(editingFinished()), this, SLOT(AcceptConfiguration()));
  QObject::connect(
    ui_.x_offset_spin_box, SIGNAL(valueChanged(double)), this,
    SLOT(SetXOffset(double)));
  QObject::connect(
    ui_.y_offset_spin_box, SIGNAL(valueChanged(double)), this,
    SLOT(SetYOffset(double)));

  source_frame_ = "/";
}

MultiresImagePlugin::~MultiresImagePlugin()
{
  delete tile_view_;
  delete tile_set_;
}

void MultiresImagePlugin::Shutdown()
{
  CloseImage();
}

void MultiresImagePlugin::ReleaseGl()
{
  if (tile_view_ != nullptr) {
    // A new view loads the tiles it draws again.  Keeping the images of the ones
    // that are loaded would take as much memory as their textures.
    delete tile_view_;
    tile_view_ = new MultiresView(tile_set_, canvas_);
  }
}

void MultiresImagePlugin::CloseImage()
{
  const mapviz::CanvasContext context(canvas_);
  loaded_ = false;
  // The view's cache threads use the tile set until the view stops them.
  delete tile_view_;
  tile_view_ = nullptr;
  delete tile_set_;
  tile_set_ = nullptr;
}

void MultiresImagePlugin::PrintError(const std::string & message)
{
  const std::string text = mapviz::StatusText(message);
  if (text == ui_.status->text().toStdString()) {
    return;
  }

  RCLCPP_ERROR(Logger(), "Error: %s", message.c_str());
  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);
  ui_.status->setText(QString::fromStdString(text));
}

void MultiresImagePlugin::PrintInfo(const std::string & message)
{
  const std::string text = mapviz::StatusText(message);
  if (text == ui_.status->text().toStdString()) {
    return;
  }

  RCLCPP_INFO(Logger(), "%s", message.c_str());
  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Info);
  ui_.status->setText(QString::fromStdString(text));
}

void MultiresImagePlugin::PrintWarning(const std::string & message)
{
  const std::string text = mapviz::StatusText(message);
  if (text == ui_.status->text().toStdString()) {
    return;
  }

  RCLCPP_WARN(Logger(), "%s", message.c_str());
  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Warning);
  ui_.status->setText(QString::fromStdString(text));
}

void MultiresImagePlugin::AcceptConfiguration()
{
  RCLCPP_INFO(Logger(), "Accept multires image configuration.");
  // A path that is typed in can be relative to where mapviz was started, but
  // once it is saved, a relative path is relative to the config file.
  const std::filesystem::path path(ui_.path->text().toStdString());
  if (!path.empty() && path.is_relative()) {
    ui_.path->setText(
      QString::fromStdString(std::filesystem::absolute(path).lexically_normal().string()));
  }
  if (tile_set_ != NULL && tile_set_->GeoReference().GeoPath() == ui_.path->text().toStdString()) {
    // Nothing to do.
  } else {
    CloseImage();
    tile_set_ = new multires_image::TileSet(ui_.path->text().toStdString());

    if (tile_set_->Load()) {
      loaded_ = true;

      source_frame_ = tile_set_->Frame();
      if (source_frame_.empty() || source_frame_[0] != '/') {
        source_frame_ = std::string("/") + source_frame_;
      }

      mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Info);
      ui_.status->setText("OK");

      initialized_ = true;

      MultiresView * view = new MultiresView(tile_set_, canvas_);
      tile_view_ = view;
    } else {
      PrintError("Failed to load image");
      delete tile_set_;
      tile_set_ = 0;
      tile_view_ = 0;
    }
  }
}

void MultiresImagePlugin::SelectFile()
{
  QFileDialog dialog(config_widget_, "Select Multires Image");
  dialog.setFileMode(QFileDialog::ExistingFile);
  dialog.setNameFilter(tr("Geo Files (*.geo)"));

  dialog.exec();

  if (dialog.result() == QDialog::Accepted && dialog.selectedFiles().count() == 1) {
    ui_.path->setText(dialog.selectedFiles().first());
    AcceptConfiguration();
  }
}

void MultiresImagePlugin::SetXOffset(double offset_x)
{
  offset_x_ = offset_x;
}

void MultiresImagePlugin::SetYOffset(double offset_y)
{
  offset_y_ = offset_y;
}

QWidget * MultiresImagePlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool MultiresImagePlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;

  return true;
}

tf2::Vector3 MultiresImagePlugin::ToTileSet(double x, double y) const
{
  // Undoes what Transform() does to the tiles, so the offset goes first.
  return inverse_transform_ * tf2::Vector3(x - offset_x_, y - offset_y_, 0.0);
}

void MultiresImagePlugin::GetCenterPoint(double x, double y)
{
  const tf2::Vector3 center = ToTileSet(x, y);
  center_x_ = center.getX();
  center_y_ = center.getY();
}

void MultiresImagePlugin::Draw(double x, double y, double scale)
{
  if (transformed_ && tile_set_ != NULL && tile_view_ != NULL) {
    GetCenterPoint(x, y);
    // scale is per logical pixel; the layer has to match the device pixels a
    // scaled (HiDPI) display draws with.
    const double device_pixel_ratio = canvas_ != nullptr ? canvas_->devicePixelRatioF() : 1.0;
    // The view can be rotated, so cover the circle around it.
    const double radius =
      canvas_ != nullptr ? std::hypot(canvas_->width(), canvas_->height()) * scale * 0.5 : 0.0;
    double half_width = 0.0;
    double half_height = 0.0;
    for (const double corner_x : {x - radius, x + radius}) {
      for (const double corner_y : {y - radius, y + radius}) {
        const tf2::Vector3 corner = ToTileSet(corner_x, corner_y);
        half_width = std::max(half_width, std::abs(corner.x() - center_x_));
        half_height = std::max(half_height, std::abs(corner.y() - center_y_));
      }
    }
    tile_view_->SetView(
      center_x_, center_y_, half_width, half_height, scale / device_pixel_ratio);

    tile_view_->Draw();

    PrintInfo("OK");
  }
}

void MultiresImagePlugin::Transform()
{
  transformed_ = false;

  if (!loaded_) {
    return;
  }

  if (!GetTransformWithoutWaiting(target_frame_, source_frame_, transform_)) {
    PrintError("Failed transform from " + source_frame_ + " to " + target_frame_);
    return;
  }

  if (!GetTransformWithoutWaiting(source_frame_, target_frame_, inverse_transform_)) {
    PrintError("Failed inverse transform from " + target_frame_ + " to " + source_frame_);
    return;
  }

  // Add in user-specified offset to map
  swri_transform_util::Transform offset(
    tf2::Transform(
      tf2::Quaternion(0, 0, 0, 1),
      tf2::Vector3(offset_x_, offset_y_, 0.0)));

  // Set relative positions of tile points based on tf transform
  for (int i = 0; i < tile_set_->LayerCount(); i++) {
    multires_image::TileSetLayer * layer = tile_set_->GetLayer(i);
    for (int r = 0; r < layer->RowCount(); r++) {
      for (int c = 0; c < layer->ColumnCount(); c++) {
        multires_image::Tile * tile = layer->GetTile(c, r);

        tile->Transform(transform_, offset);
      }
    }
  }

  transformed_ = true;
}

std::filesystem::path MultiresImagePlugin::MakePathRelative(
  const std::filesystem::path & path,
  const std::filesystem::path & base)
{
  if (path.has_root_path()) {
    if (path.root_path() != base.root_path()) {
      return path;
    } else {
      return MakePathRelative(path.relative_path(), base.relative_path());
    }
  } else {
    if (base.has_root_path()) {
      RCLCPP_WARN(Logger(), "Cannot uncomplete a path relative path from a rooted base.");
      return path;
    } else {
      typedef std::filesystem::path::const_iterator path_iterator;
      path_iterator path_it = path.begin();
      path_iterator base_it = base.begin();
      while (path_it != path.end() && base_it != base.end()) {
        if (*path_it != *base_it) {
          break;
        }
        ++path_it;
        ++base_it;
      }
      std::filesystem::path result;
      for (; base_it != base.end(); ++base_it) {
        result /= "..";
      }
      for (; path_it != path.end(); ++path_it) {
        result /= *path_it;
      }
      return result;
    }
  }
}

void MultiresImagePlugin::LoadConfig(const YAML::Node & node, const std::string & path)
{
  if (const auto saved_path = ReadSetting<std::string>(node, "path")) {
    std::string path_string = *saved_path;

    if (!path_string.empty()) {
      std::filesystem::path image_path(path_string);
      if (!image_path.is_absolute()) {
        std::filesystem::path base_path(path);
        path_string =
          (path / image_path.relative_path()).lexically_normal().string();
      }

      ui_.path->setText(path_string.c_str());

      AcceptConfiguration();
    }
  }

  if (const auto value = ReadSetting<double>(node, "offset_x")) {
    // Use the value the widget shows, which it limits and rounds.
    ui_.x_offset_spin_box->setValue(*value);
    offset_x_ = ui_.x_offset_spin_box->value();
  }
  if (const auto value = ReadSetting<double>(node, "offset_y")) {
    ui_.y_offset_spin_box->setValue(*value);
    offset_y_ = ui_.y_offset_spin_box->value();
  }
}

void MultiresImagePlugin::SaveConfig(YAML::Emitter & emitter, const std::string & path)
{
  std::filesystem::path abs_path(ui_.path->text().toStdString());
  std::filesystem::path base_path(path);
  std::filesystem::path rel_path = MakePathRelative(abs_path, base_path);

  emitter << YAML::Key << "path" << YAML::Value << rel_path.string();
  emitter << YAML::Key << "offset_x" << YAML::Value << offset_x_;
  emitter << YAML::Key << "offset_y" << YAML::Value << offset_y_;
}
}  // namespace mapviz_plugins
