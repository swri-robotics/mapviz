// *****************************************************************************
//
// Copyright (c) 2014-2010, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/robot_image_plugin.hpp>

// QT libraries
#include <QOpenGLWidget>
#include <QImage>
#include <QFileDialog>
#include <QDir>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QList>
#include <QOpenGLFunctions>
#include <QPushButton>
#include <QRadioButton>
#include <QString>
#include <QWidget>
#include <Qt>
#include <QtGlobal>

// ROS libraries
#include <rclcpp/rclcpp.hpp>
#include "ament_index_cpp/version.h"
#include "swri_transform_util/transform.h"
#include "yaml-cpp/yaml.h"
#include <mapviz/canvas_context.hpp>
#include <mapviz/status_label.hpp>

// The version is compared arithmetically rather than with
// AMENT_INDEX_CPP_VERSION_GTE(), because cppcheck does not see this header and
// treats an unresolved function-like macro in an #if as an error, while
// unresolved object-like macros simply evaluate to 0.
#if AMENT_INDEX_CPP_VERSION_MAJOR * 100 + AMENT_INDEX_CPP_VERSION_MINOR >= 113
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <mapviz/select_frame_dialog.hpp>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::RobotImagePlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
RobotImagePlugin::RobotImagePlugin()
: MapvizPlugin()
  , ui_()
  , config_widget_(new QWidget())
  , width_(2.0)
  , height_(1.0)
  , offset_x_(0.0)
  , offset_y_(0.0)
  , image_ratio_(1.0)
  , dimension_(0)
  , texture_id_(0)
  , texture_loaded_(false)
  , texture_pending_(false)
  , transformed_(false)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  UpdateShape();

  QObject::connect(ui_.browse, SIGNAL(clicked()), this, SLOT(SelectFile()));
  QObject::connect(ui_.selectframe, SIGNAL(clicked()), this, SLOT(SelectFrame()));
  QObject::connect(ui_.frame, SIGNAL(editingFinished()), this, SLOT(FrameEdited()));
  QObject::connect(ui_.image, SIGNAL(editingFinished()), this, SLOT(ImageEdited()));
  QObject::connect(ui_.width, SIGNAL(valueChanged(double)), this, SLOT(WidthChanged(double)));
  QObject::connect(ui_.height, SIGNAL(valueChanged(double)), this, SLOT(HeightChanged(double)));
  QObject::connect(
    ui_.offset_x,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(OffsetXChanged(double)));
  QObject::connect(
    ui_.offset_y,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(OffsetYChanged(double)));
  ui_.offset_x->setMinimum(-99.99);     // default is 0.0 but negative offset must be supported
  ui_.offset_y->setMinimum(-99.99);
  QObject::connect(ui_.ratio_equal, SIGNAL(toggled(bool)), this, SLOT(RatioEqualToggled(bool)));
  QObject::connect(ui_.ratio_custom, SIGNAL(toggled(bool)), this, SLOT(RatioCustomToggled(bool)));
  QObject::connect(
    ui_.ratio_original,
    SIGNAL(toggled(bool)),
    this,
    SLOT(RatioOriginalToggled(bool)));
}

void RobotImagePlugin::SelectFile()
{
  QFileDialog dialog(config_widget_, "Select PNG Image");
  dialog.setFileMode(QFileDialog::ExistingFile);
  dialog.setNameFilter(tr("PNG Image Files (*.png)"));

  dialog.exec();

  if (dialog.result() == QDialog::Accepted && dialog.selectedFiles().count() == 1) {
    ui_.image->setText(dialog.selectedFiles().first());
    filename_ = dialog.selectedFiles().first().toStdString();
    LoadImage();
  }
}

void RobotImagePlugin::SelectFrame()
{
  std::string frame = mapviz::SelectFrameDialog::selectFrame(tf_buf_);
  if (!frame.empty()) {
    ui_.frame->setText(QString::fromStdString(frame));
    FrameEdited();
  }
}

void RobotImagePlugin::ImageEdited()
{
  filename_ = ui_.image->text().toStdString();
  LoadImage();
}

void RobotImagePlugin::FrameEdited()
{
  source_frame_ = ui_.frame->text().toStdString();
  if (image_error_.empty()) {
    PrintWarning("Waiting for transform");
  }

  RCLCPP_INFO(Logger(), "Setting target frame to to %s", source_frame_.c_str());

  initialized_ = true;

  UpdateShape();
}

void RobotImagePlugin::WidthChanged(double value)
{
  width_ = value;
  if (ui_.ratio_equal->isChecked()) {
    ui_.height->setValue(width_);
  } else if (ui_.ratio_original->isChecked()) {
    ui_.height->setValue(width_ * image_ratio_);
  }
  UpdateShape();
}

void RobotImagePlugin::HeightChanged(double value)
{
  height_ = value;
  UpdateShape();
}

void RobotImagePlugin::OffsetXChanged(double value)
{
  offset_x_ = value;
  UpdateShape();
}

void RobotImagePlugin::OffsetYChanged(double value)
{
  offset_y_ = value;
  UpdateShape();
}

void RobotImagePlugin::RatioEqualToggled(bool toggled)
{
  if (toggled) {
    ui_.height->setValue(width_);
    ui_.height->setEnabled(false);
    UpdateShape();
  }
}

void RobotImagePlugin::RatioCustomToggled(bool toggled)
{
  if (toggled) {
    ui_.height->setEnabled(true);
    UpdateShape();
  }
}

void RobotImagePlugin::RatioOriginalToggled(bool toggled)
{
  if (toggled) {
    ui_.height->setValue(width_ * image_ratio_);
    ui_.height->setEnabled(false);
    UpdateShape();
  }
}

void RobotImagePlugin::UpdateShape()
{
  double hw = 0.5 * width_;   // half width
  double hh = 0.5 * height_;  // half height
  top_left_ = tf2::Vector3(offset_x_ - hw, offset_y_ + hh, 0);
  top_right_ = tf2::Vector3(offset_x_ + hw, offset_y_ + hh, 0);
  bottom_left_ = tf2::Vector3(offset_x_ - hw, offset_y_ - hh, 0);
  bottom_right_ = tf2::Vector3(offset_x_ + hw, offset_y_ - hh, 0);
}

void RobotImagePlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void RobotImagePlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void RobotImagePlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * RobotImagePlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool RobotImagePlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  return true;
}

void RobotImagePlugin::Shutdown()
{
  const mapviz::CanvasContext context(canvas_);
  if (context.Current()) {
    DeleteTexture();
  }
}

void RobotImagePlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  // LoadImage() runs from config loading and UI slots, where the canvas's GL
  // context is not current; the texture is uploaded here, where it is.
  if (texture_pending_) {
    UploadTexture();
  }

  if (texture_loaded_ && transformed_) {
    glColor3f(1.0f, 1.0f, 1.0f);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(texture_id_));

    glBegin(GL_QUADS);

    glTexCoord2f(0, 1); glVertex2d(top_left_transformed_.x(), top_left_transformed_.y());
    glTexCoord2f(1, 1); glVertex2d(top_right_transformed_.x(), top_right_transformed_.y());
    glTexCoord2f(1, 0); glVertex2d(bottom_right_transformed_.x(), bottom_right_transformed_.y());
    glTexCoord2f(0, 0); glVertex2d(bottom_left_transformed_.x(), bottom_left_transformed_.y());

    glEnd();

    glDisable(GL_TEXTURE_2D);
  }
}

void RobotImagePlugin::Transform()
{
  transformed_ = false;

  swri_transform_util::Transform transform;
  if (GetTransform(Clock()->now(), transform)) {
    top_left_transformed_ = transform * top_left_;
    top_right_transformed_ = transform * top_right_;
    bottom_left_transformed_ = transform * bottom_left_;
    bottom_right_transformed_ = transform * bottom_right_;
    transformed_ = true;
  }

  if (!initialized_) {
    return;
  }
  // Only one status fits, and without an image there is nothing to transform.
  if (!image_error_.empty()) {
    PrintError(image_error_);
  } else if (!transformed_) {
    PrintError("No transform between " + source_frame_ + " and " + target_frame_);
  } else {
    PrintInfo("OK");
  }
}

void RobotImagePlugin::LoadImage()
{
  RCLCPP_INFO(Logger(), "Loading image");
  image_error_ = filename_.empty() ? "No image selected" : "Failed to load image";
  try {
    QImage nullImage;
    image_ = nullImage;
    texture_pending_ = false;

    const std::string prefix = "$(find ";
    std::string real_filename;
    size_t spos = filename_.find(prefix);
    bool has_close = spos != std::string::npos ?
      filename_.find(')', spos) != std::string::npos :
      false;
    if (spos != std::string::npos &&
      spos + prefix.length() < filename_.size() && has_close)
    {
      std::string package = filename_.substr(spos + prefix.length());
      package = package.substr(0, package.find(')'));

#if AMENT_INDEX_CPP_VERSION_MAJOR * 100 + AMENT_INDEX_CPP_VERSION_MINOR >= 113
      std::string package_path = ament_index_cpp::get_package_share_path(package).string();
#else
      std::string package_path = ament_index_cpp::get_package_share_directory(package);
#endif
      real_filename = QDir(QString::fromStdString(package_path))
        .filePath(QString::fromStdString(filename_.substr(filename_.find(')') + 1)))
        .toStdString();
    } else {
      real_filename = filename_;
    }

    if (image_.load(real_filename.c_str())) {
      int width = image_.width();
      int height = image_.height();
      image_ratio_ = static_cast<double>(height) / static_cast<double>(width);

      float max_dim = std::max(width, height);
      dimension_ = static_cast<int>(std::pow(2, std::ceil(std::log(max_dim) / std::log(2.0f))));

      if (width != dimension_ || height != dimension_) {
        image_ = image_.scaled(
          dimension_,
          dimension_,
          Qt::IgnoreAspectRatio,
          Qt::FastTransformation);
      }

      // QImage::flipped() replaced mirrored() in Qt 6; Qt 5 only has mirrored().
#if QT_VERSION >= 0x060000
      image_ = image_.convertToFormat(QImage::Format_RGBA8888).flipped(Qt::Vertical);
#else
      image_ = image_.convertToFormat(QImage::Format_RGBA8888).mirrored(false, true);
#endif

      texture_pending_ = true;
      image_error_.clear();
      if (ui_.ratio_original->isChecked() ) {
        RatioOriginalToggled(true);
      }
    }
  } catch (const std::exception & e) {
    image_error_ = "Failed to load image: exception occurred";
  }
  if (!image_error_.empty()) {
    PrintError(image_error_);
  }
}

void RobotImagePlugin::DeleteTexture()
{
  if (texture_loaded_) {
    GLuint ids[1];
    ids[0] = static_cast<GLuint>(texture_id_);
    glDeleteTextures(1, &ids[0]);
    texture_loaded_ = false;
  }
}

void RobotImagePlugin::UploadTexture()
{
  texture_pending_ = false;

  DeleteTexture();

  if (image_.isNull()) {
    return;
  }

  GLuint ids[1];
  glGenTextures(1, &ids[0]);
  texture_id_ = ids[0];

  glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(texture_id_));
  glTexImage2D(
    GL_TEXTURE_2D,
    0,
    GL_RGBA,
    dimension_,
    dimension_,
    0,
    GL_RGBA,
    GL_UNSIGNED_BYTE,
    image_.bits());

  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

  texture_loaded_ = true;
}

void RobotImagePlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  if (const auto value = ReadSetting<std::string>(node, "frame")) {
    source_frame_ = *value;
    ui_.frame->setText(source_frame_.c_str());
  }
  if (const auto value = ReadSetting<double>(node, "offset_x")) {
    // The widget clamps a hand-edited value to its range, but only signals
    // when what it shows changes, so take the value back from it.
    ui_.offset_x->setValue(*value);
    offset_x_ = ui_.offset_x->value();
  }

  if (const auto value = ReadSetting<double>(node, "offset_y")) {
    ui_.offset_y->setValue(*value);
    offset_y_ = ui_.offset_y->value();
  }

  if (const auto value = ReadSetting<std::string>(node, "image")) {
    filename_ = *value;
    ui_.image->setText(filename_.c_str());
  }

  if (const auto value = ReadSetting<double>(node, "width")) {
    ui_.width->setValue(*value);
    width_ = ui_.width->value();
  }

  if (const auto value = ReadSetting<double>(node, "height")) {
    ui_.height->setValue(*value);
    height_ = ui_.height->value();
  }

  if (const auto value = ReadSetting<std::string>(node, "ratio")) {
    if (*value == "equal") {
      ui_.ratio_equal->setChecked(true);
    } else if (*value == "custom") {
      ui_.ratio_custom->setChecked(true);
    } else if (*value == "original") {
      ui_.ratio_original->setChecked(true);
    }
  }

  UpdateShape();
  LoadImage();
  FrameEdited();
}

void RobotImagePlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "frame" << YAML::Value << ui_.frame->text().toStdString();
  emitter << YAML::Key << "image" << YAML::Value << ui_.image->text().toStdString();
  emitter << YAML::Key << "width" << YAML::Value << width_;
  emitter << YAML::Key << "height" << YAML::Value << height_;
  emitter << YAML::Key << "offset_x" << YAML::Value << offset_x_;
  emitter << YAML::Key << "offset_y" << YAML::Value << offset_y_;
  if (ui_.ratio_custom->isChecked()) {
    emitter << YAML::Key << "ratio" << YAML::Value << "custom";
  } else if (ui_.ratio_equal->isChecked()) {
    emitter << YAML::Key << "ratio" << YAML::Value << "equal";
  } else if (ui_.ratio_original->isChecked()) {
    emitter << YAML::Key << "ratio" << YAML::Value << "original";
  }
}
}   // namespace mapviz_plugins
