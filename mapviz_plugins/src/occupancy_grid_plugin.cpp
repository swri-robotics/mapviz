// *****************************************************************************
//
// Copyright (c) 2018, Eurecat
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the copyright holder nor the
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

#include <mapviz_plugins/occupancy_grid_plugin.hpp>

// QT libraries
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPushButton>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <cmath>
#include <cstring>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <mapviz/canvas_context.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz/widgets.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Scalar.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::OccupancyGridPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
const int CHANNELS = 4;

typedef std::array<uchar, 256 *4> Palette;

Palette makeMapPalette()
{
  Palette palette;
  uchar * palette_ptr = palette.data();
  // Standard gray map palette values
  for (int i = 0; i <= 100; i++) {
    uchar v = 255 - (255 * i) / 100;
    *palette_ptr++ = v;     // red
    *palette_ptr++ = v;     // green
    *palette_ptr++ = v;     // blue
    *palette_ptr++ = 255;     // alpha
  }
  // illegal positive values in green
  for (int i = 101; i <= 127; i++) {
    *palette_ptr++ = 0;     // red
    *palette_ptr++ = 255;     // green
    *palette_ptr++ = 0;     // blue
    *palette_ptr++ = 255;     // alpha
  }
  // illegal negative (char) values in shades of red/yellow
  for (int i = 128; i <= 254; i++) {
    *palette_ptr++ = 255;     // red
    *palette_ptr++ = (255 * (i - 128)) / (254 - 128);  // green
    *palette_ptr++ = 0;     // blue
    *palette_ptr++ = 255;     // alpha
  }
  // legal -1 value is tasteful blueish greenish grayish color
  *palette_ptr++ = 0x70;    // red
  *palette_ptr++ = 0x89;    // green
  *palette_ptr++ = 0x86;    // blue
  *palette_ptr++ = 160;     // alpha

  return palette;
}

Palette makeCostmapPalette()
{
  Palette palette;
  uchar * palette_ptr = palette.data();

  // zero values have alpha=0
  *palette_ptr++ = 0;     // red
  *palette_ptr++ = 0;     // green
  *palette_ptr++ = 0;     // blue
  *palette_ptr++ = 0;     // alpha

  // Blue to red spectrum for most normal cost values
  for (int i = 1; i <= 98; i++) {
    uchar v = (255 * i) / 100;
    *palette_ptr++ = v;     // red
    *palette_ptr++ = 0;     // green
    *palette_ptr++ = 255 - v;     // blue
    *palette_ptr++ = 255;     // alpha
  }
  // inscribed obstacle values (99) in cyan
  *palette_ptr++ = 0;     // red
  *palette_ptr++ = 255;     // green
  *palette_ptr++ = 255;     // blue
  *palette_ptr++ = 255;     // alpha
  // lethal obstacle values (100) in purple
  *palette_ptr++ = 255;     // red
  *palette_ptr++ = 0;     // green
  *palette_ptr++ = 255;     // blue
  *palette_ptr++ = 255;     // alpha
  // illegal positive values in green
  for (int i = 101; i <= 127; i++) {
    *palette_ptr++ = 0;     // red
    *palette_ptr++ = 255;     // green
    *palette_ptr++ = 0;     // blue
    *palette_ptr++ = 255;     // alpha
  }
  // illegal negative (char) values in shades of red/yellow
  for (int i = 128; i <= 254; i++) {
    *palette_ptr++ = 255;     // red
    *palette_ptr++ = (255 * (i - 128)) / (254 - 128);  // green
    *palette_ptr++ = 0;     // blue
    *palette_ptr++ = 255;     // alpha
  }
  // legal -1 value is tasteful blueish greenish grayish color
  *palette_ptr++ = 0x70;    // red
  *palette_ptr++ = 0x89;    // green
  *palette_ptr++ = 0x86;    // blue
  *palette_ptr++ = 160;     // alpha

  return palette;
}

OccupancyGridPlugin::OccupancyGridPlugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  transformed_(false),
  topic_(""),
  qos_(rmw_qos_profile_default),
  texture_(nullptr),
  texture_x_(0.0),
  texture_y_(0.0),
  texture_width_(0),
  texture_height_(0),
  map_palette_(makeMapPalette()),
  costmap_palette_(makeCostmapPalette())
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(ui_.select_grid, SIGNAL(clicked()), this, SLOT(SelectTopicGrid()));

  QObject::connect(
    ui_.topic_grid,
    SIGNAL(textEdited(const QString&)),
    this,
    SLOT(TopicGridEdited()));

  QObject::connect(
    this,
    SIGNAL(TargetFrameChanged(std::string)),
    this,
    SLOT(FrameChanged(std::string)));

  QObject::connect(
    ui_.checkbox_update, &QCheckBox::toggled,
    this, &OccupancyGridPlugin::upgradeCheckBoxToggled);

  QObject::connect(
    ui_.color_scheme,
    SIGNAL(currentTextChanged(const QString&)),
    this,
    SLOT(colorSchemeUpdated(const QString&)));
}

void OccupancyGridPlugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    QPen pen(Qt::black);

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

void OccupancyGridPlugin::FrameChanged(std::string)
{
  transformed_ = false;
}

void OccupancyGridPlugin::SelectTopicGrid()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "nav_msgs/msg/OccupancyGrid",
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void OccupancyGridPlugin::TopicGridEdited()
{
  const std::string topic = ui_.topic_grid->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void OccupancyGridPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic_grid->setText(QString::fromStdString(topic));
  if ((topic_ != topic) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    grid_.reset();
    raw_buffer_.clear();
    showing_transform_error_ = false;
    PrintWarning("No messages received");

    grid_sub_.reset();
    update_sub_.reset();
    topic_ = topic;
    qos_ = qos;

    if (!topic.empty()) {
      // Subscribe() delivers each message to handleGrid()/handleGridUpdate()
      // on the GUI thread, where plugin state, the GL texture, and the
      // color-scheme widget may be touched without locking.
      Subscribe<nav_msgs::msg::OccupancyGrid>(
        topic, qos, grid_sub_,
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          handleGrid(msg);
        });
      if (ui_.checkbox_update->isChecked()) {
        // Updates are published on a sibling "<topic>_updates" topic (the
        // nav2/RViz convention the checkbox label refers to).  Subscribing
        // OccupancyGridUpdate to the grid topic itself can never match the
        // grid publisher, so updates were silently never received.
        Subscribe<map_msgs::msg::OccupancyGridUpdate>(
          topic + "_updates", qos, update_sub_,
          [this](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg) {
            handleGridUpdate(msg);
          });
      }
      RCLCPP_INFO(Logger(), "Subscribing to %s", topic.c_str());
    }
  }
}

void OccupancyGridPlugin::upgradeCheckBoxToggled([[maybe_unused]] bool checked)
{
  const std::string topic = ui_.topic_grid->text().trimmed().toStdString();
  update_sub_.reset();

  // Only subscribe while the box is actually checked; testing the widget
  // pointer here is always true, so unchecking it used to re-subscribe
  // immediately.  Subscribe() also rejects an empty topic name.
  if (ui_.checkbox_update->isChecked() && !topic.empty()) {
    // The same QoS as the grid, as connectCallback() subscribes with.
    Subscribe<map_msgs::msg::OccupancyGridUpdate>(
      topic + "_updates", qos_, update_sub_,
      [this](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg) {
        handleGridUpdate(msg);
      });
  }
}

void OccupancyGridPlugin::colorSchemeUpdated(const QString &)
{
  if (grid_ && !raw_buffer_.empty()) {
    const size_t width = grid_->info.width;
    const size_t height = grid_->info.height;
    const Palette & palette =
      (ui_.color_scheme->currentText() == "map") ? map_palette_ : costmap_palette_;

    for (size_t row = 0; row < height; row++) {
      for (size_t col = 0; col < width; col++) {
        size_t index = (col + row * texture_width_);
        uchar color = raw_buffer_[index];
        memcpy(&color_buffer_[index * CHANNELS], &palette[color * CHANNELS], CHANNELS);
      }
    }
    updateTexture();
  }
}

void OccupancyGridPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void OccupancyGridPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void OccupancyGridPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * OccupancyGridPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool OccupancyGridPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  GLint max_texture_size = 0;
  glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_texture_size);
  if (max_texture_size > 0) {
    max_texture_size_ = static_cast<size_t>(max_texture_size);
  }
  canvas->doneCurrent();
  DrawIcon();
  return true;
}

void OccupancyGridPlugin::Shutdown()
{
  const mapviz::CanvasContext context(canvas_);
  texture_.reset();
}

void OccupancyGridPlugin::updateTexture()
{
  if (canvas_ == nullptr) {
    return;
  }

  canvas_->makeCurrent();

  texture_.reset();

  texture_ = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
  texture_->setFormat(QOpenGLTexture::RGBA8_UNorm);
  texture_->setSize(static_cast<int>(texture_width_), static_cast<int>(texture_height_));
  texture_->allocateStorage(QOpenGLTexture::RGBA, QOpenGLTexture::UInt8);
  texture_->setMinificationFilter(QOpenGLTexture::Nearest);
  texture_->setMagnificationFilter(QOpenGLTexture::Nearest);
  texture_->setWrapMode(QOpenGLTexture::ClampToEdge);
  texture_->setData(
    QOpenGLTexture::RGBA,
    QOpenGLTexture::UInt8,
    static_cast<const void *>(color_buffer_.data()));

  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  canvas_->doneCurrent();
}

void OccupancyGridPlugin::handleGrid(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  // A grid without a cell for every point would be read past its end.  Keep
  // showing the last good one instead, as RViz does.
  if (msg->data.size() != static_cast<size_t>(msg->info.width) * msg->info.height) {
    PrintError(
      "Grid has " + std::to_string(msg->data.size()) + " cells instead of " +
      std::to_string(msg->info.width) + "x" + std::to_string(msg->info.height));
    return;
  }

  // The grid is drawn as one texture, a power of two each way.  One larger
  // than the GPU takes can't be shown, and its buffers would need gigabytes.
  // It used to be square, so a grid one cell high and 16384 wide, a 16 KiB
  // message, took a 16384 by 16384 texture: 1.25 GiB of buffers.
  const auto power_of_two = [](size_t cells) {
      size_t size = 2;
      while (size < cells) {
        size <<= 1;
      }
      return size;
    };
  const size_t texture_width = power_of_two(msg->info.width);
  const size_t texture_height = power_of_two(msg->info.height);
  if (texture_width > max_texture_size_ || texture_height > max_texture_size_) {
    PrintError(
      "Grid is " + std::to_string(msg->info.width) + "x" + std::to_string(msg->info.height) +
      " cells, more than the " + std::to_string(max_texture_size_) +
      " cells across that the GPU can show");
    return;
  }

  grid_ = msg;
  const size_t width = grid_->info.width;
  const size_t height = grid_->info.height;
  initialized_ = true;
  source_frame_ = grid_->header.frame_id;
  transformed_ = GetTransform(source_frame_, MessageTime(grid_->header.stamp), transform_);

  texture_width_ = texture_width;
  texture_height_ = texture_height;

  const Palette & palette =
    (ui_.color_scheme->currentText() == "map") ? map_palette_ : costmap_palette_;

  // assign(), not resize(): a smaller texture than the last one has another
  // stride, so no cell of the old grid may stay where the new one doesn't
  // write.
  raw_buffer_.assign(texture_width_ * texture_height_, 0);
  color_buffer_.assign(texture_width_ * texture_height_ * CHANNELS, 0);

  for (size_t row = 0; row < height; row++) {
    for (size_t col = 0; col < width; col++) {
      size_t index_src = (col + row * width);
      size_t index_dst = (col + row * texture_width_);
      uchar color = static_cast<uchar>( grid_->data[index_src] );
      raw_buffer_[index_dst] = color;
      memcpy(&color_buffer_[index_dst * CHANNELS], &palette[color * CHANNELS], CHANNELS);
    }
  }

  texture_x_ = static_cast<float>(width) / static_cast<float>(texture_width_);
  texture_y_ = static_cast<float>(height) / static_cast<float>(texture_height_);

  updateTexture();
  showing_transform_error_ = !transformed_;
  if (transformed_) {
    PrintInfo("Map received");
  } else {
    PrintError("No transform between " + source_frame_ + " and " + target_frame_);
  }
}

void OccupancyGridPlugin::handleGridUpdate(
  const map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg)
{
  if (!grid_) {
    PrintWarning("Ignored an update, because no grid has been received");
    return;
  }

  if (initialized_) {
    // An update that doesn't fit inside the grid, or doesn't have a cell for
    // every point it covers, would be read or written out of bounds.
    if (msg->x < 0 || msg->y < 0 ||
      static_cast<size_t>(msg->x) + msg->width > grid_->info.width ||
      static_cast<size_t>(msg->y) + msg->height > grid_->info.height)
    {
      PrintError("Update is outside of the grid");
      return;
    }
    if (msg->data.size() != static_cast<size_t>(msg->width) * msg->height) {
      PrintError(
        "Update has " + std::to_string(msg->data.size()) + " cells instead of " +
        std::to_string(msg->width) + "x" + std::to_string(msg->height));
      return;
    }

    const Palette & palette =
      (ui_.color_scheme->currentText() == "map") ? map_palette_ : costmap_palette_;

    for (size_t row = 0; row < msg->height; row++) {
      for (size_t col = 0; col < msg->width; col++) {
        size_t index_src = (col + row * msg->width);
        size_t index_dst = ( (col + msg->x) + (row + msg->y) * texture_width_);
        uchar color = static_cast<uchar>( msg->data[index_src] );
        raw_buffer_[index_dst] = color;
        memcpy(&color_buffer_[index_dst * CHANNELS], &palette[color * CHANNELS], CHANNELS);
      }
    }
    updateTexture();
    if (transformed_) {
      PrintInfo("Update Received");
    }
  }
}

void OccupancyGridPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  glPushMatrix();

  if (grid_ && transformed_) {
    double resolution = grid_->info.resolution;
    glTranslatef(
      transform_.GetOrigin().getX(),
      transform_.GetOrigin().getY(),
      0.0);

    const double RAD_TO_DEG = 180.0 / M_PI;

    tf2Scalar yaw, pitch, roll;
    tf2::Matrix3x3 mat(transform_.GetOrientation() );
    mat.getEulerYPR(yaw, pitch, roll);

    glRotatef(pitch * RAD_TO_DEG, 0, 1, 0);
    glRotatef(roll * RAD_TO_DEG, 1, 0, 0);
    glRotatef(yaw * RAD_TO_DEG, 0, 0, 1);

    glTranslatef(
      grid_->info.origin.position.x,
      grid_->info.origin.position.y,
      0.0);

    // Apply the map origin's orientation.  RViz honors this, so ignoring it
    // here makes maps with a rotated origin (e.g. a non-zero yaw) disagree
    // with RViz.
    tf2::Quaternion origin_orientation(
      grid_->info.origin.orientation.x,
      grid_->info.origin.orientation.y,
      grid_->info.origin.orientation.z,
      grid_->info.origin.orientation.w);
    // A default-constructed (all-zero) quaternion is invalid; treat it as
    // identity so maps that leave the orientation unset render as before.
    if (origin_orientation.length2() < 1.0e-6) {
      origin_orientation = tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
    } else {
      origin_orientation.normalize();
    }

    tf2Scalar origin_yaw, origin_pitch, origin_roll;
    tf2::Matrix3x3(origin_orientation).getEulerYPR(origin_yaw, origin_pitch, origin_roll);

    glRotatef(origin_pitch * RAD_TO_DEG, 0, 1, 0);
    glRotatef(origin_roll * RAD_TO_DEG, 1, 0, 0);
    glRotatef(origin_yaw * RAD_TO_DEG, 0, 0, 1);

    glScalef(resolution, resolution, 1.0);

    float width = static_cast<float>(grid_->info.width);
    float height = static_cast<float>(grid_->info.height);

    glEnable(GL_TEXTURE_2D);
    if (texture_) {
      texture_->bind();
    }
    glBegin(GL_TRIANGLES);

    glColor4f(1.0f, 1.0f, 1.0f, ui_.alpha->value() );

    glTexCoord2d(0, 0);
    glVertex2d(0, 0);
    glTexCoord2d(texture_x_, 0);
    glVertex2d(width, 0);
    glTexCoord2d(texture_x_, texture_y_);
    glVertex2d(width, height);

    glTexCoord2d(0, 0);
    glVertex2d(0, 0);
    glTexCoord2d(texture_x_, texture_y_);
    glVertex2d(width, height);
    glTexCoord2d(0, texture_y_);
    glVertex2d(0, height);

    glEnd();

    if (texture_) {
      texture_->release();
    }
    glDisable(GL_TEXTURE_2D);
  }
  glPopMatrix();
}

void OccupancyGridPlugin::Transform()
{
  if (!initialized_ || !grid_) {return;}
  transformed_ = GetTransform(source_frame_, rclcpp::Time(0), transform_);
  if (!transformed_) {
    PrintError("No transform between " + source_frame_ + " and " + target_frame_);
    showing_transform_error_ = true;
  } else if (showing_transform_error_) {
    // Only replace this error, not one about a grid or an update.
    PrintInfo("OK");
    showing_transform_error_ = false;
  }
}

void OccupancyGridPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  if (const auto topic = ReadSetting<std::string>(node, "topic")) {
    ui_.topic_grid->setText(QString::fromStdString(*topic));
  }

  if (const auto checked = ReadSetting<bool>(node, "update")) {
    ui_.checkbox_update->setChecked(*checked);
  }

  if (const auto alpha = ReadSetting<double>(node, "alpha")) {
    ui_.alpha->setValue(*alpha);
  }

  if (const auto scheme = ReadSetting<std::string>(node, "scheme")) {
    int index = ui_.color_scheme->findText(QString::fromStdString(*scheme), Qt::MatchExactly);
    if (index >= 0) {
      ui_.color_scheme->setCurrentIndex(index);
    }
    colorSchemeUpdated(QString::fromStdString(*scheme));
  }

  connectCallback(ui_.topic_grid->text().trimmed().toStdString(), qos);
}

void OccupancyGridPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "alpha" << YAML::Value << ui_.alpha->value();
  emitter << YAML::Key << "topic" << YAML::Value << ui_.topic_grid->text().toStdString();
  emitter << YAML::Key << "update" << YAML::Value << ui_.checkbox_update->isChecked();
  emitter << YAML::Key
          << "scheme"
          << YAML::Value
          << ui_.color_scheme->currentText().toStdString();
  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
