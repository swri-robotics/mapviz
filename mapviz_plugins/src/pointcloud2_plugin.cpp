// *****************************************************************************
//
// Copyright (c) 2015, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/pointcloud2_plugin.hpp>

#include <qopenglext.h>

// QT libraries
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QString>
#include <QVariant>
#include <QWidget>
#include <Qt>
#include <QtGlobal>

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <mapviz_plugins/topic_select.hpp>

// ROS libraries
#include <mapviz/canvas_context.hpp>
#include <mapviz/color_button.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz/widgets.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include "swri_transform_util/transform.h"
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::PointCloud2Plugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
namespace
{
/// The value of type @p T stored at @p data, with its bytes in the opposite
/// order from this computer's if @p swap_bytes is true.  A PointCloud2 may put
/// a field at any offset, so @p data need not be aligned for @p T, and reading
/// it through a T pointer would be undefined behavior.
template<typename T>
T ReadField(const uint8_t * data, bool swap_bytes)
{
  uint8_t bytes[sizeof(T)];
  if (swap_bytes) {
    std::reverse_copy(data, data + sizeof(T), bytes);
  } else {
    std::copy(data, data + sizeof(T), bytes);
  }
  T value;
  std::memcpy(&value, bytes, sizeof(T));
  return value;
}

/// The value of the field of PointField type @p datatype stored at @p data, as
/// a @p Number, or 0 if the type is unknown.
///
/// A float read as a float keeps its exact bits.  Packed colors are stored as
/// floats and can look like NaNs, which converting to double and back changes.
template<typename Number>
Number ReadNumber(const uint8_t * data, uint8_t datatype, bool swap_bytes)
{
  using sensor_msgs::msg::PointField;
  switch (datatype) {
    case PointField::INT8:
      return static_cast<Number>(ReadField<int8_t>(data, swap_bytes));
    case PointField::UINT8:
      return static_cast<Number>(ReadField<uint8_t>(data, swap_bytes));
    case PointField::INT16:
      return static_cast<Number>(ReadField<int16_t>(data, swap_bytes));
    case PointField::UINT16:
      return static_cast<Number>(ReadField<uint16_t>(data, swap_bytes));
    case PointField::INT32:
      return static_cast<Number>(ReadField<int32_t>(data, swap_bytes));
    case PointField::UINT32:
      return static_cast<Number>(ReadField<uint32_t>(data, swap_bytes));
    case PointField::FLOAT32:
      return static_cast<Number>(ReadField<float>(data, swap_bytes));
    case PointField::FLOAT64:
      return static_cast<Number>(ReadField<double>(data, swap_bytes));
    default:
      // DecodeScan() warns about the field once, not for each point.
      return 0;
  }
}
}  // namespace

PointCloud2Plugin::PointCloud2Plugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  alpha_(1.0),
  max_value_(100.0),
  min_value_(0.0),
  point_size_(3),
  buffer_size_(1),
  has_message_(false),
  need_new_list_(true),
  need_minmax_(false),
  point_buffer_(QOpenGLBuffer::VertexBuffer),
  color_buffer_(QOpenGLBuffer::VertexBuffer)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  // Initialize color selector colors
  ui_.min_color->setColor(Qt::white);
  ui_.max_color->setColor(Qt::black);
  // Set color transformer choices
  ui_.color_transformer->addItem(QString("Flat Color"), QVariant(0));

  QObject::connect(
    ui_.selecttopic,
    SIGNAL(clicked()),
    this,
    SLOT(SelectTopic()));
  QObject::connect(
    ui_.buttonResetBuffer,
    SIGNAL(clicked()),
    this,
    SLOT(ClearPointClouds()));
  QObject::connect(
    ui_.topic,
    SIGNAL(editingFinished()),
    this,
    SLOT(TopicEdited()));
  QObject::connect(
    ui_.alpha,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(AlphaEdited(double)));
  QObject::connect(
    ui_.color_transformer,
    SIGNAL(currentIndexChanged(int)),
    this,
    SLOT(ColorTransformerChanged(int)));
  // Picking a transformer by hand replaces one from the config that is still
  // waiting for a cloud with its field.  activated is only emitted for the
  // user's choices, not for the list being rebuilt.
  QObject::connect(
    ui_.color_transformer, qOverload<int>(&QComboBox::activated),
    this, [this](int) {saved_color_transformer_.clear();});
  QObject::connect(
    ui_.max_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(UpdateColors()));
  QObject::connect(
    ui_.min_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(UpdateColors()));
  QObject::connect(
    ui_.minValue,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(MinValueChanged(double)));
  QObject::connect(
    ui_.maxValue,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(MaxValueChanged(double)));
  QObject::connect(
    ui_.bufferSize,
    SIGNAL(valueChanged(int)),
    this,
    SLOT(BufferSizeChanged(int)));
  QObject::connect(
    ui_.pointSize,
    SIGNAL(valueChanged(int)),
    this,
    SLOT(PointSizeChanged(int)));
  QObject::connect(
    ui_.use_rainbow,
    SIGNAL(stateChanged(int)),
    this,
    SLOT(UseRainbowChanged(int)));
  QObject::connect(
    ui_.unpack_rgb,
    SIGNAL(stateChanged(int)),
    this,
    SLOT(UseRainbowChanged(int)));
  QObject::connect(
    ui_.use_automaxmin,
    SIGNAL(stateChanged(int)),
    this,
    SLOT(UseAutomaxminChanged(int)));
  QObject::connect(
    ui_.max_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(DrawIcon()));
  QObject::connect(
    ui_.min_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(DrawIcon()));
  QObject::connect(
    this,
    SIGNAL(TargetFrameChanged(const std::string&)),
    this,
    SLOT(ResetTransformedPointClouds()));
  QObject::connect(
    this,
    SIGNAL(VisibleChanged(bool)),
    this,
    SLOT(SetSubscription(bool)));
}

void PointCloud2Plugin::ClearHistory()
{
  RCLCPP_DEBUG(Logger(), "PointCloud2Plugin::ClearHistory()");
  scans_.clear();
}

void PointCloud2Plugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    QPen pen;
    pen.setWidth(4);
    pen.setCapStyle(Qt::RoundCap);

    pen.setColor(ui_.min_color->color());
    painter.setPen(pen);
    painter.drawPoint(2, 13);

    pen.setColor(ui_.min_color->color());
    painter.setPen(pen);
    painter.drawPoint(4, 6);

    pen.setColor(ui_.max_color->color());
    painter.setPen(pen);
    painter.drawPoint(12, 9);

    pen.setColor(ui_.max_color->color());
    painter.setPen(pen);
    painter.drawPoint(13, 2);

    icon_->SetPixmap(icon);
  }
}

void PointCloud2Plugin::ResetTransformedPointClouds()
{
  // Transform() works out the new positions.  The colors stay, as they don't
  // depend on the fixed frame.
  for (Scan & scan : scans_) {
    scan.transformed = false;
  }
}

void PointCloud2Plugin::ClearPointClouds()
{
  scans_.clear();
}

void PointCloud2Plugin::SetSubscription(bool subscribe)
{
  pc2_sub_.reset();

  if (subscribe && !topic_.empty()) {
    // Subscribe() runs DecodeScan() (the expensive raw-buffer decode) on the
    // ROS spin thread, then hands the prepared Scan to handleScan() on the
    // GUI thread where tf, coloring, and widgets are safe to use.  DecodeScan
    // is a static function pointer, so it cannot touch plugin state.
    Subscribe<sensor_msgs::msg::PointCloud2, Scan>(
      topic_, qos_, pc2_sub_,
      &PointCloud2Plugin::DecodeScan,
      [this](std::shared_ptr<Scan> scan) {handleScan(scan);});
    need_new_list_ = true;
  }
}

void PointCloud2Plugin::RebuildColorTransformers(const std::vector<std::string> & fields)
{
  const std::string selected = ui_.color_transformer->currentIndex() > COLOR_FLAT ?
    ui_.color_transformer->currentText().toStdString() : std::string();
  const auto index_of = [&fields](const std::string & field) {
      const auto it = std::find(fields.begin(), fields.end(), field);
      return it == fields.end() ? COLOR_FLAT : static_cast<int>(it - fields.begin()) + 1;
    };

  {
    // Recoloring against a half built list would pick the wrong fields, so
    // ColorTransformerChanged() waits until the list is complete.
    const QSignalBlocker blocker(ui_.color_transformer);

    while (ui_.color_transformer->count() > COLOR_FLAT + 1) {
      ui_.color_transformer->removeItem(ui_.color_transformer->count() - 1);
    }
    field_names_ = fields;
    for (size_t i = 0; i < fields.size(); i++) {
      ui_.color_transformer->addItem(
        QString::fromStdString(fields[i]), QVariant(static_cast<int>(i) + 1));
    }

    // A transformer from the config waits for a cloud with its field.
    // Otherwise the selected field stays selected if the new clouds have it.
    int index = COLOR_FLAT;
    if (!saved_color_transformer_.empty()) {
      index = index_of(saved_color_transformer_);
      if (index != COLOR_FLAT) {
        saved_color_transformer_.clear();
      }
    }
    if (index == COLOR_FLAT && !selected.empty()) {
      index = index_of(selected);
    }
    ui_.color_transformer->setCurrentIndex(index);
  }

  ColorTransformerChanged(ui_.color_transformer->currentIndex());
}

int PointCloud2Plugin::SelectedFeature(const Scan & scan) const
{
  if (ui_.color_transformer->currentIndex() <= COLOR_FLAT) {
    return -1;
  }
  // Looked up by name, because buffered scans can predate a change in the
  // cloud's fields.  Each point's features are in the order of the names.
  const auto it = scan.new_features.find(ui_.color_transformer->currentText().toStdString());
  if (it == scan.new_features.end()) {
    return -1;
  }
  return static_cast<int>(std::distance(scan.new_features.begin(), it));
}

QColor PointCloud2Plugin::CalculateColor(const StampedPoint & point, int feature)
{
  if (feature < 0 || static_cast<size_t>(feature) >= point.features.size()) {
    // Flat color, or a scan without the selected field.
    return ui_.min_color->color();
  }
  float val = point.features[static_cast<size_t>(feature)];

  if (ui_.unpack_rgb->isChecked()) {
    uint8_t * pixelColor = reinterpret_cast<uint8_t *>(&val);
    return QColor(pixelColor[2], pixelColor[1], pixelColor[0], 255);
  }

  // min_value_/max_value_ are settled before any point is colored -- by the
  // user in manual mode, by UpdateAutoRange() in auto mode -- so every point
  // of a given pass is normalized against the same range.
  if (max_value_ > min_value_) {
    val = (val - min_value_) / (max_value_ - min_value_);
  }
  val = std::max(0.0f, std::min(val, 1.0f));

  if (ui_.use_rainbow->isChecked()) {  // Hue Interpolation
    int hue = static_cast<int>(val * 255.0);
    return QColor::fromHsl(hue, 255, 127, 255);
  } else {
    const QColor min_color = ui_.min_color->color();
    const QColor max_color = ui_.max_color->color();
    // RGB Interpolation
    int red, green, blue;
    red = static_cast<int>(val * max_color.red() + ((1.0 - val) * min_color.red()));
    green = static_cast<int>(val * max_color.green() + ((1.0 - val) * min_color.green()));
    blue = static_cast<int>(val * max_color.blue() + ((1.0 - val) * min_color.blue()));
    return QColor(red, green, blue, 255);
  }
}

inline int32_t findChannelIndex(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud,
  const std::string & channel)
{
  for (int32_t i = 0; static_cast<size_t>(i) < cloud->fields.size(); ++i) {
    if (cloud->fields[i].name == channel) {
      return i;
    }
  }

  return -1;
}

/// How many bytes ReadNumber() reads for a field of @p datatype.
inline uint32_t fieldSize(uint8_t datatype)
{
  switch (datatype) {
    case sensor_msgs::msg::PointField::INT8:
    case sensor_msgs::msg::PointField::UINT8:
      return 1;
    case sensor_msgs::msg::PointField::INT16:
    case sensor_msgs::msg::PointField::UINT16:
      return 2;
    case sensor_msgs::msg::PointField::INT32:
    case sensor_msgs::msg::PointField::UINT32:
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8;
    default:
      return 0;
  }
}

void PointCloud2Plugin::ColorScan(Scan & scan)
{
  scan.gl_color.clear();
  scan.gl_color.reserve(scan.points.size() * 4);
  const int feature = SelectedFeature(scan);
  for (const StampedPoint & point : scan.points) {
    const QColor color = CalculateColor(point, feature);
    scan.gl_color.push_back(color.red());
    scan.gl_color.push_back(color.green());
    scan.gl_color.push_back(color.blue());
    scan.gl_color.push_back(static_cast<uint8_t>(alpha_ * 255.0 ) );
  }
}

void PointCloud2Plugin::UpdateColors()
{
  UpdateAutoRange();
  for (Scan & scan : scans_) {
    ColorScan(scan);
  }
  canvas_->update();
}

void PointCloud2Plugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "sensor_msgs/msg/PointCloud2",
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void PointCloud2Plugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void PointCloud2Plugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    scans_.clear();
    has_message_ = false;
    PrintWarning("No messages received");

    topic_ = topic;
    qos_ = qos;
    SetSubscription(this->Visible());
  }
}

void PointCloud2Plugin::MinValueChanged(double value)
{
  min_value_ = value;
  UpdateColors();
}

void PointCloud2Plugin::MaxValueChanged(double value)
{
  max_value_ = value;
  UpdateColors();
}

void PointCloud2Plugin::BufferSizeChanged(int value)
{
  buffer_size_ = static_cast<size_t>(value);

  if (buffer_size_ > 0) {
    while (scans_.size() > buffer_size_) {
      scans_.pop_front();
    }
  }

  canvas_->update();
}

void PointCloud2Plugin::PointSizeChanged(int value)
{
  point_size_ = static_cast<size_t>(value);

  canvas_->update();
}

PointCloud2Plugin::Scan PointCloud2Plugin::DecodeScan(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  // Runs on the ROS spin thread: the expensive decode of the raw point
  // buffer happens here so it never stalls rendering, then the prepared
  // scan is handed to handleScan() on the GUI thread.  This is a static
  // function pointer (it cannot capture or touch plugin state); everything
  // that depends on tf, widgets, or user-editable settings stays in
  // handleScan().
  Scan scan;

  int32_t xi = findChannelIndex(msg, "x");
  int32_t yi = findChannelIndex(msg, "y");
  int32_t zi = findChannelIndex(msg, "z");

  if (xi == -1 || yi == -1 || zi == -1) {
    // Malformed cloud: return an empty scan (no features); handleScan()
    // drops it.
    return scan;
  }

  // Every field has to fit inside a point, or reading it from the last point
  // runs past the end of the data.
  for (const auto & field : msg->fields) {
    const uint64_t size = fieldSize(field.datatype);
    if (field.offset + size > msg->point_step) {
      return scan;
    }
  }

  // Without knowing the type of a coordinate, there is nowhere to draw the
  // points.
  for (const int32_t i : {xi, yi, zi}) {
    if (fieldSize(msg->fields[i].datatype) == 0) {
      return scan;
    }
  }

  // Note that unlike some plugins, this one does not store nor rely on the
  // source_frame_ member variable.  This one can potentially store many
  // messages with different source frames, so we need to store and transform
  // them individually.
  scan.stamp = MessageTime(msg->header.stamp);
  scan.color = QColor::fromRgbF(1.0f, 0.0f, 0.0f, 1.0f);
  scan.source_frame = msg->header.frame_id;
  scan.transformed = false;

  for (const auto & field : msg->fields) {
    if (fieldSize(field.datatype) == 0) {
      static rclcpp::Clock log_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("mapviz"), log_clock, 1000,
        "Point cloud field '%s' has unknown data type %d; reading it as 0",
        mapviz::ShortStatus(field.name).c_str(), field.datatype);
    }
    FieldInfo input;
    input.offset = field.offset;
    input.datatype = field.datatype;
    scan.new_features.insert(std::pair<std::string, FieldInfo>(field.name, input));
  }

  if (!msg->data.empty() && msg->width > 0) {
    const auto & x_field = msg->fields[xi];
    const auto & y_field = msg->fields[yi];
    const auto & z_field = msg->fields[zi];
    const bool swap_bytes = msg->is_bigendian != (Q_BYTE_ORDER == Q_BIG_ENDIAN);

    // Rows can have padding after their last point.  Some publishers don't set
    // row_step, so rows that would overlap are taken to have no padding.
    const uint64_t width = msg->width;
    const uint64_t point_step = msg->point_step;
    const uint64_t row_step = std::max<uint64_t>(msg->row_step, width * point_step);

    // Only the points that are really in the data are read, whatever size the
    // cloud claims to have.
    const uint64_t full_rows = std::min<uint64_t>(msg->height, msg->data.size() / row_step);
    uint64_t num_points = full_rows * width;
    if (full_rows < msg->height) {
      num_points += std::min(width, msg->data.size() % row_step / point_step);
    }

    const size_t num_features = scan.new_features.size();
    scan.points.resize(num_points);

    std::vector<FieldInfo> field_infos;
    field_infos.reserve(num_features);
    for (const auto & new_feature : scan.new_features) {
      field_infos.push_back(new_feature.second);
    }

    for (uint64_t i = 0; i < num_points; i++) {
      const uint8_t * ptr = msg->data.data() + i / width * row_step + i % width * point_step;

      StampedPoint & point = scan.points[i];
      point.point = tf2::Vector3(
        ReadNumber<double>(ptr + x_field.offset, x_field.datatype, swap_bytes),
        ReadNumber<double>(ptr + y_field.offset, y_field.datatype, swap_bytes),
        ReadNumber<double>(ptr + z_field.offset, z_field.datatype, swap_bytes));

      point.features.resize(num_features);

      for (size_t count = 0; count < field_infos.size(); count++) {
        const FieldInfo & field = field_infos[count];
        point.features[count] =
          ReadNumber<float>(ptr + field.offset, field.datatype, swap_bytes);
      }
    }
  }

  return scan;
}

void PointCloud2Plugin::handleScan(std::shared_ptr<mapviz_plugins::PointCloud2Plugin::Scan> scan)
{
  // Runs on the GUI thread via Subscribe(), so tf, widgets, and user-editable
  // settings are all safe to use here without locking.

  // DecodeScan() returns an empty (feature-less) scan for malformed clouds;
  // drop those here, matching the old callback's early return.
  if (scan->new_features.empty()) {
    return;
  }

  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  // Each point's features are in the order of the cloud's field names.  The
  // color transformer list is rebuilt whenever they change, so every choice
  // names a field of the clouds coming in, and after subscribing, so a
  // transformer saved in the config gets applied.
  std::vector<std::string> fields;
  fields.reserve(scan->new_features.size());
  for (const auto & feature : scan->new_features) {
    fields.push_back(feature.first);
  }
  if (need_new_list_ || fields != field_names_) {
    RebuildColorTransformers(fields);
    need_new_list_ = false;
  }

  // A cloud without a transform is kept, since it may be the only one sent.
  // Transform() tries again before each frame is drawn.
  swri_transform_util::Transform transform;
  if (GetTransform(scan->source_frame, scan->stamp, transform)) {
    TransformScan(*scan, transform);
  } else {
    PrintError("No transform between " + scan->source_frame + " and " + target_frame_);
  }

  if (buffer_size_ > 0) {
    while (scans_.size() >= buffer_size_) {
      scans_.pop_front();
    }
  }
  scans_.push_back(std::move(*scan) );

  // Colors are deferred until the new cloud is in the buffer, so an auto range
  // covers every buffered cloud.  A range that moved invalidates every
  // buffered scan's colors, not just the new one's; otherwise only the scans
  // still lacking colors need them.
  const bool range_changed = UpdateAutoRange();
  for (Scan & buffered : scans_) {
    if (range_changed || buffered.gl_color.empty()) {
      ColorScan(buffered);
    }
  }

  canvas_->update();
}

void PointCloud2Plugin::TransformScan(
  Scan & scan, const swri_transform_util::Transform & transform)
{
  scan.gl_point.clear();
  scan.gl_point.reserve(scan.points.size() * 2);
  for (const StampedPoint & point : scan.points) {
    const tf2::Vector3 transformed_point = transform * point.point;
    scan.gl_point.push_back(transformed_point.getX());
    scan.gl_point.push_back(transformed_point.getY());
  }
  scan.transformed = true;
}

void PointCloud2Plugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void PointCloud2Plugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void PointCloud2Plugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * PointCloud2Plugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool PointCloud2Plugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  DrawIcon();

  return true;
}

void PointCloud2Plugin::Shutdown()
{
  const mapviz::CanvasContext context(canvas_);
  ReleaseGl();
}

void PointCloud2Plugin::ReleaseGl()
{
  point_buffer_.destroy();
  color_buffer_.destroy();
}

void PointCloud2Plugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  if (!point_buffer_.isCreated()) {
    point_buffer_.create();
  }
  if (!color_buffer_.isCreated()) {
    color_buffer_.create();
  }

  glPointSize(DevicePixels(point_size_));

  glEnableClientState(GL_VERTEX_ARRAY);
  glEnableClientState(GL_COLOR_ARRAY);

  bool all_transformed = true;
  {
    for (Scan & scan : scans_) {
      all_transformed = all_transformed && scan.transformed;
      if (scan.transformed && !scan.gl_color.empty()) {
        point_buffer_.bind();
        point_buffer_.allocate(
          scan.gl_point.data(),
          scan.gl_point.size() * sizeof(float));
        glVertexPointer(2, GL_FLOAT, 0, nullptr);

        color_buffer_.bind();
        color_buffer_.allocate(
          scan.gl_color.data(),
          scan.gl_color.size() * sizeof(uint8_t));
        glColorPointer(4, GL_UNSIGNED_BYTE, 0, nullptr);

        glDrawArrays(GL_POINTS, 0, scan.gl_point.size() / 2);
      }
    }
  }
  point_buffer_.release();
  color_buffer_.release();
  glDisableClientState(GL_VERTEX_ARRAY);
  glDisableClientState(GL_COLOR_ARRAY);
  glBindBuffer(GL_ARRAY_BUFFER, 0);

  // Otherwise Transform() has reported the error.
  if (all_transformed) {
    PrintInfo("OK");
  }
}

void PointCloud2Plugin::UseRainbowChanged([[maybe_unused]] int check_state)
{
  UpdateMinMaxWidgets();
  UpdateColors();
}

void PointCloud2Plugin::UseAutomaxminChanged(int check_state)
{
  need_minmax_ = check_state == Qt::Checked;
  if (!need_minmax_) {
    min_value_ = ui_.minValue->value();
    max_value_ = ui_.maxValue->value();
  }

  UpdateMinMaxWidgets();
  UpdateColors();
}

void PointCloud2Plugin::Transform()
{
  for (Scan & scan : scans_) {
    if (scan.transformed) {
      continue;
    }
    // Buffered clouds can be from different times, so prefer the transform at
    // each cloud's own time.  TF may no longer have it for an old cloud.
    swri_transform_util::Transform transform;
    if (GetTransform(scan.source_frame, scan.stamp, transform, false) ||
      (use_latest_transforms_ && GetTransform(scan.source_frame, scan.stamp, transform)))
    {
      TransformScan(scan, transform);
    } else {
      PrintError("No transform between " + scan.source_frame + " and " + target_frame_);
    }
  }
}

void PointCloud2Plugin::LoadConfig(
  const YAML::Node & node,
  const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);

  if (const auto value = ReadSetting<std::string>(node, "topic")) {
    std::string topic = TrimString(*value);
    ui_.topic->setText(topic.c_str());
  }
  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);

  if (const auto value = ReadSetting<size_t>(node, "size")) {
    // The widget clamps a hand-edited value to its range, but only signals
    // when what it shows changes, so take the value back from it.
    ui_.pointSize->setValue(static_cast<int>(*value));
    point_size_ = static_cast<size_t>(ui_.pointSize->value());
  }

  if (const auto value = ReadSetting<size_t>(node, "buffer_size")) {
    ui_.bufferSize->setValue(static_cast<int>(*value));
    buffer_size_ = static_cast<size_t>(ui_.bufferSize->value());
  }

  if (const auto transformer = ReadSetting<std::string>(node, "color_transformer")) {
    // Applied now if it is in the list, as when the config is loaded into a
    // display already showing clouds.  Otherwise it waits for a cloud with its
    // field, and so does one loaded with a new topic, whose clouds may have
    // other fields; until then the display shows the flat color, as a new
    // display would, rather than the field selected before.
    // ColorTransformerChanged() below recolors.
    const int index = ui_.color_transformer->findText(QString::fromStdString(*transformer));
    const bool apply_now = index == COLOR_FLAT || (index > COLOR_FLAT && !need_new_list_);
    const QSignalBlocker blocker(ui_.color_transformer);
    ui_.color_transformer->setCurrentIndex(apply_now ? index : static_cast<int>(COLOR_FLAT));
    if (apply_now) {
      saved_color_transformer_.clear();
    } else {
      saved_color_transformer_ = *transformer;
    }
  }

  if (const auto min_color_str = ReadSetting<std::string>(node, "min_color")) {
    ui_.min_color->setColor(QColor(min_color_str->c_str()));
  }

  if (const auto max_color_str = ReadSetting<std::string>(node, "max_color")) {
    ui_.max_color->setColor(QColor(max_color_str->c_str()));
  }

  if (const auto value = ReadSetting<double>(node, "value_min")) {
    ui_.minValue->setValue(*value);
    min_value_ = ui_.minValue->value();
  }

  if (const auto value = ReadSetting<double>(node, "value_max")) {
    ui_.maxValue->setValue(*value);
    max_value_ = ui_.maxValue->value();
  }

  if (const auto value = ReadSetting<double>(node, "alpha")) {
    ui_.alpha->setValue(*value);
    alpha_ = ui_.alpha->value();
  }

  if (const auto use_rainbow = ReadSetting<bool>(node, "use_rainbow")) {
    ui_.use_rainbow->setChecked(*use_rainbow);
  }

  if (const auto unpack_rgb = ReadSetting<bool>(node, "unpack_rgb")) {
    ui_.unpack_rgb->setChecked(*unpack_rgb);
  }

  // UseRainbowChanged must be called *before* ColorTransformerChanged
  UseRainbowChanged(ui_.use_rainbow->checkState());

  if (const auto use_automaxmin = ReadSetting<bool>(node, "use_automaxmin")) {
    ui_.use_automaxmin->setChecked(*use_automaxmin);
  }
  // UseRainbowChanged must be called *before* ColorTransformerChanged
  UseAutomaxminChanged(ui_.use_automaxmin->checkState());
  // ColorTransformerChanged will also update colors of all points
  ColorTransformerChanged(ui_.color_transformer->currentIndex());
}

void PointCloud2Plugin::ColorTransformerChanged(int index)
{
  RCLCPP_DEBUG(Logger(), "Color transformer changed to %d", index);
  UpdateMinMaxWidgets();
  UpdateColors();
}

void PointCloud2Plugin::UpdateMinMaxWidgets()
{
  bool color_is_flat = ui_.color_transformer->currentIndex() == COLOR_FLAT;

  if (color_is_flat) {
    ui_.maxColorLabel->hide();
    ui_.max_color->hide();
    ui_.minColorLabel->hide();
    ui_.min_max_color_widget->show();
    ui_.min_max_value_widget->hide();
    ui_.use_automaxmin->hide();
    ui_.use_rainbow->hide();
  } else {
    ui_.maxColorLabel->show();
    ui_.max_color->show();
    ui_.minColorLabel->show();
    ui_.min_max_color_widget->setVisible(!ui_.use_rainbow->isChecked());
    ui_.min_max_value_widget->setVisible(!ui_.use_automaxmin->isChecked());
    ui_.use_automaxmin->show();
    ui_.use_rainbow->show();
  }

  config_widget_->updateGeometry();
  config_widget_->adjustSize();

  Q_EMIT SizeChanged();
}

bool PointCloud2Plugin::UpdateAutoRange()
{
  if (!need_minmax_) {
    // Manual mode: the spin boxes are the source of truth.
    return false;
  }

  const int color_transformer = ui_.color_transformer->currentIndex();
  if (color_transformer <= COLOR_FLAT || ui_.unpack_rgb->isChecked()) {
    // Nothing is being scaled against a range, so there is none to report.
    return false;
  }

  // Recomputed from scratch over what is currently buffered rather than
  // accumulated forever, so the range tracks the data on screen and shrinks
  // again once outliers age out of the buffer.
  double min = std::numeric_limits<double>::max();
  double max = -std::numeric_limits<double>::max();
  for (const Scan & scan : scans_) {
    const int feature = SelectedFeature(scan);
    if (feature < 0) {
      continue;
    }
    for (const StampedPoint & point : scan.points) {
      if (static_cast<size_t>(feature) >= point.features.size()) {
        continue;
      }
      const double val = point.features[static_cast<size_t>(feature)];
      if (!std::isfinite(val)) {
        // Some sensors report missing points as infinity, and a range up to
        // it would give every other point the same color.
        continue;
      }
      min = std::min(min, val);
      max = std::max(max, val);
    }
  }

  if (min > max) {
    // No points with a finite value; leave the previous range in place.
    return false;
  }

  const bool changed = min != min_value_ || max != max_value_;
  min_value_ = min;
  max_value_ = max;

  // Blocked so this does not re-enter MinValueChanged()/MaxValueChanged()
  // and trigger another recolor.
  const QSignalBlocker block_min(ui_.minValue);
  const QSignalBlocker block_max(ui_.maxValue);
  ui_.minValue->setValue(min_value_);
  ui_.maxValue->setValue(max_value_);

  return changed;
}

/**
   * Coerces alpha to [0.0, 1.0] and stores it in alpha_
   */
void PointCloud2Plugin::AlphaEdited(double value)
{
  alpha_ = std::max(0.0f, std::min(static_cast<float>(value), 1.0f));
}

void PointCloud2Plugin::SaveConfig(
  YAML::Emitter & emitter,
  const std::string & /*path*/)
{
  std::string topic = TrimString(ui_.topic->text().toStdString());
  emitter << YAML::Key << "topic" <<
    YAML::Value << topic;
  emitter << YAML::Key << "size" <<
    YAML::Value << ui_.pointSize->value();
  emitter << YAML::Key << "buffer_size" <<
    YAML::Value << ui_.bufferSize->value();
  emitter << YAML::Key << "alpha" <<
    YAML::Value << ui_.alpha->value();
  // A transformer from the config waits in saved_color_transformer_ until a
  // cloud with that field arrives, since the list is built from the cloud's
  // fields.  Save it rather than the placeholder the list shows until then.
  const std::string color_transformer = saved_color_transformer_.empty() ?
    ui_.color_transformer->currentText().toStdString() : saved_color_transformer_;
  emitter << YAML::Key << "color_transformer" << YAML::Value << color_transformer;
  emitter << YAML::Key << "min_color" <<
    YAML::Value << ui_.min_color->color().name().toStdString();
  emitter << YAML::Key << "max_color" <<
    YAML::Value << ui_.max_color->color().name().toStdString();
  emitter << YAML::Key << "value_min" <<
    YAML::Value << ui_.minValue->value();
  emitter << YAML::Key << "value_max" <<
    YAML::Value << ui_.maxValue->value();
  emitter << YAML::Key << "use_rainbow" <<
    YAML::Value << ui_.use_rainbow->isChecked();
  emitter << YAML::Key << "use_automaxmin" <<
    YAML::Value << ui_.use_automaxmin->isChecked();
  emitter << YAML::Key << "unpack_rgb" <<
    YAML::Value << ui_.unpack_rgb->isChecked();

  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
