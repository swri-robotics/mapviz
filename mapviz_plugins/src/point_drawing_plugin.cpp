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

#include <mapviz_plugins/point_drawing_plugin.hpp>

#include <QOpenGLFunctions>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <Qt>

#include <climits>
#include <cmath>
#include <cstddef>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/widgets.hpp>
#include <opencv2/core.hpp>
#include "swri_image_util/geometry_util.h"
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Transform.hpp>

namespace mapviz_plugins
{
PointDrawingPlugin::PointDrawingPlugin()
: MapvizPlugin()
  , arrow_size_(25)
  , draw_style_(LINES)
  , position_tolerance_(0.0)
  , buffer_size_(0)
  , covariance_checked_(false)
  , show_all_covariances_checked_(false)
  , new_lap_(true)
  , lap_checked_(false)
  , buffer_holder_(false)
  , scale_(1.0)
  , static_arrow_sizes_(false)
  , got_begin_(false)
{
  QObject::connect(
    this,
    SIGNAL(TargetFrameChanged(const std::string&)),
    this,
    SLOT(ResetTransformedPoints()));
}

void PointDrawingPlugin::ClearHistory()
{
  RCLCPP_INFO(Logger(), "PointDrawingPlugin::ClearHistory()");
  ClearPoints();
}

void PointDrawingPlugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    QPen pen(color_);

    if (draw_style_ == POINTS) {
      pen.setWidth(7);
      pen.setCapStyle(Qt::RoundCap);
      painter.setPen(pen);
      painter.drawPoint(8, 8);
    } else if (draw_style_ == LINES) {
      pen.setWidth(3);
      pen.setCapStyle(Qt::FlatCap);
      painter.setPen(pen);
      painter.drawLine(1, 14, 14, 1);
    } else if (draw_style_ == ARROWS) {
      pen.setWidth(2);
      pen.setCapStyle(Qt::SquareCap);
      painter.setPen(pen);
      painter.drawLine(2, 13, 13, 2);
      painter.drawLine(13, 2, 13, 8);
      painter.drawLine(13, 2, 7, 2);
    }

    icon_->SetPixmap(icon);
  }
}

void PointDrawingPlugin::SetArrowSize(int arrowSize)
{
  arrow_size_ = arrowSize;
  ResetTransformedPoints();
}

void PointDrawingPlugin::SetDrawStyle(QString style)
{
  if (style == "lines") {
    draw_style_ = LINES;
  } else if (style == "points") {
    draw_style_ = POINTS;
  } else if (style == "arrows") {
    draw_style_ = ARROWS;
  }
  ResetTransformedPoints();
  DrawIcon();
}

void PointDrawingPlugin::SetDrawStyle(PointDrawingPlugin::DrawStyle style)
{
  draw_style_ = style;
  DrawIcon();
}

void PointDrawingPlugin::SetStaticArrowSizes(bool isChecked)
{
  static_arrow_sizes_ = isChecked;
  ResetTransformedPoints();
}

void PointDrawingPlugin::PositionToleranceChanged(double value)
{
  position_tolerance_ = value;
}

void PointDrawingPlugin::LapToggled(bool checked)
{
  lap_checked_ = checked;
}

void PointDrawingPlugin::CovariancedToggled(bool checked)
{
  covariance_checked_ = checked;
}

void PointDrawingPlugin::ShowAllCovariancesToggled(bool checked)
{
  show_all_covariances_checked_ = checked;
}

void PointDrawingPlugin::ResetTransformedPoints()
{
  // Transform() re-projects everything from the raw points on every pass, so
  // there is no cached state left to invalidate first.  Kept because callers
  // (arrow size, draw style, target frame) need the route re-projected before
  // the next draw rather than on the next frame.
  Transform();
}

void PointDrawingPlugin::pushPoint(StampedPoint point)
{
  cur_point_ = point;
  has_cur_point_ = true;

  if (points_.empty() ||
    (point.point.distance(points_.back().point)) >=
    (position_tolerance_))
  {
    points_.push_back(std::move(point));
  }

  if (buffer_size_ > 0) {
    while (static_cast<int>(points_.size()) >= buffer_size_) {
      points_.pop_front();
    }
  }
}

void PointDrawingPlugin::ClearPoints()
{
  points_.clear();

  // cur_point_ is drawn alongside points_ (see DrawLines(), DrawArrows() and
  // DrawCovariance()), so it has to be reset as well or the last point
  // received would keep being rendered after a clear.
  cur_point_ = StampedPoint();
  has_cur_point_ = false;

  // Start lap collection over too.  Give back the buffer size it parked, or
  // the next collection would park INT_MAX in its place.
  if (got_begin_) {
    buffer_size_ = buffer_holder_;
  }
  laps_.clear();
  got_begin_ = false;
  new_lap_ = true;
}

double PointDrawingPlugin::bufferSize() const
{
  // While laps are being collected, buffer_size_ is INT_MAX and the user's
  // size is parked in buffer_holder_.  Laps being enabled isn't enough to
  // tell: collection only starts with the first draw.
  if (got_begin_) {
    return buffer_holder_;
  }
  return buffer_size_;
}

double PointDrawingPlugin::positionTolerance() const
{
  return position_tolerance_;
}

const std::deque<PointDrawingPlugin::StampedPoint> & PointDrawingPlugin::points() const
{
  return points_;
}

const std::vector<std::deque<PointDrawingPlugin::StampedPoint>> &
PointDrawingPlugin::laps() const
{
  return laps_;
}

void PointDrawingPlugin::BufferSizeChanged(int value)
{
  if (got_begin_) {
    // Collecting laps keeps every point; the new size applies once laps are
    // turned off, when buffer_size_ is restored from buffer_holder_.
    buffer_holder_ = value;
    return;
  }

  buffer_size_ = value;

  if (buffer_size_ > 0) {
    while (static_cast<int>(points_.size()) >= buffer_size_) {
      points_.pop_front();
    }
  }
}

bool PointDrawingPlugin::DrawPoints(double scale)
{
  bool transformed = true;

  if (scale_ != scale && draw_style_ == ARROWS && static_arrow_sizes_) {
    ResetTransformedPoints();
  }
  scale_ = scale;
  if (lap_checked_) {
    CollectLaps();

    if (draw_style_ == ARROWS) {
      transformed &= DrawLapsArrows();
    } else {
      transformed &= DrawLaps();
    }
  } else if (buffer_size_ == INT_MAX) {
    buffer_size_ = buffer_holder_;
    laps_.clear();
    got_begin_ = false;
  }
  if (draw_style_ == ARROWS) {
    transformed &= DrawArrows();
  } else {
    transformed &= DrawLines();
  }

  return transformed;
}

void PointDrawingPlugin::CollectLaps()
{
  if (!has_cur_point_) {
    // The first lap starts at the first point.
    return;
  }

  if (!got_begin_) {
    begin_ = cur_point_.point;
    points_.clear();
    buffer_holder_ = buffer_size_;
    buffer_size_ = INT_MAX;
    got_begin_ = true;
  }
  tf2::Vector3 check = begin_ - cur_point_.point;
  if (((std::fabs(check.x()) <= 3) && (std::fabs(check.y()) <= 3)) &&
    !new_lap_)
  {
    new_lap_ = true;
    if (!points_.empty()) {
      laps_.push_back(points_);
      // The finished lap ends where the new one begins; leave that point to
      // the new lap.
      laps_.back().pop_back();
      points_.clear();
      points_.push_back(cur_point_);
    }
  }

  if (((std::fabs(check.x()) > 25) && (std::fabs(check.y()) > 25)) &&
    new_lap_)
  {
    new_lap_ = false;
  }
}

bool PointDrawingPlugin::DrawLines()
{
  bool success = cur_point_.transformed;
  glColor4d(color_.redF(), color_.greenF(), color_.blueF(), 1.0);
  if (draw_style_ == LINES && !points_.empty()) {
    glLineWidth(DevicePixels(3));
    glBegin(GL_LINE_STRIP);
  } else {
    glPointSize(DevicePixels(6));
    glBegin(GL_POINTS);
  }

  for (const auto & pt : points_) {
    success &= pt.transformed;
    if (pt.transformed) {
      glVertex2d(pt.transformed_point.getX(), pt.transformed_point.getY());
    }
  }

  if (cur_point_.transformed) {
    glVertex2d(
      cur_point_.transformed_point.getX(),
      cur_point_.transformed_point.getY());
  }

  glEnd();

  return success;
}

bool PointDrawingPlugin::DrawArrow(const StampedPoint & it)
{
  if (it.transformed) {
    glVertex2d(
      it.transformed_point.getX(),
      it.transformed_point.getY());

    glVertex2d(
      it.transformed_arrow_point.getX(),
      it.transformed_arrow_point.getY());

    glVertex2d(
      it.transformed_arrow_point.getX(),
      it.transformed_arrow_point.getY());
    glVertex2d(
      it.transformed_arrow_left.getX(),
      it.transformed_arrow_left.getY());

    glVertex2d(
      it.transformed_arrow_point.getX(),
      it.transformed_arrow_point.getY());
    glVertex2d(
      it.transformed_arrow_right.getX(),
      it.transformed_arrow_right.getY());
    return true;
  }
  return false;
}

bool PointDrawingPlugin::DrawArrows()
{
  bool success = true;
  glLineWidth(DevicePixels(4));
  glBegin(GL_LINES);
  glColor4d(color_.redF(), color_.greenF(), color_.blueF(), 0.5);
  for (const auto & pt : points_) {
    success &= DrawArrow(pt);
  }

  success &= DrawArrow(cur_point_);

  glEnd();

  return success;
}

bool PointDrawingPlugin::DrawPointsAs(double scale, DrawStyle style, const QColor & color)
{
  // Set the members directly: SetDrawStyle() and SetColor() redraw the icon.
  const DrawStyle saved_style = draw_style_;
  const QColor saved_color = color_;
  draw_style_ = style;
  color_ = color;
  const bool transformed = DrawPoints(scale);
  draw_style_ = saved_style;
  color_ = saved_color;
  return transformed;
}

void PointDrawingPlugin::SetColor(const QColor & color)
{
  if (color != color_) {
    color_ = color;
    DrawIcon();
  }
}

void PointDrawingPlugin::TransformPoint(
  StampedPoint & point,
  const swri_transform_util::Transform & transform)
{
  point.transformed_point = transform * point.point;

  if (draw_style_ == ARROWS) {
    tf2::Transform orientation(tf2::Transform(transform.GetOrientation()) *
      point.orientation);

    double size = static_cast<double>(arrow_size_);
    if (static_arrow_sizes_) {
      size *= scale_;
    } else {
      size /= 10.0;
    }
    double arrow_width = size / 5.0;
    double head_length = size * 0.75;

    // If quaternion malformed, just draw point instead
    const tf2::Quaternion q(point.orientation);
    if (std::fabs(q.x() * q.x() + q.y() * q.y() + q.z() * q.z() + q.w() * q.w() - 1) > 0.01) {
      orientation = tf2::Transform(tf2::Transform(transform.GetOrientation()));
      arrow_width = 0.0;
      head_length = 0.0;
      size = 0;
    }

    point.transformed_arrow_point =
      point.transformed_point + orientation * tf2::Vector3(size, 0.0, 0.0);
    point.transformed_arrow_left =
      point.transformed_point + orientation * tf2::Vector3(head_length, -arrow_width, 0.0);
    point.transformed_arrow_right =
      point.transformed_point + orientation * tf2::Vector3(head_length, arrow_width, 0.0);
  }

  if (covariance_checked_) {
    // Worked out here, rather than for each point received, so that points
    // received before covariances were turned on get one, and points that
    // never show one don't take the memory for it.
    if (point.cov_points.empty()) {
      point.cov_points = CovarianceOutline(point);
      point.transformed_cov_points.resize(point.cov_points.size());
    }
    for (size_t i = 0; i < point.cov_points.size(); i++) {
      point.transformed_cov_points[i] = transform * point.cov_points[i];
    }
  }
  point.transformed = true;
}

void PointDrawingPlugin::Transform()
{
  // The whole route is re-projected with one most-recent transform on every
  // pass, rather than each point keeping whichever transform happened to be
  // current when it arrived.  Caching per-point results made the drawn route
  // depend on arrival timing: any action that invalidated the cache
  // re-projected the backlog against a single transform and visibly shifted
  // the route.  Re-projecting every pass keeps the route self-consistent, and
  // one lookup per pass costs less than the per-point lookups it replaces.
  // Every point is looked up at the newest stamp, so the route is placed by
  // where its frame is *now*.  Points of a route normally share one source
  // frame, making this a single lookup per pass; a frame that changes
  // mid-route (a tf trail stores its points in the target frame, so retargeting
  // mapviz leaves older points behind in the previous one) leaves a contiguous
  // run of older points that this still resolves against their own frame.
  std::string resolved_frame;
  swri_transform_util::Transform resolved_transform;
  bool have_resolved = false;
  bool resolved_ok = false;
  bool any_transformed = false;

  auto project = [&](StampedPoint & point)
    {
      if (!have_resolved || point.source_frame != resolved_frame) {
        resolved_frame = point.source_frame;
        resolved_ok =
          GetTransform(resolved_frame, cur_point_.stamp, resolved_transform);
        have_resolved = true;
      }

      if (resolved_ok) {
        TransformPoint(point, resolved_transform);
        any_transformed = true;
      } else {
        point.transformed = false;
      }
    };

  for (auto & pt : points_) {
    project(pt);
  }

  if (has_cur_point_) {
    project(cur_point_);
  }

  for (auto & lap : laps_) {
    for (auto & pt : lap) {
      project(pt);
    }
  }

  if (!points_.empty() && !any_transformed) {
    PrintError(
      "No transform between " + cur_point_.source_frame + " and " +
      target_frame_);
  }
}

bool PointDrawingPlugin::DrawLaps()
{
  bool transformed = !points_.empty();
  glColor4d(color_.redF(), color_.greenF(), color_.blueF(), 0.5);
  glLineWidth(DevicePixels(3));
  QColor base_color = color_;

  for (size_t i = 0; i < laps_.size(); i++) {
    UpdateColor(base_color, static_cast<int>(i));
    if (draw_style_ == LINES) {
      glLineWidth(DevicePixels(3));
      glBegin(GL_LINE_STRIP);
    } else {
      glPointSize(DevicePixels(6));
      glBegin(GL_POINTS);
    }

    for (const auto & pt : laps_[i]) {
      if (pt.transformed) {
        glVertex2d(
          pt.transformed_point.getX(),
          pt.transformed_point.getY());
      }
    }
    glEnd();
  }

  if (draw_style_ == LINES) {
    glLineWidth(DevicePixels(3));
    glBegin(GL_LINE_STRIP);
  } else {
    glPointSize(DevicePixels(6));
    glBegin(GL_POINTS);
  }

  glColor4d(base_color.redF(), base_color.greenF(), base_color.blueF(), 0.5);

  if (!points_.empty()) {
    for (const auto & pt : points_) {
      transformed &= pt.transformed;
      if (pt.transformed) {
        glVertex2d(
          pt.transformed_point.getX(),
          pt.transformed_point.getY());
      }
    }
  }

  glEnd();
  return transformed;
}

QColor PointDrawingPlugin::LapColor(const QColor & base, int lap)
{
  int hue = static_cast<int>(base.hue() + lap * 10.0 * M_PI) % 360;
  if (hue < 0) {
    hue += 360;
  }
  QColor color;
  color.setHsv(hue, base.saturation(), base.value());
  return color;
}

void PointDrawingPlugin::UpdateColor(QColor base_color, int i)
{
  base_color = LapColor(color_, i + 1);
  glColor4d(
    base_color.redF(), base_color.greenF(), base_color.blueF(),
    0.5);
}

std::vector<tf2::Vector3> PointDrawingPlugin::CovarianceOutline(const StampedPoint & point)
{
  // Seen from above, a covariance ellipsoid's outline only depends on x and y.
  const auto & [xx, xy, yx, yy] = point.covariance;
  // Unknown covariances are left at zero, or set to -1, NaN or a huge value.
  // None of them, nor one that isn't positive definite, has an ellipse.
  const bool valid = xx > 0.0 && yy > 0.0 && xx * yy > xy * yx;
  if (!valid || xx >= 100000 || yy >= 100000) {
    return {};
  }

  cv::Mat covariance(2, 2, CV_32FC1);
  covariance.at<float>(0, 0) = static_cast<float>(xx);
  covariance.at<float>(0, 1) = static_cast<float>(xy);
  covariance.at<float>(1, 0) = static_cast<float>(yx);
  covariance.at<float>(1, 1) = static_cast<float>(yy);
  std::vector<tf2::Vector3> outline =
    swri_image_util::GetEllipsePoints(covariance, point.point, 3, 32);

  // GetEllipsePoints returns points with z set to zero rather than the
  // center's z; restore it so the ellipse stays centered on the point through
  // 3D transforms.
  for (tf2::Vector3 & outline_point : outline) {
    outline_point.setZ(point.point.z());
  }
  return outline;
}

void PointDrawingPlugin::DrawCovariance()
{
  glLineWidth(DevicePixels(4));

  glColor4d(color_.redF(), color_.greenF(), color_.blueF(), 1.0);

  if (show_all_covariances_checked_) {
    for (const auto & pt : points_) {
      if (!pt.transformed || pt.transformed_cov_points.empty()) {
        continue;
      }
      glBegin(GL_LINE_STRIP);

      for (const auto & transformed_cov_point : pt.transformed_cov_points) {
        glVertex2d(
          transformed_cov_point.getX(),
          transformed_cov_point.getY());
      }

      glVertex2d(
        pt.transformed_cov_points.front().getX(),
        pt.transformed_cov_points.front().getY());

      glEnd();
    }
  } else if (cur_point_.transformed && !cur_point_.transformed_cov_points.empty()) {
    glBegin(GL_LINE_STRIP);

    for (auto & transformed_cov_point : cur_point_.transformed_cov_points) {
      glVertex2d(
        transformed_cov_point.getX(),
        transformed_cov_point.getY());
    }

    glVertex2d(
      cur_point_.transformed_cov_points.front().getX(),
      cur_point_.transformed_cov_points.front().getY());

    glEnd();
  }
}

bool PointDrawingPlugin::DrawLapsArrows()
{
  bool success = !laps_.empty() && !points_.empty();
  glColor4d(color_.redF(), color_.greenF(), color_.blueF(), 0.5);
  glLineWidth(DevicePixels(2));
  QColor base_color = color_;
  if (!laps_.empty()) {
    for (size_t i = 0; i < laps_.size(); i++) {
      UpdateColor(base_color, static_cast<int>(i));
      for (const auto & pt : laps_[i]) {
        glBegin(GL_LINE_STRIP);
        success &= DrawArrow(pt);
        glEnd();
      }
    }

    base_color = LapColor(color_, static_cast<int>(laps_.size()));
    glColor4d(
      base_color.redF(), base_color.greenF(), base_color.blueF(),
      0.5);
  }

  if (!points_.empty()) {
    for (const auto & pt : points_) {
      glBegin(GL_LINE_STRIP);
      success &= DrawArrow(pt);
      glEnd();
    }
  }

  return success;
}
}   // namespace mapviz_plugins
