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

#ifndef MAPVIZ_PLUGINS__POINT_DRAWING_PLUGIN_HPP_
#define MAPVIZ_PLUGINS__POINT_DRAWING_PLUGIN_HPP_

// QT libraries
#include <QOpenGLFunctions_1_1>
#include <QObject>
#include <QColor>
#include <QString>

// C++ standard libraries
#include <array>
#include <deque>
#include <string>
#include <vector>

#include <mapviz/mapviz_plugin.hpp>

// ROS libraries
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace mapviz_plugins
{
class PointDrawingPlugin : public mapviz::MapvizPlugin, protected QOpenGLFunctions_1_1
{
  Q_OBJECT

public:
  struct StampedPoint
  {
    // tf2's own default constructors leave these uninitialized.
    tf2::Vector3 point{0.0, 0.0, 0.0};
    tf2::Quaternion orientation{0.0, 0.0, 0.0, 1.0};
    tf2::Vector3 transformed_point{0.0, 0.0, 0.0};
    tf2::Vector3 transformed_arrow_point{0.0, 0.0, 0.0};
    tf2::Vector3 transformed_arrow_left{0.0, 0.0, 0.0};
    tf2::Vector3 transformed_arrow_right{0.0, 0.0, 0.0};
    std::string source_frame;
    bool transformed{false};
    rclcpp::Time stamp;

    /// The covariance of x and y: xx, xy, yx and yy.  All zeros if unknown.
    std::array<double, 4> covariance{};
    /// The outline drawn for the covariance.  Empty until covariances are
    /// shown, and if there is no valid one.
    std::vector<tf2::Vector3> cov_points;
    std::vector<tf2::Vector3> transformed_cov_points;
  };

  enum DrawStyle
  {
    LINES = 0,
    POINTS,
    ARROWS
  };

  PointDrawingPlugin();
  ~PointDrawingPlugin() override = default;
  void ClearHistory() override;

  virtual bool DrawPoints(double scale);
  /// Draws as DrawPoints() would with @p style and @p color, for this call
  /// only: the display's own settings and icon are left as they were.
  bool DrawPointsAs(double scale, DrawStyle style, const QColor & color);
  virtual bool DrawArrows();
  virtual bool DrawArrow(const StampedPoint & point);
  virtual bool DrawLaps();
  virtual bool DrawLines();
  virtual void CollectLaps();
  virtual bool DrawLapsArrows();
  // Projects a single point with an already-resolved transform.  Transform()
  // resolves one transform per pass and applies it to the whole route, so
  // points no longer each carry the transform that was current when they
  // arrived.
  virtual void TransformPoint(
    StampedPoint & point,
    const swri_transform_util::Transform & transform);
  virtual void UpdateColor(QColor base_color, int i);
  /// @p base rotated around the color wheel for lap number @p lap, with the
  /// hue kept in the 0 to 359 range QColor::setHsv() accepts.
  static QColor LapColor(const QColor & base, int lap);
  virtual void DrawCovariance();
  /// The ellipse three standard deviations around @p point, or nothing if its
  /// covariance is unknown, invalid or huge.
  static std::vector<tf2::Vector3> CovarianceOutline(const StampedPoint & point);

protected Q_SLOTS:
  virtual void BufferSizeChanged(int value);
  void DrawIcon() override;
  virtual void SetColor(const QColor & color);
  virtual void SetDrawStyle(QString style);
  virtual void SetDrawStyle(DrawStyle style);
  virtual void SetStaticArrowSizes(bool isChecked);
  virtual void SetArrowSize(int arrowSize);
  virtual void PositionToleranceChanged(double value);
  virtual void LapToggled(bool checked);
  virtual void CovariancedToggled(bool checked);
  virtual void ShowAllCovariancesToggled(bool checked);
  void ResetTransformedPoints();
  void ClearPoints();

protected:
  void Transform() override;

  void pushPoint(StampedPoint point);
  double bufferSize() const;
  double positionTolerance() const;
  const std::deque<StampedPoint> & points() const;
  const std::vector<std::deque<StampedPoint>> & laps() const;

private:
  int arrow_size_;
  DrawStyle draw_style_;
  StampedPoint cur_point_;
  /// cur_point_ was received.  It is blank at first, and after ClearPoints().
  bool has_cur_point_{false};
  std::deque<StampedPoint> points_;
  double position_tolerance_;
  int buffer_size_;
  bool covariance_checked_;
  bool show_all_covariances_checked_;
  bool new_lap_;
  QColor color_;
  bool lap_checked_;
  int buffer_holder_;
  double scale_;
  bool static_arrow_sizes_;

private:
  std::vector<std::deque<StampedPoint>> laps_;
  bool got_begin_;
  tf2::Vector3 begin_{0.0, 0.0, 0.0};
};
}   // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__POINT_DRAWING_PLUGIN_HPP_
