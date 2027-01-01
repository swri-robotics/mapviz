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

#include <mapviz_plugins/move_base_plugin.hpp>

// QT libraries
#include <QApplication>
#include <QColor>
#include <QCursor>
#include <QEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPixmap>
#include <QPushButton>
#include <QString>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>

#include <mapviz/qt_mouse_event_compat.hpp>
#include <mapviz/status_label.hpp>

// ROS libraries
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::MoveBasePlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
namespace
{
// Geometry of the pose arrow drawn while dragging, in an arrow-local frame
// (tip on +x, shaft centered on the origin).  Scaled by kArrowScale times the
// view scale before being rotated to the drag angle and translated to the tail.
struct ArrowPoint
{
  double x;
  double y;
};

constexpr std::array<ArrowPoint, 7> kArrowShape = {{
  {10.0, 0.0},    // tip
  {6.0, -2.5},    // barb, one side
  {6.5, -1.0},
  {0.0, -1.0},    // shaft, one side
  {0.0, 1.0},     // shaft, other side
  {6.5, 1.0},
  {6.0, 2.5}      // barb, other side
}};

constexpr double kArrowScale = 10.0;
constexpr float kArrowLineWidth = 2.0F;

// Arrow fill and outline colors.
constexpr Qt::GlobalColor kArrowFillColor = Qt::green;
constexpr Qt::GlobalColor kArrowOutlineColor = Qt::darkGreen;

// How often to poll the action server for connectivity, in milliseconds.
constexpr int kServerPollIntervalMs = 1000;

// Publisher queue depth for /initialpose.
constexpr int kInitialPoseQueueDepth = 1;

// How far off an initial pose placed by hand may be, as variances in m^2 and
// rad^2.  These are the defaults of RViz's 2D Pose Estimate tool: standard
// deviations of half a meter and 15 degrees.
constexpr double kInitialPosePositionVariance = 0.5 * 0.5;
constexpr double kInitialPoseYawVariance = (M_PI / 12.0) * (M_PI / 12.0);

// Where the variances are in a pose's row-major 6x6 covariance, whose rows are
// x, y, z, roll, pitch and yaw.
constexpr size_t kVarianceX = 0;
constexpr size_t kVarianceY = 7;
constexpr size_t kVarianceYaw = 35;

// Throttle for status-label updates, in seconds.
constexpr double kStatusThrottleSec = 1.0;
}  // namespace

MoveBasePlugin::MoveBasePlugin()
: config_widget_(new QWidget())
  , map_canvas_(nullptr)
  , action_status_(IDLE)
  , is_mouse_down_(false)
  , arrow_angle_(0.0)
{
  ui_.setupUi(config_widget_);

  ui_.status->setText("OK");
  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Info);

  QObject::connect(
    ui_.pushButtonInitialPose, &QPushButton::toggled,
    this, &MoveBasePlugin::on_pushButtonInitialPose_toggled);
  QObject::connect(
    ui_.pushButtonGoalPose, &QPushButton::toggled,
    this, &MoveBasePlugin::on_pushButtonGoalPose_toggled);
  QObject::connect(
    ui_.pushButtonAbort, &QPushButton::clicked,
    this, &MoveBasePlugin::on_pushButtonAbort_clicked);
  QObject::connect(
    this, &MoveBasePlugin::VisibleChanged,
    this, &MoveBasePlugin::UpdateButtons);

  // The action-client callbacks fire on the ROS spin thread; hand the status
  // to the GUI thread, which owns action_status_ and the widgets.  Qt makes
  // this a queued connection because the emitting thread differs from this
  // object's thread.
  QObject::connect(
    this, &MoveBasePlugin::ActionStatusChanged,
    this, &MoveBasePlugin::handleActionStatus);
}

MoveBasePlugin::~MoveBasePlugin()
{
  if (map_canvas_) {
    map_canvas_->removeEventFilter(this);
  }
  // A display removed while placing a pose would otherwise leave the
  // cursor changed for the rest of the session.
  if (has_cursor_) {
    QApplication::restoreOverrideCursor();
  }
}

void MoveBasePlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message, kStatusThrottleSec);
}

void MoveBasePlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message, kStatusThrottleSec);
}

void MoveBasePlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message, kStatusThrottleSec);
}

QWidget * MoveBasePlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);
  return config_widget_;
}

bool MoveBasePlugin::Initialize(QOpenGLWidget * canvas)
{
  map_canvas_ = dynamic_cast<mapviz::MapCanvas *>(canvas);
  map_canvas_->installEventFilter(this);
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  init_pose_pub_ = Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", rclcpp::QoS(kInitialPoseQueueDepth));
  move_base_client_ = rclcpp_action::create_client<NavigateToPose>(
    NodeUnsafe(), "navigate_to_pose");

  // A QTimer (not a ROS wall timer) so timerCallback() runs on the GUI thread,
  // which owns the widgets and status it touches.
  QObject::connect(&timer_, &QTimer::timeout, this, &MoveBasePlugin::timerCallback);
  timer_.start(kServerPollIntervalMs);

  initialized_ = true;
  return true;
}

bool MoveBasePlugin::eventFilter(QObject * /*object*/, QEvent * event)
{
  switch (event->type()) {
    case QEvent::MouseButtonPress:
      return handleMousePress(dynamic_cast<QMouseEvent *>(event));
    case QEvent::MouseButtonRelease:
      return handleMouseRelease(dynamic_cast<QMouseEvent *>(event));
    case QEvent::MouseMove:
      return handleMouseMove(dynamic_cast<QMouseEvent *>(event));
    default:
      return false;
  }
}

void MoveBasePlugin::handleActionStatus(int status, quint64 goal)
{
  MAPVIZ_ASSERT_GUI_THREAD();
  if (goal != goal_number_) {
    // Another goal has been sent since.
    return;
  }
  action_status_ = static_cast<ActionStatus>(status);
}

void MoveBasePlugin::timerCallback()
{
  MAPVIZ_ASSERT_GUI_THREAD();
  UpdateButtons();

  if (!ServerConnected()) {
    PrintError("[navigate_to_pose] server not connected");
    return;
  }

  switch (action_status_) {
    case ACTIVE:
      PrintInfo("Goal active");
      break;
    case SUCCEEDED:
      PrintInfo("Goal succeeded");
      break;
    case CANCELED:
      PrintWarning("Goal canceled");
      break;
    case REJECTED:
      PrintError("Goal rejected by server");
      break;
    case ABORTED:
      PrintError("Goal aborted by server");
      break;
    case IDLE:
    // Fallthrough intentional
    default:
      PrintInfo("Ready to send command");
      break;
  }
}

bool MoveBasePlugin::handleMousePress(QMouseEvent * event)
{
  const bool init_checked = ui_.pushButtonInitialPose->isChecked();
  const bool goal_checked = ui_.pushButtonGoalPose->isChecked();
  if (!init_checked && !goal_checked) {
    return false;
  }

  if (event->button() == Qt::LeftButton) {
    is_mouse_down_ = true;
    arrow_angle_ = 0;
    arrow_tail_position_ = map_canvas_->MapGlCoordToFixedFrame(mapviz::MouseEventPosition(event));
    return true;
  }
  return false;
}

bool MoveBasePlugin::handleMouseMove(QMouseEvent * event)
{
  if (is_mouse_down_) {
    QPointF head_pos = map_canvas_->MapGlCoordToFixedFrame(mapviz::MouseEventPosition(event));
    arrow_angle_ = atan2(
      head_pos.y() - arrow_tail_position_.y(),
      head_pos.x() - arrow_tail_position_.x());
  }
  return false;
}

bool MoveBasePlugin::handleMouseRelease(QMouseEvent * event)
{
  // The map got the presses of the other buttons, so it needs their releases.
  if (!is_mouse_down_ || event->button() != Qt::LeftButton) {
    return false;
  }
  is_mouse_down_ = false;

  const bool init_checked = ui_.pushButtonInitialPose->isChecked();
  const bool goal_checked = ui_.pushButtonGoalPose->isChecked();
  if (!init_checked && !goal_checked) {
    return false;
  }

  tf2::Quaternion quat;
  quat.setRPY(0.0, 0.0, arrow_angle_);

  if (goal_checked) {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = target_frame_;
    goal.pose.header.stamp = Now();
    goal.pose.pose.position.x = arrow_tail_position_.x();
    goal.pose.pose.position.y = arrow_tail_position_.y();
    goal.pose.pose.position.z = 0.0;
    goal.pose.pose.orientation = tf2::toMsg(quat);

    ++goal_number_;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    // Both callbacks run on the ROS spin thread; they only emit a queued
    // signal, so they never touch plugin state or widgets directly.
    options.goal_response_callback =
      [this, number = goal_number_](GoalHandle::SharedPtr handle)
      {
        Q_EMIT ActionStatusChanged(handle ? ACTIVE : REJECTED, number);
      };
    options.result_callback =
      [this, number = goal_number_](const GoalHandle::WrappedResult & result)
      {
        int status = ABORTED;
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            status = SUCCEEDED;
            break;
          case rclcpp_action::ResultCode::CANCELED:
            status = CANCELED;
            break;
          case rclcpp_action::ResultCode::ABORTED:
          // Fallthrough intentional
          default:
            status = ABORTED;
            break;
        }
        Q_EMIT ActionStatusChanged(status, number);
      };

    move_base_client_->async_send_goal(goal, options);
    action_status_ = ACTIVE;
    ui_.pushButtonGoalPose->setChecked(false);
  }
  if (init_checked) {
    geometry_msgs::msg::PoseWithCovarianceStamped initpose;
    initpose.header.frame_id = target_frame_;
    initpose.header.stamp = Now();
    initpose.pose.pose.position.x = arrow_tail_position_.x();
    initpose.pose.pose.position.y = arrow_tail_position_.y();
    initpose.pose.pose.position.z = 0.0;
    initpose.pose.pose.orientation = tf2::toMsg(quat);
    // All zeros would mean that the pose is exact.
    initpose.pose.covariance[kVarianceX] = kInitialPosePositionVariance;
    initpose.pose.covariance[kVarianceY] = kInitialPosePositionVariance;
    initpose.pose.covariance[kVarianceYaw] = kInitialPoseYawVariance;

    init_pose_pub_->publish(initpose);
    ui_.pushButtonInitialPose->setChecked(false);
  }
  return true;
}

void MoveBasePlugin::Draw(double /*x*/, double /*y*/, double scale)
{
  if (is_mouse_down_) {
    tf2::Quaternion quat;
    quat.setRPY(0.0, 0.0, arrow_angle_);
    tf2::Transform transform(quat);

    std::array<QPointF, kArrowShape.size()> transformed_points;
    for (size_t i = 0; i < kArrowShape.size(); i++) {
      tf2::Vector3 point(kArrowShape[i].x, kArrowShape[i].y, 0.0);
      point *= (scale * kArrowScale);
      point = transform * point;
      transformed_points[i] = QPointF(
        point.x() + arrow_tail_position_.x(),
        point.y() + arrow_tail_position_.y());
    }
    const QColor fill_color(kArrowFillColor);
    glColor3d(fill_color.redF(), fill_color.greenF(), fill_color.blueF());
    glLineWidth(DevicePixels(kArrowLineWidth));
    glBegin(GL_TRIANGLE_FAN);
    for (const QPointF & point : transformed_points) {
      glVertex2d(point.x(), point.y());
    }
    glEnd();

    const QColor outline_color(kArrowOutlineColor);
    glColor3d(outline_color.redF(), outline_color.greenF(), outline_color.blueF());
    glBegin(GL_LINE_LOOP);
    for (const QPointF & point : transformed_points) {
      glVertex2d(point.x(), point.y());
    }
    glEnd();
  }
}

void MoveBasePlugin::LoadConfig(const YAML::Node & /*node*/, const std::string & /*path*/)
{
}

void MoveBasePlugin::SaveConfig(YAML::Emitter & /*emitter*/, const std::string & /*path*/)
{
}

void MoveBasePlugin::on_pushButtonInitialPose_toggled(bool checked)
{
  if (checked) {
    ui_.pushButtonGoalPose->setChecked(false);
  }
  UpdateCursor();
}

void MoveBasePlugin::on_pushButtonGoalPose_toggled(bool checked)
{
  if (checked) {
    ui_.pushButtonInitialPose->setChecked(false);
  }
  UpdateCursor();
}

bool MoveBasePlugin::ServerConnected() const
{
  return move_base_client_ && move_base_client_->action_server_is_ready();
}

void MoveBasePlugin::UpdateButtons()
{
  const auto set_usable = [](QPushButton * button, bool usable) {
      button->setEnabled(usable);
      if (!usable) {
        // It would go on taking clicks on the map, and couldn't be unchecked.
        button->setChecked(false);
      }
    };

  const bool connected = ServerConnected();
  ui_.pushButtonAbort->setEnabled(connected);
  set_usable(ui_.pushButtonGoalPose, connected && Visible());
  // The initial pose goes to the localization node, which doesn't need the
  // action server.  Nav2 can even wait for the pose before starting it.
  set_usable(ui_.pushButtonInitialPose, Visible());
}

void MoveBasePlugin::UpdateCursor()
{
  const bool placing =
    ui_.pushButtonInitialPose->isChecked() || ui_.pushButtonGoalPose->isChecked();
  if (!placing) {
    is_mouse_down_ = false;
  }
  if (placing && !has_cursor_) {
    QApplication::setOverrideCursor(QCursor(QPixmap(":/images/green-arrow.png")));
    has_cursor_ = true;
  } else if (!placing && has_cursor_) {
    QApplication::restoreOverrideCursor();
    has_cursor_ = false;
  }
}

void MoveBasePlugin::on_pushButtonAbort_clicked()
{
  if (move_base_client_) {
    move_base_client_->async_cancel_all_goals();
  }
}

}   // namespace mapviz_plugins
