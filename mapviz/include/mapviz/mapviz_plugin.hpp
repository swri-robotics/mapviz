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

#ifndef MAPVIZ__MAPVIZ_PLUGIN_HPP_
#define MAPVIZ__MAPVIZ_PLUGIN_HPP_

#include <yaml-cpp/yaml.h>

// QT libraries
#include <QWidget>
#include <QObject>
#include <QOpenGLWidget>
#include <QThread>

// C++ standard libraries
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <exception>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

// ROS libraries
#include <builtin_interfaces/msg/time.hpp>
#include "swri_transform_util/frames.h"
#include "swri_transform_util/local_xy_util.h"
#include "swri_transform_util/transform.h"
#include "swri_transform_util/transform_manager.h"
#include "swri_transform_util/transform_util.h"
#include <rclcpp/rclcpp.hpp>
#include <tf2/time.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <mapviz/read_setting.hpp>
#include <mapviz/topic_source.hpp>
#include <mapviz/widgets.hpp>
#include "mapviz/status_label.hpp"
#include "mapviz/stopwatch.hpp"

namespace mapviz
{

/**
 * Asserts that the calling code is running on the GUI thread (the thread that
 * owns this plugin object).  Plugin state, widgets, the GL context, and
 * tf_manager_ may only be touched from that thread.
 *
 * The framework entry points that reach Draw(), Paint(), Transform(),
 * LoadConfig(), and SaveConfig() (DrawPlugin(), PaintPlugin(),
 * SetTargetFrame(), LoadConfigPlugin(), and SaveConfigPlugin()) already
 * assert this, so plugin overrides of those methods do not need it.  Use it
 * at the top of any *other* entry point that assumes the GUI thread -- e.g. a
 * QTimer callback or an eventFilter() -- where the caller isn't the mapviz
 * framework.
 *
 * Unlike a bare Q_ASSERT (which is compiled out when QT_NO_DEBUG is defined,
 * i.e. in the Release builds that ROS packages ship), this always logs an
 * error when the check fails, and additionally aborts via Q_ASSERT in debug
 * builds.  It must be used from a non-static member function of a MapvizPlugin
 * (it relies on thread() and Logger()).
 */
#define MAPVIZ_ASSERT_GUI_THREAD() \
  do { \
    if (QThread::currentThread() != this->thread()) { \
      RCLCPP_ERROR( \
        this->Logger(), \
        "%s: called off the GUI thread; mapviz plugin state is not " \
        "thread-safe and must only be accessed on the GUI thread", __func__); \
      Q_ASSERT(!"mapviz: this function must run on the GUI thread"); \
    } \
  } while (0)

/**
 * The TF frame that TransformManager looks @p frame up through, or an empty
 * string when it doesn't use TF for it.  A frame in TF is its own TF frame,
 * even one named wgs84.  wgs84, utm and local_xy otherwise go through the
 * frame of the local XY origin.
 */
inline std::string TfFrameForLookup(
  const tf2_ros::Buffer & tf_buffer,
  const swri_transform_util::TransformManager & tf_manager,
  const std::string & frame)
{
  const std::string id = swri_transform_util::NormalizeFrameId(frame);
  if (tf_buffer._frameExists(id)) {
    return id;
  }

  if (id == swri_transform_util::_wgs84_frame || id == swri_transform_util::_utm_frame ||
    id == swri_transform_util::_local_xy_frame)
  {
    const swri_transform_util::LocalXyWgs84UtilPtr & local_xy = tf_manager.LocalXyUtil();
    if (local_xy && local_xy->Initialized()) {
      return swri_transform_util::NormalizeFrameId(local_xy->Frame());
    }
  }

  return "";
}

/**
 * False when tf_manager.GetTransform(target, source, time) would look up a
 * transform that TF can't give yet.  TransformManager waits for such a
 * transform, up to 100 ms, before it fails, and mapviz looks transforms up
 * on the GUI thread, once per frame drawn, mouse move or marker.  This
 * check doesn't wait.  True when the lookup needs nothing from TF or TF can
 * give it: TransformManager then answers at once.
 *
 * canTransform() gets no error string: when the frames are in a loop, tf2
 * writes every frame it has into it.
 */
inline bool CanTransformWithoutWaiting(
  const tf2_ros::Buffer & tf_buffer,
  const swri_transform_util::TransformManager & tf_manager,
  const std::string & target,
  const std::string & source,
  const tf2::TimePoint & time)
{
  if (swri_transform_util::NormalizeFrameId(target) ==
    swri_transform_util::NormalizeFrameId(source))
  {
    return true;
  }

  const std::string target_id = TfFrameForLookup(tf_buffer, tf_manager, target);
  const std::string source_id = TfFrameForLookup(tf_buffer, tf_manager, source);
  if (target_id.empty() || source_id.empty() || target_id == source_id) {
    return true;
  }

  return tf_buffer.canTransform(target_id, source_id, time, nullptr);
}
class MapvizPlugin : public QObject
{
  Q_OBJECT

public:
  ~MapvizPlugin() override = default;

  /**
   * Threading model
   *
   * ROS message callbacks run on a background spin thread, while rendering,
   * widgets, and the (not thread safe) TransformManager belong to the GUI
   * thread.  Plugins bridge the two with queued signals: the subscription
   * callback does any expensive, configuration-independent decoding on
   * local data, then emits the result through a signal connected to a slot
   * on this object.  Because the emitting thread differs from the receiving
   * object's thread, Qt delivers it as a queued event on the GUI thread,
   * where all plugin state may be used without locking.  Carry results in
   * shared_ptrs (declared with Q_DECLARE_METATYPE and registered with
   * qRegisterMetaType) so queued copies stay cheap.  See OdometryPlugin
   * (simple handoff) and PointCloud2Plugin (heavy decode in the callback)
   * for the pattern.
   *
   * The rules this imposes on plugin code:
   *  - Subscription callbacks must not touch widgets, the GL context,
   *    tf_manager_, or any state shared with the GUI thread; they decode
   *    and emit.
   *  - Everything else (Draw/Paint/Transform, config slots, GetTransform)
   *    runs on the GUI thread and needs no synchronization.
   */

  virtual bool Initialize(
    std::shared_ptr<tf2_ros::Buffer> tf_buffer,
    std::shared_ptr<tf2_ros::TransformListener> tf_listener,
    swri_transform_util::TransformManagerPtr tf_manager,
    QOpenGLWidget * canvas)
  {
    tf_buf_ = tf_buffer;
    tf_ = tf_listener;
    tf_manager_ = tf_manager;
    // For DevicePixels(), which draws lines and points too thin without it.
    canvas_ = canvas;
    return Initialize(canvas);
  }

  virtual void Shutdown() = 0;

  /**
   * Frees the textures, buffers and other OpenGL objects that this display has
   * made, and has Draw() make them again.
   *
   * The canvas calls this just before its OpenGL context goes away, with that
   * context current.  That happens when the canvas moves to another window, such
   * as when Mapviz's panel in rqt is dragged out.  What was made in the old
   * context can't be used in the new one, and trying to can crash Mapviz.
   *
   * It can be called for a display that hasn't been drawn, and isn't called when
   * a display is removed, which only gets Shutdown().
   */
  virtual void ReleaseGl() {}

  virtual void ClearHistory() {}

  void SetUseLatestTransforms(bool value)
  {
    if (value != use_latest_transforms_) {
      use_latest_transforms_ = value;
      Q_EMIT UseLatestTransformsChanged(use_latest_transforms_);
    }
  }

  void SetName(const std::string & name) {name_ = name;}

  std::string Name() const {return name_;}

  void SetType(const std::string & type) {type_ = type;}

  std::string Type() const {return type_;}

  int DrawOrder() const {return draw_order_;}

  void SetDrawOrder(int order)
  {
    if (draw_order_ != order) {
      draw_order_ = order;
      Q_EMIT DrawOrderChanged(draw_order_);
    }
  }

  virtual void SetNode(rclcpp::Node & node)
  {
    // node_ = node;
    node_ = node.shared_from_this();
  }

  void DrawPlugin(double x, double y, double scale)
  {
    MAPVIZ_ASSERT_GUI_THREAD();
    if (visible_ && initialized_) {
      ReportExceptions(
        "drawing", [&]() {
          meas_transform_.start();
          Transform();
          meas_transform_.stop();
          transformed_for_paint_ = true;

          meas_draw_.start();
          Draw(x, y, scale);
          meas_draw_.stop();
        });
    }
  }

  void PaintPlugin(QPainter * painter, double x, double y, double scale)
  {
    MAPVIZ_ASSERT_GUI_THREAD();
    if (visible_ && initialized_) {
      ReportExceptions(
        "painting", [&]() {
          // The canvas paints right after drawing, so the transform DrawPlugin()
          // just made is still current.
          if (!transformed_for_paint_) {
            meas_transform_.start();
            Transform();
            meas_transform_.stop();
          }
          transformed_for_paint_ = false;

          meas_paint_.start();
          Paint(painter, x, y, scale);
          meas_paint_.stop();
        });
    }
  }

  void SetTargetFrame(const std::string & frame_id)
  {
    MAPVIZ_ASSERT_GUI_THREAD();
    if (frame_id != target_frame_) {
      target_frame_ = frame_id;

      ReportExceptions(
        "changing the target frame", [&]() {
          meas_transform_.start();
          Transform();
          meas_transform_.stop();
        });

      Q_EMIT TargetFrameChanged(target_frame_);
    }
  }

  bool Visible() const {return visible_;}

  void SetVisible(bool visible)
  {
    if (visible_ != visible) {
      visible_ = visible;
      Q_EMIT VisibleChanged(visible_);
    }
  }

  bool GetTransform(
    const rclcpp::Time & stamp,
    swri_transform_util::Transform & transform,
    bool use_latest_transforms = true)
  {
    return GetTransform(source_frame_, stamp, transform, use_latest_transforms);
  }

  bool GetTransform(
    const std::string & source,
    const rclcpp::Time & stamp,
    swri_transform_util::Transform & transform,
    bool use_latest_transforms = true)
  {
    if (!initialized_) {
      return false;
    }

    tf2::TimePoint time;
    rclcpp::Time now = node_->now();

    if (use_latest_transforms_ && use_latest_transforms) {
      time = tf2::TimePointZero;
    } else {
      // Not tf2::timeFromSec(): it throws for a time 2^31 seconds or more
      // after the epoch, which a message's stamp can be.
      time = tf2::TimePoint(std::chrono::nanoseconds(stamp.nanoseconds()));
    }

    if (GetTransformWithoutWaiting(source, time, transform)) {
      return true;
    } else if (time != tf2::TimePointZero) {
      rclcpp::Duration elapsed = now - stamp;

      if (elapsed.seconds() < 0.1) {
        // If the stamped transform failed because it is too recent, find the
        // most recent transform in the cache instead.
        if (GetTransformWithoutWaiting(source, tf2::TimePointZero, transform)) {
          return true;
        }
      }
    }

    return false;
  }

  /**
   * tf_manager_->GetTransform() from source to target, except that it fails
   * at once when TF can't give the transform yet, instead of waiting up to
   * 100 ms; see CanTransformWithoutWaiting().  This runs on the GUI thread,
   * often once per marker or point: a MarkerArray of 200 markers in a frame
   * not yet connected to the fixed frame froze the GUI for 20 s.  A
   * transform that arrives later is picked up by the next message or the
   * next frame drawn.  Use this rather than tf_manager_->GetTransform() for
   * any lookup on the GUI thread.
   */
  bool GetTransformWithoutWaiting(
    const std::string & target,
    const std::string & source,
    const tf2::TimePoint & time,
    swri_transform_util::Transform & transform)
  {
    if (tf_buf_ &&
      !CanTransformWithoutWaiting(*tf_buf_, *tf_manager_, target, source, time))
    {
      return false;
    }

    return tf_manager_->GetTransform(target, source, time, transform);
  }

  /// The latest transform from source to target, without waiting.
  bool GetTransformWithoutWaiting(
    const std::string & target,
    const std::string & source,
    swri_transform_util::Transform & transform)
  {
    return GetTransformWithoutWaiting(target, source, tf2::TimePointZero, transform);
  }

  /// The transform from source to target_frame_, without waiting.
  bool GetTransformWithoutWaiting(
    const std::string & source,
    const tf2::TimePoint & time,
    swri_transform_util::Transform & transform)
  {
    return GetTransformWithoutWaiting(target_frame_, source, time, transform);
  }

  /**
   * The framework's entry points to LoadConfig()/SaveConfig().  Like
   * DrawPlugin()/PaintPlugin(), these assert the GUI thread on behalf of the
   * plugin's overrides, which read and write widgets.
   *
   * If ReadSetting() skipped settings that can't be read, LoadConfigPlugin()
   * throws an UnreadableSettings that lists them, after loading the others.
   */
  void LoadConfigPlugin(const YAML::Node & load, const std::string & path)
  {
    MAPVIZ_ASSERT_GUI_THREAD();
    unreadable_settings_.clear();
    LoadConfig(load, path);
    if (!unreadable_settings_.empty()) {
      throw UnreadableSettings(unreadable_settings_);
    }
  }

  void SaveConfigPlugin(YAML::Emitter & emitter, const std::string & path)
  {
    MAPVIZ_ASSERT_GUI_THREAD();
    SaveConfig(emitter, path);
  }

  virtual QWidget * GetConfigWidget(QWidget * /* parent */) {return nullptr;}

  virtual void PrintError(const std::string & message) = 0;
  virtual void PrintInfo(const std::string & message) = 0;
  virtual void PrintWarning(const std::string & message) = 0;

  void SetIcon(IconWidget * icon) {icon_ = icon;}

  void PrintMeasurements()
  {
    std::string header = type_ + " (" + name_ + ")";
    meas_transform_.printInfo(node_->get_logger(), header + " Transform()");
    meas_paint_.printInfo(node_->get_logger(), header + " Paint()");
    meas_draw_.printInfo(node_->get_logger(), header + " Draw()");
  }

  void PrintErrorHelper(
    QLabel * status_label,
    const std::string & message,
    double throttle = 0.0);
  void PrintInfoHelper(
    QLabel * status_label,
    const std::string & message,
    double throttle = 0.0);
  void PrintWarningHelper(
    QLabel * status_label,
    const std::string & message,
    double throttle = 0.0);

public Q_SLOTS:
  virtual void DrawIcon() {}

  /**
   * Override this to return "true" if you want QPainter support for your
   * plugin.
   */
  virtual bool SupportsPainting()
  {
    return false;
  }

Q_SIGNALS:
  void DrawOrderChanged(int draw_order);
  void SizeChanged();
  void TargetFrameChanged(const std::string & target_frame);
  void UseLatestTransformsChanged(bool use_latest_transforms);
  void VisibleChanged(bool visible);

protected:
  /**
   * Customization hooks, deliberately protected: the framework only invokes
   * them through the public wrappers (DrawPlugin(), PaintPlugin(),
   * SetTargetFrame(), LoadConfigPlugin(), SaveConfigPlugin()), which assert
   * the GUI thread before dispatching, so nothing can call these off-thread
   * through the base class.
   */

  /**
   * Draws on the Mapviz canvas using OpenGL commands; this will be called
   * before Paint();
   */
  virtual void Draw(double x, double y, double scale) = 0;

  /**
   * Draws on the Mapviz canvas using a QPainter; this is called after Draw().
   * You only need to implement this if you're actually using a QPainter.
   */
  virtual void Paint(
    QPainter * /* painter */, double /* x */,
    double /* y */, double /* scale */) {}

  virtual void Transform() = 0;

  /// Read each setting with ReadSetting(), so that one that can't be read
  /// doesn't keep the others from loading.
  virtual void LoadConfig(const YAML::Node & load, const std::string & path) = 0;
  virtual void SaveConfig(YAML::Emitter & emitter, const std::string & path) = 0;

  /**
   * Reads the setting @p key of a config as a @p T, for LoadConfig().
   *
   * A setting that can't be read, such as a word where a number belongs, gives
   * nothing, like a missing one.  LoadConfigPlugin() reports it once the other
   * settings have been loaded.
   *
   * @param[in] config The map that has the setting.
   * @param[in] key    The setting to read.
   * @param[in] group  Put before the key in the report, such as "colors." for
   *                   settings nested in "colors".
   */
  template<typename T>
  std::optional<T> ReadSetting(
    const YAML::Node & config, const std::string & key, const std::string & group = "")
  {
    return mapviz::ReadSetting<T>(
      config, key,
      [this, &group](const std::string & unreadable_key, const std::string & reason) {
        ReportUnreadableSetting(group + unreadable_key, reason);
      });
  }

  /// Has LoadConfigPlugin() report a setting that ReadSetting() can't check, such
  /// as a list with a bad entry.
  void ReportUnreadableSetting(const std::string & key, const std::string & reason)
  {
    if (!unreadable_settings_.empty()) {
      unreadable_settings_ += "; ";
    }
    unreadable_settings_ += key + " (" + reason + ")";
  }

  /**
   * Subscribe to @p topic, delivering every message to @p on_gui_thread on the
   * GUI thread.  The subscription is created on the node's default callback
   * group, so it is serviced by the background ROS spin thread; this helper
   * marshals each message onto the GUI thread through a queued invocation, so
   * @p on_gui_thread may freely touch plugin state, widgets, and tf_manager_
   * without any locking.  Use this overload when the per-message work is cheap
   * (the common "store it and repaint" case).
   *
   * The subscription is written into @p out_sub; reset it (or overwrite it via
   * another Subscribe call) to unsubscribe.  If ROS rejects @p topic as a
   * name, the error is shown with PrintError() and @p out_sub is left empty.
   */
  template<typename MsgT>
  void Subscribe(
    const std::string & topic,
    const rmw_qos_profile_t & qos,
    typename rclcpp::Subscription<MsgT>::SharedPtr & out_sub,
    std::function<void(typename MsgT::ConstSharedPtr)> on_gui_thread)
  {
    rclcpp::QoS ros_qos(rclcpp::QoSInitialization::from_rmw(qos), qos);
    try {
      out_sub = node_->create_subscription<MsgT>(
        topic, ros_qos,
        [this, cb = std::move(on_gui_thread)](typename MsgT::ConstSharedPtr msg)
        {
          // Runs on the ROS spin thread.  Hand the message to the GUI thread
          // and return immediately; using 'this' as the invocation context
          // means Qt discards the event if the plugin is destroyed, and
          // because teardown runs on the GUI thread there is no race.
          QMetaObject::invokeMethod(
            this, [this, cb, msg]() {
              ReportExceptions("handling a message", [&]() {cb(msg);});
            }, Qt::QueuedConnection);
        });
    } catch (const rclcpp::exceptions::NameValidationError & e) {
      out_sub.reset();
      ReportInvalidName(e);
    } catch (const rclcpp::exceptions::RCLError & e) {
      // Such as a QoS the middleware rejects.  Thrown out of here, it left the
      // display without a subscription and without saying why.
      out_sub.reset();
      PrintError("Could not subscribe to " + topic + ": " + e.what());
    }
  }

  /**
   * Subscribe to @p topic, running @p decode on the background ROS spin thread
   * and delivering its result to @p on_gui_thread on the GUI thread.  Use this
   * overload when decoding a message is expensive (e.g. unpacking a point
   * cloud) and you want that work off the GUI thread.
   *
   * @p decode is a plain function pointer, not a std::function: it therefore
   * cannot capture, which structurally prevents it from touching plugin state
   * from the spin thread.  It must depend only on the message (any
   * configuration-dependent work belongs in @p on_gui_thread).  Its result is
   * moved into a shared_ptr and marshaled to the GUI thread.  Invalid topic
   * names are handled as in the overload above.
   */
  template<typename MsgT, typename DecodedT>
  void Subscribe(
    const std::string & topic,
    const rmw_qos_profile_t & qos,
    typename rclcpp::Subscription<MsgT>::SharedPtr & out_sub,
    DecodedT (* decode)(const typename MsgT::ConstSharedPtr &),
    std::function<void(std::shared_ptr<DecodedT>)> on_gui_thread)
  {
    rclcpp::QoS ros_qos(rclcpp::QoSInitialization::from_rmw(qos), qos);
    try {
      out_sub = node_->create_subscription<MsgT>(
        topic, ros_qos,
        [this, decode, cb = std::move(on_gui_thread)](typename MsgT::ConstSharedPtr msg)
        {
          // Runs on the ROS spin thread.  'decode' may only look at the
          // message; the decoded result is handed to the GUI thread.
          auto decoded = std::make_shared<DecodedT>(decode(msg));
          QMetaObject::invokeMethod(
            this, [this, cb, decoded]() {
              ReportExceptions("handling a message", [&]() {cb(decoded);});
            }, Qt::QueuedConnection);
        });
    } catch (const rclcpp::exceptions::NameValidationError & e) {
      out_sub.reset();
      ReportInvalidName(e);
    } catch (const rclcpp::exceptions::RCLError & e) {
      // Such as a QoS the middleware rejects.  Thrown out of here, it left the
      // display without a subscription and without saying why.
      out_sub.reset();
      PrintError("Could not subscribe to " + topic + ": " + e.what());
    }
  }

  /**
   * Create a publisher on the mapviz node.  Publishing is thread-safe, so this
   * may be called from the GUI thread.  Arguments are forwarded to
   * rclcpp::Node::create_publisher().  If ROS rejects the topic as a name, the
   * error is shown with PrintError() and nullptr is returned, so check the
   * result before publishing.
   */
  template<typename MsgT, typename ... Args>
  typename rclcpp::Publisher<MsgT>::SharedPtr Publisher(Args &&... args)
  {
    try {
      return node_->create_publisher<MsgT>(std::forward<Args>(args)...);
    } catch (const rclcpp::exceptions::NameValidationError & e) {
      ReportInvalidName(e);
      return nullptr;
    }
  }

  /**
   * Shows a topic or service name that ROS rejected, such as one containing a
   * space, on the plugin's status line.  The name is kept as entered so the
   * user can correct it; the plugin just has nothing to subscribe or publish
   * to until then.
   */
  void ReportInvalidName(const rclcpp::exceptions::NameValidationError & e)
  {
    PrintError("Invalid " + e.name_type + " \"" + e.name + "\": " + e.error_msg);
  }

  /**
   * Runs @p action, and shows what it throws with PrintError() as an error
   * while @p doing, such as "drawing".
   *
   * An exception that leaves a slot or an event handler ends the program when
   * mapviz runs in rqt.  On its own, mapviz catches it in
   * MapvizApplication::notify(), but rqt has its own application object.  The
   * framework runs a plugin's message handlers and its Draw(), Paint() and
   * Transform() through this.  Use it for other slots that could throw.
   */
  template<typename ActionT>
  void ReportExceptions(const std::string & doing, const ActionT & action)
  {
    try {
      action();
    } catch (const std::exception & e) {
      PrintError("Error while " + doing + ": " + e.what());
    }
  }

  /// The mapviz node's logger.  Safe to call from any thread.
  rclcpp::Logger Logger() const
  {
    return node_ ? node_->get_logger() : rclcpp::get_logger("mapviz");
  }

  /// The current time from the mapviz node's clock.
  rclcpp::Time Now() const {return node_->now();}

  /// The mapviz node's clock.
  rclcpp::Clock::SharedPtr Clock() const {return node_->get_clock();}

  /**
   * The time a message's header stamp gives.  Use this instead of converting
   * the stamp to rclcpp::Time directly: rclcpp::Time can't hold a time before
   * the epoch and throws for one, and a throw in a message callback ends
   * mapviz.  A negative stamp gives time 0, which transform lookups treat as
   * "the latest transform".
   */
  static rclcpp::Time MessageTime(const builtin_interfaces::msg::Time & stamp)
  {
    if (stamp.sec < 0) {
      return rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
    return rclcpp::Time(stamp, RCL_ROS_TIME);
  }

  /**
   * Direct access to the underlying node, for APIs the safe helpers above do
   * not wrap (image_transport, service clients, node introspection).  You are
   * responsible for the thread-safety of anything you do with it: in
   * particular, never register a subscription/timer callback here that
   * touches plugin state, since those run on the background spin thread --
   * use Subscribe() instead.  For the topic/service selection dialogs, use
   * TopicSource() instead of handing over the node.
   */
  rclcpp::Node::SharedPtr NodeUnsafe() {return node_;}

  /**
   * A restricted view of the node for topic/service discovery (e.g. the
   * SelectTopicDialog): thread-safe, read-only graph queries and a logger,
   * with none of NodeUnsafe()'s caveats.  Once ROS has shut down, as after
   * Ctrl-C, the queries find nothing.
   */
  mapviz::TopicSource TopicSource() const
  {
    // The queries throw after a shutdown, and timers keep asking until the
    // window closes.
    const auto ok = [node = node_] {
        return rclcpp::ok(node->get_node_base_interface()->get_context());
      };
    return {
      [node = node_, ok] {
        return ok() ? node->get_topic_names_and_types() : mapviz::TopicSource::NamesAndTypes{};
      },
      [node = node_, ok] {
        return ok() ? node->get_service_names_and_types() : mapviz::TopicSource::NamesAndTypes{};
      },
      Logger(),
      [node = node_](const std::string & topic) -> std::string {
        try {
          return node->get_node_topics_interface()->resolve_topic_name(topic);
        } catch (const std::exception &) {
          return "";
        }
      }
    };
  }

  bool initialized_;
  bool visible_;
  // Set by DrawPlugin() for the PaintPlugin() that follows it in a frame.
  bool transformed_for_paint_ = false;

  QOpenGLWidget * canvas_;
  IconWidget * icon_;

  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_;
  swri_transform_util::TransformManagerPtr tf_manager_;

  std::string target_frame_;
  std::string source_frame_;
  std::string type_;
  std::string name_;

  bool use_latest_transforms_;

  int draw_order_;

  virtual bool Initialize(QOpenGLWidget * canvas) = 0;

  MapvizPlugin()
  : initialized_(false),
    visible_(true),
    canvas_(nullptr),
    icon_(nullptr),
    tf_(),
    target_frame_(""),
    source_frame_(""),
    use_latest_transforms_(false),
    draw_order_(0),
    node_(nullptr)
  {}

  /**
   * Reads the QoS a config saved with SaveQosConfig() into @p qos.
   *
   * A value that isn't one of the policy's settings (or a negative depth) is
   * ignored with a warning, keeping what @p qos had: cast to the rmw enums it
   * was undefined behavior, and rcl then refused the subscription.
   */
  void LoadQosConfig(
    const YAML::Node & node, rmw_qos_profile_t & qos,
    const std::string prefix = "")
  {
    auto read = [this, &node, &prefix](
      const std::string & key, std::initializer_list<int> valid, auto & field)
      {
        const std::optional<int> value = ReadSetting<int>(node, prefix + key);
        if (!value) {
          return;
        }
        if (std::find(valid.begin(), valid.end(), *value) == valid.end()) {
          RCLCPP_WARN(
            Logger(), "Ignoring %s%s: %d is not one of its settings", prefix.c_str(),
            key.c_str(), *value);
          return;
        }
        field = static_cast<std::remove_reference_t<decltype(field)>>(*value);
      };

    if (const auto depth = ReadSetting<int>(node, prefix + "qos_depth")) {
      if (*depth < 0) {
        RCLCPP_WARN(Logger(), "Ignoring %sqos_depth: %d is negative", prefix.c_str(), *depth);
      } else {
        qos.depth = static_cast<size_t>(*depth);
      }
    }
    read(
      "qos_history", {RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT, RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        RMW_QOS_POLICY_HISTORY_KEEP_ALL}, qos.history);
    read(
      "qos_reliability", {RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT,
        RMW_QOS_POLICY_RELIABILITY_RELIABLE, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT},
      qos.reliability);
    read(
      "qos_durability", {RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT,
        RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, RMW_QOS_POLICY_DURABILITY_VOLATILE},
      qos.durability);
  }

  void SaveQosConfig(
    YAML::Emitter & emitter, const rmw_qos_profile_t & qos,
    const std::string prefix = "") const
  {
    emitter << YAML::Key << prefix + "qos_depth" << YAML::Value << qos.depth;
    emitter << YAML::Key << prefix + "qos_history" << YAML::Value << qos.history;
    emitter << YAML::Key << prefix + "qos_reliability" << YAML::Value << qos.reliability;
    emitter << YAML::Key << prefix + "qos_durability" << YAML::Value << qos.durability;
  }

  /**
   * Converts a size in the canvas's logical pixels to device pixels.
   *
   * The canvas lays the map out in logical pixels, but glLineWidth() and
   * glPointSize() take device pixels, so pass sizes through this to keep lines
   * and points the same apparent width at every display scale.
   */
  float DevicePixels(double logical_pixels) const
  {
    const double ratio = canvas_ ? canvas_->devicePixelRatioF() : 1.0;
    return static_cast<float>(logical_pixels * ratio);
  }

  // Dealing with YAML frequently requires trimming whitespace from strings
  inline std::string TrimString(const std::string & str)
  {
    // Not std::isspace(): a char of UTF-8 text can be negative, which it doesn't
    // allow, and as an unsigned char some count as spaces on macOS.
    constexpr std::string_view whitespace = " \t\n\v\f\r";
    const size_t begin = str.find_first_not_of(whitespace);
    if (begin == std::string::npos) {
      return "";
    }
    return str.substr(begin, str.find_last_not_of(whitespace) - begin + 1);
  }

private:
  // The mapviz node.  Private so plugins reach it only through the accessors
  // above (Subscribe(), Publisher(), Logger(), Now(), Clock(), NodeUnsafe()),
  // which steer subscription callbacks onto the GUI thread and make raw,
  // thread-unsafe access explicit at the call site.
  std::shared_ptr<rclcpp::Node> node_;

  // The settings that ReadSetting() couldn't read during LoadConfigPlugin().
  std::string unreadable_settings_;

  // Collect basic profiling info to know how much time each plugin
  // spends in Transform(), Paint(), and Draw().
  Stopwatch meas_transform_;
  Stopwatch meas_paint_;
  Stopwatch meas_draw_;

  // Deduplicates status messages; the print helpers can be called from the
  // ROS spin thread, so the label text can't be read there for comparison.
  std::mutex status_mutex_;
  std::string last_status_msg_;
  std::map<std::string, std::chrono::steady_clock::time_point> logged_status_;

  // Returns true the first time each unique message is seen; used so the
  // status label and log are only updated when the message changes.
  bool StatusMessageChanged(const std::string & message)
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (message == last_status_msg_) {
      return false;
    }
    last_status_msg_ = message;
    return true;
  }

  // Returns false for a status message logged within the last ten seconds.
  // A display whose status alternates between two messages, such as an
  // error for one marker and "OK" for the next, changes status every frame,
  // and logged two lines a frame.
  bool ShouldLogStatus(const std::string & message)
  {
    const auto now = std::chrono::steady_clock::now();
    const auto interval = std::chrono::seconds(10);
    std::lock_guard<std::mutex> lock(status_mutex_);
    auto found = logged_status_.find(message);
    if (found != logged_status_.end() && now - found->second < interval) {
      return false;
    }
    if (logged_status_.size() >= 32) {
      for (auto it = logged_status_.begin(); it != logged_status_.end(); ) {
        it = now - it->second < interval ? std::next(it) : logged_status_.erase(it);
      }
    }
    if (logged_status_.size() < 32) {
      logged_status_[message] = now;
    }
    return true;
  }
};
typedef std::shared_ptr<MapvizPlugin> MapvizPluginPtr;

// Implementation
//
// The print helpers may be called from the ROS spin thread, but QLabel can
// only be touched from the GUI thread, so the label update is posted to the
// label's thread with a queued invocation when necessary.  The label is used
// as the invocation context so pending updates are dropped if it is deleted.
inline void MapvizPlugin::PrintErrorHelper(
  QLabel * status_label, const std::string & full_message,
  double throttle)
{
  const std::string message = ShortStatus(full_message);
  if (!StatusMessageChanged(message)) {
    return;
  }

  if (ShouldLogStatus(message)) {
    auto logger = node_ ? node_->get_logger() : rclcpp::get_logger("mapviz");
    if (throttle > 0.0) {
      RCLCPP_ERROR(logger, "Error: %s", message.c_str());
    } else {
      RCLCPP_ERROR(logger, "%s", message.c_str());
    }
  }
  auto update_label = [status_label, message]() {
      SetStatusLevel(status_label, StatusLevel::Error);
      status_label->setText(QString::fromStdString(StatusText(message)));
    };
  if (QThread::currentThread() == status_label->thread()) {
    update_label();
  } else {
    QMetaObject::invokeMethod(status_label, update_label, Qt::QueuedConnection);
  }
}

inline void MapvizPlugin::PrintInfoHelper(
  QLabel * status_label, const std::string & full_message,
  double throttle)
{
  const std::string message = ShortStatus(full_message);
  if (!StatusMessageChanged(message)) {
    return;
  }

  if (ShouldLogStatus(message)) {
    auto logger = node_ ? node_->get_logger() : rclcpp::get_logger("mapviz");
    if (throttle > 0.0) {
      RCLCPP_INFO(logger, "%s", message.c_str());
    } else {
      RCLCPP_INFO(logger, "%s", message.c_str());
    }
  }
  auto update_label = [status_label, message]() {
      SetStatusLevel(status_label, StatusLevel::Info);
      status_label->setText(QString::fromStdString(StatusText(message)));
    };
  if (QThread::currentThread() == status_label->thread()) {
    update_label();
  } else {
    QMetaObject::invokeMethod(status_label, update_label, Qt::QueuedConnection);
  }
}

inline void MapvizPlugin::PrintWarningHelper(
  QLabel * status_label, const std::string & full_message,
  double throttle)
{
  const std::string message = ShortStatus(full_message);
  if (!StatusMessageChanged(message)) {
    return;
  }

  if (ShouldLogStatus(message)) {
    auto logger = node_ ? node_->get_logger() : rclcpp::get_logger("mapviz");
    if (throttle > 0.0) {
      RCLCPP_WARN(logger, "%s", message.c_str());
    } else {
      RCLCPP_WARN(logger, "%s", message.c_str());
    }
  }
  auto update_label = [status_label, message]() {
      SetStatusLevel(status_label, StatusLevel::Warning);
      status_label->setText(QString::fromStdString(StatusText(message)));
    };
  if (QThread::currentThread() == status_label->thread()) {
    update_label();
  } else {
    QMetaObject::invokeMethod(status_label, update_label, Qt::QueuedConnection);
  }
}

}   // namespace mapviz

#endif  // MAPVIZ__MAPVIZ_PLUGIN_HPP_
