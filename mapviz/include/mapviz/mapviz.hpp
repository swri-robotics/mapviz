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

#ifndef MAPVIZ__MAPVIZ_HPP_
#define MAPVIZ__MAPVIZ_HPP_

// QT libraries
#include <QtGui/QtGui>  // IWYU pragma: keep
#include <QDialog>  // IWYU pragma: keep
#include <QMenu>
#include <QTimer>
#include <QString>
#include <QShowEvent>  // IWYU pragma: keep
#include <QCloseEvent>  // IWYU pragma: keep
#include <QListWidgetItem>
#include <QModelIndex>  // IWYU pragma: keep
#include <QColor>
#include <QToolButton>
#include <QWidget>
#include <QStringList>  // IWYU pragma: keep
#include <QMainWindow>
#include <QShortcut>  // IWYU pragma: keep
#include <QAction>
#include <QEvent>  // IWYU pragma: keep
#include <QImage>
#include <QLabel>
#include <QObject>
#include <QPushButton>
#include <QThread>
#include <Qt>
#include <yaml-cpp/yaml.h>  // IWYU pragma: keep

// C++ standard libraries
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>  // IWYU pragma: keep

#include "swri_transform_util/transform_manager.h"
#include <mapviz_interfaces/srv/add_mapviz_display.hpp>  // Service
#include <mapviz_interfaces/srv/remove_mapviz_display.hpp>  // Service
#include <mapviz/display_loader.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/video_writer.hpp>

// ROS libraries
#include <rclcpp/rclcpp.hpp>
#include "rclcpp/version.h"  // IWYU pragma: keep
#include <pluginlib/class_loader.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <std_srvs/srv/empty.hpp>  // IWYU pragma: keep

// Auto-generated UI files
#include "ui/ui_mapviz.h"
#include "ui/ui_pluginselect.h"  // IWYU pragma: keep
#include "mapviz/stopwatch.hpp"

namespace mapviz
{
class Mapviz : public QMainWindow
{
  Q_OBJECT

public:
  Mapviz(
    bool is_standalone,
    int argc,
    char ** argv,
    QWidget * parent = 0,
    Qt::WindowFlags flags = Qt::WindowFlags());
  ~Mapviz();

  /**
   * Saves the configuration, stops handling ROS messages, and shuts every
   * display down.  Standalone mapviz does this when its window closes, and
   * rqt when it unloads the plugin.  Only the first call does anything.
   */
  void Shutdown();

  rclcpp::Node::SharedPtr GetNode();

  void Initialize();

public Q_SLOTS:
  void AutoSave();
  void OpenConfig();
  void SaveConfig();
  void ClearConfig();
  void SelectNewDisplay();
  /// Sets the frames, and adds a map, and displays for the point clouds, paths,
  /// routes and GPS fixes that are being published and not shown yet.  Asks first
  /// if there are displays already.
  void AutoSetup();
  void RemoveDisplay();
  void RemoveDisplay(QListWidgetItem * item);
  void DuplicateDisplay();
  void DuplicateDisplay(QListWidgetItem * item);
  void RenameDisplay();
  void RenameDisplay(QListWidgetItem * item);
  void RenamePlugin(QListWidgetItem * item, const QString & name);
  void ReorderDisplays();
  void FixedFrameSelected(const QString & text);
  void TargetFrameSelected(const QString & text);
  void ToggleUseLatestTransforms(bool on);
  void UpdateFrames();
  void SpinOnce();
  void UpdateSizeHints();
  void ToggleConfigPanel(bool on);
  void TogglePinConfigPanel(bool pinned);
  void ToggleStatusBar(bool on);
  void ToggleCaptureTools(bool on);
  void ToggleFixOrientation(bool on);
  void ToggleRotate90(bool on);
  void ToggleEnableAntialiasing(bool on);
  void ToggleShowPlugin(QListWidgetItem * item, bool visible);
  void ToggleRecord(bool on);
  void SetImageTransport(QAction * transport_action);
  void UpdateImageTransportMenu();
  void CaptureVideoFrame();
  void StopRecord();
  void Screenshot();
  void Force720p(bool on);
  void Force480p(bool on);
  void SetResizable(bool on);
  void SelectBackgroundColor(const QColor & color);
  void SetMinViewScale(double scale);
  void SetMaxViewScale(double scale);
  void SetLean(int percent);
  void SetCaptureDirectory();
  void Hover(double x, double y, double scale);
  void Recenter();
  void HandleProfileTimer();
  void ClearHistory();

Q_SIGNALS:
  /**
   * Emitted every time a frame is grabbed when Mapviz is in video recording
   * mode, typically at a rate of 30 FPS.
   * Note that the QImage emitted says its format is ARGB, but its pixel
   * order is actually BGRA.
   */
  void FrameGrabbed(QImage);
  void ImageTransportChanged();

protected:
  void Open(const std::string & filename);
  void Save(const std::string & filename);

  MapvizPluginPtr CreateNewDisplay(
    const std::string & name,
    const std::string & type,
    bool visible,
    bool collapsed,
    int draw_order = 0);

  /// Every TF frame, with its parent, or an empty string for one without.
  std::map<std::string, std::string> FrameParents() const;
  /// Lists TF's frames in the fixed and target frame boxes.
  void UpdateFrameLists();

  /// Creates and configures a display.  Throws if that fails, or some of its
  /// settings can't be read, in which case the display stays in the list.
  void LoadDisplay(
    const DisplaySpec & display, const std::string & config_path, int draw_order = 0);

  void AddDisplay(
    const mapviz_interfaces::srv::AddMapvizDisplay::Request::SharedPtr req,
    mapviz_interfaces::srv::AddMapvizDisplay::Response::SharedPtr resp);

  // Handles the remove_mapviz_display service.
  void RemoveDisplays(
    const mapviz_interfaces::srv::RemoveMapvizDisplay::Request::SharedPtr req,
    mapviz_interfaces::srv::RemoveMapvizDisplay::Response::SharedPtr resp);

  void ClearDisplays();
  void AdjustWindowSize();

  QString GetDefaultConfigPath();

  virtual void showEvent(QShowEvent * event);
  virtual void closeEvent(QCloseEvent * event);
  bool eventFilter(QObject * object, QEvent * event) override;
  bool event(QEvent * event) override;

  // Sizes that follow the font or the display scale (the small icon buttons,
  // the theme's style sheet, header icons and chevrons) are computed once and
  // have to be recomputed when either changes: mapviz moving to a monitor
  // with a different scale factor, a monitor being added or removed, or the
  // system font changing.  Requests are coalesced into one refresh.
  void SizeToolButtons();
  int PinnedPanelMinimumWidth() const;
  void ScheduleAppearanceRefresh();
  void RefreshScaledAppearance();

  static const QString ROS_WORKSPACE_VAR;
  static const QString MAPVIZ_CONFIG_FILE;
  static const char IMAGE_TRANSPORT_PARAM[];

  Ui::mapviz ui_;

  QMenu * image_transport_menu_;

  QTimer frame_timer_;
  QTimer spin_timer_;
  QTimer save_timer_;
  QTimer record_timer_;
  QTimer profile_timer_;

  QLabel * xy_pos_label_;
  QLabel * lat_lon_pos_label_;

  QWidget * spacer1_;
  QWidget * spacer2_;
  QWidget * spacer3_;
  QPushButton * recenter_button_;
  QPushButton * rec_button_;
  QPushButton * stop_button_;
  QPushButton * screenshot_button_;

  int argc_;
  char ** argv_;

  bool is_standalone_;
  bool initialized_;
  bool shut_down_ = false;
  bool force_720p_;
  bool force_480p_;
  bool resizable_;
  QColor background_;

  std::string capture_directory_;
  QThread video_thread_;
  VideoWriter * vid_writer_;

  bool updating_frames_;
  /// The TF frames that the frame lists were last filled with.
  std::vector<std::string> listed_frames_;
  /// Whether Mapviz still chooses the fixed frame, because nothing has set it.
  bool choose_fixed_frame_;

  std::shared_ptr<rclcpp::Node> node_;

  // Spins only gui_callback_group_ (currently the add_mapviz_display and
  // remove_mapviz_display services, which manipulate widgets); pumped from a QTimer on the GUI
  // thread via SpinOnce().
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::CallbackGroup::SharedPtr gui_callback_group_;

  // Spins everything else on the node (plugin subscriptions, tf, etc.) on a
  // background thread so message waiting and decoding never block the GUI.
  // Plugin callbacks hand their results to the GUI thread through queued
  // signal connections, so no data locking is needed; the only
  // synchronization is plugin_teardown_mutex_, which keeps a plugin from
  // being destroyed while one of its callbacks is being dispatched.
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> ros_executor_;
  std::thread ros_spin_thread_;
  std::atomic_bool spinning_;
  std::mutex plugin_teardown_mutex_;

  void StopSpinThread();

  rclcpp::Service<mapviz_interfaces::srv::AddMapvizDisplay>::SharedPtr add_display_srv_;
  rclcpp::Service<mapviz_interfaces::srv::RemoveMapvizDisplay>::SharedPtr remove_display_srv_;
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_;
  swri_transform_util::TransformManagerPtr tf_manager_;

  pluginlib::ClassLoader<MapvizPlugin> * loader_;
  MapCanvas * canvas_;
  std::map<QListWidgetItem *, MapvizPluginPtr> plugins_;

  // Config dock pin/auto-hide
  QToolButton * pin_button_ = nullptr;
  QLabel * title_label_ = nullptr;
  QWidget * collapsed_label_ = nullptr;
  bool config_panel_pinned_ = false;
  int pinned_panel_width_;

  Stopwatch meas_spin_;

  bool appearance_refresh_pending_ = false;
  bool screen_signals_connected_ = false;
};
}   // namespace mapviz

#endif  // MAPVIZ__MAPVIZ_HPP_
