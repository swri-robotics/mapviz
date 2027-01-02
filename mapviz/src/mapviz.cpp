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

#include <mapviz/mapviz.hpp>

// C++ standard libraries
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <ctime>
#include <functional>
#include <iomanip>
#include <iterator>

#if CV_MAJOR_VERSION > 2
#include <opencv2/videoio/videoio.hpp>  // IWYU pragma: keep
#endif

// QT libraries
#if QT_VERSION >= 0x050000
#include <QtWidgets/QApplication>  // IWYU pragma: keep
#else
#include <QtGui/QApplication>
#endif
#include <QFileDialog>
#include <QActionGroup>
#include <QLabel>
#include <QMessageBox>
#include <QProcessEnvironment>
#include <QFileInfo>
#include <QListWidgetItem>
#include <QEvent>
#include <QHBoxLayout>
#include <QPainter>
#include <QVBoxLayout>
#include <QAbstractButton>
#include <QScreen>
#include <QTimer>
#include <QWindow>
#include <QApplication>
#include <QChar>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFontMetrics>
#include <QGuiApplication>
#include <QKeySequence>
#include <QLayout>
#include <QList>
#include <QListWidget>
#include <QMargins>
#include <QPushButton>
#include <QRect>
#include <QShortcut>
#include <QSize>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStatusBar>
#include <QStringAlgorithms>
#include <QtGlobal>

// YAML libraries
#include <yaml-cpp/yaml.h>

// Other Project libraries
#include "swri_math_util/constants.h"
#include "swri_transform_util/frames.h"
#include <mapviz/auto_setup.hpp>
#include <mapviz/capture_filename.hpp>
#include <mapviz/config_item.hpp>
#include <mapviz/display_loader.hpp>
#include <mapviz/lean_25d.hpp>
#include <mapviz/theme.hpp>
#include <image_transport/image_transport.hpp>
#include "swri_transform_util/transform.h"
#include "swri_transform_util/transform_manager.h"
#include "ui_configitem.h"  // NOLINT(build/include_subdir)
#include "ui_mapviz.h"  // NOLINT(build/include_subdir)
#include "ui_pluginselect.h"  // NOLINT(build/include_subdir)
#include <mapviz/color_button.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/video_writer.hpp>
#include <mapviz/widgets.hpp>
#include <marti_common_msgs/msg/key_value.hpp>
#include <opencv2/core.hpp>
#include <pluginlib/exceptions.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/time.hpp>

namespace mapviz
{

// Constants for VerticalLabel padding. Arbitrarily chosen to look good with
// the default font and size
constexpr int VERTICAL_LABEL_PADDING_VERTICAL = 4;
constexpr int VERTICAL_LABEL_PADDING_HORIZONTAL = 8;

// Minimum width for config panel when pinned.  This has to cover the widest row
// the dock lays out, otherwise Qt quietly overrides it: a QLayout never shrinks
// below its own minimum, so asking for less than the contents need leaves
// resizeDocks() and setMinimumWidth() with no effect.  The Add/Duplicate/Remove/
// Rename row is the widest at roughly 370 pixels; the settings grid above it
// needs about 305.  Both grow with display DPI and font scaling, so this is a
// floor rather than an exact fit.
constexpr int CONFIG_PANEL_PINNED_WIDTH = 380;
// Minimum width for collapsed state, set to accommodate the vertical label
constexpr int CONFIG_PANEL_COLLAPSED_WIDTH = 28;

// A label that paints its text rotated 90° clockwise (reads top-to-bottom)
class VerticalLabel : public QWidget
{
public:
  explicit VerticalLabel(const QString & text, QWidget * parent = nullptr)
  : QWidget(parent), text_(text)
  {
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Expanding);
  }
  QSize sizeHint() const override
  {
    QFontMetrics fm(font());
    return QSize(
      fm.height() + VERTICAL_LABEL_PADDING_VERTICAL, fm.horizontalAdvance(
        text_) + VERTICAL_LABEL_PADDING_HORIZONTAL);
  }
  QSize minimumSizeHint() const override {return sizeHint();}

protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    QFont f = font();
    f.setBold(true);
    p.setFont(f);
    p.translate(width(), 0);
    p.rotate(90);
    p.drawText(QRect(4, 0, height(), width()), Qt::AlignVCenter | Qt::AlignLeft, text_);
  }

private:
  QString text_;
};

const QString Mapviz::ROS_WORKSPACE_VAR = "ROS_WORKSPACE";
const QString Mapviz::MAPVIZ_CONFIG_FILE = "/.mapviz_config";
const char Mapviz::IMAGE_TRANSPORT_PARAM[] = "image_transport";

Mapviz::Mapviz(bool is_standalone, int argc, char ** argv, QWidget * parent, Qt::WindowFlags flags)
: QMainWindow(parent, flags),
  xy_pos_label_(new QLabel("fixed: 0.0,0.0")),
  lat_lon_pos_label_(new QLabel("lat/lon: 0.0,0.0")),
  argc_(argc),
  argv_(argv),
  is_standalone_(is_standalone),
  initialized_(false),
  force_720p_(false),
  force_480p_(false),
  resizable_(true),
  background_(Qt::gray),
  capture_directory_("~"),
  vid_writer_(nullptr),
  updating_frames_(false),
  choose_fixed_frame_(true),
  node_(nullptr),
  canvas_(nullptr),
  pin_button_(nullptr),
  title_label_(nullptr),
  collapsed_label_(nullptr),
  config_panel_pinned_(true),
  pinned_panel_width_(CONFIG_PANEL_PINNED_WIDTH)
{
  // Multiple users could be using mapviz, so its name needs to be anonymous,
  // but ROS 2 Dashing doesn't have a way to set that through node options;
  // we manually do it the same way that ros::init did in ROS 1
  std::stringstream name;
  name << "mapviz";
  char buf[200];
  std::snprintf(
    buf, sizeof(buf), "_%" PRIu64,
    static_cast<uint64_t>(rclcpp::Clock().now().nanoseconds()));
  name << buf;
  node_ = std::make_shared<rclcpp::Node>(name.str());

  // Callbacks that must run on the GUI thread (the add_mapviz_display
  // service creates widgets) go in this group, which is spun by executor_
  // from a QTimer.  The rest of the node's callbacks are serviced by
  // ros_executor_ on a background thread; see Initialize().
  gui_callback_group_ = node_->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive,
    false /* don't add to the executor that spins the node */);
  executor_.add_callback_group(gui_callback_group_, node_->get_node_base_interface());

  ros_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  ros_executor_->add_node(node_);
  spinning_ = false;

  QString default_path = GetDefaultConfigPath();
  node_->declare_parameter("config", default_path.toStdString());
  node_->declare_parameter("auto_save_backup", true);
  node_->declare_parameter("print_profile_data", false);
  node_->declare_parameter(IMAGE_TRANSPORT_PARAM, "raw");

  // Appearance only.  Standalone, mapviz owns the application and themes all
  // of it; embedded in rqt, it leaves the host's look alone and styles just
  // its own widgets from the host's palette.
  if (is_standalone_) {
    Theme::Apply(Theme::SavedMode());
  }

  ui_.setupUi(this);

  if (!is_standalone_) {
    Theme::ApplyTo(this);
  }
  NormalizeConfigForm(ui_.widget_2);

  // Set up custom title bar for configdock with pin button
  {
    QWidget * title_bar = new QWidget(ui_.configdock);
    title_bar->setObjectName("config_title");
    QHBoxLayout * title_layout = new QHBoxLayout(title_bar);
    title_layout->setContentsMargins(4, 4, 4, 2);
    title_layout->setSpacing(4);

    pin_button_ = new QToolButton(title_bar);
    pin_button_->setCheckable(true);
    pin_button_->setChecked(true);
    pin_button_->setToolTip("Pin panel (unpin to auto-hide)");
    pin_button_->setIcon(Theme::Icon(ThemeIcon::Pin));
    pin_button_->setAutoRaise(true);
    title_layout->addWidget(pin_button_);

    title_label_ = new QLabel("Config", title_bar);
    QFont title_font = title_label_->font();
    title_font.setBold(true);
    title_label_->setFont(title_font);
    title_layout->addWidget(title_label_);
    title_layout->addStretch();

    title_bar->setLayout(title_layout);
    ui_.configdock->setTitleBarWidget(title_bar);

    connect(pin_button_, SIGNAL(toggled(bool)), this, SLOT(TogglePinConfigPanel(bool)));
    ui_.configdock->installEventFilter(this);
    ui_.configs->viewport()->installEventFilter(this);
  }

  // Add vertical label to dock contents for collapsed state
  collapsed_label_ = new VerticalLabel("Config", ui_.dockWidgetContents);
  collapsed_label_->setVisible(false);
  ui_.verticalLayout->insertWidget(0, collapsed_label_);

  xy_pos_label_->setVisible(false);
  lat_lon_pos_label_->setVisible(false);

  ui_.statusbar->addPermanentWidget(xy_pos_label_);
  ui_.statusbar->addPermanentWidget(lat_lon_pos_label_);

  spacer1_ = new QWidget(ui_.statusbar);
  ui_.statusbar->addPermanentWidget(spacer1_);

  screenshot_button_ = new QPushButton();
  screenshot_button_->setObjectName("screenshotbutton");
  screenshot_button_->setIcon(Theme::Icon(ThemeIcon::Screenshot));
  screenshot_button_->setFlat(true);
  screenshot_button_->setToolTip("Capture screenshot of display canvas");
  ui_.statusbar->addPermanentWidget(screenshot_button_);

  spacer2_ = new QWidget(ui_.statusbar);
  ui_.statusbar->addPermanentWidget(spacer2_);

  rec_button_ = new QPushButton();
  rec_button_->setObjectName("recordbutton");
  rec_button_->setIcon(Theme::Icon(ThemeIcon::Record));
  rec_button_->setCheckable(true);
  rec_button_->setFlat(true);
  rec_button_->setToolTip("Start recording video of display canvas");
  ui_.statusbar->addPermanentWidget(rec_button_);

  stop_button_ = new QPushButton();
  stop_button_->setObjectName("stopbutton");
  stop_button_->setIcon(Theme::Icon(ThemeIcon::Stop));
  stop_button_->setToolTip("Stop recording video of display canvas");
  stop_button_->setEnabled(false);
  stop_button_->setFlat(true);
  ui_.statusbar->addPermanentWidget(stop_button_);

  spacer3_ = new QWidget(ui_.statusbar);
  ui_.statusbar->addPermanentWidget(spacer3_);

  recenter_button_ = new QPushButton();
  recenter_button_->setObjectName("recenterbutton");
  recenter_button_->setIcon(Theme::Icon(ThemeIcon::Recenter));
  recenter_button_->setToolTip("Reset the viewport to the default location and zoom level");
  recenter_button_->setFlat(true);
  ui_.statusbar->addPermanentWidget(recenter_button_);

  SizeToolButtons();

  ui_.statusbar->setVisible(true);

  QActionGroup * group = new QActionGroup(this);

  ui_.actionForce_720p->setActionGroup(group);
  ui_.actionForce_480p->setActionGroup(group);
  ui_.actionResizable->setActionGroup(group);

  ui_.targetframe->addItem("<none>");

  canvas_ = new MapCanvas(this);
  setCentralWidget(canvas_);

  connect(
    canvas_,
    SIGNAL(Hover(double,double,double)),  // NOLINT(whitespace/comma)
    this,
    SLOT(Hover(double,double,double)));  // NOLINT(whitespace/comma)
  connect(ui_.configs, SIGNAL(ItemsMoved()), this, SLOT(ReorderDisplays()));
  connect(ui_.actionExit, SIGNAL(triggered()), this, SLOT(close()));
  connect(ui_.actionClear, SIGNAL(triggered()), this, SLOT(ClearConfig()));
  connect(
    ui_.bg_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(SelectBackgroundColor(const QColor&)));

  connect(ui_.autobutton, &QPushButton::clicked, this, &Mapviz::AutoSetup);
  connect(ui_.duplicatebutton, SIGNAL(clicked()), this, SLOT(DuplicateDisplay()));
  connect(ui_.renamebutton, SIGNAL(clicked()), this, SLOT(RenameDisplay()));

  connect(
    ui_.min_view_scale,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(SetMinViewScale(double)));
  connect(
    ui_.max_view_scale,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(SetMaxViewScale(double)));
  connect(
    ui_.lean_25d,
    SIGNAL(valueChanged(int)),
    this,
    SLOT(SetLean(int)));

  connect(recenter_button_, SIGNAL(clicked()), this, SLOT(Recenter()));
  connect(rec_button_, SIGNAL(toggled(bool)), this, SLOT(ToggleRecord(bool)));
  connect(stop_button_, SIGNAL(clicked()), this, SLOT(StopRecord()));
  connect(screenshot_button_, SIGNAL(clicked()), this, SLOT(Screenshot()));
  connect(ui_.actionClear_History, SIGNAL(triggered()), this, SLOT(ClearHistory()));

  // Use a separate thread for writing video files so that it won't cause
  // lag on the main thread.
  // It's ok for the video writer to be a pointer that we instantiate here and
  // then forget about; the worker thread will delete it when the thread exits.
  vid_writer_ = new VideoWriter();
  vid_writer_->moveToThread(&video_thread_);
  connect(&video_thread_, SIGNAL(finished()), vid_writer_, SLOT(deleteLater()));
  connect(this, SIGNAL(FrameGrabbed(QImage)), vid_writer_, SLOT(processFrame(QImage)));
  video_thread_.start();

  // Mark the display that the Duplicate / Remove / Rename buttons act on.
  connect(
    ui_.configs, &QListWidget::currentItemChanged, this,
    [this](QListWidgetItem * current, QListWidgetItem * previous) {
      for (QListWidgetItem * item : {previous, current}) {
        auto * config_item =
        item ? dynamic_cast<ConfigItem *>(ui_.configs->itemWidget(item)) : nullptr;
        if (config_item != nullptr) {
          config_item->SetSelected(item == current);
        }
      }
    });

  if (is_standalone_) {
    // The theme is a per-user preference rather than part of a display
    // configuration, so it is kept in QSettings instead of the config file.
    QMenu * theme_menu = new QMenu("Theme", ui_.menu_View);
    ui_.menu_View->addMenu(theme_menu);
    QActionGroup * theme_group = new QActionGroup(theme_menu);
    const std::pair<const char *, ThemeMode> theme_modes[] = {
      {"System", ThemeMode::System},
      {"Light", ThemeMode::Light},
      {"Dark", ThemeMode::Dark}};
    for (const auto & entry : theme_modes) {
      const ThemeMode mode = entry.second;
      QAction * action = theme_menu->addAction(entry.first);
      action->setCheckable(true);
      action->setChecked(mode == Theme::CurrentMode());
      theme_group->addAction(action);
      connect(
        action, &QAction::triggered, this, [mode]() {
          Theme::Apply(mode);
          Theme::SaveMode(mode);
        });
    }
  }

  image_transport_menu_ = new QMenu("Default Image Transport", ui_.menu_View);
  ui_.menu_View->addMenu(image_transport_menu_);

  connect(image_transport_menu_, SIGNAL(aboutToShow()), this, SLOT(UpdateImageTransportMenu()));

  ui_.bg_color->setColor(background_);
  canvas_->SetBackground(background_);

  // Keyboard shortcuts for the main window
  QShortcut * remove_display_shortcut = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_X), this);
  connect(remove_display_shortcut, SIGNAL(activated()), this, SLOT(RemoveDisplay()));
  QShortcut * rename_display_shortcut = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_R), this);
  connect(rename_display_shortcut, SIGNAL(activated()), this, SLOT(RenameDisplay()));
  QShortcut * add_display_shortcut = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_N), this);
  connect(add_display_shortcut, SIGNAL(activated()), this, SLOT(SelectNewDisplay()));
  QShortcut * duplicate_display_shortcut = new QShortcut(QKeySequence(Qt::CTRL | Qt::Key_D), this);
  connect(duplicate_display_shortcut, SIGNAL(activated()), this, SLOT(DuplicateDisplay()));
}

Mapviz::~Mapviz()
{
  // In case nothing shut the displays down: rqt doesn't always call
  // shutdownPlugin() before destroying the widget.
  Shutdown();
  StopSpinThread();
  video_thread_.quit();
  video_thread_.wait();
}

rclcpp::Node::SharedPtr Mapviz::GetNode()
{
  return node_;
}

void Mapviz::showEvent([[maybe_unused]] QShowEvent * event)
{
  Initialize();
}

void Mapviz::closeEvent([[maybe_unused]] QCloseEvent * event)
{
  Shutdown();
}

void Mapviz::Shutdown()
{
  if (shut_down_) {
    return;
  }
  shut_down_ = true;

  // A save after the displays are gone would leave an empty configuration.
  save_timer_.stop();
  // Before Initialize() no configuration has been loaded, so a save would
  // overwrite the user's with an empty one.
  if (initialized_) {
    AutoSave();
  }

  // Stop servicing message callbacks before tearing the plugins down.
  StopSpinThread();

  for (auto & display : plugins_) {
    MapvizPluginPtr plugin = display.second;
    canvas_->RemovePlugin(plugin);
  }

  plugins_.clear();
}

void Mapviz::Initialize()
{
  if (!screen_signals_connected_ && window()->windowHandle() != nullptr) {
    // Qt 6.6 and later also deliver QEvent::DevicePixelRatioChange (see
    // event()); these signals cover older versions, and a monitor being
    // plugged in or removed, which can change the sharpest scale in use.
    screen_signals_connected_ = true;
    connect(
      window()->windowHandle(), &QWindow::screenChanged, this,
      [this](QScreen *) {ScheduleAppearanceRefresh();});
    connect(
      qApp, &QGuiApplication::screenAdded, this,
      [this](QScreen *) {ScheduleAppearanceRefresh();});
    connect(
      qApp, &QGuiApplication::screenRemoved, this,
      [this](QScreen *) {ScheduleAppearanceRefresh();});
  }

  if (!initialized_) {
    // executor_ only services the GUI callback group; this timer runs in
    // both standalone and rqt modes.
    spin_timer_.start(30);
    connect(&spin_timer_, SIGNAL(timeout()), this, SLOT(SpinOnce()));

    // Create a sub-menu that lists all available Image Transports
    // image_common < 6.4.0 (e.g. ROS Humble) exposes
    // ImageTransport(rclcpp::Node::SharedPtr); 6.4.0+ replaced it with
    // ImageTransport(rclcpp::Node&).
#ifdef MAPVIZ_IMAGE_TRANSPORT_TAKES_NODE_REF
    image_transport::ImageTransport it(*node_);
#else
    image_transport::ImageTransport it(node_);
#endif
    std::vector<std::string> transports = it.getLoadableTransports();
    QActionGroup * group = new QActionGroup(image_transport_menu_);
    for (const auto & iter : transports) {
      QString transport = QString::fromStdString(iter).replace(
        QString::fromStdString(IMAGE_TRANSPORT_PARAM) + "/", "");
      QAction * action = image_transport_menu_->addAction(transport);
      action->setCheckable(true);
      group->addAction(action);
    }

    connect(group, SIGNAL(triggered(QAction*)), this, SLOT(SetImageTransport(QAction*)));

    rclcpp::QoS dynamic_tf_qos(100);
    dynamic_tf_qos.best_effort();
    dynamic_tf_qos.durability_volatile();
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_buf_->setUsingDedicatedThread(true);
    // tf2_ros 0.46.1 removed the deprecated constructor overload that accepted a
    // Node::SharedPtr, requiring a bare node reference instead.
#if USE_NEW_TF2_ROS_CTORS
    tf_ = std::make_shared<tf2_ros::TransformListener>(
      *tf_buf_,
      *node_,
      false,
      dynamic_tf_qos);
#else
    tf_ = std::make_shared<tf2_ros::TransformListener>(
      *tf_buf_,
      node_,
      false,
      dynamic_tf_qos);
#endif

    tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(node_);
    try {
      tf_manager_->Initialize(tf_buf_);
    } catch (...) {
      RCLCPP_ERROR(node_->get_logger(), "Error initializing tf_manager");
    }

    // Every window shares one that is never deleted.  Deleting it would unload
    // the displays' libraries, and Qt can still use what they registered.
    static auto * const loader = new pluginlib::ClassLoader<MapvizPlugin>(
      "mapviz", "mapviz::MapvizPlugin");
    loader_ = loader;

    std::vector<std::string> plugins = loader_->getDeclaredClasses();
    for (const auto & plugin : plugins) {
      RCLCPP_INFO(node_->get_logger(), "Found mapviz plugin: %s", plugin.c_str());
    }

    canvas_->InitializeTf(tf_buf_);
    canvas_->SetFixedFrame(ui_.fixedframe->currentText().toStdString());
    canvas_->SetTargetFrame(ui_.targetframe->currentText().toStdString());

    // These services create and destroy widgets, so they must be handled on
    // the GUI thread; the GUI callback group is spun there by SpinOnce().
    add_display_srv_ = node_->create_service<mapviz_interfaces::srv::AddMapvizDisplay>(
      "add_mapviz_display",
      std::bind(
        &Mapviz::AddDisplay,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
#if RCLCPP_VERSION_MAJOR >= 17
      // Iron and newer take rclcpp::QoS
      rclcpp::ServicesQoS(),
#else
      // Humble takes rmw_qos_profile_t
      rmw_qos_profile_services_default,
#endif
      gui_callback_group_);
    remove_display_srv_ = node_->create_service<mapviz_interfaces::srv::RemoveMapvizDisplay>(
      "remove_mapviz_display",
      std::bind(
        &Mapviz::RemoveDisplays,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
#if RCLCPP_VERSION_MAJOR >= 17
      rclcpp::ServicesQoS(),
#else
      rmw_qos_profile_services_default,
#endif
      gui_callback_group_);

    QString default_path = GetDefaultConfigPath();

    std::string config;
    node_->get_parameter_or("config", config, default_path.toStdString());

    bool auto_save;
    node_->get_parameter_or("auto_save_backup", auto_save, true);

    Open(config);

    UpdateFrames();
    frame_timer_.start(1000);
    connect(&frame_timer_, SIGNAL(timeout()), this, SLOT(UpdateFrames()));

    if (auto_save) {
      save_timer_.start(10000);
      connect(&save_timer_, SIGNAL(timeout()), this, SLOT(AutoSave()));
    }

    connect(&record_timer_, SIGNAL(timeout()), this, SLOT(CaptureVideoFrame()));

    bool print_profile_data;
    node_->get_parameter_or("print_profile_data", print_profile_data, false);
    if (print_profile_data) {
      profile_timer_.start(2000);
      connect(&profile_timer_, SIGNAL(timeout()), this, SLOT(HandleProfileTimer()));
    }

    setFocus();   // Set the main window as focused object,
                  // prevent other fields from obtaining focus at startup

    // Service ROS message callbacks on a background thread so that message
    // waiting and decoding never block the GUI.  Plugin callbacks only
    // decode and emit queued signals, so no data lock is needed; the
    // teardown mutex just keeps RemoveDisplay()/ClearDisplays() from
    // destroying a plugin while one of its callbacks is being dispatched.
    spinning_ = true;
    ros_spin_thread_ = std::thread(
      [this]() {
        while (spinning_ && rclcpp::ok()) {
          try {
            std::lock_guard<std::mutex> lock(plugin_teardown_mutex_);
            ros_executor_->spin_some();
          } catch (const std::exception & e) {
            // Nothing above this thread catches, so a throw from one
            // message callback would end mapviz; drop that message instead,
            // as MapvizApplication::notify() does on the GUI thread.
            RCLCPP_ERROR_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 1000,
              "Unhandled std::exception in a ROS callback: %s", e.what());
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
      });

    initialized_ = true;
  }
}

void Mapviz::StopSpinThread()
{
  spinning_ = false;
  if (ros_spin_thread_.joinable()) {
    ros_spin_thread_.join();
  }
}

QString Mapviz::GetDefaultConfigPath()
{
  QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
  QString default_path = QDir::homePath();
  if (env.contains(ROS_WORKSPACE_VAR)) {
    // If the ROS_WORKSPACE environment variable is defined, try to read our
    // config file out of that.  If we can't read it, fall back to trying to
    // read one from the user's home directory.
    QString ws_path = env.value(ROS_WORKSPACE_VAR, default_path);
    if (QFileInfo(ws_path + MAPVIZ_CONFIG_FILE).isReadable()) {
      default_path = ws_path;
    } else {
      RCLCPP_WARN(
        node_->get_logger(),
        "Could not load config file from ROS_WORKSPACE at %s; trying home directory...",
        ws_path.toStdString().c_str());
    }
  }
  default_path += MAPVIZ_CONFIG_FILE;

  return default_path;
}

void Mapviz::SpinOnce()
{
  if (rclcpp::ok()) {
    meas_spin_.start();
    try {
      executor_.spin_some();
    } catch (const std::exception & e) {
      // In rqt, nothing above this catches: see MapvizPlugin::ReportExceptions().
      RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Unhandled std::exception in a ROS callback: %s", e.what());
    }
    meas_spin_.stop();
  } else {
    // ROS was shut down out from under us, most commonly by SIGINT (Ctrl-C).
    // Stop the timer first so that this only runs once.
    spin_timer_.stop();

    if (is_standalone_) {
      // close() delivers a QCloseEvent, so closeEvent() auto-saves the
      // configuration and tears the plugins down before the event loop ends.
      // Leaving via QApplication::exit() would skip all of that, losing any
      // configuration changes made since the last periodic auto-save.
      close();
    } else {
      // Embedded in rqt, which owns the application lifecycle; save the
      // configuration directly since closeEvent() won't run here.
      AutoSave();
      QApplication::exit();
    }
  }
}

std::map<std::string, std::string> Mapviz::FrameParents() const
{
  std::vector<std::string> frames;
  tf_buf_->_getFrameStrings(frames);
  std::map<std::string, std::string> parents;
  for (const std::string & frame : frames) {
    std::string parent;
    if (!tf_buf_->_getParent(frame, tf2::TimePointZero, parent)) {
      parent.clear();
    }
    parents[frame] = parent;
  }
  return parents;
}

void Mapviz::UpdateFrames()
{
  UpdateFrameLists();

  // The frames may have been connected since, even if there are no new ones.
  if (choose_fixed_frame_) {
    const std::string current = ui_.fixedframe->currentText().toStdString();
    const std::string fixed = DefaultFixedFrame(FrameParents(), current);
    if (fixed != current) {
      ui_.fixedframe->setEditText(QString::fromStdString(fixed));
      // FixedFrameSelected() took that for a choice of the user's.
      choose_fixed_frame_ = true;
    }
  }
}

void Mapviz::UpdateFrameLists()
{
  std::vector<std::string> frames;
  tf_buf_->_getFrameStrings(frames);
  std::sort(frames.begin(), frames.end());

  if (
    ui_.fixedframe->count() >= 0 &&
    static_cast<size_t>(ui_.fixedframe->count()) == frames.size())
  {
    bool changed = false;
    for (size_t i = 0; i < frames.size(); i++) {
      if (frames[i] != ui_.fixedframe->itemText(i).toStdString()) {
        changed = true;
      }
    }

    if (!changed) {
      return;
    }
  }

  updating_frames_ = true;

  std::string current_fixed = ui_.fixedframe->currentText().toStdString();

  ui_.fixedframe->clear();
  for (const auto & frame : frames) {
    ui_.fixedframe->addItem(frame.c_str());
  }

  if (!current_fixed.empty()) {
    int index = ui_.fixedframe->findText(current_fixed.c_str());
    if (index < 0) {
      ui_.fixedframe->addItem(current_fixed.c_str());
    }

    index = ui_.fixedframe->findText(current_fixed.c_str());
    ui_.fixedframe->setCurrentIndex(index);
  } else {
    // Adding the first frame selected it.
    ui_.fixedframe->setCurrentIndex(-1);
  }

  std::string current_target = ui_.targetframe->currentText().toStdString();

  ui_.targetframe->clear();
  ui_.targetframe->addItem("<none>");
  for (const auto & frame : frames) {
    ui_.targetframe->addItem(frame.c_str());
  }

  if (!current_target.empty()) {
    int index = ui_.targetframe->findText(current_target.c_str());
    if (index < 0) {
      ui_.targetframe->addItem(current_target.c_str());
    }

    index = ui_.targetframe->findText(current_target.c_str());
    ui_.targetframe->setCurrentIndex(index);
  }

  updating_frames_ = false;

  if (current_target != ui_.targetframe->currentText().toStdString()) {
    TargetFrameSelected(ui_.targetframe->currentText());
  }
}

void Mapviz::Force720p(bool on)
{
  if (force_720p_ != on) {
    force_720p_ = on;

    if (force_720p_) {
      force_480p_ = false;
      resizable_ = false;
    }

    AdjustWindowSize();
  }
}

void Mapviz::Force480p(bool on)
{
  if (force_480p_ != on) {
    force_480p_ = on;

    if (force_480p_) {
      force_720p_ = false;
      resizable_ = false;
    }

    AdjustWindowSize();
  }
}

void Mapviz::SetResizable(bool on)
{
  if (resizable_ != on) {
    resizable_ = on;

    if (resizable_) {
      force_720p_ = false;
      force_480p_ = false;
    }

    AdjustWindowSize();
  }
}

void Mapviz::AdjustWindowSize()
{
  canvas_->setSizePolicy(QSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred));
  setSizePolicy(QSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred));

  this->setMinimumSize(QSize(100, 100));
  this->setMaximumSize(QSize(10000, 10000));

  if (force_720p_) {
    canvas_->setMinimumSize(1280, 720);
    canvas_->setMaximumSize(1280, 720);
    canvas_->setSizePolicy(QSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed));
    adjustSize();
    this->setMaximumSize(this->sizeHint());
    this->setMinimumSize(this->sizeHint());
    setSizePolicy(QSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed));
  } else if (force_480p_) {
    canvas_->setMinimumSize(640, 480);
    canvas_->setMaximumSize(640, 480);
    canvas_->setSizePolicy(QSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed));
    adjustSize();
    this->setMaximumSize(this->sizeHint());
    this->setMinimumSize(this->sizeHint());
    setSizePolicy(QSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed));
  } else if (stop_button_->isEnabled()) {
    canvas_->setMinimumSize(canvas_->width(), canvas_->height());
    canvas_->setMaximumSize(canvas_->width(), canvas_->height());
    canvas_->setSizePolicy(QSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed));
    adjustSize();
    this->setMaximumSize(this->sizeHint());
    this->setMinimumSize(this->sizeHint());
    setSizePolicy(QSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed));
  } else {
    canvas_->setMinimumSize(100, 100);
    canvas_->setMaximumSize(10000, 10000);
  }
}

void Mapviz::Open(const std::string & filename)
{
  RCLCPP_INFO(node_->get_logger(), "Loading configuration from %s", filename.c_str());

  // A file that can't be read leaves the current config, and the rest of
  // startup, alone.
  const std::optional<YAML::Node> config = LoadConfigFile(filename, node_->get_logger());
  if (!config) {
    return;
  }
  YAML::Node doc = *config;

  std::string title;
  size_t last_slash = filename.find_last_of('/');
  if (last_slash != std::string::npos && last_slash != filename.size() - 1) {
    title = filename.substr(last_slash + 1) + " (" +
      filename.substr(0, last_slash + 1) + ")";
  } else {
    title = filename;
  }

  title += " - mapviz";
  setWindowTitle(QString::fromStdString(title));

  std::vector<std::string> failed_plugins;

  try {
    std::filesystem::path filepath(filename);
    std::string config_path = filepath.parent_path().string();

    ClearDisplays();

    // Each setting is read on its own: one that can't be read is logged and
    // skipped, and the rest of the config, displays included, still loads.
    const rclcpp::Logger logger = node_->get_logger();

    if (const auto directory = ReadSetting<std::string>(doc, "capture_directory", logger)) {
      capture_directory_ = *directory;
    }

    if (const auto fixed_frame = ReadSetting<std::string>(doc, "fixed_frame", logger)) {
      ui_.fixedframe->setEditText(fixed_frame->c_str());
      choose_fixed_frame_ = fixed_frame->empty();
    }

    if (const auto target_frame = ReadSetting<std::string>(doc, "target_frame", logger)) {
      ui_.targetframe->setEditText(target_frame->c_str());
    }

    if (const auto fix_orientation = ReadSetting<bool>(doc, "fix_orientation", logger)) {
      ui_.actionFix_Orientation->setChecked(*fix_orientation);
    }

    if (const auto rotate_90 = ReadSetting<bool>(doc, "rotate_90", logger)) {
      ui_.actionRotate_90->setChecked(*rotate_90);
    }

    if (const auto antialiasing = ReadSetting<bool>(doc, "enable_antialiasing", logger)) {
      ui_.actionEnable_Antialiasing->setChecked(*antialiasing);
    }

    if (const auto show_displays = ReadSetting<bool>(doc, "show_displays", logger)) {
      ui_.actionConfig_Dock->setChecked(*show_displays);
    }

    if (const auto show_capture_tools = ReadSetting<bool>(doc, "show_capture_tools", logger)) {
      ui_.actionShow_Capture_Tools->setChecked(*show_capture_tools);
    }

    if (const auto show_status_bar = ReadSetting<bool>(doc, "show_status_bar", logger)) {
      ui_.actionShow_Status_Bar->setChecked(*show_status_bar);
    }

    // First, because neither the panel nor the window can change size while it
    // is fixed.
    const bool force_720p = ReadSetting<bool>(doc, "force_720p", logger).value_or(false);
    const bool force_480p = ReadSetting<bool>(doc, "force_480p", logger).value_or(false);
    if (!force_720p && !force_480p) {
      ui_.actionResizable->setChecked(true);
    }

    if (const auto panel_width = ReadSetting<int>(doc, "panel_width", logger)) {
      if (*panel_width >= CONFIG_PANEL_PINNED_WIDTH) {
        pinned_panel_width_ = *panel_width;
        // While it is unpinned it stays collapsed, and opens to this width.
        if (config_panel_pinned_) {
          resizeDocks({ui_.configdock}, {*panel_width}, Qt::Horizontal);
          ui_.configdock->setMinimumWidth(PinnedPanelMinimumWidth());
        }
      }
    }

    // A window takes memory for every pixel, so a size from a damaged config
    // could take all there is.  The desktop covers every monitor.
    const QSize desktop = screen()->virtualSize();

    if (const auto window_width = ReadSetting<int>(doc, "window_width", logger)) {
      resize(std::min(*window_width, desktop.width()), height());
    }

    if (const auto window_height = ReadSetting<int>(doc, "window_height", logger)) {
      resize(width(), std::min(*window_height, desktop.height()));
    }

    // Each of these limits the other, so a minimum above the old maximum only
    // fits once the new maximum is set.
    const auto min_scale = ReadSetting<double>(doc, "min_view_scale", logger);
    const auto max_scale = ReadSetting<double>(doc, "max_view_scale", logger);
    if (min_scale) {
      ui_.min_view_scale->setValue(*min_scale);
    }
    if (max_scale) {
      ui_.max_view_scale->setValue(*max_scale);
    }
    if (min_scale) {
      ui_.min_view_scale->setValue(*min_scale);
    }

    if (const auto scale = ReadSetting<float>(doc, "view_scale", logger)) {
      canvas_->SetViewScale(*scale);
    }

    if (const auto x = ReadSetting<float>(doc, "offset_x", logger)) {
      canvas_->SetOffsetX(*x);
    }

    if (const auto y = ReadSetting<float>(doc, "offset_y", logger)) {
      canvas_->SetOffsetY(*y);
    }

    if (force_720p) {
      ui_.actionForce_720p->setChecked(true);
    }

    if (force_480p) {
      ui_.actionForce_480p->setChecked(true);
    }

    const auto image_transport = ReadSetting<std::string>(doc, IMAGE_TRANSPORT_PARAM, logger);
    if (image_transport) {
      node_->set_parameter({IMAGE_TRANSPORT_PARAM, *image_transport});
    }

    const bool use_latest_transforms =
      ReadSetting<bool>(doc, "use_latest_transforms", logger).value_or(true);
    ui_.uselatesttransforms->setChecked(use_latest_transforms);
    canvas_->ToggleUseLatestTransforms(use_latest_transforms);

    if (const auto color = ReadSetting<std::string>(doc, "background", logger)) {
      background_ = QColor(color->c_str());
      ui_.bg_color->setColor(background_);
      canvas_->SetBackground(background_);
    }

    // Before the displays, so those drawn in 2.5D start with it.
    ui_.lean_25d->setValue(static_cast<int>(std::lround(LeanFromConfig(doc) * 100.0)));

    if (doc["displays"]) {
      // Each display loads on its own, so one that fails, for whatever
      // reason, doesn't keep the rest of the config from loading.  A display
      // whose config fails to load stays in the list with what it did load.
      failed_plugins = LoadDisplays(
        doc["displays"],
        [this, &config_path](const DisplaySpec & display) {LoadDisplay(display, config_path);},
        node_->get_logger());
    }
  } catch (const YAML::ParserException & e) {
    RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
    return;
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
    return;
  }

  if (!failed_plugins.empty()) {
    ShowLoadFailures(this, failed_plugins);
  }
}

void Mapviz::Save(const std::string & filename)
{
  std::filesystem::path filepath(filename);
  std::string config_path = filepath.parent_path().string();

  YAML::Emitter out;

  out << YAML::BeginMap;
  out << YAML::Key << "capture_directory" << YAML::Value << capture_directory_;
  out << YAML::Key << "fixed_frame" << YAML::Value << ui_.fixedframe->currentText().toStdString();
  out << YAML::Key << "target_frame" << YAML::Value << ui_.targetframe->currentText().toStdString();
  out << YAML::Key << "fix_orientation" << YAML::Value << ui_.actionFix_Orientation->isChecked();
  out << YAML::Key << "rotate_90" << YAML::Value << ui_.actionRotate_90->isChecked();
  out << YAML::Key
      << "enable_antialiasing"
      << YAML::Value
      << ui_.actionEnable_Antialiasing->isChecked();
  out << YAML::Key
      << "show_displays"
      << YAML::Value
      << ui_.actionConfig_Dock->isChecked();
  out << YAML::Key << "show_status_bar" << YAML::Value << ui_.actionShow_Status_Bar->isChecked();
  out << YAML::Key
      << "show_capture_tools"
      << YAML::Value
      << ui_.actionShow_Capture_Tools->isChecked();
  out << YAML::Key << "window_width" << YAML::Value << width();
  out << YAML::Key << "window_height" << YAML::Value << height();
  // Not the panel's own width, which is that of a narrow strip while it is
  // unpinned.
  out << YAML::Key << "panel_width" << YAML::Value << pinned_panel_width_;
  out << YAML::Key << "view_scale" << YAML::Value << canvas_->ViewScale();
  out << YAML::Key << "min_view_scale" << YAML::Value << canvas_->MinViewScale();
  out << YAML::Key << "max_view_scale" << YAML::Value << canvas_->MaxViewScale();
  out << YAML::Key << "offset_x" << YAML::Value << canvas_->OffsetX();
  out << YAML::Key << "offset_y" << YAML::Value << canvas_->OffsetY();
  out << YAML::Key
      << "use_latest_transforms"
      << YAML::Value
      << ui_.uselatesttransforms->isChecked();
  out << YAML::Key << "background" << YAML::Value << background_.name().toStdString();
  out << YAML::Key << "lean_25d" << YAML::Value << canvas_->Lean();
  std::string image_transport;
  if (node_->get_parameter(IMAGE_TRANSPORT_PARAM, image_transport)) {
    out << YAML::Key << IMAGE_TRANSPORT_PARAM << YAML::Value << image_transport;
  }

  if (force_720p_) {
    out << YAML::Key << "force_720p" << YAML::Value << force_720p_;
  }

  if (force_480p_) {
    out << YAML::Key << "force_480p" << YAML::Value << force_480p_;
  }

  if (ui_.configs->count() > 0) {
    out << YAML::Key << "displays" << YAML::Value << YAML::BeginSeq;

    for (int i = 0; i < ui_.configs->count(); i++) {
      out << YAML::BeginMap;
      out << YAML::Key << "type" << YAML::Value << plugins_[ui_.configs->item(i)]->Type();
      out << YAML::Key
          << "name"
          << YAML::Value
          << (dynamic_cast<ConfigItem *>(ui_.configs->itemWidget(ui_.configs->item(i))))
        ->Name().toStdString();
      out << YAML::Key << "config" << YAML::Value;
      out << YAML::BeginMap;

      auto * config_item =
        dynamic_cast<ConfigItem *>(ui_.configs->itemWidget(ui_.configs->item(i)));
      out << YAML::Key << "visible" << YAML::Value << plugins_[ui_.configs->item(i)]->Visible();
      out << YAML::Key << "collapsed" << YAML::Value << config_item->Collapsed();

      const MapvizPluginPtr & plugin = plugins_[ui_.configs->item(i)];
      try {
        plugin->SaveConfigPlugin(out, config_path);
      } catch (const std::exception & e) {
        // Keep the file that is there over one that is missing displays.
        RCLCPP_ERROR(
          node_->get_logger(), "Did not save the config, as %s (%s) failed: %s",
          plugin->Type().c_str(), plugin->Name().c_str(), e.what());
        return;
      }

      out << YAML::EndMap;
      out << YAML::EndMap;
    }

    out << YAML::EndSeq;
  }

  out << YAML::EndMap;

  SaveConfigFile(filename, out.c_str(), node_->get_logger());
}

void Mapviz::AutoSave()
{
  QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
  QString default_path = QDir::homePath();

  if (env.contains(ROS_WORKSPACE_VAR)) {
    // Try to save our config in the ROS_WORKSPACE directory, but if we can't write
    // to that -- probably because it is read-only -- try to use the home directory
    // instead.
    QString ws_path = env.value(ROS_WORKSPACE_VAR, default_path);
    QString ws_file = ws_path + MAPVIZ_CONFIG_FILE;
    QFileInfo file_info(ws_file);
    QFileInfo dir_info(ws_path);
    if (
      (!file_info.exists() && dir_info.isWritable()) ||
      file_info.isWritable())
    {
      // Note that FileInfo::isWritable will return false if a file does not exist, so
      // we need to check both if the target file is writable and if the target dir is
      // writable if the file doesn't exist.
      default_path = ws_path;
    } else {
      RCLCPP_WARN(
        node_->get_logger(),
        "Could not write config file to %s. Trying home directory.",
        (ws_path + MAPVIZ_CONFIG_FILE).toStdString().c_str());
    }
  }
  default_path += MAPVIZ_CONFIG_FILE;

  Save(default_path.toStdString());
}

void Mapviz::OpenConfig()
{
  QFileDialog dialog(this, "Select Config File");
  dialog.setFileMode(QFileDialog::ExistingFile);
  dialog.setNameFilter(tr("Mapviz Config Files (*.mvc)"));

  dialog.exec();

  if (dialog.result() == QDialog::Accepted && dialog.selectedFiles().count() == 1) {
    std::string path = dialog.selectedFiles().first().toStdString();
    Open(path);
  }
}

void Mapviz::ClearConfig()
{
  ClearDisplays();
}

void Mapviz::SaveConfig()
{
  QFileDialog dialog(this, "Save Config File");
  dialog.setFileMode(QFileDialog::AnyFile);
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setNameFilter(tr("Mapviz Config Files (*.mvc)"));
  dialog.setDefaultSuffix("mvc");

  dialog.exec();

  if (dialog.result() == QDialog::Accepted && dialog.selectedFiles().count() == 1) {
    std::string path = dialog.selectedFiles().first().toStdString();

    std::string title;
    size_t last_slash = path.find_last_of('/');
    if (last_slash != std::string::npos && last_slash != path.size() - 1) {
      title = path.substr(last_slash + 1) + " (" +
        path.substr(0, last_slash + 1) + ")";
    } else {
      title = path;
    }
    title += " - mapviz";
    setWindowTitle(QString::fromStdString(title));
    Save(path);
  }
}

void Mapviz::ClearHistory()
{
  RCLCPP_DEBUG(node_->get_logger(), "Mapviz::ClearHistory()");
  for (auto & plugin : plugins_) {
    plugin.second->ClearHistory();
  }
}

void Mapviz::SelectNewDisplay()
{
  RCLCPP_INFO(rclcpp::get_logger("mapviz"), "Select new display ...");
  QDialog dialog;
  Ui::pluginselect ui;
  ui.setupUi(&dialog);

  std::vector<std::string> plugins = loader_->getDeclaredClasses();
  std::map<std::string, std::string> plugin_types;
  for (const auto & plugin : plugins) {
    QString type(plugin.c_str());
    type = type.split('/').last();
    ui.displaylist->addItem(type);
    plugin_types[type.toStdString()] = plugin;
  }
  ui.displaylist->setCurrentRow(0);

  // The list can be empty, and Ctrl-clicking the selected display deselects it.
  QListWidget * list = ui.displaylist;
  QPushButton * ok_button = ui.buttonBox->button(QDialogButtonBox::Ok);
  const auto update_ok_button = [list, ok_button]() {
      ok_button->setEnabled(!list->selectedItems().isEmpty());
    };
  connect(list, &QListWidget::itemSelectionChanged, ok_button, update_ok_button);
  update_ok_button();

  dialog.exec();

  // Double-clicking accepts the dialog without the button, so check again.
  const QList<QListWidgetItem *> selection = list->selectedItems();
  if (dialog.result() == QDialog::Accepted && !selection.isEmpty()) {
    std::string type_name = selection.first()->text().toStdString();
    std::string type = plugin_types[type_name];
    std::string name = "new display";
    // Creating it runs the plugin's own code, which can throw anything.
    const std::optional<std::string> failure =
      TryLoadDisplay([&]() {CreateNewDisplay(name, type, true, false);});
    if (failure) {
      RCLCPP_ERROR(node_->get_logger(), "%s %s", type.c_str(), failure->c_str());
      std::stringstream message;
      message << "Unable to load " << type << "." << std::endl
              << "Check the ROS log for more details.";
      QMessageBox::warning(this, "Plugin failed to load", QString::fromStdString(message.str()));
    }
  }
}

void Mapviz::LoadDisplay(
  const DisplaySpec & display, const std::string & config_path, int draw_order)
{
  MapvizPluginPtr plugin = CreateNewDisplay(
    display.name, display.type, display.visible, display.collapsed, draw_order);
  try {
    plugin->LoadConfigPlugin(display.config, config_path);
  } catch (...) {
    // The display stays in the list, so it needs its icon anyway.
    plugin->DrawIcon();
    throw;
  }
  plugin->DrawIcon();
}

void Mapviz::AutoSetup()
{
  if (!plugins_.empty()) {
    const QMessageBox::StandardButton answer = QMessageBox::warning(
      this, "Set up automatically?",
      "This may reset how your displays are shown: it can change the fixed and target "
      "frames, move the view, and add more displays.  The displays you have are kept.\n\n"
      "Do you want to continue?",
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    if (answer != QMessageBox::Yes) {
      return;
    }
  }

  UpdateFrames();
  const AutoFrames chosen = ChooseFrames(FrameParents());

  std::vector<PublishedTopic> topics;
  for (const auto & [name, types] : node_->get_topic_names_and_types()) {
    // A topic can have more than one type, and the types include those that are
    // only subscribed to, so go by the publishers of each one.
    std::map<std::string, PublishedTopic> by_type;
    for (const auto & publisher : node_->get_publishers_info_by_topic(name)) {
      const auto [found, is_new] = by_type.try_emplace(publisher.topic_type());
      PublishedTopic & topic = found->second;
      if (is_new) {
        topic.name = name;
        topic.type = publisher.topic_type();
        topic.is_transient_local = true;
      }
      const rmw_qos_profile_t qos = publisher.qos_profile().get_rmw_qos_profile();
      topic.is_reliable &= qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE;
      topic.is_transient_local &= qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
    for (const auto & [type, topic] : by_type) {
      topics.push_back(topic);
    }
  }

  // What is shown already, so that pressing the button again adds nothing.
  std::set<ShownTopic> shown;
  bool has_map = false;
  for (const auto & [item, plugin] : plugins_) {
    has_map |= plugin->Type() == MAP_PLUGIN_TYPE;
    if (!IsAutoDisplayType(plugin->Type())) {
      continue;
    }
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    plugin->SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    const auto topic = ReadSetting<std::string>(
      YAML::Load(emitter.c_str()), "topic", node_->get_logger());
    if (!topic || topic->empty()) {
      continue;
    }
    try {
      shown.emplace(
        plugin->Type(), node_->get_node_topics_interface()->resolve_topic_name(*topic));
    } catch (const std::exception &) {
      // An invalid name can't be the name of a topic that is being published.
    }
  }

  const std::vector<DisplaySpec> displays = ChooseDisplays(topics, shown);
  if (!chosen.fixed && !chosen.target && displays.empty() && shown.empty()) {
    auto * box = new QMessageBox(
      QMessageBox::Information, "Nothing found",
      "Nothing is publishing a point cloud, a path, a route, a GPS fix, or a map, odom or "
      "base_link frame.  "
      "If something was just started, wait a few seconds and try again.",
      QMessageBox::Ok, this);
    box->setAttribute(Qt::WA_DeleteOnClose);
    box->open();
    return;
  }

  if (chosen.fixed) {
    ui_.fixedframe->setEditText(QString::fromStdString(*chosen.fixed));
    choose_fixed_frame_ = false;
  }
  if (chosen.target) {
    ui_.targetframe->setEditText(QString::fromStdString(*chosen.target));
  }

  size_t added = 0;
  std::vector<std::string> failures;
  const auto add = [this, &added, &failures](const DisplaySpec & display, int draw_order) {
      const std::optional<std::string> failure =
        TryLoadDisplay([&]() {LoadDisplay(display, "", draw_order);});
      if (failure) {
        RCLCPP_ERROR(
          node_->get_logger(), "%s (%s) %s", display.type.c_str(), display.name.c_str(),
          failure->c_str());
        failures.push_back(display.type + " (" + display.name + ")");
      } else {
        added++;
      }
    };

  // tile_map is a package of its own, so it may not be installed.
  if (!has_map && loader_->isClassAvailable(std::string(MAP_PLUGIN_TYPE))) {
    // Below everything else.
    add(MapDisplay(), 1);
  }
  for (const DisplaySpec & display : displays) {
    add(display, 0);
  }

  if (!failures.empty()) {
    ShowLoadFailures(this, failures);
  }
  const QString fixed_frame = ui_.fixedframe->currentText();
  const QString summary = QString("Fixed frame: %1.  Target frame: %2.  Displays added: %3.")
    .arg(fixed_frame.isEmpty() ? "<none>" : fixed_frame, ui_.targetframe->currentText())
    .arg(added);
  RCLCPP_INFO(node_->get_logger(), "%s", summary.toStdString().c_str());
  ui_.statusbar->showMessage(summary, 10000);
}

void Mapviz::AddDisplay(
  const mapviz_interfaces::srv::AddMapvizDisplay::Request::SharedPtr req,
  mapviz_interfaces::srv::AddMapvizDisplay::Response::SharedPtr resp)
{
  std::map<std::string, std::string> properties;
  for (auto & property : req->properties) {
    properties[property.key] = property.value;
  }

  YAML::Node config;
  for (auto & property_pair : properties) {
    config[property_pair.first] = property_pair.second;
  }

  // A property of the wrong type, such as a word where a number belongs,
  // makes the display's config throw once the other properties have been
  // loaded.  This runs on the GUI thread, where that would end the event loop,
  // so report it instead.  As with a config file, the display keeps whatever it
  // loaded.
  auto respond = [this, &req, &resp](const std::optional<std::string> & failure) {
      resp->success = !failure;
      if (failure) {
        resp->message = "Display \"" + req->name + "\" " + *failure;
        RCLCPP_ERROR(node_->get_logger(), "%s", resp->message.c_str());
      }
    };

  for (auto & display : plugins_) {
    MapvizPluginPtr plugin = display.second;
    if (!plugin) {
      RCLCPP_ERROR(node_->get_logger(), "Invalid plugin ptr.");
      continue;
    }

    if (plugin->Name() == req->name && plugin->Type() == req->type) {
      const std::optional<std::string> failure =
        TryLoadDisplay([&]() {plugin->LoadConfigPlugin(config, "");});
      plugin->SetVisible(req->visible);
      plugin->DrawIcon();

      if (req->draw_order != 0) {
        ui_.configs->SetDrawOrder(display.first, req->draw_order);
        ReorderDisplays();
      }

      respond(failure);
      return;
    }
  }

  MapvizPluginPtr plugin;
  std::optional<std::string> failure = TryLoadDisplay(
    [&]() {
      plugin = CreateNewDisplay(req->name, req->type, req->visible, false, req->draw_order);
    });
  if (plugin) {
    failure = TryLoadDisplay([&]() {plugin->LoadConfigPlugin(config, "");});
    plugin->DrawIcon();
  }
  respond(failure);
}

void Mapviz::RemoveDisplays(
  const mapviz_interfaces::srv::RemoveMapvizDisplay::Request::SharedPtr req,
  mapviz_interfaces::srv::RemoveMapvizDisplay::Response::SharedPtr resp)
{
  // Find them all first, since removing a display deletes its list item.
  std::vector<QListWidgetItem *> requested;
  for (int i = 0; i < ui_.configs->count(); i++) {
    QListWidgetItem * item = ui_.configs->item(i);
    auto display = plugins_.find(item);
    if (display != plugins_.end() && display->second &&
      IsRequestedDisplay(display->second->Name(), display->second->Type(), req->name, req->type))
    {
      requested.push_back(item);
    }
  }

  for (QListWidgetItem * item : requested) {
    RemoveDisplay(item);
  }

  resp->success = !requested.empty();
  if (requested.empty()) {
    resp->message = "No display named \"" + req->name + "\"";
    if (!req->type.empty()) {
      resp->message += " of type " + req->type;
    }
    RCLCPP_WARN(node_->get_logger(), "%s to remove", resp->message.c_str());
  } else {
    resp->message = "Removed " + std::to_string(requested.size()) + " display(s)";
  }
}

void Mapviz::Hover(double x, double y, double scale)
{
  if (ui_.statusbar->isVisible()) {
    if (scale == 0) {
      xy_pos_label_->setVisible(false);
      lat_lon_pos_label_->setVisible(false);
      return;
    }

    int32_t precision = static_cast<int32_t>(std::ceil(std::max(0.0, std::log10(1.0 / scale))));

    QString text = ui_.fixedframe->currentText();
    if (text.isEmpty() || text == "/") {
      text = "fixed";
    }
    text += ": ";

    std::ostringstream x_ss;
    x_ss << std::fixed << std::setprecision(precision);
    x_ss << x;
    text += x_ss.str().c_str();

    text += ", ";

    std::ostringstream y_ss;
    y_ss << std::fixed << std::setprecision(precision);
    y_ss << y;
    text += y_ss.str().c_str();

    xy_pos_label_->setText(text);
    xy_pos_label_->setVisible(true);
    xy_pos_label_->update();

    swri_transform_util::Transform transform;
    std::string fixed_frame = ui_.fixedframe->currentText().toStdString();
    if
    (
      fixed_frame.length() > 0 &&
      tf_manager_->SupportsTransform(
        swri_transform_util::_wgs84_frame,
        fixed_frame) &&
      // This runs on every mouse move, so it mustn't wait for TF.
      CanTransformWithoutWaiting(
        *tf_buf_, *tf_manager_, swri_transform_util::_wgs84_frame, fixed_frame,
        tf2::TimePointZero) &&
      tf_manager_->GetTransform(
        swri_transform_util::_wgs84_frame,
        fixed_frame,
        transform))
    {
      tf2::Vector3 point(x, y, 0);
      point = transform * point;

      QString lat_lon_text = "lat/lon: ";

      double lat_scale = (1.0 / 111111.0) * scale;
      int32_t lat_precision = static_cast<int32_t>(
        std::ceil(std::max(0.0, std::log10(1.0 / lat_scale))));

      std::ostringstream lat_ss;
      lat_ss << std::fixed << std::setprecision(lat_precision);
      lat_ss << point.y();
      lat_lon_text += lat_ss.str().c_str();

      lat_lon_text += ", ";

      double lon_scale = (1.0 /
        (111111.0 * std::cos(point.y() * swri_math_util::_deg_2_rad))) * scale;
      int32_t lon_precision = static_cast<int32_t>(
        std::ceil(std::max(0.0, std::log10(1.0 / lon_scale))));

      std::ostringstream lon_ss;
      lon_ss << std::fixed << std::setprecision(lon_precision);
      lon_ss << point.x();
      lat_lon_text += lon_ss.str().c_str();

      lat_lon_pos_label_->setText(lat_lon_text);
      lat_lon_pos_label_->setVisible(true);
      lat_lon_pos_label_->update();
    } else if (lat_lon_pos_label_->isVisible()) {
      lat_lon_pos_label_->setVisible(false);
    }
  }
}

MapvizPluginPtr Mapviz::CreateNewDisplay(
  const std::string & name,
  const std::string & type,
  bool visible,
  bool collapsed,
  int draw_order)
{
  // Loading the plugin below throws if it isn't installed, so this owns the
  // widget until the display list does.
  auto new_config_item = std::make_unique<ConfigItem>();
  ConfigItem * config_item = new_config_item.get();

  config_item->SetName(name.c_str());

  std::string real_type = type;
  if (real_type == "mapviz_plugins/mutlires_image") {
    // The "multires_image" plugin was originally accidentally named "mutlires_image".
    // Loading a mapviz config file that still has the old name would normally cause it
    // to crash, so this will check for and correct it.
    real_type = "mapviz_plugins/multires_image";
  }

  RCLCPP_INFO(node_->get_logger(), "creating: %s", real_type.c_str());
  MapvizPluginPtr plugin = loader_->createSharedInstance(real_type);

  // Setup configure widget
  config_item->SetWidget(plugin->GetConfigWidget(this));
  plugin->SetIcon(config_item->ui_.icon);
  plugin->SetType(real_type);
  plugin->SetName(name);
  plugin->SetNode(*node_);
  plugin->Initialize(tf_buf_, tf_, tf_manager_, canvas_);
  plugin->SetVisible(visible);

  if (draw_order == 0) {
    plugin->SetDrawOrder(ui_.configs->count());
  } else if (draw_order > 0) {
    plugin->SetDrawOrder(std::min(ui_.configs->count(), draw_order - 1));
  } else if (draw_order < 0) {
    plugin->SetDrawOrder(std::max(0, ui_.configs->count() + draw_order + 1));
  }

  QString pretty_type(real_type.c_str());
  pretty_type = pretty_type.split('/').last();
  config_item->SetType(pretty_type);
  QListWidgetItem * item = new QListWidgetItem();
  config_item->SetListItem(item);
  item->setSizeHint(QSize(0, config_item->sizeHint().height()));
  connect(config_item, SIGNAL(UpdateSizeHint()), this, SLOT(UpdateSizeHints()));
  connect(
    config_item,
    SIGNAL(ToggledDraw(QListWidgetItem*,bool)),  // NOLINT(whitespace/comma)
    this,
    SLOT(ToggleShowPlugin(QListWidgetItem*,bool)));  // NOLINT(whitespace/comma)
  connect(
    config_item,
    SIGNAL(RemoveRequest(QListWidgetItem*)),
    this,
    SLOT(RemoveDisplay(QListWidgetItem*)));
  connect(
    config_item,
    SIGNAL(DuplicateRequest(QListWidgetItem*)),
    this,
    SLOT(DuplicateDisplay(QListWidgetItem*)));
  connect(config_item, &ConfigItem::NameChanged, this, &Mapviz::RenamePlugin);
  connect(plugin.get(), SIGNAL(VisibleChanged(bool)), config_item, SLOT(ToggleDraw(bool)));
  connect(plugin.get(), SIGNAL(SizeChanged()), this, SLOT(UpdateSizeHints()));

  if (real_type == "mapviz_plugins/image") {
    // This is a little kludgey because we're relying on hard-coding a
    // plugin type here... feel free to suggest a better way.
    // If the default image transport has changed, we want to notify all of our
    // image plugins of it so that they will resubscribe appropriately.
    connect(
      this, SIGNAL(ImageTransportChanged()),
      plugin.get(), SLOT(Resubscribe()));
  }

  if (draw_order == 0) {
    ui_.configs->addItem(item);
  } else {
    ui_.configs->insertItem(plugin->DrawOrder(), item);
  }

  ui_.configs->setItemWidget(item, new_config_item.release());

  // Add plugin to canvas
  plugin->SetTargetFrame(ui_.fixedframe->currentText().toStdString());
  plugin->SetUseLatestTransforms(ui_.uselatesttransforms->isChecked());
  plugins_[item] = plugin;
  canvas_->AddPlugin(plugin, -1);

  config_item->ToggleDraw(visible);

  if (collapsed) {
    config_item->Hide();
  }

  ReorderDisplays();

  return plugin;
}

void Mapviz::ToggleShowPlugin(QListWidgetItem * item, bool visible)
{
  RCLCPP_INFO(node_->get_logger(), "Toggle show plugin");

  if (plugins_.count(item) == 1) {
    plugins_[item]->SetVisible(visible);
  }
  canvas_->UpdateView();
}

void Mapviz::FixedFrameSelected(const QString & text)
{
  if (!updating_frames_) {
    choose_fixed_frame_ = false;
    RCLCPP_INFO(
      node_->get_logger(),
      "fixed frame selected: %s",
      text.toStdString().c_str());
    if (canvas_ != nullptr) {
      canvas_->SetFixedFrame(text.toStdString());
    }
  }
}

void Mapviz::TargetFrameSelected(const QString & text)
{
  if (!updating_frames_) {
    RCLCPP_INFO(
      node_->get_logger(),
      "Target frame selected: %s",
      text.toStdString().c_str());

    if (canvas_ != nullptr) {
      canvas_->SetTargetFrame(text.toStdString());
    }
  }
}

void Mapviz::ToggleUseLatestTransforms(bool on)
{
  canvas_->ToggleUseLatestTransforms(on);
}

void Mapviz::ToggleFixOrientation(bool on)
{
  canvas_->ToggleFixOrientation(on);
}

void Mapviz::ToggleRotate90(bool on)
{
  canvas_->ToggleRotate90(on);
}

void Mapviz::ToggleEnableAntialiasing(bool on)
{
  canvas_->ToggleEnableAntialiasing(on);
}

void Mapviz::ToggleConfigPanel(bool on)
{
  if (on) {
    ui_.configdock->show();
  } else {
    ui_.configdock->hide();
  }

  AdjustWindowSize();
}

void Mapviz::TogglePinConfigPanel(bool pinned)
{
  config_panel_pinned_ = pinned;
  if (pinned) {
    pin_button_->setToolTip("Panel pinned (click to auto-hide)");
    // Restore full dock
    const int target = std::max(pinned_panel_width_, PinnedPanelMinimumWidth());
    title_label_->setText("Config");
    ui_.configdock->setMaximumWidth(QWIDGETSIZE_MAX);
    resizeDocks({ui_.configdock}, {target}, Qt::Horizontal);
    ui_.configdock->setMinimumWidth(PinnedPanelMinimumWidth());
    collapsed_label_->setVisible(false);
    ui_.widget_2->show();
    ui_.configs->show();
    ui_.widget->show();
  } else {
    pin_button_->setToolTip("Panel unpinned (click to pin)");
    // Collapse to narrow strip with vertical label
    title_label_->setText("");
    ui_.widget_2->hide();
    ui_.configs->hide();
    ui_.widget->hide();
    collapsed_label_->setVisible(true);
    ui_.configdock->setMinimumWidth(28);
    ui_.configdock->setMaximumWidth(28);
  }
  AdjustWindowSize();
}

void Mapviz::ToggleStatusBar(bool on)
{
  ui_.statusbar->setVisible(on);

  AdjustWindowSize();
}

void Mapviz::ToggleCaptureTools(bool on)
{
  if (on) {
    ui_.actionShow_Status_Bar->setChecked(true);
  }

  screenshot_button_->setVisible(on);
  rec_button_->setVisible(on);
  stop_button_->setVisible(on);
  spacer1_->setVisible(on);
  spacer2_->setVisible(on);
  spacer3_->setVisible(on);
}

void Mapviz::ToggleRecord(bool on)
{
  stop_button_->setEnabled(true);

  if (on) {
    rec_button_->setIcon(Theme::Icon(ThemeIcon::Pause));
    rec_button_->setToolTip("Pause recording video of display canvas");
    if (!vid_writer_->isRecording()) {
      // Lock the window size.
      AdjustWindowSize();

      const std::string filename = CaptureFilename(
        capture_directory_, ".avi", std::time(nullptr));
      const QSize frame_size = canvas_->CaptureSize();
      if (!vid_writer_->initializeWriter(filename, frame_size.width(), frame_size.height())) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to open video file for writing");
        StopRecord();
        return;
      }

      RCLCPP_INFO(node_->get_logger(), "Writing video to: %s", filename.c_str());
      ui_.statusbar->showMessage("Recording video to " + QString::fromStdString(filename));

      canvas_->update();
    }

    record_timer_.start(1000.0 / 30.0);
  } else {
    rec_button_->setIcon(Theme::Icon(ThemeIcon::Record));
    rec_button_->setToolTip("Continue recording video of display canvas");
    record_timer_.stop();
  }
}

void Mapviz::SetImageTransport(QAction * transport_action)
{
  std::string transport = transport_action->text().toStdString();
  RCLCPP_INFO(
    node_->get_logger(),
    "Setting %s to %s",
    IMAGE_TRANSPORT_PARAM,
    transport.c_str());
  node_->set_parameter({IMAGE_TRANSPORT_PARAM, transport});

  Q_EMIT (ImageTransportChanged());
}

void Mapviz::UpdateImageTransportMenu()
{
  QList<QAction *> actions = image_transport_menu_->actions();

  std::string current_transport;
  node_->get_parameter_or(IMAGE_TRANSPORT_PARAM, current_transport, std::string("raw"));
  for (const auto action : actions) {
    if (action->text() == QString::fromStdString(current_transport)) {
      action->setChecked(true);
      return;
    }
  }

  RCLCPP_WARN(
    node_->get_logger(),
    "%s param was set to an unrecognized value: %s",
    IMAGE_TRANSPORT_PARAM,
    current_transport.c_str());
}

void Mapviz::CaptureVideoFrame()
{
  // Renders the canvas into its framebuffer and reads it back at the
  // screen's resolution.  The video writer takes ARGB32, which is BGRA in
  // memory, as OpenCV expects.
  const QImage frame = canvas_->grabFramebuffer().convertToFormat(QImage::Format_ARGB32);
  if (frame.isNull()) {
    RCLCPP_ERROR(rclcpp::get_logger("mapviz"), "Failed to capture a video frame");
    return;
  }
  Q_EMIT (FrameGrabbed(frame));
}

void Mapviz::Recenter()
{
  canvas_->ResetLocation();
}

void Mapviz::StopRecord()
{
  rec_button_->setChecked(false);
  stop_button_->setEnabled(false);

  record_timer_.stop();
  if (vid_writer_) {
    vid_writer_->stop();
  }

  ui_.statusbar->showMessage(QString(""));
  rec_button_->setToolTip("Start recording video of display canvas");

  AdjustWindowSize();
}

void Mapviz::Screenshot()
{
  // Renders the canvas into its framebuffer and reads it back at the
  // screen's resolution.
  const QImage screenshot = canvas_->grabFramebuffer().convertToFormat(QImage::Format_RGB32);

  const std::string filename = CaptureFilename(capture_directory_, ".png", std::time(nullptr));
  if (screenshot.isNull() || !screenshot.save(QString::fromStdString(filename))) {
    RCLCPP_ERROR(rclcpp::get_logger("mapviz"), "Failed to take screenshot.");
    return;
  }

  RCLCPP_INFO(rclcpp::get_logger("mapviz"), "Writing screenshot to: %s", filename.c_str());
  ui_.statusbar->showMessage("Saved image to " + QString::fromStdString(filename));
}

void Mapviz::UpdateSizeHints()
{
  const int width = ui_.configs->viewport()->width();
  for (int i = 0; i < ui_.configs->count(); i++) {
    QListWidgetItem * item = ui_.configs->item(i);
    auto * widget = dynamic_cast<ConfigItem *>(ui_.configs->itemWidget(item));
    if (widget) {
      // Make sure the ConfigItem in the QListWidgetItem we're getting really
      // exists; if this method is called before it's been initialized, it would
      // cause a crash.
      // A form with word-wrapped text (a long status message, say) needs
      // more height the narrower the panel is, which sizeHint() doesn't
      // account for; ask for the height at the list's actual width.
      int height = widget->sizeHint().height();
      if (widget->hasHeightForWidth() && width > 0) {
        height = std::max(height, widget->heightForWidth(width));
      }
      item->setSizeHint(QSize(0, height));
    }
  }
}

void Mapviz::SizeToolButtons()
{
  // The pin and the status bar tools follow the font size, so they don't
  // shrink beside larger text.
  const int icon_size = IconWidget::IconSize();
  const int button_size = icon_size + 6;
  const QSize button(button_size, button_size);
  const QSize icon(icon_size, icon_size);

  for (QAbstractButton * tool : std::initializer_list<QAbstractButton *>{
      pin_button_, screenshot_button_, rec_button_, stop_button_, recenter_button_})
  {
    if (tool != nullptr) {
      tool->setFixedSize(button);
      tool->setIconSize(icon);
    }
  }
  for (QWidget * spacer : {spacer1_, spacer2_, spacer3_}) {
    if (spacer != nullptr) {
      spacer->setFixedSize(button);
    }
  }
}

int Mapviz::PinnedPanelMinimumWidth() const
{
  // The settings grid and the Add/Duplicate/Remove/Rename row grow with the
  // font, so the floor has to as well, or they'd be clipped.  A hidden
  // widget still reports the size its layout needs.
  int contents = std::max(
    ui_.widget->minimumSizeHint().width(), ui_.widget_2->minimumSizeHint().width());
  if (const QLayout * layout = ui_.dockWidgetContents->layout()) {
    const QMargins margins = layout->contentsMargins();
    contents += margins.left() + margins.right();
  }
  return std::max(CONFIG_PANEL_PINNED_WIDTH, contents);
}

bool Mapviz::event(QEvent * event)
{
  switch (event->type()) {
#if QT_VERSION >= 0x060600
    case QEvent::DevicePixelRatioChange:
#endif
    case QEvent::ApplicationFontChange:
      ScheduleAppearanceRefresh();
      break;
    default:
      break;
  }
  return QMainWindow::event(event);
}

void Mapviz::ScheduleAppearanceRefresh()
{
  if (appearance_refresh_pending_) {
    return;
  }
  appearance_refresh_pending_ = true;
  QTimer::singleShot(
    0, this, [this]() {
      appearance_refresh_pending_ = false;
      RefreshScaledAppearance();
    });
}

void Mapviz::RefreshScaledAppearance()
{
  // The style sheet sizes the display visibility check boxes from the font.
  if (is_standalone_) {
    Theme::Apply(Theme::CurrentMode());
  } else {
    Theme::ApplyTo(this);
  }

  SizeToolButtons();
  NormalizeConfigForm(ui_.widget_2);

  // Widen the panel if larger text no longer fits.
  if (config_panel_pinned_) {
    const int minimum = PinnedPanelMinimumWidth();
    ui_.configdock->setMinimumWidth(minimum);
    if (ui_.configdock->width() < minimum) {
      resizeDocks({ui_.configdock}, {minimum}, Qt::Horizontal);
    }
  }

  // Header icons and chevrons are pixmaps, rendered for the font size and the
  // sharpest display at the time; draw them again.
  for (int i = 0; i < ui_.configs->count(); i++) {
    QListWidgetItem * item = ui_.configs->item(i);
    auto * config_item = dynamic_cast<ConfigItem *>(ui_.configs->itemWidget(item));
    if (config_item != nullptr) {
      config_item->RefreshAppearance();
    }
    auto plugin = plugins_.find(item);
    if (plugin != plugins_.end() && plugin->second) {
      plugin->second->DrawIcon();
    }
  }
  UpdateSizeHints();
}

void Mapviz::RemoveDisplay()
{
  QListWidgetItem * item = ui_.configs->takeItem(ui_.configs->currentRow());
  RemoveDisplay(item);
}

void Mapviz::RemoveDisplay(QListWidgetItem * item)
{
  RCLCPP_INFO(rclcpp::get_logger("mapviz"), "Remove display ...");

  if (item) {
    // Hold the teardown mutex so the plugin (and its subscriptions) can't be
    // destroyed while the spin thread is dispatching one of its callbacks.
    std::lock_guard<std::mutex> lock(plugin_teardown_mutex_);

    canvas_->RemovePlugin(plugins_[item]);
    plugins_.erase(item);

    delete item;
  }
}

void Mapviz::RenameDisplay()
{
  QListWidgetItem * item = ui_.configs->currentItem();
  RenameDisplay(item);
}

void Mapviz::RenameDisplay(QListWidgetItem * item)
{
  if (item) {
    ConfigItem * config_item = static_cast<ConfigItem *>(ui_.configs->itemWidget(item));
    config_item->EditName();
  }
}

void Mapviz::RenamePlugin(QListWidgetItem * item, const QString & name)
{
  // The add_mapviz_display service finds displays by their plugin's name.
  auto plugin = plugins_.find(item);
  if (plugin != plugins_.end()) {
    plugin->second->SetName(name.toStdString());
  }
}

void Mapviz::DuplicateDisplay()
{
  QListWidgetItem * item = ui_.configs->item(ui_.configs->currentRow());
  if (item != nullptr) {
    DuplicateDisplay(item);
  }
}

void Mapviz::DuplicateDisplay(QListWidgetItem * item)
{
  RCLCPP_INFO(node_->get_logger(), "Duplicating active display... ");
  // - Get plugin associated with QListWidgetItem
  if (plugins_.count(item) != 1) {
    RCLCPP_ERROR(node_->get_logger(), "Item attempted to duplicate is not a plugin.");
    return;
  }
  MapvizPluginPtr target_plugin = plugins_[item];
  ConfigItem * target_config_item = static_cast<ConfigItem *>(ui_.configs->itemWidget(item));

  DisplaySpec original;
  original.type = target_plugin->Type();
  original.name = target_config_item->Name().toStdString();
  original.visible = target_plugin->Visible();
  original.collapsed = target_config_item->Collapsed();

  try {
    // The copy is saved and loaded against the same (empty) base path, so
    // settings a plugin stores relative to the config file come back as they
    // were.
    const DisplaySpec copy = CopyDisplay(
      original,
      [&target_plugin](YAML::Emitter & out) {target_plugin->SaveConfigPlugin(out, "");});

    MapvizPluginPtr duplicate_plugin = CreateNewDisplay(
      copy.name, copy.type, copy.visible, copy.collapsed);
    duplicate_plugin->LoadConfigPlugin(copy.config, "");
    duplicate_plugin->DrawIcon();
  } catch (const pluginlib::LibraryLoadException & e) {
    RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      node_->get_logger(), "Cannot duplicate display %s of type %s: %s",
      original.name.c_str(), original.type.c_str(), e.what());
  }
}

void Mapviz::ClearDisplays()
{
  // See RemoveDisplay(): plugins must not be destroyed mid-callback.
  std::lock_guard<std::mutex> lock(plugin_teardown_mutex_);

  while (ui_.configs->count() > 0) {
    RCLCPP_INFO(node_->get_logger(), "Remove display ...");

    QListWidgetItem * item = ui_.configs->takeItem(0);

    canvas_->RemovePlugin(plugins_[item]);
    plugins_.erase(item);

    delete item;
  }
}

void Mapviz::ReorderDisplays()
{
  RCLCPP_INFO(rclcpp::get_logger("mapviz"), "Reorder displays");
  for (int i = 0; i < ui_.configs->count(); i++) {
    plugins_[ui_.configs->item(i)]->SetDrawOrder(i);
  }
  canvas_->ReorderDisplays();
}

void Mapviz::SetMinViewScale(double scale)
{
  // Each spin box bounds the other, so the pair can never ask the canvas for an
  // inverted range.  Update the sibling's bound before the canvas so that if
  // raising this value drags the other one up, the canvas sees the widened
  // maximum first and never has to reject the pair.
  ui_.max_view_scale->setMinimum(scale);
  canvas_->SetMinViewScale(static_cast<float>(scale));
}

void Mapviz::SetMaxViewScale(double scale)
{
  ui_.min_view_scale->setMaximum(scale);
  canvas_->SetMaxViewScale(static_cast<float>(scale));
}

void Mapviz::SetLean(int percent)
{
  canvas_->SetLean(percent / 100.0);
}

void Mapviz::SelectBackgroundColor(const QColor & color)
{
  background_ = color;
  canvas_->SetBackground(background_);
}

void Mapviz::SetCaptureDirectory()
{
  QFileDialog dialog(this, "Select Capture Directory");
  dialog.setFileMode(QFileDialog::Directory);
  dialog.setOption(QFileDialog::ShowDirsOnly, true);

  dialog.exec();

  if (dialog.result() == QDialog::Accepted && dialog.selectedFiles().count() == 1) {
    capture_directory_ = dialog.selectedFiles().first().toStdString();
  }
}

void Mapviz::HandleProfileTimer()
{
  RCLCPP_INFO(node_->get_logger(), "Mapviz Profiling Data");
  meas_spin_.printInfo(node_->get_logger(), "ROS SpinOnce()");
  for (auto & display : plugins_) {
    MapvizPluginPtr plugin = display.second;
    if (plugin) {
      plugin->PrintMeasurements();
    }
  }
}

bool Mapviz::eventFilter(QObject * object, QEvent * event)
{
  if (object == ui_.configs->viewport() && event->type() == QEvent::Resize) {
    // Wrapped text in the display forms reflows when the panel width changes.
    UpdateSizeHints();
    return false;
  }

  if (object == ui_.configdock && config_panel_pinned_ &&
    event->type() == QEvent::Resize)
  {
    // Grab the resized panel width
    pinned_panel_width_ = ui_.configdock->width();
  } else if (object == ui_.configdock && !config_panel_pinned_) {
    if (event->type() == QEvent::Enter) {
      // Expand on mouse enter
      const int target = std::max(pinned_panel_width_, PinnedPanelMinimumWidth());
      title_label_->setText("Config");
      ui_.configdock->setMaximumWidth(QWIDGETSIZE_MAX);
      resizeDocks({ui_.configdock}, {target}, Qt::Horizontal);
      ui_.configdock->setMinimumWidth(PinnedPanelMinimumWidth());
      collapsed_label_->setVisible(false);
      ui_.widget_2->show();
      ui_.configs->show();
      ui_.widget->show();
    } else if (event->type() == QEvent::Leave) {
      // Collapse on mouse leave
      title_label_->setText("");
      ui_.widget_2->hide();
      ui_.configs->hide();
      ui_.widget->hide();
      collapsed_label_->setVisible(true);
      ui_.configdock->setMinimumWidth(CONFIG_PANEL_COLLAPSED_WIDTH);
      ui_.configdock->setMaximumWidth(CONFIG_PANEL_COLLAPSED_WIDTH);
    }
  }
  return QMainWindow::eventFilter(object, event);
}
}   // namespace mapviz
