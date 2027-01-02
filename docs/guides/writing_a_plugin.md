---
title: Writing a plugin
parent: Guides
has_children: false
---

# Writing a plugin
{: .no_toc }

Mapviz displays are plugins loaded at runtime through
[pluginlib](https://github.com/ros/pluginlib). The core application knows
nothing about the data types your plugin displays and interacts with it only
through the `mapviz::MapvizPlugin` interface, so you can add support for new
message types in your own package without modifying mapviz itself. The
`tile_map` and `multires_image` packages in this repository are examples of
plugins that live in separate packages.

1. TOC
{:toc}

## Package setup

Your plugin package depends on `mapviz` (the core package, not
`mapviz_plugins`), `pluginlib`, `rclcpp`, and whatever message packages it
displays.

Declare the plugin manifest in `package.xml` so mapviz can discover it:

```xml
<export>
  <mapviz plugin="${prefix}/mapviz_plugins.xml" />
</export>
```

The manifest (`mapviz_plugins.xml`) names each display class you export:

```xml
<library path="my_plugin_library">
  <class name="my_package/my_display"
         type="my_package::MyDisplayPlugin"
         base_class_type="mapviz::MapvizPlugin">
    <description>Displays MyMessage data.</description>
  </class>
</library>
```

In `CMakeLists.txt`, build your plugin as a shared library with `AUTOMOC`
enabled (the plugin is a `QObject`), link it against mapviz and Qt, and
register the manifest:

```cmake
find_package(mapviz REQUIRED)
find_package(pluginlib REQUIRED)

set(CMAKE_AUTOMOC ON)

add_library(my_plugin_library SHARED src/my_display_plugin.cpp)
target_link_libraries(my_plugin_library
  ${mapviz_TARGETS}
  pluginlib::pluginlib
  # ... Qt5::Widgets, message packages, etc.
)

pluginlib_export_plugin_description_file(mapviz mapviz_plugins.xml)
```

Finally, export the class from your source file:

```cpp
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(my_package::MyDisplayPlugin, mapviz::MapvizPlugin)
```

When mapviz starts it logs every discovered class
(`Found mapviz plugin: my_package/my_display`), and the display appears in
the *Add display* dialog.

## The MapvizPlugin interface

Subclass `mapviz::MapvizPlugin` (see `mapviz/mapviz_plugin.hpp`) and
implement:

| Method | Purpose |
|:-|:-|
| `Initialize(QOpenGLWidget* canvas)` | One-time setup; the canvas is provided for GL work. |
| `Shutdown()` | Tear down anything not handled by the destructor. |
| `Draw(x, y, scale)` | Render with OpenGL. Called every frame while visible; the GL context is already current. |
| `Transform()` | Re-project stored data into the current target frame. Called before every draw and when the target frame changes. |
| `LoadConfig(node, path)` / `SaveConfig(emitter, path)` | Persist settings to the mapviz config file (yaml-cpp). |
| `GetConfigWidget(parent)` | Return the Qt widget shown in the config panel. |
| `PrintError/PrintInfo/PrintWarning` | Status reporting; delegate to the `Print*Helper` base-class methods with your status `QLabel`. |

Optionally override `Paint()` (and return `true` from `SupportsPainting()`)
to draw with a `QPainter` on top of the GL scene, `DrawIcon()` to render the
display-list icon, and `ClearHistory()` to drop buffered data.

Override `ReleaseGl()` if your display keeps OpenGL objects, such as textures or
vertex buffers. Mapviz calls it before the canvas's GL context goes away, which
happens when its panel is dragged out of an rqt window. Free the objects there,
and have `Draw()` make them again; using them in the new context can crash
Mapviz. For images, `mapviz::Texture` (see `mapviz/texture.hpp`) keeps track of
when to upload.

Use the base class `GetTransform(...)` to look up transforms, and the
`LoadQosConfig`/`SaveQosConfig` helpers to persist subscription QoS.

In `LoadConfig()`, read each setting with `ReadSetting<T>(node, "key")`, which
returns a `std::optional<T>`. It is empty if the setting is missing or can't be
read, such as a word where a number belongs. `node["key"].as<T>()` throws
instead, which skips the settings after it, and mapviz then saves their
defaults. Mapviz tells the user which settings couldn't be read. Call
`ReportUnreadableSetting(key, reason)` to report anything else that is wrong,
such as a list with a bad entry.

To test that every control in your display's panel is saved and loaded again,
call `mapviz::CheckSettings()` (see `mapviz/settings_check.hpp`) from a unit
test. It changes each control, saves the display, loads that into a new one, and
compares the two.

The rendering and config hooks (`Draw`, `Paint`, `Transform`, `LoadConfig`,
`SaveConfig`) are protected virtual methods. Override them, but do not call
them directly; the framework invokes them through public wrappers
(`DrawPlugin()`, `SetTargetFrame()`, `LoadConfigPlugin()`, and others) that
check GUI-thread affinity first. See [Threading model](#threading-model).

## A skeleton plugin

The example below covers the common case: subscribe to a topic, store each
message on the GUI thread, re-project it in `Transform()`, and render it in
`Draw()`. The comments note which thread each method runs on.

```cpp
// my_display_plugin.hpp
#include <mapviz/config_widget_holder.hpp>
#include <mapviz/mapviz_plugin.hpp>

#include <QOpenGLFunctions_1_1>
#include <QWidget>
#include <rclcpp/rclcpp.hpp>

#include <my_msgs/msg/my_message.hpp>
#include "ui_my_display_config.h"   // Qt Designer-generated config widget

namespace my_package
{
// Inherit QOpenGLFunctions_* if Draw() issues GL calls.
class MyDisplayPlugin : public mapviz::MapvizPlugin,
                        protected QOpenGLFunctions_1_1
{
  Q_OBJECT

 public:
  MyDisplayPlugin();

  // Framework lifecycle, all called on the GUI thread.
  bool Initialize(QOpenGLWidget* canvas) override;
  void Shutdown() override {}
  QWidget* GetConfigWidget(QWidget* parent) override;
  bool SupportsPainting() override { return true; }   // only if you override Paint()

 protected:
  // Customization hooks: protected virtuals the framework reaches through its
  // GUI-thread-asserting wrappers. Override them; never call them directly.
  void Draw(double x, double y, double scale) override;
  void Paint(QPainter* painter, double x, double y, double scale) override;  // optional
  void Transform() override;
  void LoadConfig(const YAML::Node& node, const std::string& path) override;
  void SaveConfig(YAML::Emitter& emitter, const std::string& path) override;

  void PrintError(const std::string& message) override;
  void PrintInfo(const std::string& message) override;
  void PrintWarning(const std::string& message) override;

 protected Q_SLOTS:
  void TopicEdited();   // wired to the config widget's topic field; GUI thread

 private:
  // Subscribe() marshals each message here, on the GUI thread, so this may
  // freely touch data_, widgets, and GetTransform() without any locking.
  void handleMessage(my_msgs::msg::MyMessage::ConstSharedPtr msg);

  Ui::my_display_config ui_;
  // Deletes the widget with the plugin, unless GetConfigWidget() has handed
  // it to Mapviz's config panel, which then owns it.
  mapviz::ConfigWidgetHolder config_widget_;

  rclcpp::Subscription<my_msgs::msg::MyMessage>::SharedPtr sub_;
  rmw_qos_profile_t qos_ = rmw_qos_profile_default;

  MyDecodedData data_;   // written by handleMessage(), projected by Transform(),
                         // and read by Draw() on the GUI thread
};
}  // namespace my_package
```

```cpp
// my_display_plugin.cpp
#include <my_package/my_display_plugin.hpp>
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(my_package::MyDisplayPlugin, mapviz::MapvizPlugin)

namespace my_package
{
MyDisplayPlugin::MyDisplayPlugin()
: config_widget_(new QWidget())
{
  ui_.setupUi(config_widget_);
  QObject::connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
}

bool MyDisplayPlugin::Initialize(QOpenGLWidget* canvas)
{
  canvas_ = canvas;              // the base class leaves canvas_ null
  canvas->makeCurrent();
  initializeOpenGLFunctions();   // required before any GL call in Draw()
  canvas->doneCurrent();
  initialized_ = true;
  return true;
}

QWidget* MyDisplayPlugin::GetConfigWidget(QWidget* parent)
{
  config_widget_->setParent(parent);
  return config_widget_;
}

void MyDisplayPlugin::TopicEdited()
{
  // Subscribe() creates the subscription (serviced by the spin thread) and
  // delivers every message to handleMessage() on the GUI thread. Overwriting
  // sub_ drops the previous subscription.
  Subscribe<my_msgs::msg::MyMessage>(
      ui_.topic->text().toStdString(), qos_, sub_,
      [this](my_msgs::msg::MyMessage::ConstSharedPtr msg) { handleMessage(msg); });
}

void MyDisplayPlugin::handleMessage(my_msgs::msg::MyMessage::ConstSharedPtr msg)
{
  // GUI thread. Copy what you need out of msg into data_; no locking.
  data_ = Decode(*msg);
}

void MyDisplayPlugin::Transform()
{
  // GUI thread. Re-project data_ into target_frame_ with GetTransform(...).
}

void MyDisplayPlugin::Draw(double x, double y, double scale)
{
  // GUI thread, GL context current. Render data_.
}

// PrintError/PrintInfo/PrintWarning delegate to the base Print*Helper()s with
// the config widget's status QLabel; LoadConfig/SaveConfig read and write the
// ui_ fields. Omitted here for brevity.
}  // namespace my_package
```

`OdometryPlugin` is the closest in-tree example of this structure.

## Accessing the ROS node

The mapviz node is private to `MapvizPlugin`, so plugins do not access a
`node_` member directly. Instead, the base class exposes helper methods so
that callbacks serviced on the background ROS thread go through `Subscribe()`,
which marshals results back to the GUI thread:

| Accessor | Use |
|:-|:-|
| `Subscribe<MsgT>(...)` | Subscribe to a topic and receive messages on the GUI thread. See [Threading model](#threading-model). |
| `Publisher<MsgT>(topic, qos)` | Create a publisher (thin wrapper over `create_publisher`). Publishing is thread-safe. |
| `Logger()` | The node's `rclcpp::Logger`. Safe to call from any thread. |
| `Now()` / `Clock()` | The node's current time / clock. |
| `TopicSource()` | A read-only, thread-safe view of the ROS graph (topic and service discovery plus a logger) for the topic and service selection dialogs. Pass this to the dialog instead of a raw node. |
| `NodeUnsafe()` | Returns the underlying `rclcpp::Node::SharedPtr` for APIs the helpers do not wrap, such as `image_transport`, service clients, and node introspection. Callers are responsible for thread safety; do not register subscription or timer callbacks here that touch plugin state, since those run on the spin thread. Use `Subscribe()` instead. |

## Threading model

Mapviz spins ROS callbacks on a background thread so that message traffic does
not stall rendering. Rendering, Qt widgets, the OpenGL context, and
`TransformManager` (which is not thread-safe) all belong to the GUI thread.

`Draw()`, `Paint()`, `Transform()`, and config-widget slots all run on the GUI
thread and need no locking. Only message reception runs on the spin thread,
and `Subscribe()` handles moving received data onto the GUI thread.

### Subscribing

`Subscribe<MsgT>()` creates the subscription on the spin thread and delivers
each message to a handler on the GUI thread, where it is safe to access
buffers, widgets, `GetTransform()`, and configuration:

```cpp
// my_display_plugin.hpp
private:
  rclcpp::Subscription<my_msgs::msg::MyMessage>::SharedPtr sub_;
  // Runs on the GUI thread; owns all plugin state.
  void handleMessage(my_msgs::msg::MyMessage::ConstSharedPtr msg);
```

```cpp
// my_display_plugin.cpp (from a topic-edited slot, SelectTopic(), or LoadConfig()):
Subscribe<my_msgs::msg::MyMessage>(
    topic, qos, sub_,
    [this](my_msgs::msg::MyMessage::ConstSharedPtr msg) { handleMessage(msg); });
```

The subscription is stored in `sub_`; reset it or call `Subscribe()` again to
unsubscribe. No `Q_DECLARE_METATYPE`, `qRegisterMetaType`, Qt signal, or
`connect` call is needed. Marshaling is handled internally, and messages are
passed as `ConstSharedPtr` so queuing only copies a shared pointer.
`OdometryPlugin` is a minimal example.

### Decoding off the GUI thread

If decoding a message is expensive (e.g. unpacking a point cloud), use the
two-type overload to do that work on the spin thread and hand only the decoded
result to the GUI thread:

```cpp
Subscribe<sensor_msgs::msg::PointCloud2, Scan>(
    topic, qos, sub_,
    &MyDisplayPlugin::DecodeScan,                       // Scan (*)(const PointCloud2::ConstSharedPtr&)
    [this](std::shared_ptr<Scan> scan) { handleScan(scan); });
```

`DecodeScan` is a plain function pointer rather than a lambda or
`std::function`, so it cannot capture `this` or access plugin state from the
spin thread. Make it a `static` member function or free function that depends
only on the message; any configuration-dependent work (coloring, TF lookups,
widgets) belongs in the GUI-thread handler. Its return value is moved into a
`std::shared_ptr` and delivered to the handler. `PointCloud2Plugin` is a full
example.

### Asserting the thread

`MAPVIZ_ASSERT_GUI_THREAD()` logs an error if called off the GUI thread (in
all build types, including Release, unlike `Q_ASSERT`) and aborts in debug
builds.

You do not need it in `Draw()`, `Paint()`, `Transform()`, `LoadConfig()`, or
`SaveConfig()`: the public wrappers (`DrawPlugin()`, `PaintPlugin()`,
`SetTargetFrame()`, `LoadConfigPlugin()`, `SaveConfigPlugin()`) already check
before calling them, and `Subscribe()` handlers are always invoked on the GUI
thread.

Use it at the top of other entry points that assume the GUI thread when the
caller is not the mapviz framework, such as a `QTimer` slot, an
`eventFilter()`, or a service response callback after marshaling back to the
GUI thread:

```cpp
void MyDisplayPlugin::onRetryTimer()   // connected to a QTimer::timeout
{
  MAPVIZ_ASSERT_GUI_THREAD();
  // ... safe to touch widgets and plugin state
}
```

Notes:

- The `Print*Helper` methods are safe to call from either thread.
- `Subscribe()` does not apply backpressure. If a topic can outrun the GUI,
  keep only the latest message or bound the queue in your handler.
- If a `Subscribe()` handler, `Draw()`, `Paint()` or `Transform()` throws, the
  error is shown as the display's status. An exception that leaves any other slot
  or event handler ends the program when Mapviz runs in rqt, so catch it there,
  or run the code through `ReportExceptions()`.
- For periodic work, use a `QTimer` (which fires on the GUI thread) rather
  than `NodeUnsafe()->create_wall_timer()` (which fires on the spin thread);
  see `TfFramePlugin`.
- Create and reset subscriptions from GUI code (topic-edited slots or
  `LoadConfig`), as the built-in plugins do.
- For APIs that `Subscribe()` cannot wrap (such as `image_transport`), the
  callback runs on the spin thread and must only decode the message and emit a
  queued Qt signal to a slot on the GUI thread. Declare the carried type with
  `Q_DECLARE_METATYPE(...)` in the header and register it with
  `qRegisterMetaType<...>()` in the constructor; see `ImagePlugin`.

## Drawing in 2.5D

A display can draw geometry with height, as the Tile Map's 2.5D rendering does
for buildings and trees. The view stays top-down, so flat displays still line
up: a point `h` meters above the ground is drawn `lean * h` meters up the
screen, regardless of map rotation. The lean is a single setting, **2.5D
Lean** in the main panel, shared by every 2.5D display.

`mapviz/lean_25d.hpp` provides:

- `MapCanvas::Lean()`, the current lean. The canvas emits `LeanChanged()` and
  redraws when it changes, so reading it in `Draw()` is enough. Get the canvas
  with `dynamic_cast<mapviz::MapCanvas *>(canvas_)`, and fall back to
  `mapviz::DEFAULT_LEAN` when the cast fails, as it does in headless tests.
- `CurrentScreenUp(&up)`, the direction that is up on the screen in the frame
  being drawn, from the current projection and modelview matrices. (The canvas
  rotates the view in the projection matrix, so the modelview alone isn't
  enough.)
- `LeanMatrix(up, lean, matrix)`, the matrix to multiply onto the modelview.
  It shifts each vertex `lean * z` up the screen and sets its depth from `z`,
  so higher points are drawn in front.

Store each vertex's height above the ground in `z`, and draw with the depth
test on:

```cpp
void MyDisplayPlugin::Draw(double x, double y, double scale)
{
  const auto * map_canvas = dynamic_cast<const mapviz::MapCanvas *>(canvas_);
  const double lean = map_canvas ? map_canvas->Lean() : mapviz::DEFAULT_LEAN;

  tf2::Vector3 up;
  if (!mapviz::CurrentScreenUp(&up)) {
    return;
  }
  GLdouble lean_matrix[16];
  mapviz::LeanMatrix(up, lean, lean_matrix);

  glPushAttrib(GL_DEPTH_BUFFER_BIT | GL_ENABLE_BIT);
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glMultMatrixd(lean_matrix);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  // ... draw triangles with x, y on the ground and z = height in meters
  glPopMatrix();
  glPopAttrib();
}
```

In this view a higher point is always nearer the viewer along any line of
sight, so the depth test alone decides what is in front. The canvas clears the
depth buffer each frame, and `DEPTH_PER_METER` keeps heights up to 500 m inside
the canvas's depth range. 2.5D displays that use the depth test hide each
other correctly in any display order. Displays drawn without it, such as the
Tile Map's imagery, cover everything drawn before them, so put 2.5D displays
after them in the display list.
