---
layout: default
title: Usage
nav_order: 2
---

# Usage
{: .no_toc }

1. TOC
{:toc}

## Running Mapviz

Run Mapviz directly as a standalone application:

```bash
ros2 run mapviz mapviz
```

To load a specific `.mvc` configuration file on startup:

```bash
ros2 run mapviz mapviz --ros-args -p config:=/path/to/config.mvc
```

An example launch file that starts Mapviz alongside `swri_transform_util`'s `initialize_origin.py` node is also provided:

```bash
ros2 launch mapviz mapviz.launch.py
```

Mapviz can also be embedded inside `rqt` via **Plugins > Visualization > Mapviz** (or `rqt --standalone mapviz`).

## Coordinate Frames and `local_xy_origin`

At the top of the configuration panel, Mapviz provides two frame selectors:

- **Fixed Frame**: The world-aligned reference frame in which all displays are rendered (for example, `map`, `odom`, or `wgs84`).
- **Target Frame**: An optional frame that the camera tracks as it moves (for example, `base_link`). Choose `<none>` to keep the camera stationary while panning manually.

Plugins that project geographic coordinates (`tile_map`, `navsat`, `gps`, `multires_image`) require a local tangent-plane origin published on `/local_xy_origin` by `swri_transform_util/initialize_origin.py`. See `mapviz/launch/mapviz.launch.py` for a complete launch setup:

```python
launch_ros.actions.Node(
    package='swri_transform_util',
    executable='initialize_origin.py',
    name='initialize_origin',
    parameters=[
        {'local_xy_frame': 'map'},
        {'local_xy_origin': 'swri'},
        {'local_xy_origins': """[
            {"name": "swri",
             "latitude": 29.45196669,
             "longitude": -98.61370577,
             "altitude": 233.719,
             "heading": 0.0}
        ]"""},
    ],
)
```

## Node Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `config` | string | `~/.mapviz_config` (or `$ROS_WORKSPACE/.mapviz_config` if set) | Path to the `.mvc` configuration file loaded at startup. |
| `auto_save_backup` | bool | `true` | Automatically writes a backup of the active configuration. |
| `print_profile_data` | bool | `false` | Logs per-plugin rendering profile timings to the console. |
| `image_transport` | string | `raw` | Default `image_transport` plugin used by image displays. |

## Adding Displays Programmatically

Mapviz advertises the `add_mapviz_display` service (`mapviz_interfaces/srv/AddMapvizDisplay`) so external nodes or scripts can add or update displays at runtime.

| Field | Type | Description |
| :--- | :--- | :--- |
| `name` | `string` | Display name in the Mapviz panel. If a display with the same name and type exists, its properties are updated. |
| `type` | `string` | Plugin type name (for example, `mapviz_plugins/odometry` or `mapviz_plugins/multires_image`). |
| `draw_order` | `int32` | Stacking order in the display list (1-based; lower values are drawn underneath). |
| `visible` | `bool` | Whether the display starts enabled. |
| `properties` | `marti_common_msgs/KeyValue[]` | Plugin-specific configuration key/value pairs matching the keys saved in `.mvc` files. |

The `remove_mapviz_display` service (`mapviz_interfaces/srv/RemoveMapvizDisplay`) removes displays.

| Field | Type | Description |
| :--- | :--- | :--- |
| `name` | `string` | Name of the display to remove. Every display with this name is removed. |
| `type` | `string` | Plugin type of the display to remove, or empty to remove displays of any type. |

It succeeds if at least one display was removed.

## Interface, Shortcuts, and Capture Tools

### Keyboard Shortcuts

- `Ctrl+N`: Add a new display
- `Ctrl+D`: Duplicate the selected display
- `Ctrl+R`: Rename the selected display
- `Ctrl+X`: Remove the selected display

### Display Panel and Menus

- **Configuration files**: Use **File > Open Config** and **File > Save Config** to load and save `.mvc` files. Drag displays in the list to change their draw order, or pin/auto-hide the configuration dock to maximize canvas space.
- **2.5D Lean**: How far displays drawn in 2.5D shift a point up the screen, as a percentage of its height (0 to 200%, default 60%). All 2.5D displays share this setting, so buildings, trees, and robot models line up. It is saved as `lean_25d` in the config; a config without `lean_25d` takes the value from the `lean` setting of its first Tile Map display.
- **Topic QoS**: Clicking **Select** next to a topic field opens the topic picker, where you can adjust QoS settings (reliability, durability, and history depth) for subscriptions that do not match the default QoS.
- **View options**: The **View** menu controls the UI **Theme** (`System`, `Light`, `Dark`), **Default Image Transport**, **Fix Orientation**, **Rotate 90°**, **Enable Antialiasing**, **Clear History**, and fixed canvas sizes (**Force 720p**, **Force 480p**, **Resizable**).

### Screenshots and Video Capture

Enable **View > Show Capture Tools** to reveal the screenshot and video recording buttons on the toolbar. Recorded videos are saved as 30 fps `.avi` files. Change the output folder via **File > Set Capture Directory**.

## Multi-Resolution Image Tools

The `multires_image` package includes two companion executables in addition to the [Multi-Res Image]({{ site.baseurl }}/plugins/multires_image/) display plugin. To make a tile set for them, see [Setting up Multi-Res Image]({{ site.baseurl }}/guides/multires_image_setup).

### `mapviz_tile_loader`

`mapviz_tile_loader` scans a directory tree for `.geo` tile set files and automatically loads the tile set covering the vehicle's current position into Mapviz via `add_mapviz_display`.

```bash
ros2 launch multires_image mapviz_tile_loader.launch.py
```

This example launch file also starts Mapviz and `initialize_origin.py`, and sets `base_directory` to `~/.map_tiles` and `use_local_xy` to `true`. The defaults below are the node's own.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `base_directory` | string | `~/.ros` | Root directory to search for `.geo` files. |
| `max_search_depth` | int | `1` | Maximum subdirectory depth to search under `base_directory`. |
| `rate` | double | `1.0` | Check frequency in Hz. |
| `display_name` | string | `satellite` | Name of the display created or updated in Mapviz. |
| `draw_order` | int | `1` | Draw order passed to `add_mapviz_display`. |
| `use_local_xy` | bool | `false` | When `true`, selects tile sets from `/local_xy_origin` (`geometry_msgs/PoseStamped`) instead of from the position on `gps` (`gps_msgs/GPSFix`) or `gnss_fix` (`gps_msgs/GNSSFix`). |

### `multires_view_node`

`multires_view_node` is a standalone viewer for inspecting a single `.geo` multi-resolution tile set outside of Mapviz:

```bash
ros2 launch multires_image multires.launch.xml image_path:=/path/to/map.geo
```
