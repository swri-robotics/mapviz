---
title: Try Mapviz with a simulated car
parent: Guides
nav_order: 0
has_children: false
---

# Try Mapviz with a simulated car
{: .no_toc }

The `mapviz_example` package simulates a car driving a loop on Culebra Road,
outside Southwest Research Institute (SwRI) in San Antonio, Texas. It has a TF
tree, GPS, and a lidar, so you can learn Mapviz before you connect your own
robot.

1. TOC
{:toc}

## Start it

Launch the simulated car and let Mapviz configure the displays automatically.

> **Save your existing setup first.** Mapviz automatically saves your active
> configuration to `~/.mapviz_config` (or `$ROS_WORKSPACE/.mapviz_config` if
> `ROS_WORKSPACE` is set). If you already use Mapviz, save your current setup
> first with **File > Save Config**.

1. Install the example. It brings in Mapviz and the displays it needs:

   ```bash
   sudo apt install ros-$ROS_DISTRO-mapviz-example
   ```

   If there's no such package for your ROS version yet,
   [build Mapviz from source]({{ site.baseurl }}/#building-from-source) instead.

2. Start it:

   ```bash
   ros2 launch mapviz_example example.launch.py
   ```

3. Click **Auto** below the display list.

Mapviz shows the car's surroundings as it drives along Culebra Road. The map
comes from OpenStreetMap, so it needs an internet connection.

![Mapviz showing the simulated car's lidar and GPS track on a street map]({{ site.baseurl | append: '/assets/images/' }}example-car.jpg)

- The **rings** are where the lidar's beams meet the ground, and the **arcs**
  beside the road are trees. The colors show height, from red at the bottom to
  violet at the top. The ground is flat and the trees are made up, so they don't
  match the map.
- The **purple line** is where the GPS antenna has been.

Drag to pan, and scroll to zoom. The button at the bottom right resets the view.
The view turns with the car, so the map is upside down while it drives west. To
keep north up, check **View > Fix Orientation**.

## Set it up by hand

**Auto** does the steps below for you. Doing them once yourself shows how Mapviz
fits together. To remove the displays and start over, choose
**File > Clear Config**.

### Choose the frames

Configure the reference and camera tracking frames at the top of the panel:

- Set **Fixed Frame** to `map`. Mapviz draws everything in this frame, so pick
  one that doesn't move.
- Set **Target Frame** to `base_link`, which is the car. The view follows this
  frame as it moves and turns.

Mapviz picks `map` by itself if you haven't chosen a fixed frame, but it doesn't
follow the car until you set a target.

### Add the map

Add a `tile_map` display to show streets or aerial imagery beneath the car:

1. Click **Add** and choose `tile_map`.
2. Set **Source** to `OpenStreetMap`, or `USGS Satellite` for aerial imagery.
   Neither needs an API key.

Map tiles are placed by latitude and longitude, but the `map` frame is in
meters. The launch file runs `initialize_origin.py` to connect the two: it
publishes the latitude and longitude of the `map` frame's origin on
`/local_xy_origin`. Without it, neither the map nor the GPS track can be drawn.

For other sources and your own location, see
[Setting up the Tile Map]({{ site.baseurl }}/guides/tile_map_setup).

### Add the lidar

Add a `pointcloud2` display for the simulated lidar returns:

1. Click **Add** and choose `pointcloud2`.
2. Click **Select** next to **Topic**, and choose `/lidar/points`.
3. In the same window, set **Reliability** to **Best Effort**, and click **OK**.
   Most lidar drivers publish this way, and a reliable display gets nothing from
   them.
4. When points appear, set **Color Transformer** to `z`, and check
   **Use Rainbow** and **Use Auto Max/Min**.

### Add the GPS

Click **Add**, choose `navsat`, and select the topic `/fix`.

## What the car publishes

The simulated car publishes TF transforms, GPS fixes, and lidar scans on the
following topics:

| Topic | Type | What it is |
|:-|:-|:-|
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Where each frame is |
| `/fix` | `sensor_msgs/NavSatFix` | The GPS antenna's latitude and longitude |
| `/lidar/points` | `sensor_msgs/PointCloud2` | What the lidar sees, in the `lidar` frame |

The frames follow the usual ROS layout
([REP 105](https://www.ros.org/reps/rep-0105.html)):

```text
map                 fixed to the Earth, at /local_xy_origin
└── odom            where the car started
    └── base_link   the car: x forward, y left, z up
        ├── gps     the GPS antenna, on the roof
        └── lidar   the lidar, on the roof
```

| Transform | Represents | On a real robot, it comes from |
|:-|:-|:-|
| `map` → `odom` | Where odometry started, corrected for drift. The example's odometry doesn't drift, so this stays the same. | Localization, such as `robot_localization` |
| `odom` → `base_link` | How far the car has moved since it started | Wheel odometry or an IMU |
| `base_link` → `gps`, `lidar` | Where the sensors are mounted. This never changes. | Your URDF, through `robot_state_publisher` |

The lidar only knows how far things are from itself. TF is what puts its points
in the right place on the map: Mapviz follows the tree from `lidar` up to `map`
to find where each point goes.

## Things to try

Experiment with the frames and displays to see how TF and the camera interact:

- **Let the car drive away.** Set **Target Frame** to `<none>`. The map stays
  put, and the car drives across it. The trees don't move, even though the lidar
  sees them from somewhere new each time. If they smeared or swung around, TF
  would be wrong.
- **See the frames.** Add a `tf_frame` display for `base_link`, and another for
  `odom`. One moves with the car, and the other marks where it started.
- **See what the lidar sees.** Set **Fixed Frame** to `lidar` and
  **Target Frame** to `<none>`. The car's surroundings now move and turn around
  it.

## Use your own robot

Your robot needs the same things as the car:

1. A TF tree that connects `map` or `odom` to each sensor's frame. Check it with
   `ros2 run tf2_tools view_frames`.
2. For maps and GPS, `/local_xy_origin`, published by `initialize_origin.py`
   with
   [your own location]({{ site.baseurl }}/guides/tile_map_setup/#set-the-origin-to-your-location).
3. Sensor messages whose `header.frame_id` is a frame in the tree.

Then click **Auto**, or add the displays yourself. If the map doesn't appear,
see
[If the map doesn't appear]({{ site.baseurl }}/guides/tile_map_setup/#if-the-map-doesnt-appear).
