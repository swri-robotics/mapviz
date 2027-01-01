Mapviz
======

Mapviz is a [ROS](http://www.ros.org/) based visualization tool with a plug-in system similar to [RViz](https://github.com/ros2/rviz) focused on visualizing data in 2D.

![Mapviz showing USGS satellite imagery from the Tile Map plugin in 2.5D, with extruded trees, a lidar point cloud, a route, and a vehicle icon](docs/assets/images/mapviz.png)

Usage
-----

[View the documentation](https://swri-robotics.github.io/mapviz/) for usage information.

To see Mapviz working without a robot, [try it with a simulated car](https://swri-robotics.github.io/mapviz/guides/example_car).

Carto API Key
-----
The Tile Map plugin's default `Carto` source requires an API key.

1. Sign up or log in at [carto.com/basemaps/apikey](https://carto.com/basemaps/apikey) and create a key. Note there are limits on non-commercial vs. commercial usage.
2. In the Tile Map plugin, select `Carto` as the source, paste the key into the `Carto API Key` field and click `Save`.
3. Save the Mapviz config to keep the key; it is stored as `carto_api_key`, e.g.

   ```yaml
   - type: mapviz_plugins/tile_map
     config:
       carto_api_key: "<your key>"
       source: Carto
   ```

See [Setting up the Tile Map](https://swri-robotics.github.io/mapviz/guides/tile_map_setup) for other sources, including ones that don't need a key.

v4.0.0 Special Note
-----
v4.0.0 introduced several breaking changes.

- Many header files had their extensions changed from `.h` to `.hpp` to conform to ROS conventions.
- The UI and ROS callbacks were split into separate threads. This significantly impacts the plugin architecture. Please see the documentation for instructions on how to safely apply these changes and for examples of plugins that use the new architecture.

Plugins
-----
Built-in display plugins:

Plugin | Subscribes to | Description
:--- | :--- | :---
`attitude_indicator` | `geometry_msgs/Pose`<br>`nav_msgs/Odometry`<br>`sensor_msgs/Imu` | Shows the vehicle's roll, pitch, and heading on an aircraft-style attitude indicator.
`coordinate_picker` | None | Converts the points you click into a frame of your choice, lists them, and copies the latest one to the clipboard.
`disparity` | `stereo_msgs/DisparityImage` | Overlays a stereo disparity image on the canvas.
`draw_marker` | None | Draws points, lines, or polygons on the map and publishes them as a `visualization_msgs/Marker`.
`draw_polygon` | None | Draws a polygon on the map and publishes it as a `geometry_msgs/PolygonStamped`.
`float` | `std_msgs/Float32`<br>`std_msgs/Float64`<br>`marti_common_msgs/Float32Stamped`<br>`marti_common_msgs/Float64Stamped`<br>`marti_sensor_msgs/Velocity` | Displays the latest numeric value from a topic at a fixed position on the canvas.
`gps` | `gps_msgs/GNSSFix`<br>`gps_msgs/GPSFix` | Plots GPS fixes on the map as points, lines, or arrows.
`grid` | None | Draws a grid of evenly spaced lines over the map.
`image` | `sensor_msgs/Image` | Displays a camera image at a fixed position on the canvas.
`laserscan` | `sensor_msgs/LaserScan` | Draws laser scan returns, colored by intensity, range, or position.
`marker` | `visualization_msgs/Marker`<br>`visualization_msgs/MarkerArray` | Draws RViz-style markers such as arrows, lines, shapes, and text.
`measuring` | None | Measures the distance between points you click on the map.
`move_base` | None | Sends initial pose estimates or Nav2 navigation goals clicked on the map.
`multires_image` | None | Displays a large georeferenced image from disk.
`navsat` | `sensor_msgs/NavSatFix` | Plots GPS fixes from `NavSatFix` messages on the map.
`occupancy_grid` | `nav_msgs/OccupancyGrid`<br>`map_msgs/OccupancyGridUpdate` | Displays occupancy grid maps.
`odometry` | `nav_msgs/Odometry` | Draws the robot's position and heading from odometry, with an optional trail of past positions.
`path` | `nav_msgs/Path` | Draws a path as a line on the map.
`plan_route` | None | Plans a route through clicked waypoints via a `marti_nav_msgs/PlanRoute` service and publishes the resulting `marti_nav_msgs/Route`.
`point_click_publisher` | None | Publishes a `geometry_msgs/PointStamped` for every point you click on the map.
`pointcloud2` | `sensor_msgs/PointCloud2` | Draws point clouds from above, colored by a field such as height or intensity.
`pose` | `geometry_msgs/PoseStamped` | Draws a pose as an arrow, with an optional trail of past poses.
`robot_image` | None | Draws an image from disk at a TF frame to represent the robot.
`robot_model` | `std_msgs/String` | Draws a top-down view of the robot's URDF model.
`route` | `marti_nav_msgs/Route`<br>`marti_nav_msgs/RoutePosition` | Draws a route and the vehicle's current position along it.
`speedometer` | `nav_msgs/Odometry` | Shows the vehicle's speed on a dial.
`string` | `std_msgs/String`<br>`marti_common_msgs/StringStamped` | Displays the latest text message at a fixed position on the canvas.
`textured_marker` | `marti_visualization_msgs/TexturedMarker`<br>`marti_visualization_msgs/TexturedMarkerArray` | Draws textured quads placed in the map frame by `TexturedMarker` messages.
`tf_frame` | `tf` tree | Draws a TF frame's position and orientation, with an optional trail of past positions.
`tile_map` | None | Displays map or satellite imagery from tile servers (OpenStreetMap, Carto, Stadia, Bing, USGS, or custom WMTS), with optional 2.5D terrain shading, extruded buildings and trees, and topographic contour lines.

Build Status
------

### Branches

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
Branch | [`humble`](https://github.com/swri-robotics/mapviz/tree/ros2-devel) | [`jazzy`](https://github.com/swri-robotics/mapviz/tree/ros2-devel) | [`lyrical`](https://github.com/swri-robotics/mapviz/tree/ros2-devel) | [`rolling`](https://github.com/swri-robotics/mapviz/tree/ros2-devel)

### Released Versions

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
Version | [![ROS2 Humble](https://img.shields.io/ros/v/humble/mapviz.svg?style=flat-square)](https://index.ros.org/r/mapviz/#humble) | [![ROS2 Jazzy](https://img.shields.io/ros/v/jazzy/mapviz.svg?style=flat-square)](https://index.ros.org/r/mapviz/#jazzy) | [![ROS2 Lyrical](https://img.shields.io/ros/v/lyrical/mapviz.svg?style=flat-square)](https://index.ros.org/r/mapviz/#lyrical) | [![ROS2 Rolling](https://img.shields.io/ros/v/rolling/mapviz.svg?style=flat-square)](https://index.ros.org/r/mapviz/#rolling)

### CI

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
`testing` | [![humble testing](https://github.com/swri-robotics/mapviz/actions/workflows/humble_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/humble_testing.yml) | [![jazzy testing](https://github.com/swri-robotics/mapviz/actions/workflows/jazzy_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/jazzy_testing.yml) | [![lyrical testing](https://github.com/swri-robotics/mapviz/actions/workflows/lyrical_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/lyrical_testing.yml) | [![rolling testing](https://github.com/swri-robotics/mapviz/actions/workflows/rolling_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/rolling_testing.yml)
`main` | [![humble main](https://github.com/swri-robotics/mapviz/actions/workflows/humble_main.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/humble_main.yml) | [![jazzy main](https://github.com/swri-robotics/mapviz/actions/workflows/jazzy_main.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/jazzy_main.yml) | [![lyrical main](https://github.com/swri-robotics/mapviz/actions/workflows/lyrical_main.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/lyrical_main.yml) | not built
`main` (arm64) | not built | [![jazzy main arm64](https://github.com/swri-robotics/mapviz/actions/workflows/jazzy_main_arm64.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/jazzy_main_arm64.yml) | [![lyrical main arm64](https://github.com/swri-robotics/mapviz/actions/workflows/lyrical_main_arm64.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/mapviz/blob/ros2-devel/.github/workflows/lyrical_main_arm64.yml) | not built

### amd64 dev

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
[`mapviz`](https://github.com/swri-robotics/mapviz) | [![dev](https://build.ros2.org/buildStatus/icon?job=Hdev__mapviz__ubuntu_jammy_amd64)](https://build.ros2.org/job/Hdev__mapviz__ubuntu_jammy_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Jdev__mapviz__ubuntu_noble_amd64)](https://build.ros2.org/job/Jdev__mapviz__ubuntu_noble_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Ldev__mapviz__ubuntu_resolute_amd64)](https://build.ros2.org/job/Ldev__mapviz__ubuntu_resolute_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Rdev__mapviz__ubuntu_resolute_amd64)](https://build.ros2.org/job/Rdev__mapviz__ubuntu_resolute_amd64/)

### amd64 bin

Package | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
[`mapviz`](https://index.ros.org/p/mapviz/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__mapviz__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__mapviz__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__mapviz__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__mapviz__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__mapviz__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__mapviz__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__mapviz__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__mapviz__ubuntu_resolute_amd64__binary/)
[`mapviz_interfaces`](https://index.ros.org/p/mapviz_interfaces/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__mapviz_interfaces__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__mapviz_interfaces__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__mapviz_interfaces__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__mapviz_interfaces__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__mapviz_interfaces__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__mapviz_interfaces__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__mapviz_interfaces__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__mapviz_interfaces__ubuntu_resolute_amd64__binary/)
[`mapviz_plugins`](https://index.ros.org/p/mapviz_plugins/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__mapviz_plugins__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__mapviz_plugins__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__mapviz_plugins__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__mapviz_plugins__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__mapviz_plugins__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__mapviz_plugins__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__mapviz_plugins__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__mapviz_plugins__ubuntu_resolute_amd64__binary/)
[`multires_image`](https://index.ros.org/p/multires_image/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__multires_image__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__multires_image__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__multires_image__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__multires_image__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__multires_image__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__multires_image__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__multires_image__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__multires_image__ubuntu_resolute_amd64__binary/)
[`tile_map`](https://index.ros.org/p/tile_map/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__tile_map__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__tile_map__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__tile_map__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__tile_map__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__tile_map__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__tile_map__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__tile_map__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__tile_map__ubuntu_resolute_amd64__binary/)

### arm64 bin

Package | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
[`mapviz`](https://index.ros.org/p/mapviz/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__mapviz__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__mapviz__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__mapviz__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__mapviz__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__mapviz__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__mapviz__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__mapviz__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__mapviz__ubuntu_resolute_arm64__binary/)
[`mapviz_interfaces`](https://index.ros.org/p/mapviz_interfaces/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__mapviz_interfaces__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__mapviz_interfaces__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__mapviz_interfaces__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__mapviz_interfaces__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__mapviz_interfaces__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__mapviz_interfaces__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__mapviz_interfaces__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__mapviz_interfaces__ubuntu_resolute_arm64__binary/)
[`mapviz_plugins`](https://index.ros.org/p/mapviz_plugins/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__mapviz_plugins__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__mapviz_plugins__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__mapviz_plugins__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__mapviz_plugins__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__mapviz_plugins__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__mapviz_plugins__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__mapviz_plugins__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__mapviz_plugins__ubuntu_resolute_arm64__binary/)
[`multires_image`](https://index.ros.org/p/multires_image/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__multires_image__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__multires_image__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__multires_image__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__multires_image__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__multires_image__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__multires_image__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__multires_image__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__multires_image__ubuntu_resolute_arm64__binary/)
[`tile_map`](https://index.ros.org/p/tile_map/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__tile_map__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__tile_map__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__tile_map__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__tile_map__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__tile_map__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__tile_map__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__tile_map__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__tile_map__ubuntu_resolute_arm64__binary/)
