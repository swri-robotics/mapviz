---
title: "Attitude Indicator"
description: "Displays a pitch and roll attitude indicator overlay from a `geometry_msgs/Pose`, `nav_msgs/Odometry`, or `sensor_msgs/Imu` topic."
image: ""
details: |
  The indicator can be dragged and resized directly on the canvas. It ignores invalid orientations, and those from an IMU that sets the first element of `orientation_covariance` to -1 or NaN because it doesn't provide one.
parameters:
  - name: "Topic"
    description: "The `geometry_msgs/Pose`, `nav_msgs/Odometry`, or `sensor_msgs/Imu` topic to subscribe to."
---
