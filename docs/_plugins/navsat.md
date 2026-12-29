---
title: "NavSat"
description: "Projects `sensor_msgs/NavSatFix` message data into the scene. Requires an initialized `local_xy_origin`."
image: ""
parameters:
  - name: "Topic"
    description: "The `sensor_msgs/NavSatFix` topic."
  - name: "Color"
    description: "The color of the GPS data."
  - name: "Draw Style"
    description: "(lines | points)"
  - name: "Position Tolerance"
    description: "Distance threshold in meters for adding new GPS points to the buffer. 0 adds one for every message."
  - name: "Buffer Size"
    description: "Size of the circular buffer of GPS points."
---
