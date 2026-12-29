---
title: "GPS"
description: "Projects `gps_msgs/GNSSFix` or `gps_msgs/GPSFix` message data into the scene."
image: ""
details: |
  `gps_msgs/GNSSFix` supersedes `gps_msgs/GPSFix`, and needs `gps_msgs` 4.1.0 or newer when Mapviz is built. The type is detected from the topic.
parameters:
  - name: "Topic"
    description: "The `gps_msgs/GNSSFix` or `gps_msgs/GPSFix` topic."
  - name: "Color"
    description: "The color of the GPS data."
  - name: "Draw Style"
    description: "(lines | points | arrows)"
  - name: "Static Arrow Sizes"
    description: "When checked, draws arrows at a fixed pixel size controlled by the slider instead of scaling with zoom."
  - name: "Position Tolerance"
    description: "Distance threshold in meters for adding new GPS points to the buffer. 0 adds one for every message."
  - name: "Buffer Size"
    description: "Size of the circular buffer of GPS points."
  - name: "Show Laps"
    description: "When checked, multiple loops of GPS coordinates are drawn in different colors."
---
