---
title: "Speedometer"
description: "Shows the speed from a nav_msgs/Odometry topic on a dial drawn over the map."
image: ""
details: "The speed is the length of the odometry's linear velocity, in meters per second, so it doesn't matter which axes the source puts it on.  Below the needle the dial also shows the speed as a number, which stays right when the needle is pegged.  Drag the dial to move it, or drag a corner to resize it; its place and size are saved with the configuration."
parameters:
  - name: "Topic"
    description: "The nav_msgs/Odometry topic to read the speed from"
  - name: "Max Speed (m/s)"
    description: "Speed at the top of the dial.  Faster speeds peg the needle at the maximum."
  - name: "Color"
    description: "Color of the dial and needle"
---
