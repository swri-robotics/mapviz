---
title: "Speedometer"
description: "Shows the speed from a `nav_msgs/Odometry` topic on a dial drawn over the map."
image: ""
details: "Speed is computed from the magnitude of the odometry message's linear velocity (in m/s), regardless of which axes carry the motion. A numeric readout below the needle shows the actual speed even when the needle is pegged. Drag the dial to move it, or drag a corner to resize it; its position and size are saved with the configuration."
parameters:
  - name: "Topic"
    description: "The `nav_msgs/Odometry` topic to read speed from"
  - name: "Max Speed (m/s)"
    description: "Maximum speed on the dial scale. Higher speeds peg the needle at the maximum."
  - name: "Color"
    description: "Color of the dial and needle"
---
