---
title: "Occupancy Grid"
description: "Draws a 2D occupancy grid from a `nav_msgs/OccupancyGrid` topic, with optional incremental updates."
image: ""
parameters:
  - name: "Select Topic"
    description: "The `nav_msgs/OccupancyGrid` topic to subscribe to."
  - name: "Subscribe to grid_updates"
    description: "When checked, also subscribes to `map_msgs/OccupancyGridUpdate` messages on `<topic>_updates`."
  - name: "Alpha"
    description: "Opacity of the rendered grid, from 0.0 (transparent) to 1.0 (opaque)."
  - name: "Color Scheme"
    description: "Color palette used to render cell occupancy values (`map` or `costmap`)."
---
