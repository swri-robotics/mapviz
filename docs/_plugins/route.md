---
title: "Route"
description: "Draws a `marti_nav_msgs/Route` topic and optionally highlights the current position from a `marti_nav_msgs/RoutePosition` topic."
image: ""
parameters:
  - name: "Topic"
    description: "The `marti_nav_msgs/Route` topic to subscribe to."
  - name: "Color"
    description: "Color used to draw the route."
  - name: "Draw Style"
    description: "Selects whether the route is drawn as `lines` or `points`."
  - name: "Position Topic"
    description: "Optional `marti_nav_msgs/RoutePosition` topic used to mark the current position along the route."
  - name: "Waypoint Color"
    description: "Color of the marker drawn at the current route position."
  - name: "Icon Size"
    description: "Size of the current route position marker."
---
