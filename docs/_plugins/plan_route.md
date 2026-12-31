---
title: "Plan Route"
description: "Plans a route from canvas waypoints via a `marti_nav_msgs/PlanRoute` service and publishes the resulting `marti_nav_msgs/Route`."
image: ""
details: |
  Click on the canvas to add waypoints, drag a waypoint to move it, or right-click to remove a waypoint. The route is planned again when you release a dragged waypoint.
parameters:
  - name: "Plan Route Service"
    description: "Name of the `marti_nav_msgs/PlanRoute` service to call."
  - name: "Route Topic"
    description: "The `marti_nav_msgs/Route` topic to publish the planned route on."
  - name: "Start From Vehicle"
    description: "When checked, starts the planned route from the vehicle's current position."
  - name: "Preview Color"
    description: "Color used to draw the planned route preview."
  - name: "Clear"
    description: "Removes all waypoints and clears the route preview."
  - name: "Publish Route"
    description: "Publishes the planned route to the configured topic."
---
