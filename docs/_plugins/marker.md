---
title: "Marker"
description: "Projects a `visualization_msgs/Marker` or `visualization_msgs/MarkerArray` message into the scene."
image: ""
details: |
  Markers support most standard RViz marker primitives (arrows, cubes, spheres, cylinders, line strips, line lists, point lists, text, and triangles). Incoming marker namespaces are listed in the plugin panel so individual namespaces can be toggled on or off.
parameters:
  - name: "Topic"
    description: "The `visualization_msgs/Marker` or `visualization_msgs/MarkerArray` topic."
  - name: "Namespaces"
    description: "Checklist of received marker namespaces to show or hide individually. Hidden namespaces are saved with the display."
  - name: "Use pixel scale (legacy)"
    description: "When unchecked (default), point and line marker scales are interpreted in meters to match RViz. Check this to restore the legacy pixel-based scaling."
  - name: "Clear All Markers"
    description: "Removes all currently cached markers from the display."
---
