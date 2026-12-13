---
title: "Draw Polygon"
description: "Draw a polygon on the canvas and publish it as a `geometry_msgs/PolygonStamped` message."
image: ""
details: |
  Click on the canvas to add vertices, drag a vertex to reposition it, or right-click to remove a vertex.
parameters:
  - name: "Frame"
    description: "TF frame for the published polygon coordinates."
  - name: "Topic"
    description: "The `geometry_msgs/PolygonStamped` topic to publish to."
  - name: "Color"
    description: "Color used to draw the polygon outline and vertices."
  - name: "Clear"
    description: "Removes all vertices from the current polygon."
  - name: "Publish Polygon"
    description: "Publishes the current polygon to the configured topic."
---
