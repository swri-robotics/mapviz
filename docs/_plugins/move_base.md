---
title: "Move Base"
description: "Sets an initial pose estimate or sends 2D navigation goals to Nav2."
image: ""
details: |
  Select **Estimated Pose** or **2D Nav Goal**, then click and drag on the canvas to set the target position and heading. Both are disabled while the display is hidden. This plugin is built only when `nav2_msgs` is available in the workspace.
parameters:
  - name: "Abort"
    description: "Cancels the active `navigate_to_pose` goal."
  - name: "Estimated Pose"
    description: "Enables click-and-drag placement of a `geometry_msgs/PoseWithCovarianceStamped` message published on `/initialpose`. Works without the `navigate_to_pose` action server. The covariance is the default of RViz's 2D Pose Estimate tool: standard deviations of 0.5 m in x and y, and 15 degrees in yaw."
  - name: "2D Nav Goal"
    description: "Enables click-and-drag placement of a `nav2_msgs/action/NavigateToPose` goal sent to the `navigate_to_pose` action server. Disabled while the server isn't available."
---
