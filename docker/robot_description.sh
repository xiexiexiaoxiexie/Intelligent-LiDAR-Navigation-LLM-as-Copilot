#!/bin/bash
# TurtleBot3 Waffle description with the 6 m LiDAR of the paper (the stock model has 3.5 m)
# and without its camera, which needs a display and is not used.
set -eo pipefail
urdf=$(rospack find turtlebot3_description)/urdf
xacro "$urdf/turtlebot3_waffle.urdf.xacro" | python3 -c '
import sys
import xml.etree.ElementTree as ET
root = ET.fromstring(sys.stdin.read())
for gazebo in list(root.findall("gazebo")):
    for sensor in list(gazebo.findall("sensor")):
        if sensor.get("type") == "depth":
            root.remove(gazebo)
            break
        limit = sensor.find("ray/range/max")
        if limit is not None:
            limit.text = "6.0"
            # with rays longer than 3.5 m Gazebo reports random hits on the camera housing, 0.13 m
            # ahead, which the costmaps of the paper (no clearing) would keep as obstacles
            sensor.find("ray/range/min").text = "0.20"
print(ET.tostring(root, encoding="unicode"))'
