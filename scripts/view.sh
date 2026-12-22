#!/bin/bash
set -e
cd /ws
source /opt/ros/humble/setup.bash
g++ -I/usr/include/OGRE/Paging -I/usr/include/OGRE/Terrain -shared -fPIC scripts/follow_camera.cc -o /tmp/rover_view.so $(pkg-config --cflags --libs gazebo OGRE) -std=c++17
echo 0 > /tmp/rover_view_mode
exec gzclient -g /tmp/rover_view.so
