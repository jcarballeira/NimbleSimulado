#!/bin/bash

# Prepare CAN comunicaion with EXOSKELETON
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

# Prepare CAN comunication with Cable ROBOT
sudo ip link set can1 type can bitrate 1000000
sudo ip link set can1 up

# Lanzar el launcher del workspace
ros2 launch nimble nimble_launch.py