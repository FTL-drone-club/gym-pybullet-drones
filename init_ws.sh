#!/bin/bash

# Activate conda workspace
conda activate drone
echo "Conda environment activated"

# Initialize ROS2
source /opt/ros/humble/setup.bash
echo "ROS2 initialized"