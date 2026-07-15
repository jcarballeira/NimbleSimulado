#!/bin/bash

# Go to main directory (avoid issues with relative paths)
cd "$(dirname "$0")"

# Compile entire workspace
colcon build --symlink-install --cmake-clean-cache

# Copy necessary files for moving EXO to the nimble share directory
cp ./src/analisis_rangos.mat ./install/nimble/share/nimble/
cp -r ./src/csvs ./install/nimble/share/nimble/