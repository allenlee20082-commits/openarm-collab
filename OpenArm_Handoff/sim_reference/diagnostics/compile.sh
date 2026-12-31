#!/bin/bash
set -e
cd "$(dirname "$0")"
mkdir -p bin
includes=()
for path in /opt/ros/jazzy/include/*; do if [[ -d "$path" ]]; then includes+=("-isystem" "$path"); fi; done
g++ -std=c++17 -O1 src/sample.cpp "${includes[@]}" -L/opt/ros/jazzy/lib -ljoint_trajectory_controller -lrclcpp -lopenarm_can -o bin/sample
g++ -std=c++17 -O1 src/mesh.cpp -I/usr/include/eigen3 -lassimp -lfcl -lccd -loctomap -loctomath -o bin/mesh
g++ -std=c++17 -O1 src/codec.cpp -lopenarm_can -o bin/codec
