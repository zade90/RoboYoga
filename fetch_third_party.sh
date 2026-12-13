#!/usr/bin/env sh
# Fetch the official Booster robot model and SDK (not vendored in this repo).
set -e
mkdir -p third_party && cd third_party
[ -d booster_assets ] || git clone --depth 1 https://github.com/BoosterRobotics/booster_assets.git
[ -d booster_robotics_sdk ] || git clone --depth 1 https://github.com/BoosterRobotics/booster_robotics_sdk.git
