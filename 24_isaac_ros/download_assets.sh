#!/bin/bash
# Lesson 24: downloads the isaac_ros_unet example assets (the recording quickstart.bag etc.). Run it inside the Isaac ROS container.
#   bash /workspaces/isaac_ros-dev/download_assets.sh
# Finds the newest asset version on NGC that matches Isaac ROS 4.0 and unpacks it into ${ISAAC_ROS_WS}/isaac_ros_assets.
set -e
API="https://api.ngc.nvidia.com/v2/resources/nvidia/isaac/isaac_ros_unet_assets/versions"
MAJOR=4
MINOR=0

version=$(curl -s -H "Accept: application/json" "$API" \
    | jq -r '.recipeVersions[].versionId' \
    | grep -E '^[0-9]+\.[0-9]+\.[0-9]+$' \
    | awk -F. -v M=$MAJOR -v m=$MINOR '$1 == M && $2 <= m' \
    | sort -V | tail -n 1)
if [ -z "$version" ]; then
    echo "No asset version found that matches Isaac ROS $MAJOR.$MINOR."
    exit 1
fi
echo "Asset version: $version"

mkdir -p "${ISAAC_ROS_WS}/isaac_ros_assets"
cd /tmp
curl -L -o quickstart.tar.gz "$API/$version/files/quickstart.tar.gz"
tar -xf quickstart.tar.gz -C "${ISAAC_ROS_WS}/isaac_ros_assets"
rm quickstart.tar.gz
echo "Downloaded:"
ls "${ISAAC_ROS_WS}/isaac_ros_assets/isaac_ros_unet"
