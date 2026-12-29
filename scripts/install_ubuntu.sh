#!/usr/bin/env bash
# Installs ROS2 Jazzy and everything this project needs on Ubuntu 24.04. Follows
# https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html and is safe to repeat.
set -euo pipefail

. /etc/os-release
if [[ "${ID}" != ubuntu || "${VERSION_ID}" != 24.04 ]]; then
  echo "This needs Ubuntu 24.04, but this is ${PRETTY_NAME}." >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive
apt_install() { sudo -E apt-get install -y "$@"; }

sudo apt-get update
apt_install curl git locales software-properties-common
sudo locale-gen en_US.UTF-8
sudo add-apt-repository -y universe

if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  latest=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
    https://github.com/ros-infrastructure/ros-apt-source/releases/latest)
  version=${latest##*/}
  package=$(mktemp --suffix=.deb)
  curl -fsSL -o "${package}" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i "${package}"
  rm "${package}"
fi

sudo apt-get update
sudo -E apt-get upgrade -y
apt_install \
  clang-format-18 \
  libgl-dev \
  libglfw3-dev \
  ros-dev-tools \
  ros-jazzy-desktop \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers

line='source /opt/ros/jazzy/setup.bash'
grep -qxF "${line}" ~/.bashrc || echo "${line}" >>~/.bashrc

echo
echo "Done. Close this terminal and open a new one, so that ROS2 is loaded."
