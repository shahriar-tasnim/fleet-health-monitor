#!/usr/bin/env bash
# Fleet Health Monitor - system packages (Ubuntu 24.04 + ROS 2 Jazzy already installed)
set -euo pipefail

sudo apt update
sudo apt install -y \
  git curl \
  python3-venv python3-pip \
  ros-dev-tools \
  ros-jazzy-launch-testing ros-jazzy-launch-testing-ament-cmake \
  mosquitto-clients libnotify-bin \
  docker.io docker-compose-v2 \
  libgl1 libglfw3

# Let your user run docker without sudo (log out and back in afterwards)
sudo usermod -aG docker "$USER"

# rosdep (safe to re-run)
sudo rosdep init 2>/dev/null || true
rosdep update

echo "System packages done. Log out and back in once so the docker group applies."
