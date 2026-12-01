#!/usr/bin/env bash
# Native Ubuntu Noble ROS Jazzy apt setup. Exact upstream package and digest.
set -euo pipefail
. /etc/os-release
test "$VERSION_CODENAME" = noble
f=$(mktemp /tmp/ros2-apt-source.XXXXXX.deb)
trap 'rm -f "$f"' EXIT
curl --fail --location --silent --show-error --retry 5 --retry-all-errors --connect-timeout 20 --max-time 120 \
  -o "$f" https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb
echo "f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296  $f" | sha256sum -c -
sudo dpkg -i "$f"
sudo apt-get -o Acquire::Retries=3 -o APT::Update::Error-Mode=any update
