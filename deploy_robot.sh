#!/bin/bash

set -euo pipefail

DEPLOY_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
NETWORK_READER="$DEPLOY_DIR/bringup/scripts/network_config.py"
# Only IP literals and validated Linux user names are read, without sourcing code.
BANANA="${CBR_BANANA_SSH:-$(python3 "$NETWORK_READER" CBR_BANANA_USER)@$(python3 "$NETWORK_READER" CBR_BANANA_WIFI_IP)}"
RASPBERRY="${CBR_RASPBERRY_SSH:-$(python3 "$NETWORK_READER" CBR_RASPBERRY_USER)@$(python3 "$NETWORK_READER" CBR_RASPBERRY_WIFI_IP)}"

SOURCE_DIR="$DEPLOY_DIR/"

sync_sources() {
  local host="$1"

  # Do not preserve source mtimes: a changed CMakeLists.txt must be newer than
  # the remote CMake cache so newly registered ROS interfaces are regenerated.
  rsync -av \
    --delete \
    --exclude build \
    --exclude install \
    --exclude log \
    --exclude .git \
    --exclude tools/robot_test_dashboard/ \
    --exclude .pytest_cache \
    --exclude __pycache__ \
    --exclude .pyc \
    --exclude .pyo \
    --exclude .pyd \
    "$SOURCE_DIR" \
    "$host":~/ros2_ws/src/cbr_work/
}

sync_sources "$BANANA"
sync_sources "$RASPBERRY"
