#!/usr/bin/env bash
# RoboStack activation hooks read unset variables, so do not enable nounset here.
set -eo pipefail
GS_SCRIPT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$GS_SCRIPT_ROOT/deployment/server/env/activate.sh"
case "${1:-}" in
  bridge)
    # Zenoh uses ROS_DISTRO to select the local ROS graph's GID wire format.
    exec env ROS_DISTRO=humble zenoh-bridge-ros2dds -c "$GS_PROJECT_ROOT/deployment/server/config/zenoh.json5"
    ;;
  slam)
    if [[ -z "${CUDA_VISIBLE_DEVICES:-}" ]]; then
      echo "Set CUDA_VISIBLE_DEVICES to your allocated GPU index before starting SLAM." >&2
      exit 2
    fi
    shift
    cd "$GS_PROJECT_ROOT/MonoGS"
    exec python slam.py --headless --config "${1:-configs/live/ROS_headless.yaml}"
    ;;
  *)
    echo "Usage: bash deployment/server/run/start.sh {bridge|slam [config]}" >&2
    exit 2
    ;;
esac
