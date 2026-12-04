#!/usr/bin/env bash
set -eo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
action="${1:-help}"
if [[ $# -gt 0 ]]; then
  shift
fi
case "$action" in
  sim|check|rviz)
    source "$project_root/deployment/local/env/activate.sh"
    launch=(ros2 launch "$project_root/deployment/local/launch/turtlebot4_sim.launch.py")
    case "$action" in
      sim)
        unset LIBGL_ALWAYS_SOFTWARE
        exec "${launch[@]}" world:=warehouse "$@"
        ;;
      check)
        exec "${launch[@]}" --show-args
        ;;
      rviz)
        exec rviz2 -d "$project_root/deployment/local/config/monogs.rviz" "$@"
        ;;
    esac
    ;;
  help|-h|--help)
    echo "Native Jazzy / Gazebo Harmonic TurtleBot4 simulator"
    echo "Usage: bash deployment/local/run/turtlebot4.sh {check|sim [launch arguments]|rviz [RViz arguments]}"
    ;;
  *)
    echo "Unknown command: $action. Use --help for usage." >&2
    exit 2
    ;;
esac
