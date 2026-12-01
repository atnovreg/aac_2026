#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export PATH="$root/bin:$HOME/.local/bin:$PATH"
export AAC_MAP_DIR="$root/map"
export AAC_INITIAL_BASE_POSE="${AAC_INITIAL_BASE_POSE:-rviz}"
export AAC_ODOM_FUSION="${AAC_ODOM_FUSION:-1}"
export AAC_MAP_LOCALIZER="${AAC_MAP_LOCALIZER:-ndt}"
export AAC_NDT_SETUP="${AAC_NDT_SETUP:-$root/../ndt-course/install/setup.bash}"
export AAC_VESC_CAN_SETUP="${AAC_VESC_CAN_SETUP-$root/../vesc-can.RsD4LB/install/local_setup.bash}"
export AAC_AUTONOMY_PROFILE="$root/system/f1tenth/config/agx/indoor_drive.yaml"
action="${1:-preview}"
case "$action" in
  check) exec bash "$root/start.sh" check autonomy ;;
  stop)
    systemctl --user stop aac-vehicle.service
    exec bash "$root/stop.sh"
    ;;
  preview|drive)
    if (( $# )); then shift; fi
    if [[ "$action" == drive ]]; then
      if [[ -n "$AAC_VESC_CAN_SETUP" ]]; then
        manual_state="$(systemctl --user show f1tenth-manual.service -p SubState --value 2>/dev/null || true)"
        case "$manual_state" in
          start-pre|auto-restart) systemctl --user stop f1tenth-manual.service ;;
        esac
      fi
      export AAC_AUTONOMY_HARDWARE=1
      export AAC_EXTERNAL_VEHICLE=1
    else
      export AAC_AUTONOMY_HARDWARE=0
    fi
    exec bash "$root/start.sh" autonomy "$@"
    ;;
  *) echo 'Usage: bash launch.sh [check|preview [-d]|drive [-d]|stop]' >&2; exit 2 ;;
esac
