#!/usr/bin/env bash
set -eo pipefail
case "${1:-}" in online|offline) RVIZ_MODE="$1" ;; *) exit 2 ;; esac
case "${2:-unitree}" in unitree|policy) RVIZ_BACKEND="${2:-unitree}" ;; *) exit 2 ;; esac
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
unset ROS_HOSTNAME ROS_IP ROS_MASTER_URI

# Select a directly usable robot path.  In particular, do not mistake the
# Wi-Fi default route for a wired path to the 192.168.123.0/24 robot network.
has_direct_route() {
  local target="$1" interface="$2" source_prefix="$3" route link
  route="$(ip -4 route get "$target" 2>/dev/null)" || return 1
  [[ "$route" == *" dev $interface "* && "$route" == *" src $source_prefix"* &&
     "$route" != *" via "* ]] || return 1
  link="$(ip -o link show dev "$interface" 2>/dev/null)" || return 1
  [[ "$link" == *LOWER_UP* ]]
}

select_transport() {
  if has_direct_route 192.168.123.164 enp43s0 192.168.123.; then
    printf 'wired\n'
  elif has_direct_route 192.168.8.11 wlp0s20f3 192.168.8.; then
    printf 'wifi\n'
  fi
}

configure_transport() {
  case "$1" in
    wired)
      if [[ "$RVIZ_BACKEND" == "policy" ]]; then
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        unset CYCLONEDDS_URI
        export FASTRTPS_DEFAULT_PROFILES_FILE="${WORKSPACE_DIR}/config/fastdds_ai_pc_policy.xml"
      else
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        export CYCLONEDDS_URI="file://${WORKSPACE_DIR}/config/cyclonedds_ai_pc.xml"
        unset FASTRTPS_DEFAULT_PROFILES_FILE
      fi
      ;;
    wifi)
      if [[ "$RVIZ_BACKEND" == "policy" ]]; then
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        unset CYCLONEDDS_URI
        export FASTRTPS_DEFAULT_PROFILES_FILE="${WORKSPACE_DIR}/config/fastdds_ai_pc_policy_wifi.xml"
      else
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        export CYCLONEDDS_URI="file://${WORKSPACE_DIR}/config/cyclonedds_ai_pc_wifi.xml"
        unset FASTRTPS_DEFAULT_PROFILES_FILE
      fi
      ;;
    *) return 1 ;;
  esac
}

child_pid=""
stop_child() {
  local sig
  [[ -n "$child_pid" ]] || return 0
  for sig in INT TERM; do
    if ! kill -"$sig" -- "-$child_pid" 2>/dev/null &&
       ! kill -"$sig" "$child_pid" 2>/dev/null; then
      break
    fi
    for _ in {1..20}; do
      kill -0 -- "-$child_pid" 2>/dev/null || break
      sleep 0.1
    done
  done
  kill -KILL -- "-$child_pid" 2>/dev/null || true
  wait "$child_pid" 2>/dev/null || true
  child_pid=""
}
trap 'stop_child; exit 0' INT TERM HUP

transport=""
previous_transport=""
while :; do
  if [[ -n "$child_pid" ]] && ! kill -0 "$child_pid" 2>/dev/null; then
    wait "$child_pid"
    exit 0
  fi
  next_transport="$(select_transport)"
  # Wait for two consecutive observations to avoid reopening on a transient route.
  if [[ -n "$next_transport" && "$next_transport" == "$previous_transport" &&
        "$next_transport" != "$transport" ]]; then
    stop_child
    configure_transport "$next_transport"
    transport="$next_transport"
    printf 'RViz transport=%s\n' "$transport"
    setsid ros2 launch h1_2_slam_bringup h1_2_nav2_rviz.launch.py \
      "mode:=${RVIZ_MODE}" &
    child_pid=$!
  fi
  previous_transport="$next_transport"
  sleep 2
done
