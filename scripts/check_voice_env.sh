#!/usr/bin/env bash
# Read-only checks. Do not open PCM/serial devices or start PulseAudio.
set -euo pipefail

usage() { echo "Usage: $0 [--deps-only]"; }
[[ $# -le 1 ]] || { usage >&2; exit 2; }
case "${1:-}" in
    --help|-h) usage; exit 0 ;;
    --deps-only|'') ;;
    *) usage >&2; exit 2 ;;
esac

failed=0
fail() { echo "FAIL $*" >&2; failed=1; }
warn() { echo "WARN $*" >&2; }
source /etc/os-release
echo "Host $(hostname) • $PRETTY_NAME • $(uname -m)"
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || fail "Expected Ubuntu 22.04 for ROS 2 Humble."
[[ -f /opt/ros/humble/setup.bash ]] || fail "Missing /opt/ros/humble/setup.bash."
if [[ -n ${ROS_DISTRO:-} && $ROS_DISTRO != humble ]]; then
    fail "Active ROS_DISTRO=$ROS_DISTRO, expected humble."
fi
for package in ament_cmake rclcpp std_msgs launch_ros; do
    [[ -f /opt/ros/humble/share/$package/package.xml ]] || fail "Missing ROS package $package."
done
for tool in cmake make g++ colcon pkg-config aplay arecord; do
    command -v "$tool" >/dev/null || fail "Missing $tool."
done
for module in alsa nlohmann_json; do
    if version=$(pkg-config --modversion "$module" 2>/dev/null); then
        echo "$module $version"
    else
        fail "Missing pkg-config module $module."
    fi
done
if [[ $failed == 0 ]]; then echo "Build dependencies OK"; fi
if [[ ${1:-} == --deps-only ]]; then exit "$failed"; fi

echo "Current session $(id -un) • $(id -Gn)"
if (( EUID == 0 )); then warn "Run as the service user to check access without root privileges."; fi
for group in audio dialout; do
    if [[ " $(id -Gn) " != *" $group "* ]]; then
        warn "No $group group in this session. Desktop ACL access may differ from SSH or services."
    fi
done

check_access() {
    if [[ ! -c $1 ]]; then
        fail "Missing character device $1."
    elif [[ ! -r $1 || ! -w $1 ]]; then
        fail "No read/write access to $1."
    else
        echo "$1 accessible"
    fi
}

check_card() {
    local card usb_id card_id number
    for card in /proc/asound/card[0-9]*; do
        [[ -r $card/usbid ]] || continue
        usb_id=$(<"$card/usbid")
        [[ $usb_id == "$1" ]] || continue
        card_id=$(<"$card/id")
        number=${card##*/card}
        echo "$usb_id card $number ($card_id)"
        [[ $card_id == "$2" ]] || fail "voice.yaml expects CARD=$2."
        check_access "/dev/snd/controlC$number"
        check_access "/dev/snd/pcmC${number}D0$3"
        return
    done
    fail "Missing ALSA card $2 ($1)."
}
check_card 0d8c:0012 Device p
check_card 2207:0001 XFMDPV0018 c

matches=0
for tty in /sys/class/tty/ttyACM* /sys/class/tty/ttyCH343USB*; do
    usb=$tty/device/..
    [[ -r $usb/idVendor && -r $usb/idProduct ]] || continue
    [[ $(<"$usb/idVendor") == 1a86 && $(<"$usb/idProduct") == 55d4 ]] || continue
    matches=$((matches + 1))
    port=/dev/${tty##*/}
    echo "1a86:55d4 $port"
    check_access "$port"
    [[ /dev/wheeltec_mic -ef $port ]] || fail "/dev/wheeltec_mic does not point to $port."
    mode=$(stat -Lc '%a %G' "$port" 2>/dev/null || true)
    [[ $mode == "660 dialout" ]] || warn "$port has '$mode', recommended '660 dialout'."
done
[[ $matches == 1 ]] || fail "Expected one M2 serial device (1a86:55d4), found $matches."
exit "$failed"
