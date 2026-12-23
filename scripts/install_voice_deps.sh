#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
usage() {
    cat <<USAGE
Usage: $0 [--install] [--configure-device]
No options: run read-only checks.
--install           Install Ubuntu 22.04 dependencies from configured apt sources.
--configure-device  Grant the invoking user audio/dialout membership and install
                    the 1a86:55d4 serial rule for future device events.
No reboot, USB trigger, build or deployment is performed.
USAGE
}
install_deps=false
configure=false
for arg in "$@"; do
    case $arg in
        --install) install_deps=true ;;
        --configure-device) configure=true ;;
        --help|-h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if ! $install_deps && ! $configure; then exec "$here/check_voice_env.sh"; fi

source /etc/os-release
if [[ $ID != ubuntu || $VERSION_ID != 22.04 ]]; then
    echo "Expected Ubuntu 22.04 for ROS 2 Humble." >&2
    exit 1
fi
admin=()
if (( EUID != 0 )); then admin=(sudo); fi
if $configure; then
    target=$(id -un)
    if (( EUID == 0 )); then target=${SUDO_USER:-root}; fi
    if [[ $(id -u "$target") == 0 ]]; then
        echo "Run as the intended non-root service user (sudo is supported)." >&2
        exit 1
    fi
    path=/etc/udev/rules.d/70-h1-2-wheeltec-mic.rules
    rule='SUBSYSTEM=="tty", KERNEL=="ttyACM*|ttyCH343USB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", GROUP:="dialout", MODE:="0660", SYMLINK+="wheeltec_mic"'
    if [[ -L $path ]] || { [[ -e $path ]] && ! cmp -s "$path" <(printf '%s\n' "$rule"); }; then
        echo "Refusing to overwrite a different rule at $path." >&2
        exit 1
    fi
fi
if $install_deps; then
    "${admin[@]}" apt-get install --no-install-recommends build-essential cmake pkg-config \
        libasound2-dev alsa-utils nlohmann-json3-dev python3-colcon-common-extensions \
        ros-humble-ament-cmake ros-humble-rclcpp ros-humble-std-msgs ros-humble-launch-ros
    "$here/check_voice_env.sh" --deps-only
fi
if $configure; then
    if [[ ! -e $path ]]; then
        printf '%s\n' "$rule" | "${admin[@]}" install -m 0644 /dev/stdin "$path"
    fi
    "${admin[@]}" udevadm control --reload-rules
    "${admin[@]}" usermod -aG audio,dialout "$target"
    echo "Configured $target and $path. Groups apply to new login sessions, rules on the next device event."
    echo "Run $here/check_voice_env.sh as $target to verify effective access."
fi
