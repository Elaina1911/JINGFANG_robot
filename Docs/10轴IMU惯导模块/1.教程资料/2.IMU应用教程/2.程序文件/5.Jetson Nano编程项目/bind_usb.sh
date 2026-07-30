#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
RULE_SRC="${SCRIPT_DIR}/imu_usb.rules"
RULE_DST="/etc/udev/rules.d/99-imu-usb.rules"
SYMLINK_PATH="/dev/imu_usb"

usage() {
    cat <<'EOF'
Usage:
  ./bind_usb.sh install             Install imu_usb.rules and reload udev rules
  ./bind_usb.sh list                List current ttyUSB/ttyACM devices
  ./bind_usb.sh info DEVICE         Show udev properties and KERNELS candidates
  ./bind_usb.sh make-rule DEVICE    Generate a rule for /dev/ttyUSB* or /dev/ttyACM*
                                    Rewrite local imu_usb.rules for this physical USB port

Default command is: install

Tutorial layout:
  The three binding files are normally stored in ~/IMU.
  Run from that directory, for example:
       cd ~/IMU
       ./bind_usb.sh list
  The script locates imu_usb.rules beside itself, so the files must stay together.

Typical flow:
  1. Plug the IMU into the USB port you want to reserve.
  2. Run: ./bind_usb.sh list
  3. After confirming which device is the IMU, generate and install its rule:
       ./bind_usb.sh make-rule /dev/ttyUSB0   # or /dev/ttyACM0
       ./bind_usb.sh install
  4. Check: ls -l /dev/imu_usb
EOF
}

die() {
    echo "ERROR: $*" >&2
    exit 1
}

need_cmd() {
    command -v "$1" >/dev/null 2>&1 || die "missing command: $1"
}

sudo_cmd() {
    if [ "$(id -u)" -eq 0 ]; then
        "$@"
    else
        need_cmd sudo
        sudo "$@"
    fi
}

udev_prop() {
    local dev="$1"
    local key="$2"
    udevadm info --query=property --name "$dev" 2>/dev/null | awk -F= -v key="$key" '$1 == key {print substr($0, length(key) + 2); exit}'
}

shell_quote() {
    # Single-quote a value for human-readable shell snippets.
    printf "'%s'" "$(printf '%s' "$1" | sed "s/'/'\\''/g")"
}

check_device() {
    local dev="$1"
    [ -e "$dev" ] || die "device does not exist: $dev"
    need_cmd udevadm
}

kernel_pattern_for_device() {
    local dev="$1"
    case "$dev" in
        /dev/ttyUSB[0-9]*)
            [[ "$dev" =~ ^/dev/ttyUSB[0-9]+$ ]] || die "unsupported device node: $dev (expected /dev/ttyUSB<number> or /dev/ttyACM<number>)"
            printf '%s\n' 'ttyUSB*'
            ;;
        /dev/ttyACM[0-9]*)
            [[ "$dev" =~ ^/dev/ttyACM[0-9]+$ ]] || die "unsupported device node: $dev (expected /dev/ttyUSB<number> or /dev/ttyACM<number>)"
            printf '%s\n' 'ttyACM*'
            ;;
        *)
            die "unsupported device node: $dev (expected /dev/ttyUSB<number> or /dev/ttyACM<number>)"
            ;;
    esac
}

list_devices() {
    need_cmd udevadm
    echo "Current serial devices:"
    local found=0
    local dev
    for dev in /dev/ttyUSB* /dev/ttyACM*; do
        [ -e "$dev" ] || continue
        found=1
        local vendor product serial id_path by_id by_path
        vendor="$(udev_prop "$dev" ID_VENDOR_ID || true)"
        product="$(udev_prop "$dev" ID_MODEL_ID || true)"
        serial="$(udev_prop "$dev" ID_SERIAL_SHORT || true)"
        id_path="$(udev_prop "$dev" ID_PATH || true)"
        by_id="$(find -L /dev/serial/by-id -samefile "$dev" 2>/dev/null | head -n 1 || true)"
        by_path="$(find -L /dev/serial/by-path -samefile "$dev" 2>/dev/null | head -n 1 || true)"
        echo "  $dev"
        echo "    VID:PID : ${vendor:-unknown}:${product:-unknown}"
        echo "    serial  : ${serial:-none}"
        echo "    ID_PATH : ${id_path:-none}"
        echo "    by-id   : ${by_id:-none}"
        echo "    by-path : ${by_path:-none}"
    done
    if [ "$found" -eq 0 ]; then
        echo "  no /dev/ttyUSB* or /dev/ttyACM* devices found"
    fi

    if [ -e "$SYMLINK_PATH" ]; then
        echo ""
        echo "Stable IMU link:"
        ls -l "$SYMLINK_PATH"
    fi
}

show_info() {
    local dev="$1"
    check_device "$dev"

    echo "udev properties for $dev:"
    udevadm info --query=property --name "$dev" | sort

    echo ""
    echo "Useful ancestor match candidates from: udevadm info -a -n $dev"
    echo "Look for KERNELS values that look like a USB port path, for example 1-1.2 or 1-1.2:1.0."
    udevadm info -a -n "$dev" | awk '
        /looking at parent device/ {print ""; print}
        /KERNELS==/ || /ATTRS\{idVendor\}==/ || /ATTRS\{idProduct\}==/ || /ATTRS\{serial\}==/ || /ATTRS\{devpath\}==/ {print}
    '
}

make_rule() {
    local dev="$1"
    local kernel_pattern
    kernel_pattern="$(kernel_pattern_for_device "$dev")"
    check_device "$dev"

    local vendor product id_path
    vendor="$(udev_prop "$dev" ID_VENDOR_ID || true)"
    product="$(udev_prop "$dev" ID_MODEL_ID || true)"
    id_path="$(udev_prop "$dev" ID_PATH || true)"

    [ -n "$vendor" ] || die "ID_VENDOR_ID is empty for $dev; cannot generate a reliable rule"
    [ -n "$product" ] || die "ID_MODEL_ID is empty for $dev; cannot generate a reliable rule"
    [ -n "$id_path" ] || die "ID_PATH is empty for $dev; cannot generate a physical-port rule"

    cat > "$RULE_SRC" <<EOF
# Hiwonder IMU USB stable device name.
# Generated by bind_usb.sh for: $dev
# Physical port ID_PATH: $id_path
#
# Re-generate this file if you move the IMU to another physical USB port or hub.

SUBSYSTEM=="tty", KERNEL=="$kernel_pattern", ATTRS{idVendor}=="$vendor", ATTRS{idProduct}=="$product", ENV{ID_PATH}=="$id_path", GROUP="dialout", MODE="0660", TAG+="uaccess", SYMLINK+="imu_usb"
EOF

    echo "Updated local rule: $RULE_SRC"
    echo "Matched VID:PID ${vendor}:${product} on physical ID_PATH: $id_path"
    echo "Next step: $(shell_quote "${SCRIPT_DIR}/bind_usb.sh") install"
}

install_rules() {
    need_cmd udevadm
    [ -f "$RULE_SRC" ] || die "rule file not found: $RULE_SRC"

    echo "Installing $RULE_SRC -> $RULE_DST"
    sudo_cmd install -m 0644 "$RULE_SRC" "$RULE_DST"

    echo "Reloading udev rules"
    sudo_cmd udevadm control --reload-rules

    echo "Triggering tty devices"
    sudo_cmd udevadm trigger --subsystem-match=tty || sudo_cmd udevadm trigger
    sleep 1

    echo ""
    list_devices

    echo ""
    if [ -e "$SYMLINK_PATH" ]; then
        echo "OK: $SYMLINK_PATH is available"
    else
        echo "WARNING: $SYMLINK_PATH was not created yet."
        echo "Check that the IMU is plugged in, then run: $(shell_quote "${SCRIPT_DIR}/bind_usb.sh") list"
        echo "For a physical-port rule, run: $(shell_quote "${SCRIPT_DIR}/bind_usb.sh") make-rule /dev/ttyUSB0"
        echo "For a ttyACM device, replace the node with its actual path, for example: /dev/ttyACM0"
    fi
}

main() {
    local cmd="${1:-install}"
    case "$cmd" in
        install)
            install_rules
            ;;
        list)
            list_devices
            ;;
        info)
            [ $# -eq 2 ] || die "usage: ./bind_usb.sh info /dev/ttyUSB0  # or /dev/ttyACM0"
            show_info "$2"
            ;;
        make-rule)
            [ $# -eq 2 ] || die "usage: ./bind_usb.sh make-rule /dev/ttyUSB0  # or /dev/ttyACM0"
            make_rule "$2"
            ;;
        -h|--help|help)
            usage
            ;;
        *)
            usage >&2
            die "unknown command: $cmd"
            ;;
    esac
}

main "$@"
