#!/bin/bash
# Load motor control IIO kernel modules in required order
# This script ensures proper initialization sequence for motor control hardware

set -e

MODULES="mpfs_mc_adc mpfs_mc_picon mpfs_mc_pwm mpfs_mc_ratelim mpfs_mc_sqmng mpfs_mc_stptheta"
OVERLAY_FILE="mpfs_motor_control_bldc.dtbo"
OVERLAY_SCRIPT="/opt/microchip/dt-overlays/overlay.sh"
OVERLAY_DIR="/sys/kernel/config/device-tree/overlays/$OVERLAY_FILE"

# Max time (in 0.1 s steps) to wait for each driver to probe and register its IIO device
IIO_PROBE_TIMEOUT_STEPS=50

# Exact match on the module name column of lsmod
module_loaded() {
    lsmod | grep -q "^${1} "
}

load_overlay() {
    # overlay.sh exits with an error if the overlay already exists
    # (e.g. on "systemctl restart motor-modules"), so skip it in that case
    if [ -e "$OVERLAY_DIR" ]; then
        echo "Device tree overlay $OVERLAY_FILE already applied"
        return 0
    fi

    echo "Loading device tree overlay: $OVERLAY_FILE"

    cd /boot || {
        echo "Failed to change to /boot" >&2
        exit 1
    }

    if ! "$OVERLAY_SCRIPT" "$OVERLAY_FILE"; then
        echo "Error: Failed to apply overlay '$OVERLAY_FILE'" >&2
        exit 1
    fi

    echo "Device tree overlay loaded successfully"

    # The new platform devices make udev autoload the mpfs_mc_* modules
    # (they carry of: aliases) in no particular order. Wait until udev is
    # done, so load_modules() can see what it loaded and start clean.
    if ! udevadm settle --timeout=60; then
        echo "Error: udev did not settle after applying the overlay" >&2
        exit 1
    fi
}

# Wait until an IIO device with the given name exists, i.e. the driver has
# probed. The IIO device names are the same as the module names.
wait_iio() {
    local i
    for i in $(seq "$IIO_PROBE_TIMEOUT_STEPS"); do
        if grep -qx "$1" /sys/bus/iio/devices/iio:device*/name 2>/dev/null; then
            return 0
        fi
        sleep 0.1
    done
    echo "Error: $1 did not probe (no IIO device named '$1')" >&2
    return 1
}

load_modules() {
    # If anything (udev autoload) already loaded some of the modules, their
    # probe order is unknown: unload all of them and load again in order.
    for mod in $MODULES; do
        if module_loaded "$mod"; then
            echo "$mod already loaded - reloading all modules in the required order"
            unload_modules
            break
        fi
    done

    # Load one module at a time and wait for its device to probe before
    # loading the next, so the probe order (and IIO numbering) is fixed.
    for mod in $MODULES; do
        echo "Loading $mod..."
        modprobe "$mod"
        wait_iio "$mod"
    done
    echo "All motor control modules loaded"
}

unload_modules() {
    # Unload in reverse order
    for mod in mpfs_mc_stptheta mpfs_mc_sqmng mpfs_mc_ratelim mpfs_mc_pwm mpfs_mc_picon mpfs_mc_adc; do
        if module_loaded "$mod"; then
            echo "Unloading $mod..."
            rmmod "$mod"
        fi
    done
    echo "All motor control modules unloaded"
}

status_modules() {
    echo "Motor control module status:"
    for mod in $MODULES; do
        if module_loaded "$mod"; then
            echo "  $mod: loaded"
        else
            echo "  $mod: not loaded"
        fi
    done
}

case "${1:-load}" in
    load)
        load_overlay
        load_modules
        ;;
    unload)
        unload_modules
        ;;
    reload)
        unload_modules
        sleep 1
        load_modules
        ;;
    status)
        status_modules
        ;;
    *)
        echo "Usage: $0 {load|unload|reload|status}"
        exit 1
        ;;
esac
