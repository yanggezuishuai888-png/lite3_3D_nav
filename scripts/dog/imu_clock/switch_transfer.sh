#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "Usage: sudo bash $0 {enable|update} [--trace] | {disable|status}" >&2
}

if (( EUID != 0 )); then
    usage
    exit 2
fi

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
unit=transfer_ros2.service
dropin_dir="/run/systemd/system/${unit}.d"
dropin="$dropin_dir/92-lite3-board-imu-clock.conf"
binary="$here/transfer-build/jetson2motion"
production=/home/ysc/lite_cog_ros2/transfer/install/transfer/lib/transfer/jetson2motion
runtime=/run/lite3-board-imu-clock
marker='# Lite3 board IMU clock test'
exec 9>/run/lock/lite3-board-imu-clock.lock
flock 9

is_ours() {
    [[ -f "$dropin" && ! -L "$dropin" && "$(head -n 1 "$dropin")" == "$marker" ]]
}

restart_transfer() {
    systemctl daemon-reload &&
    systemctl restart "$unit" &&
    systemctl is-active --quiet "$unit"
}

finish_switch() {
    if [[ "$restore" == yes ]]; then
        if [[ -f "$prepared/previous.conf" ]]; then
            mv -f -- "$prepared/previous-binary" "$runtime/jetson2motion"
            mv -f -- "$prepared/previous.conf" "$dropin"
        else
            rm -f -- "$dropin"
        fi
        if restart_transfer; then
            echo 'Previous transfer restored.' >&2
        else
            echo 'Could not restart the previous transfer. Check systemctl status transfer_ros2.service.' >&2
        fi
    fi
    rm -rf -- "$prepared"
}

case "${1:-}" in
    enable|update)
        action="$1"
        shift
        if (( $# > 1 )) || [[ $# == 1 && "$1" != --trace ]]; then
            usage
            exit 2
        fi
        if [[ ! -x "$binary" ]]; then
            echo 'The isolated binary is missing.' >&2
            exit 1
        fi
        if [[ "$action" == enable && ( -e "$dropin" || -L "$dropin" ) ]]; then
            echo 'An override already exists. Use update to replace the board IMU clock build.' >&2
            exit 1
        fi
        if [[ "$action" == update ]] && ! is_ours; then
            echo 'The board IMU clock override is missing. Use enable for the first switch.' >&2
            exit 1
        fi
        resolved="$(readlink -f -- "$production")"
        test -x "$resolved"
        install -d -m 0755 "$runtime" "$dropin_dir"
        prepared="$(mktemp -d "$runtime/switch.XXXXXX")"
        restore=no
        trap finish_switch EXIT
        trap 'exit 130' INT
        trap 'exit 143' TERM HUP
        trace_file=""
        if [[ "${1:-}" == --trace ]]; then
            trace_dir="$(mktemp -d /var/tmp/lite3-motion-imu-trace.XXXXXX)"
            chmod 0755 "$trace_dir"
            trace_file="$trace_dir/motion.csv"
        fi
        install -m 0755 "$binary" "$prepared/next-binary"
        {
          printf '%s\n[Service]\nEnvironment=LITE3_IMU_BOARD_CLOCK=1\nBindReadOnlyPaths=%s/jetson2motion:%s\n' \
                 "$marker" "$runtime" "$resolved"
          if [[ -n "$trace_file" ]]; then
              printf 'Environment=LITE3_MOTION_IMU_TRACE=%s\n' "$trace_file"
          fi
        } > "$prepared/next.conf"
        chmod 0644 "$prepared/next.conf"
        if [[ "$action" == update ]]; then
            cp -p -- "$runtime/jetson2motion" "$prepared/previous-binary"
            cp -p -- "$dropin" "$prepared/previous.conf"
        fi
        restore=yes
        mv -f -- "$prepared/next-binary" "$runtime/jetson2motion"
        mv -f -- "$prepared/next.conf" "$dropin"
        restart_transfer
        invocation="$(systemctl show "$unit" -p InvocationID --value)"
        for (( retry=0; retry<25; ++retry )); do
            if journalctl "_SYSTEMD_INVOCATION_ID=$invocation" --no-pager -o cat |
                    grep -F 'Corrected IMU timestamps ready' >/dev/null &&
                systemctl is-active --quiet "$unit" &&
                [[ -z "$trace_file" || -s "$trace_file" ]]; then
                restore=no
                echo 'Corrected IMU is ready on /imu/data_corrected'
                if [[ -n "$trace_file" ]]; then
                    printf 'Motion IMU trace: %s\n' "$trace_file"
                fi
                exit 0
            fi
            sleep 1
        done
        echo 'Corrected IMU or its requested trace never became ready.' >&2
        exit 1
        ;;
    disable)
        if ! is_ours; then
            echo 'No board IMU clock override is installed.' >&2
            exit 1
        fi
        rm -- "$dropin"
        restart_transfer
        echo 'Production transfer restored.'
        ;;
    status)
        systemctl status "$unit" --no-pager
        if is_ours; then
            echo 'Board IMU clock override is installed.'
            sed -n 's/^Environment=LITE3_MOTION_IMU_TRACE=/Motion IMU trace: /p' "$dropin"
        fi
        ;;
    *)
        usage
        exit 2
        ;;
esac
