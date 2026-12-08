#!/bin/sh
# Load an ELF into the AM67A MAIN R5F through Linux remoteproc, start it and
# show its trace buffer. Runs as root (installed as /usr/local/sbin/r5f-run,
# see install-r5f-run.sh for password-less sudo).
#
#   sudo r5f-run <firmware.elf> [--timer N] [--follow]
#       --timer N   keep MAIN DMTimer N (0-7) powered; the embassy-time driver
#                   uses DMTimer2 by default
#       --follow    keep printing the trace buffer every second
#   sudo r5f-run --stop             stop the core
#   sudo r5f-run --trace [--follow] print the trace buffer
#   sudo r5f-run --status           core state and recent kernel messages
set -eu
PATH=/usr/sbin:/usr/bin:/sbin:/bin

RPROC_DEV=78400000.r5f      # MAIN R5FSS0 core 0
FW_NAME=embassy-k3-main-r5f0.elf

die() { echo "r5f-run: $*" >&2; exit 1; }

rproc=""
for r in /sys/class/remoteproc/remoteproc*; do
    if [ "$(basename "$(readlink -f "$r/device")")" = "$RPROC_DEV" ]; then rproc=$r; fi
done
[ -n "$rproc" ] || die "remoteproc for $RPROC_DEV not found"
name=$(basename "$rproc")
trace=/sys/kernel/debug/remoteproc/$name/trace0

stop() {
    if [ "$(cat "$rproc/state")" = running ]; then
        echo stop > "$rproc/state"
    fi
}

show_trace() {
    if [ -e "$trace" ]; then
        echo "---- $trace"
        cat "$trace"; echo
        if [ "$1" -eq 1 ]; then
            while sleep 1; do clear; cat "$trace"; echo; done
        fi
    else
        echo "no trace0 (core not running, or no resource table)"
    fi
}

status() {
    echo "$name ($RPROC_DEV): $(cat "$rproc/state"), firmware $(cat "$rproc/firmware")"
    dmesg | grep -e "$RPROC_DEV" -e "$name" | tail -5
}

case "${1:-}" in
    "") die "usage: r5f-run <firmware.elf> [--timer N] [--follow] | --stop | --trace [--follow] | --status" ;;
    --stop) stop; status; exit 0 ;;
    --status) status; exit 0 ;;
    --trace) show_trace "$([ "${2:-}" = --follow ] && echo 1 || echo 0)"; exit 0 ;;
esac

elf=$1
shift
timer=""
follow=0
while [ $# -gt 0 ]; do
    case "$1" in
        --timer) timer=${2:-}; shift 2 ;;
        --follow) follow=1; shift ;;
        *) die "unknown option $1" ;;
    esac
done

# Read the firmware with the invoking user's permissions, not root's.
user=${SUDO_USER:-root}
tmp=$(mktemp)
trap 'rm -f "$tmp"' EXIT
runuser -u "$user" -- cat -- "$elf" > "$tmp" || die "cannot read $elf as $user"
[ "$(head -c 4 "$tmp" | od -An -tx1 | tr -d ' ')" = 7f454c46 ] || die "$elf is not an ELF file"

if [ -n "$timer" ]; then
    case "$timer" in [0-7]) ;; *) die "--timer must be 0-7" ;; esac
    t=/sys/bus/platform/devices/24${timer}0000.timer
    echo on > "$t/power/control"
    echo "DMTimer$timer: $(cat "$t/power/runtime_status")"
fi

stop
install -m 0644 "$tmp" "/lib/firmware/$FW_NAME"
echo "$FW_NAME" > "$rproc/firmware"
echo start > "$rproc/state"
sleep 1
status
show_trace "$follow"
