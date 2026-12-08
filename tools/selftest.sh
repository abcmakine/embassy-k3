#!/bin/sh
# Run the embassy-k3 examples one after another on the MAIN R5F and collect
# their trace output. Stops at the first firmware that cannot be stopped
# (a stuck core needs a power cycle; `reboot` hangs in that state).
#
#   sh selftest.sh [dir-with-elfs] > selftest.log
set -u
dir=${1:-$HOME/embassy-k3}

run() {
    name=$1; secs=$2; shift 2
    echo "=================== $name (${secs}s)"
    sudo -n r5f-run "$dir/$name" > /dev/null 2>&1
    sleep "$secs"
    # Optional Linux-side test command.
    if [ $# -gt 0 ]; then echo "--- linux: $*"; "$@" 2>&1; fi
    sudo -n r5f-run --trace
    if ! sudo -n r5f-run --stop > /dev/null 2>&1 || \
       [ "$(cat /sys/class/remoteproc/remoteproc3/state)" != offline ]; then
        echo "!!! $name: core could not be stopped - aborting"
        dmesg | grep -e 78400000 -e remoteproc3 | tail -3
        exit 1
    fi
    echo "--- $name: stopped ok"
}

run hello 3
run bench 3
run tisci 2
run ticker 4
run spi_probe 4
run priority 5
run uart_loopback 3
run pwm_test 4
run dshot_test 6
run sensors 6
run control_loop 8
run watchdog_test 3
run rpmsg_echo 2 sh -c "python3 $dir/rpmsg_test.py 2000 14 && python3 $dir/rpmsg_test.py 2000 15"
run hang_test 2
echo "=================== all done"
