#!/bin/sh
# One-time setup on the board (run as root):
#   sudo sh install-r5f-run.sh
# Installs r5f-run.sh as /usr/local/sbin/r5f-run (root-owned, not writable by
# users) and lets the invoking user run exactly that command with sudo without
# a password. Nothing else is allowed.
set -eu
here=$(dirname "$0")
user=${SUDO_USER:?run with sudo}

install -o root -g root -m 0755 "$here/r5f-run.sh" /usr/local/sbin/r5f-run

rule=$(mktemp)
echo "$user ALL=(root) NOPASSWD: /usr/local/sbin/r5f-run" > "$rule"
visudo -cf "$rule"
install -o root -g root -m 0440 "$rule" /etc/sudoers.d/r5f-run
rm -f "$rule"
echo "ok: '$user' can run 'sudo r5f-run ...' without a password"
