#!/bin/sh
# Save the end of the previous boots' system journal (shutdown phase) to
# ~/shutdown-logs/ so it can be read without root.
#
#   sudo sh dump-shutdown-logs.sh
set -eu
user=${SUDO_USER:-root}
out=$(getent passwd "$user" | cut -d: -f6)/shutdown-logs
mkdir -p "$out"
for b in -1 -2 -3 -4; do
    journalctl -b "$b" -o short-monotonic --no-pager 2>/dev/null | tail -200 > "$out/boot$b.log" || true
done
journalctl --list-boots --no-pager > "$out/boots.txt" 2>&1 || true
chown -R "$user" "$out"
echo "saved to $out"
