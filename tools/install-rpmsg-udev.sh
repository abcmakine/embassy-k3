#!/bin/sh
# Let members of the `dialout` group open the RPMsg character devices
# (/dev/rpmsg_ctrlN to create endpoints, /dev/rpmsgN to use them), so
# tools/rpmsg_test.py and the flight computer do not need root.
#
#   sudo sh install-rpmsg-udev.sh
set -eu
rule=/etc/udev/rules.d/60-rpmsg.rules
cat > "$rule" <<'EOF'
# embassy-k3: RPMsg char devices for the dialout group
SUBSYSTEM=="rpmsg", KERNEL=="rpmsg_ctrl[0-9]*", GROUP="dialout", MODE="0660"
SUBSYSTEM=="rpmsg", KERNEL=="rpmsg[0-9]*", GROUP="dialout", MODE="0660"
EOF
udevadm control --reload-rules
udevadm trigger --subsystem-match=rpmsg
echo "installed $rule"
ls -l /dev/rpmsg* 2>/dev/null || true
