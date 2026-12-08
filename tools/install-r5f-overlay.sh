#!/bin/sh
# Install the gemstone-o1-r5f device tree overlay so Linux stops driving the
# controllers the MAIN R5F uses (MCU_MCSPI0, EPWM0, EPWM1, UART1), and drop
# the vendor overlays that hand the same controllers or their pins to Linux
# (spidev0-2cs, pwm-epwm1-gpio13, and pwm-ecap0-gpio12, which takes header
# pin 32 = motor output 4). Takes effect after a reboot.
#
#   sudo sh install-r5f-overlay.sh gemstone-o1-r5f.dtbo
#
# Undo: sudo cp /boot/uEnv.txt.pre-r5f /boot/uEnv.txt && sudo reboot
set -eu
dtbo=${1:?usage: install-r5f-overlay.sh <gemstone-o1-r5f.dtbo>}
env=/boot/uEnv.txt
[ -f "$env.pre-r5f" ] || cp "$env" "$env.pre-r5f"
install -m 0644 "$dtbo" /boot/overlays/gemstone-o1-r5f.dtbo
awk '
/^overlays=/ {
    n = split(substr($0, 10), o, " "); out = ""
    for (i = 1; i <= n; i++)
        if (o[i] != "k3-am67a-t3-gem-o1-spidev0-2cs.dtbo" &&
            o[i] != "k3-am67a-t3-gem-o1-pwm-epwm1-gpio13.dtbo" &&
            o[i] != "k3-am67a-t3-gem-o1-pwm-ecap0-gpio12.dtbo" &&
            o[i] != "gemstone-o1-r5f.dtbo")
            out = out o[i] " "
    print "overlays=" out "gemstone-o1-r5f.dtbo"; next
}
{ print }' "$env" > "$env.new"
mv "$env.new" "$env"
sync
grep '^overlays=' "$env"
echo "installed; reboot to apply (backup: $env.pre-r5f)"
