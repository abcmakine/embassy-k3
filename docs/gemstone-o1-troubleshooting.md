# T3 Gemstone O1: problems and fixes

Board-level problems met while setting up a T3 Gemstone O1 (TI AM67A) as a
Linux flight computer with an R5F flight controller, in the order they came
up, with the cause and the fix. Image: vendor Gemstone image, kernel
6.12.24-ti. Host PC: Windows.

| # | Problem | Status |
|---|---|---|
| 1 | Connecting to the board needs a password every time | fixed |
| 2 | Board does not boot from eMMC after moving the boot switch | fixed |
| 3 | Board unreachable over Ethernet after a power cycle | fixed |
| 4 | CPU "very hot", fan reads 0 RPM | temperature normal; fan open |
| 5 | sudo password for every R5F run | fixed |
| 6 | Linux cannot stop the R5F (`stop`: I/O error / -110) | fixed in firmware |
| 7 | `reboot` hangs until power is unplugged | fixed (eMMC reset function) |
| 8 | LPS22DF barometer stops answering until power cycle | fixed in SPI driver |
| 9 | Linux `spidev` fails with `ENODEV` after the R5F used the SPI | known limitation |
| - | USB gadget Ethernet, SSH over Wi-Fi, Bluetooth service | open |

---

## 1. Connecting needs a password every time

**Setup:** the board is plugged into the PC's Ethernet port; Windows
Internet Connection Sharing (ICS) gives it an address in `192.168.137.0/24`
(PC side `192.168.137.1`).

**Fix:** SSH key and host alias on the PC.

```sh
ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519 -C gemstone-pc
```

`~/.ssh/config`:

```
Host gemstone
    HostName 192.168.137.26
    User gemstone
    IdentityFile ~/.ssh/id_ed25519
```

Copy the public key once (asks for the password one last time):

```sh
ssh gemstone 'mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys' < ~/.ssh/id_ed25519.pub
```

Check: `ssh -o BatchMode=yes gemstone hostname` prints `t3-gem-o1`.

The USB Type-C port can also act as a USB gadget (Ethernet at
`192.168.7.2`, serial, mass storage; enabled in Gemstone Imager under
Services → Gadgets, `ethernetgadget=1` / `serialgadgets=1` in
`/boot/config.ini`). Not tested yet.

## 2. Board does not boot from eMMC

**Symptom:** the SD image was written with "Write SD Card's Image to eMMC
on First Boot"; after setting the boot switch to eMMC the board does not
boot at all.

**Cause:** the first-boot copy had not happened (why is not known: it runs
in the initramfs and left no log). The eMMC held an old, never-booted image,
its `boot0` hardware partition was empty and boot was not enabled in the
eMMC (`PARTITION_CONFIG` = 0x00, `BOOT_BUS_CONDITIONS` = 0x00). In eMMC
boot mode the boot ROM loads `tiboot3.bin` from `boot0`.

**Fix:** while running from SD, copy the system to the eMMC and set it up
for eMMC boot (same steps as the vendor's U-Boot DFU flow). As root, never
touching the SD card (`mmcblk1`):

1. `apt-get install mmc-utils`
2. Partition `/dev/mmcblk0` like the SD card (p1 128 MiB FAT, bootable; p2
   the rest), `mkfs.vfat -n BOOT`, `mkfs.btrfs -L root`.
3. Copy `/boot/*` to p1 and change `bootpart=1:1` to `bootpart=0:1` in its
   `uEnv.txt`. Copy the root file system:
   `rsync -aHAXx --numeric-ids / <p2>/` (excluding `/tmp`, `/var/tmp`,
   `/mnt`), and point `/etc/fstab` of the copy to the new UUIDs.
4. Write the boot loaders into `boot0`:

   ```sh
   echo 0 > /sys/block/mmcblk0boot0/force_ro
   dd if=/boot/tiboot3.bin of=/dev/mmcblk0boot0 bs=512 seek=0
   dd if=/boot/tispl.bin   of=/dev/mmcblk0boot0 bs=512 seek=1024    # 0x400
   dd if=/boot/u-boot.img  of=/dev/mmcblk0boot0 bs=512 seek=5120    # 0x1400
   echo 1 > /sys/block/mmcblk0boot0/force_ro
   ```

5. Enable boot from `boot0` with an acknowledge, 8-bit bus:

   ```sh
   mmc bootpart enable 1 1 /dev/mmcblk0          # PARTITION_CONFIG = 0x48
   mmc bootbus set single_backward x1 x8 /dev/mmcblk0   # BOOT_BUS_CONDITIONS = 0x02
   ```

6. `poweroff`, set the boot switch to eMMC, remove the SD card, power on.

Check: `/proc/cmdline` has `root=/dev/mmcblk0p2`, `findmnt /` shows
`mmcblk0p2`. The SD card stays untouched as a fallback.

## 3. Board unreachable over Ethernet

**Symptom:** `ssh gemstone` times out; nothing answers in `192.168.137.0/24`.

**Causes (several at once):**

- the Windows ICS service (`SharedAccess`) was stopped, and sharing on the
  Ethernet adapter had been turned off, so the board got no DHCP lease;
- the cable was not fully seated on the PC side (link at 100 Mbit/s instead
  of 1 Gbit/s);
- the board's NetworkManager connection `eth0-dhcp` waited for DHCP forever.

**Fix:**

- On the PC: start `SharedAccess` and re-enable sharing (Wi-Fi adapter
  shared, Ethernet adapter as the private side, which gets `192.168.137.1`).
- Reach the board over IPv6 link-local in the meantime:
  `ssh "gemstone@fe80::<board-address>%<interface-index>"` (in
  `~/.ssh/config` the `%` must be written `%%`).
- On the board, a static address so it no longer depends on ICS DHCP:

  ```sh
  sudo nmcli connection modify eth0-dhcp ipv4.method manual \
      ipv4.addresses 192.168.137.26/24 ipv4.never-default yes
  sudo nmcli connection up eth0-dhcp
  ```

  `never-default` keeps the board's internet route on Wi-Fi.

## 4. CPU "very hot", fan at 0 RPM

The SoC thermal zones read 54-55 °C at idle; trip points are 40/48/60 °C
(fan steps) and 125 °C (critical), so this is normal. There is no cpufreq
scaling. The `pwm-fan` device was at cooling state 2/4 (`pwm1=125`) but
`fan1_input` read 0 RPM: check that the fan is connected and its tach wire
is attached. **Open.**

## 5. sudo password for every R5F run

Loading firmware on the R5F needs root (`/sys/class/remoteproc`, debugfs
trace). Fixed with one narrow helper and sudoers rules, installed once with
`sudo sh tools/install-r5f-run.sh`:

- `/usr/local/sbin/r5f-run` (root, 0755): load/start/stop/trace only;
- `/etc/sudoers.d/r5f-run`: `<user> ALL=(root) NOPASSWD: /usr/local/sbin/r5f-run`;
- `/etc/sudoers.d/r5f-reboot`: `<user> ALL=(root) NOPASSWD: /usr/sbin/reboot`;
- RPMsg devices for the `dialout` group: `sudo sh tools/install-rpmsg-udev.sh`
  (`/etc/udev/rules.d/60-rpmsg.rules`).

Rules are checked with `visudo -cf` before installing. Every other sudo
command still asks for the password.

## 6. Linux cannot stop the R5F

**Symptom:** `echo stop > /sys/class/remoteproc/remoteproc3/state` fails
(`I/O error`, or `-110` after a firmware panic); the core keeps running.

**Cause:** the TI kernel's remoteproc stop is a handshake. Linux sends
`RP_MBOX_SHUTDOWN` (`0xFFFFFF14`) over the mailbox, waits up to 5 s for
`0xFFFFFF15`, then requires the core to be in WFI within 2 ms. Firmware
without the handshake never acknowledges; after a panic a pending interrupt
made WFI return at once.

**Fix (in `embassy-k3`):** the handshake is served from the mailbox FIQ
(works even when the application hangs with IRQs off), every VIM line is
masked and the mailbox interrupt cleared before acknowledging, and the
panic / abort handlers keep polling the mailbox. Tested with `hang_test`.

## 7. `reboot` hangs until power is unplugged

**Symptom:** after `sudo reboot` the board never comes back; the LEDs look
like it is stuck in boot. Only unplugging the power helps. It happened with
the R5F never started, and even with `echo b > /proc/sysrq-trigger`, so it
is not a shutdown problem: the warm reset happens, the board does not boot
again.

**Cause:** the board boots from the eMMC `boot0` partition. Linux runs the
eMMC in HS200 (`HS_TIMING` = 0x02). On a warm reset the eMMC is not reset,
because its hardware reset input is disabled by default
(`RST_N_FUNCTION` = 0x00 in EXT_CSD), so the boot ROM finds it in HS200 and
cannot read it. Same issue as TI's AM62x FAQ "how to check and configure
eMMC flash RST_n signal to support warm reset from eMMC booting".

The board is wired for it: in the schematic (`t3gemstone/hardware`,
`design/t3-gem-o1-v0_2.pdf`, eMMC page) `eMMC_RSTn` is the output of an AND
gate (SN74LVC1G08) of `RESETSTATz` (SoC warm-reset status) and `GPIO0_6`.

**Fix:** enable the eMMC hardware reset function. This is one-time
programmable and cannot be undone.

```sh
sudo mmc extcsd read /dev/mmcblk0 | grep RST_N   # 0x00 before
sudo mmc hwreset enable /dev/mmcblk0
sudo mmc extcsd read /dev/mmcblk0 | grep RST_N   # 0x01 after
```

Check: `sudo reboot` brings the board back in about 35 s, with or without
R5F firmware having run.

## 8. LPS22DF barometer stops answering until a power cycle

**Symptom:** after the R5F sensor application ran, the barometer
(MCU_MCSPI0 CS1) read `WHO_AM_I` = 0x00 and stayed that way across R5F
restarts; only a power cycle helped. A probe that talked to the barometer
first worked fine.

**Cause:** after a McSPI soft reset every channel has `CHxCONF.EPOL` = 0
(chip select active high), so the chip select of a channel not used yet
sits low, i.e. selected. The application configured the ICM-20948 (CS3)
first, and the barometer received all those register writes too, some into
its reserved registers.

**Fix (in `embassy-k3` `spi`):** right after the reset, every channel is set
to active-low chip select (idle high) before any transfer.

## 9. Linux `spidev` fails with `ENODEV` after the R5F used the SPI

Once the R5F has requested a device through TISCI (e.g. MCU_MCSPI0), Linux
cannot power it any more (`spi_master spi0: Failed to power device: -19`)
until the next boot. Decide per boot whether Linux or the R5F owns a
peripheral.

## 10. Async SPI hangs waiting for the end-of-transfer interrupt

**Symptom:** the async McSPI driver on MCU_MCSPI0 hung at a random chunk
(sometimes the second, sometimes the tenth). Adding a timeout around the
wait "fixed" it. The EOW status bit was set, `IRQENABLE` read back 0, and
the R5F interrupt handler had not run.

**Cause:** Linux's `omap2_mcspi` driver is bound to the same controller
(`4b00000.spi`, the base device tree enables it and the vendor
`spidev0-2cs` overlay adds spidev nodes). McSPI interrupts reach both the
A53 GIC and the R5F VIM, and Linux's handler writes `IRQENABLE = 0` on every
interrupt (`/proc/interrupts` showed thousands for `4b00000.spi` although
Linux never used the bus). Whichever core got there first won.

**Fix:** Linux must not have a driver on a peripheral the R5F uses. The
`gemstone-o1-r5f` overlay
(`boards/gemstone-o1/overlay/gemstone-o1-r5f.dtso`, binary built by
`tools/gen-r5f-overlay.py`) sets MCU_MCSPI0, EPWM0, EPWM1 and UART1 to
`status = "reserved"`; `tools/install-r5f-overlay.sh` installs it and drops
the vendor overlays that claim the same controllers (backup in
`/boot/uEnv.txt.pre-r5f`). Linux then no longer muxes the sensor pads, so
the R5F calls `gemstone_o1::configure_sensor_pins()`.

Install (password prompt needs a terminal, hence `-t`):

```sh
scp tools/install-r5f-overlay.sh boards/gemstone-o1/overlay/gemstone-o1-r5f.dtbo gemstone:/tmp/
ssh -t gemstone "sudo sh /tmp/install-r5f-overlay.sh /tmp/gemstone-o1-r5f.dtbo && sudo reboot"
```

After the reboot `/proc/device-tree/chosen/overlays/gemstone-o1-r5f.kernel`
exists, `4b00000.spi` is gone from `/proc/interrupts` and `/dev/spidev*` no
longer exists; fan (EPWM2), I2C and Bluetooth are unaffected. With it, async
SPI passed every test, and the blocking ICM-20948 reads at 1 MHz that
occasionally failed (79/100) became 100/100 as well.

Check which interrupts Linux handles: `grep -E "spi|serial|pwm" /proc/interrupts`.

## 11. UART loopback test loses bytes (UART6 is the Bluetooth UART)

**Symptom:** the async UART loopback on UART6 received 197 of 200 bytes.

**Cause:** UART6 (`2860000.serial`) carries the on-board Bluetooth
controller (`hci0`) and is driven by Linux's `omap8250`; its interrupt
handler read the bytes out of the RX FIFO. Testing on it also disturbs
Bluetooth until the next boot.

**Fix:** the test uses UART3, which Linux does not use (UART0 = console,
UART1 = header RC receiver, reserved for the R5F; UART6 = Bluetooth).

## Open items

- USB gadget Ethernet (`192.168.7.2`) on the Type-C port: not tested.
- SSH over Wi-Fi times out although ping works (suspected router client
  isolation, not verified).
- `bluetooth.service` fails with `203/EXEC`: the unit points to
  `/usr/libexec/bluetooth/bluetoothd`, the binary is elsewhere (image bug).
- Fan reads 0 RPM (see 4).
- The exact boot-switch positions for SD / eMMC / USB DFU: see the vendor
  documentation.
