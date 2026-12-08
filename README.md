# embassy-k3

[Embassy](https://embassy.dev) support for the Cortex-R5F cores of TI K3 SoCs,
running next to Linux on the Cortex-A53 cores and managed by Linux `remoteproc`.

Target so far: T3 Gemstone O1 (TI AM67A / J722S), MAIN domain R5FSS0 core 0,
kernel `6.12.24-ti`. Goal: the real-time half of a flight controller, with
Linux on the A53 cores as the flight computer.

## Status

| Feature | Module | Status |
|---|---|---|
| Start-up from ATCM, MPU, L1 caches (12-47x faster than uncached) | `rt`, `mpu`, `cache` | tested |
| remoteproc resource table, trace buffer (`trace0`) | `rsc_table`, `trace` | tested |
| Linux stop/start handshake over the mailbox | `remoteproc`, `mailbox` | tested |
| Handshake served from FIQ (works even if the app hangs with IRQs off) | `remoteproc`, `vim` | tested (`hang_test`) |
| VIM interrupt controller, nested IRQs by priority | `vim` | tested |
| `embassy-time` driver: GTC 200 MHz time base, DMTimer alarm (`time-driver-timerN` feature) | `time_driver` | tested |
| Periodic timer interrupt for hard real-time loops, overrun counter | `timer` | tested: 1 kHz, start jitter <= 10 ns, SPI read in the ISR 40 us |
| Monotonic µs clock (GTC) | `gtc::now_us` | tested |
| Thread executor + priority interrupt executors | `executor` | tested: 1 kHz loop late <= 14 us next to a 5 ms CPU hog |
| TISCI client (device power, clocks) | `tisci` | tested |
| McSPI master, blocking and async (FIFO + interrupt), `embedded-hal(-async)` 1.0 `SpiDevice` | `spi` | tested up to 12.5 MHz, shared bus |
| UART: async TX/RX (interrupts), parity / stop bits, baud change in place, `embedded-io` 0.7 | `uart` | tested (internal loopback, 115200 to 3 Mbaud 8N1, 100 kbaud 8E2, `set_baudrate` across four rates) |
| EPWM (motor / servo outputs), lock-free emergency trip (FIQ-safe) | `pwm` | tested (pulse width within 10 us, trip forces outputs low; read back through GPIO) |
| Pin muxing, GPIO | `pinmux`, `gpio` | tested |
| RPMsg (virtio) to Linux, name service, multi-endpoint router with `embedded-io-async` endpoints | `rpmsg` | tested: echo round trip median 45 us, p99 < 70 us (2000 messages, 2 endpoints) |
| Watchdog (RTI8, windowed), fail-safe callback as FIQ | `watchdog` | tested: expiry, hang with IRQs off, restart |
| I2C master, blocking, `embedded-hal` 1.0 `I2c` (merged ops, repeated start) | `i2c` | tested: HDC2010 on I2C0 at 100 / 400 kHz, NACK recovery |
| Unique device ID (eFuse MAC), JTAG ID; no RNG (the TRNG belongs to the secure world) | `uid` | tested: matches the Linux Ethernet address |
| DShot150/300/600 on both outputs of an EPWM module (FIQ per bit, no DMA) | `pwm::Dshot` | tested (3000 random frames per speed read back bit-exact through GPIO; trip forces low) |
| Async I2C, MCAN, ECAP (bidirectional DShot), DMA, MCU R5F core | | todo |

Board support (`boards/gemstone-o1`):

| Device | Bus | Status |
|---|---|---|
| ICM-20948 IMU (accel, gyro, temp) | MCU_MCSPI0 CS3 | tested: 1 kHz, 14-byte read <= 53 us at 7 MHz |
| LPS22DF barometer | MCU_MCSPI0 CS1 | tested: 25 Hz pressure + temperature |
| Motor outputs 1-4 | EPWM0/1 on header pins 29, 31, 33, 32 | tested (pulse width and trip on all four) |

## Layout

- `embassy-k3/` - the HAL crate (feature `am67a-main-r5f` selects the core)
- `boards/gemstone-o1/` - board wiring and on-board sensor drivers
- `examples/am67a-main-r5f/` - test programs (see below)
- `tools/` - board-side scripts: `r5f-run`, `selftest.sh`, `rpmsg_test.py`

## Memory map (MAIN R5F, from the board device tree)

| Region | Address | Use | Cache |
|---|---|---|---|
| ATCM (`loczrama = 1`) | `0x0000_0000`, 32 KiB | vector table, reset code | - |
| BTCM | `0x4101_0000`, 32 KiB | free | - |
| DMA carve-out | `0xA200_0000`, 1 MiB | vrings and rpmsg buffers (Linux allocates) | off |
| Carve-out | `0xA210_0000` +64 KiB | resource table | off |
| | `0xA211_0000` +64 KiB | trace buffer | off |
| | `0xA212_0000` .. `0xA300_0000` | code, data, stacks | write-back |

The ELF entry point is the vector table at `0x0`, because the kernel requires
a boot address aligned to 1 MiB.

## Executors and priorities

`embassy-executor` is used **without** a `platform-*` feature; `embassy-k3`
provides `__pender`, a thread executor and interrupt executors:

```rust
static HIGH: InterruptExecutor = InterruptExecutor::new();
fn high_irq() { unsafe { HIGH.on_interrupt() } }

let high = HIGH.start(SOFT_IRQ[0], 2, high_irq);  // VIM priority 2
high.spawn(control_loop().unwrap());               // preempts the thread executor
EXECUTOR.init(Executor::new()).run(|s| s.spawn(telemetry().unwrap()));
```

VIM priorities: 0 = highest, reserved for the application's hard real-time
interrupt (e.g. a `timer::PeriodicTimer` control loop). The time driver alarm
uses 1, UART 4, the RPMsg wake-up 6, McSPI 8 (defaults, configurable per
driver). FIQs preempt every IRQ: the remoteproc mailbox (FIQ priority 0, a
few µs), the watchdog fail-safe (1) and the DShot bit handler (2, a fraction
of a µs per bit).

## Build

```sh
rustup target add armv7r-none-eabihf
cargo build --release
```

On Windows, if the checkout path is long, build scripts can fail to link with
`LNK1104` (MAX_PATH). Set a short `CARGO_TARGET_DIR` in that case.

## Run on the board

One-time setup (installs `/usr/local/sbin/r5f-run` and a password-less sudo
rule for exactly that command):

```sh
sudo sh tools/install-r5f-run.sh
sudo sh tools/install-rpmsg-udev.sh   # /dev/rpmsg* for the dialout group
```

Then:

```sh
sudo r5f-run hello                 # load + start, print trace
sudo r5f-run --trace --follow      # watch the trace buffer
sudo r5f-run --stop
sh tools/selftest.sh > selftest.log   # all examples, stops at the first failure
```

Peripherals are powered by the firmware through TISCI. Linux must not use
the same peripherals (e.g. `/dev/spidev0.*` while the sensors run on the R5F).

## Examples

| Example | What it shows |
|---|---|
| `hello` | bare loop, trace output, mailbox polling |
| `bench` | cache speed-up |
| `tisci` | firmware version, device power, clock queries |
| `ticker` | executor + timers |
| `spi_probe` | sensor chip selects at several SPI clocks |
| `priority` | 1 kHz loop in a high-priority executor next to a CPU hog |
| `uart_loopback` | UART3 internal loopback at up to 3 Mbaud, then baud changes in place |
| `pwm_test` | 400 Hz ESC pulses on header pins 29/31/33, emergency trip, OneShot125 at 2 kHz; measured through GPIO |
| `dshot_test` | DShot300/600 frames on header pins 29/31/33, decoded back through GPIO; busy drop, trip, FIQ load |
| `sensors` | ICM-20948 at 1 kHz + LPS22DF at 25 Hz |
| `rpmsg_echo` | two RPMsg endpoints (message and `embedded-io` APIs); Linux side: `tools/rpmsg_test.py [count] [14\|15]` |
| `i2c_probe` | I2C0: HDC2010 IDs, measurement, NACKs (Linux loses the HDC2010 until reboot) |
| `uid` | JTAG ID and unique ID |
| `watchdog_test` | watchdog: serviced, unserviced, hang with IRQs off (fail-safe FIQ) |
| `control_loop` | 1 kHz `PeriodicTimer` at priority 0 reading the IMU from the ISR; jitter, run time, overruns |
| `hang_test` | app hangs with IRQs off; Linux must still stop the core |

## Pitfalls

Board-level problems (eMMC boot, network, reboot hang, ...) and their fixes:
[docs/gemstone-o1-troubleshooting.md](docs/gemstone-o1-troubleshooting.md).


- **A core that cannot be stopped cannot be restarted.** If the firmware does
  not answer `RP_MBOX_SHUTDOWN` and park in WFI within 2 ms, `stop` fails.
  `embassy-k3` serves the handshake from FIQ, masks every VIM line before
  acknowledging (a pending interrupt makes WFI return at once), and
  panic/abort handlers keep polling the mailbox.
- **Gemstone O1: `reboot` hangs until the eMMC reset is enabled.** The board
  boots from the eMMC boot partition; Linux leaves the eMMC in HS200, and the
  eMMC ignores its RST_n pin by default, so after a warm reset the boot ROM
  cannot read it. The board wires RST_n to the SoC warm-reset status
  (`RESETSTATz`), so enabling the eMMC's one-time-programmable reset function
  fixes it: `sudo mmc hwreset enable /dev/mmcblk0` (check with
  `mmc extcsd read /dev/mmcblk0 | grep RST_N`, expect `0x01`). Not related to
  the R5F firmware.
- **McSPI reset leaves every chip select active.** After a soft reset all
  `CHxCONF.EPOL` bits are 0 (chip select active high), so the CS line of a
  channel that has not been used yet sits low and its device receives the
  transfers of the other channels. On the Gemstone O1 the ICM-20948 set-up
  writes went into the LPS22DF, which then read `0x00` until a power cycle.
  `Spi::new` sets every channel to active-low CS right after the reset.
- **Linux must not drive a peripheral the R5F uses.** Interrupts reach both
  the A53 and the R5F; Linux's `omap2_mcspi` handler clears `IRQENABLE`, so
  the R5F lost McSPI interrupts, and `omap8250` drains UART RX FIFOs. Mark
  the controllers `status = "reserved"` in the device tree (Gemstone O1:
  `tools/install-r5f-overlay.sh`) and check `/proc/interrupts`.
- Once the R5F has requested a device through TISCI (e.g. MCU_MCSPI0), Linux
  cannot power it any more (`spidev` returns `ENODEV`) until the next boot.
- Waking tasks from FIQ is not allowed (it can break a critical section that
  the FIQ interrupted); FIQ handlers pend a software IRQ instead.
- Hardware constants come from TI's MCU+ SDK for K3 (`mcupsdk-core-k3`,
  branch `k3_main`); each module names its source.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
