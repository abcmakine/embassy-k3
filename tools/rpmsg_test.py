#!/usr/bin/env python3
"""Talk to the rpmsg_echo firmware from Linux.

Creates an rpmsg endpoint through /dev/rpmsg_ctrlN (RPMSG_CREATE_EPT_IOCTL),
sends messages to the R5F (remote address 14 by default) and measures the
round trip. Replies may carry an "echo: " prefix.

    python3 rpmsg_test.py [count] [remote-addr]
"""
import fcntl
import glob
import os
import struct
import sys
import time

RPMSG_CREATE_EPT_IOCTL = 0x4028B501  # _IOW(0xb5, 0x1, struct rpmsg_endpoint_info)
RPMSG_DESTROY_EPT_IOCTL = 0xB502     # _IO(0xb5, 0x2)
REMOTE_ADDR = 14
RPROC_DEV = "78400000.r5f"


def find_ctrl():
    """The rpmsg_ctrl device belonging to the MAIN R5F's virtio device."""
    for ctrl in sorted(glob.glob("/sys/class/rpmsg/rpmsg_ctrl*")):
        if RPROC_DEV in os.path.realpath(ctrl):
            return "/dev/" + os.path.basename(ctrl)
    ctrls = sorted(glob.glob("/dev/rpmsg_ctrl*"))
    return ctrls[0] if ctrls else None


def main():
    count = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
    remote = int(sys.argv[2]) if len(sys.argv) > 2 else REMOTE_ADDR
    ctrl = find_ctrl()
    if not ctrl:
        sys.exit("no /dev/rpmsg_ctrl* (is rpmsg_ctrl loaded and the firmware running?)")
    before = set(glob.glob("/dev/rpmsg[0-9]*"))
    info = struct.pack("32sII", b"embassy-k3-test", 0xFFFFFFFF, remote)
    with open(ctrl, "rb+", buffering=0) as c:
        fcntl.ioctl(c, RPMSG_CREATE_EPT_IOCTL, info)
    for _ in range(50):
        new = set(glob.glob("/dev/rpmsg[0-9]*")) - before
        if new:
            break
        time.sleep(0.02)
    else:
        sys.exit("endpoint device did not appear")
    dev = sorted(new)[0]
    print(f"ctrl {ctrl} -> endpoint {dev} (remote {remote})")

    # udev sets the group / mode of the new node a moment after it appears.
    for _ in range(100):
        if os.access(dev, os.R_OK | os.W_OK):
            break
        time.sleep(0.02)
    fd = os.open(dev, os.O_RDWR)
    try:
        os.write(fd, b"hello R5F")
        print("reply:", os.read(fd, 512))
        rtts = []
        for i in range(count):
            payload = struct.pack("<I", i) + bytes(28)
            t0 = time.perf_counter()
            os.write(fd, payload)
            r = os.read(fd, 512)
            rtts.append(time.perf_counter() - t0)
            off = 6 if r.startswith(b"echo: ") else 0
            if r[off:off + 4] != payload[:4]:
                print(f"mismatch at {i}: {r[:16]!r}")
                break
        rtts.sort()
        n = len(rtts)
        print(f"{n} round trips: min {rtts[0]*1e6:.0f} us, median {rtts[n//2]*1e6:.0f} us, "
              f"p99 {rtts[int(n*0.99)]*1e6:.0f} us, max {rtts[-1]*1e6:.0f} us")
    finally:
        try:
            fcntl.ioctl(fd, RPMSG_DESTROY_EPT_IOCTL)
        except OSError:
            pass
        os.close(fd)


if __name__ == "__main__":
    main()
