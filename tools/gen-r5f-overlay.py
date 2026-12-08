#!/usr/bin/env python3
"""Write boards/gemstone-o1/overlay/gemstone-o1-r5f.dtbo (no dtc needed).

Content mirrors gemstone-o1-r5f.dtso: target-path fragments only, so no
__fixups__ / __symbols__ are required.
"""
import struct
import sys
from pathlib import Path

RESERVED = [
    "/bus@f0000/bus@4000000/spi@4b00000",  # MCU_MCSPI0
    "/bus@f0000/pwm@23000000",  # EPWM0
    "/bus@f0000/pwm@23010000",  # EPWM1
    "/bus@f0000/serial@2810000",  # UART1 (RC receiver, header pins 8 / 10)
]


def build() -> bytes:
    strings = bytearray()
    offs = {}
    struct_ = bytearray()

    def s_off(name):
        if name not in offs:
            offs[name] = len(strings)
            strings.extend(name.encode() + b"\0")
        return offs[name]

    def pad():
        while len(struct_) % 4:
            struct_.append(0)

    def begin(name):
        struct_.extend(struct.pack(">I", 1))
        struct_.extend(name.encode() + b"\0")
        pad()

    def end():
        struct_.extend(struct.pack(">I", 2))

    def prop(name, value: bytes):
        struct_.extend(struct.pack(">III", 3, len(value), s_off(name)))
        struct_.extend(value)
        pad()

    def cstr(v):
        return v.encode() + b"\0"

    begin("")
    begin("fragment@0")
    prop("target-path", cstr("/chosen"))
    begin("__overlay__")
    begin("overlays")
    prop("gemstone-o1-r5f.kernel", cstr("embassy-k3"))
    end()
    end()
    end()
    for i, path in enumerate(RESERVED, start=1):
        begin(f"fragment@{i}")
        prop("target-path", cstr(path))
        begin("__overlay__")
        prop("status", cstr("reserved"))
        end()
        end()
    end()
    struct_.extend(struct.pack(">I", 9))

    hdr_len = 40
    rsv = bytes(16)
    off_rsv = hdr_len
    off_struct = off_rsv + len(rsv)
    off_strings = off_struct + len(struct_)
    total = off_strings + len(strings)
    hdr = struct.pack(
        ">10I", 0xD00DFEED, total, off_struct, off_strings, off_rsv, 17, 16, 0, len(strings), len(struct_)
    )
    return hdr + rsv + bytes(struct_) + bytes(strings)


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "boards/gemstone-o1/overlay/gemstone-o1-r5f.dtbo"
    out.write_bytes(build())
    print(out)
