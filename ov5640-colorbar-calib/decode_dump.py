#!/usr/bin/env python3
import base64, binascii, re, sys
from PIL import Image

log = open(sys.argv[1] if len(sys.argv) > 1 else "dump_uart.log", "rb").read().decode("ascii", "ignore")
m = re.search(r"FBDUMP_BEGIN\s*\n([A-Za-z0-9+/=\s]+?)\nFBDUMP_END crc32=0x([0-9a-fA-F]{8})", log)
if not m:
    print("FAIL: markers not found"); sys.exit(1)
raw = base64.b64decode(re.sub(r"\s+", "", m.group(1)))
crc_expect = int(m.group(2), 16)
crc_actual = binascii.crc32(raw) & 0xFFFFFFFF
print(f"raw bytes={len(raw)} crc expect={crc_expect:08x} actual={crc_actual:08x} match={crc_expect==crc_actual}")
assert len(raw) == 640*480*2, len(raw)
assert crc_expect == crc_actual
open("framebuffer_rgb565le.bin", "wb").write(raw)
img = Image.new("RGB", (640, 480))
px = []
for i in range(0, len(raw), 2):
    v = raw[i] | (raw[i+1] << 8)
    r = ((v >> 11) & 0x1F) * 255 // 31
    g = ((v >> 5) & 0x3F) * 255 // 63
    b = (v & 0x1F) * 255 // 31
    px.append((r, g, b))
img.putdata(px)
img.save("framebuffer.png")
# mean color for sanity
n = len(px)
print("mean RGB=", tuple(sum(c[i] for c in px)//n for i in range(3)))
print("saved framebuffer_rgb565le.bin and framebuffer.png")
