import struct, sys
for p in sys.argv[1:]:
  b = bytearray(open(p, "rb").read())
  assert b[:4] == b"\x7fELF" and b[4] == 2
  phoff = struct.unpack_from("<Q", b, 0x20)[0]; phentsize, phnum = struct.unpack_from("<HH", b, 0x36)
  for i in range(phnum):
    o = phoff + i * phentsize
    ptype, flags = struct.unpack_from("<II", b, o)
    if ptype == 0x6474e551 and flags & 1:
      struct.pack_into("<I", b, o + 4, flags & ~1); open(p, "wb").write(b); print("cleared", p)
