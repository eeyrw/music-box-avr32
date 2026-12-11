#!/usr/bin/env python3
"""Convert a little-endian WaveTableBank v8 .bin to big-endian and emit a C
array for the AVR32 (big-endian) firmware.

v8 layout (packed, little-endian on the source side):
  header 20B : magic[4], version u16, header_size u16, zone_count u16,
               preset_count u16, instrument_count u16, output_rate u32, flags u16
  preset  8B : bank,program,key_low,key_high u8 ; first_instrument,instrument_count u16
  instr   8B : first_zone,zone_count u16 ; key_low,key_high u8 ; reserved u16
  zone   36B : sample_offset u32, pitch_scale_q32 u32,
               sample_len,loop_len,delay_ms,hold_ms,attack_ms,decay_ms,
               release_ms,sustain_cb,pregain_q15,filter_coeff_q15  (10 x u16)
               root_note,key_low,key_high,vel_low,vel_high,flags,
               keynum_to_hold,keynum_to_decay (8 x u8/i8)
  PCM after zones: int16 LE samples (or 8-bit if zone flags bit2), per-zone
  sample_offset relative to PCM start.

Usage: python wtb_to_be.py <in.bin> <out_basename> [--c]
"""
import struct
import sys

def swap16(b, o):
    b[o], b[o+1] = b[o+1], b[o]

def swap32(b, o):
    b[o], b[o+3] = b[o+3], b[o]
    b[o+1], b[o+2] = b[o+2], b[o+1]

def parse(b):
    magic = bytes(b[0:4])
    version, hsz, zones, presets, instr = struct.unpack_from("<HHHHH", b, 4)
    rate, flags = struct.unpack_from("<IH", b, 14)
    return dict(magic=magic, version=version, header_size=hsz, zones=zones,
                presets=presets, instr=instr, rate=rate, flags=flags)

def main():
    if len(sys.argv) < 3:
        print(__doc__); return 2
    src, out = sys.argv[1], sys.argv[2]
    want_c = "--c" in sys.argv
    data = bytearray(open(src, "rb").read())
    h = parse(data)
    assert h["magic"] == b"WTB1", h["magic"]
    assert h["version"] == 8 and h["header_size"] == 20, h
    assert h["rate"] == 32000, h["rate"]

    presets, instr, zones = h["presets"], h["instr"], h["zones"]
    preset_off = 20
    instr_off = preset_off + presets * 8
    zone_off = instr_off + instr * 8
    pcm_off = zone_off + zones * 36
    assert pcm_off <= len(data), (pcm_off, len(data))

    # --- swap header ---
    for o in (4, 6, 8, 10, 12):
        swap16(data, o)
    swap32(data, 14)
    swap16(data, 18)
    # --- presets ---
    for i in range(presets):
        o = preset_off + i * 8
        swap16(data, o + 4); swap16(data, o + 6)
    # --- instruments ---
    for i in range(instr):
        o = instr_off + i * 8
        swap16(data, o + 0); swap16(data, o + 2); swap16(data, o + 6)
    # --- zones ---
    done = [False] * len(data)
    for i in range(zones):
        o = zone_off + i * 36
        so, ps = struct.unpack_from("<II", data, o)  # still LE here
        # read original LE values for PCM handling before swapping
        z = struct.unpack_from("<IIHHHHHHHHHHBBBBBBbb", data, o)
        sample_offset, sample_len, zflags = z[0], z[2], z[17]
        swap32(data, o); swap32(data, o + 4)
        for k in range(10):
            swap16(data, o + 8 + k * 2)
        # PCM region (16-bit samples -> swap pairs; 8-bit -> leave)
        if not (zflags & 4):
            start = pcm_off + sample_offset
            nbytes = (sample_len + 1) * 2   # include the interpolation guard halfword
            for p in range(start, min(start + nbytes, len(data)) - 1, 2):
                if not done[p] and not done[p + 1]:
                    swap16(data, p)
                    done[p] = done[p + 1] = True

    # --- self verify: BE parse must equal the original LE values ---
    hb = dict(magic=bytes(data[0:4]),
              version=struct.unpack_from(">H", data, 4)[0],
              header_size=struct.unpack_from(">H", data, 6)[0],
              zones=struct.unpack_from(">H", data, 8)[0],
              presets=struct.unpack_from(">H", data, 10)[0],
              instr=struct.unpack_from(">H", data, 12)[0],
              rate=struct.unpack_from(">I", data, 14)[0],
              flags=struct.unpack_from(">H", data, 18)[0])
    assert hb == h, (hb, h)

    open(out + ".bin", "wb").write(data)
    print(f"v={h['version']} zones={zones} presets={presets} instr={instr} "
          f"rate={h['rate']} bytes={len(data)} -> {out}.bin")
    if want_c:
        with open(out + ".c", "w", encoding="utf-8") as f:
            f.write("/* Generated from a little-endian WaveTableBank v8 by\n"
                    " * tools/wtb_to_be.py; do not edit. Big-endian image. */\n")
            f.write("#include <stdint.h>\n\n")
            f.write("const uint8_t g_waveTableBank[] __attribute__((aligned(4))) = {\n")
            for i in range(0, len(data), 16):
                f.write("    " + ",".join(f"0x{b:02x}" for b in data[i:i+16]) + ",\n")
            f.write("};\n\n")
            f.write(f"const uint32_t g_waveTableBankSize = {len(data)};\n")
        print(f"wrote {out}.c")

if __name__ == "__main__":
    sys.exit(main())
