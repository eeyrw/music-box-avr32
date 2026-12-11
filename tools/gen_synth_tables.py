#!/usr/bin/env python3
"""Generate / verify the lookup tables hard-coded in WaveTableSynthesizer/SynthCore.c.

Every table in SynthCore.c is derived from a closed-form expression with no
libm at run time. This script is the authoritative source for those numbers:
run it to (a) print the tables and (b) verify the C file matches exactly.

    python tools/gen_synth_tables.py            # verify C against formulas
    python tools/gen_synth_tables.py --emit     # print C initialisers

Formulas
--------
k_env_exp2_neg_q16[33] = round(65536 * 2^(-k/32)),            k = 0..32
    Envelope gain = 2^-x, sampled every 1/32 of an octave, Q16 (2^0 * 65536 = 65536).
    Used by env_cb_to_q15() (cb -> linear Q15).

k_env_log2_frac[32]    = round(65536 * log2(1 + k/32)),       k = 0..31
    Inverse of the above over one octave (level -> centibels), Q16, k/32 mantissa.

k_exp2_frac_q16[65]    = round(65536 * 2^(k/64)),             k = 0..64
    Fractional part of 2^x for pow2_q16() (1/64 octave resolution), Q16.

k_sin_q15[130]         = round(32767 * sin(k*pi/256)),        k = 0..128, then [128] duplicated
    Quarter-wave sine (0..pi/2) for sin_q15()/cos_q15() (Q15). Entry 129 repeats
    entry 128 so the linear interpolation can read a[k+1] at the boundary.

k_velocity_q15[128]    = round(32768 * (v/127)^2),            v = 0..127
    Velocity curve (squared / "quadratic dB taper"), Q15; 127 -> 32768 (unity).
"""
import math
import os
import re
import sys

C_PATH = os.path.join(os.path.dirname(__file__), "..",
                      "WaveTableSynthesizer", "SynthTables.h")


def _rnd(x):
    return int(round(x))


def gen_tables():
    t = {}
    t["k_env_exp2_neg_q16"] = [_rnd(65536 * 2.0 ** (-k / 32.0)) for k in range(33)]
    t["k_env_log2_frac"] = [_rnd(65536 * math.log2(1 + k / 32.0)) for k in range(32)]
    t["k_exp2_frac_q16"] = [_rnd(65536 * 2.0 ** (k / 64.0)) for k in range(65)]
    sine = [_rnd(32767 * math.sin(k * math.pi / 256.0)) for k in range(129)]
    t["k_sin_q15"] = sine + [sine[128]]
    t["k_velocity_q15"] = [_rnd(32768 * (v / 127.0) ** 2) for v in range(128)]
    return t


def parse_c_table(text, name):
    m = re.search(r"\b" + re.escape(name) + r"\s*\[[^\]]*\]\s*=\s*\{(.*?)\};",
                  text, re.S)
    if not m:
        return None
    return [int(x, 0) for x in re.findall(r"0x[0-9A-Fa-f]+|\b\d+\b", m.group(1))]


def emit_c(name, vals):
    out = ["static const uint32_t %s[%d] = {" % (name, len(vals))]
    for i in range(0, len(vals), 10):
        out.append("    " + ", ".join(str(v) for v in vals[i:i + 10]) + ",")
    out.append("};")
    return "\n".join(out)


def main():
    text = open(C_PATH, encoding="utf-8").read()
    tabs = gen_tables()
    ok = True
    for name, vals in tabs.items():
        c = parse_c_table(text, name)
        if c is None:
            print("MISSING in C:", name)
            ok = False
            continue
        if c == vals:
            print("OK   %-20s len=%d" % (name, len(vals)))
        else:
            ok = False
            print("DIFF %-20s len C/ref = %d/%d" % (name, len(c), len(vals)))
            for i, (a, b) in enumerate(zip(c, vals)):
                if a != b:
                    print("     idx %d: C=%d ref=%d" % (i, a, b))
    if "--emit" in sys.argv:
        for name, vals in tabs.items():
            print()
            print(emit_c(name, vals))
    print("\nRESULT:", "ALL TABLES MATCH" if ok else "MISMATCH")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
