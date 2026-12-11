"""Offline numeric audit of the compressor tables and gain mapping."""
import math

LOG = [0, 2909, 5732, 8473, 11136, 13727, 16248, 18704,
       21098, 23433, 25711, 27936, 30109, 32234, 34312, 36346,
       38336, 40286, 42196, 44068, 45904, 47705, 49472, 51207,
       52911, 54584, 56229, 57845, 59434, 60997, 62534, 64047]
GAIN = [32768, 29205, 26029, 23198, 20675, 18427, 16423, 14637, 13045, 11627,
        10362, 9235, 8231, 7336, 6538, 5827, 5193, 4629, 4125, 3677,
        3277, 2920, 2603, 2320, 2068, 1843, 1642, 1464, 1305, 1163,
        1036, 924, 823, 734, 654, 583, 519, 463, 413, 368,
        328, 292, 260, 232, 207, 184, 164, 146, 130, 116,
        104, 92, 82, 73, 65, 58, 52, 46, 41, 37, 33]


def db_q8(peak):
    if peak == 0:
        return 0
    clz = 32 - peak.bit_length()
    e = 31 - clz
    norm = (peak << (31 - e)) & 0xFFFFFFFF
    idx = (norm >> 26) & 31
    frac = (norm >> 10) & 0xFFFF
    l0 = LOG[idx]
    l1 = 65536 if idx == 31 else LOG[idx + 1]
    lf = l0 + (((l1 - l0) * frac) >> 16)
    return (((e << 16) + lf) - (15 << 16)) * 1541 >> 16


def gain_from_att(att):
    att = max(0, min(60 * 256, att))
    gi, gf = att >> 8, att & 255
    if gi >= 60:
        return GAIN[60]
    return (GAIN[gi] * (256 - gf) + GAIN[gi + 1] * gf) >> 8


def main():
    max_err = (0.0, None)
    for p in range(1, 1000000, 137):
        d = db_q8(p) / 256.0
        true = 20 * math.log10(p / 32768.0)
        err = abs(d - true)
        if err > max_err[0]:
            max_err = (err, (p, d, true))
    print('max dB error under 1e6:', max_err)
    for p in (1, 100, 1000, 10000, 32768, 365856, 2**31 - 1):
        d = db_q8(p) / 256.0
        over = db_q8(p) - (-12 * 256)
        att = (over * 213) >> 8 if over > 0 else 0
        print(p, 'dB', round(d, 3), 'gain', gain_from_att(att), 'att_dB', round(att / 256, 3))


if __name__ == '__main__':
    main()
