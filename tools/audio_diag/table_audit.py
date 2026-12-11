"""Quantify compressor/volume lookup-table interpolation error."""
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
    clz = 32 - peak.bit_length()
    e = 31 - clz
    norm = (peak << (31 - e)) & 0xFFFFFFFF
    idx = (norm >> 26) & 31
    frac = (norm >> 10) & 0xFFFF
    l0 = LOG[idx]
    l1 = 65536 if idx == 31 else LOG[idx + 1]
    lf = l0 + (((l1 - l0) * frac) >> 16)
    return (((e << 16) + lf) - (15 << 16)) * 1541 >> 16


def gain(att):
    att = max(0, min(60 * 256, att))
    gi, gf = att >> 8, att & 255
    if gi >= 60:
        return GAIN[60]
    return (GAIN[gi] * (256 - gf) + GAIN[gi + 1] * gf) >> 8


def main():
    worst = (0.0, None)
    for att in range(0, 60 * 256 + 1):
        g = gain(att)
        exact = 32768.0 * 10 ** (-(att / 256.0) / 20.0)
        err = abs(20 * math.log10(g / exact))
        if err > worst[0]:
            worst = (err, att / 256.0)
    print('gain table max abs error:', round(worst[0], 4), 'dB at', worst[1], 'dB attenuation')

    worst_log = (0.0, None)
    for peak in range(1, 1000000, 1):
        d = db_q8(peak) / 256.0
        true = 20 * math.log10(peak / 32768.0)
        err = abs(d - true)
        if err > worst_log[0]:
            worst_log = (err, peak)
    print('log2 table max abs error:', round(worst_log[0], 4), 'dB at peak', worst_log[1])

    for att_db in (1, 6, 12, 18, 24, 30, 40, 50, 58, 60):
        att = att_db * 256
        g = gain(att)
        exact = 32768.0 * 10 ** (-(att / 256.0) / 20.0)
        print(f'{att_db:2d} dB: gain={g:5d} exact={exact:8.2f} err={20*math.log10(g/exact):+.4f} dB')


if __name__ == '__main__':
    main()
