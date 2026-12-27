#!/usr/bin/env python3
"""compare.py PASS1 PASS2...: what did decoding the rest of the signal add?

New: no message in an earlier pass within 5 us. Checked: altitude (DF0/4/16/20) and squawk (DF5/21)
against what the same aircraft sent in pass 1 within 10 seconds."""
import bisect, collections as C, sys

def load(fn):
    out = []
    for l in open(fn):
        if l[0] == '@':
            out.append((int(l[1:13], 16), l[13:].split(';')[0].lower()))
    out.sort()
    return out

POLY = 0xfff409
def crc(h):
    v = int(h, 16); n = len(h) * 4; v0 = v & 0xffffff; v >>= 24; r = 0
    for i in range(n - 25, -1, -1):
        r = ((r << 1) ^ (POLY if ((r >> 23) ^ (v >> i)) & 1 else 0)) & 0xffffff
    return r ^ v0

def info(h):
    """DF, address, kind, value"""
    v = int(h, 16); n = len(h) * 4; df = v >> (n - 5)
    if df in (11, 17, 18):
        a = h[2:8]
        if df == 17 and 9 <= int(h[8:10], 16) >> 3 <= 18:
            ac = (v >> (n - 52)) & 0xfff
            return df, a, 'alt', (((ac >> 5) << 4) | (ac & 15)) * 25 - 1000 if ac & 16 else None
        return df, a, None, None
    a = '%06x' % crc(h); f = (v >> (n - 32)) & 0x1fff
    if df in (5, 21):
        return df, a, 'sq', f
    if f & 0x50 == 0x10:
        return df, a, 'alt', (((f >> 7) << 5) | ((f >> 1) & 0x10) | (f & 15)) * 25 - 1000
    return df, a, None, None

def check(msgs, ref):
    good = bad = 0
    for t, h in msgs:
        df, a, k, val = info(h)
        if df in (11, 17, 18) or val is None:
            continue
        near = [w for u, w in ref.get((a, k), ()) if u != t and abs(u - t) < 120000000]
        if len(near) < 3:
            continue
        ok = min(abs(w - val) for w in near) <= (300 if k == 'alt' else 0)
        good += ok; bad += not ok
    return good, bad

base = load(sys.argv[1]); seen = [t for t, _ in base]
ref = C.defaultdict(list)
for t, h in base:
    df, a, k, val = info(h)
    if val is not None and (k == 'sq' or df == 17):     # altitudes only from messages with a full CRC
        ref[a, k].append((t, val))
g, b = check(base, ref)
print('pass 1: %d messages; checked %d, wrong %.2f%%' % (len(base), g + b, 100 * b / max(1, g + b)))
for fn in sys.argv[2:]:
    allm = load(fn); new = []
    for t, h in allm:
        i = bisect.bisect_left(seen, t - 60)
        if i == len(seen) or seen[i] > t + 60:
            new.append((t, h))
    here = sorted(t for t, _ in allm); lost = 0
    for t in seen:
        i = bisect.bisect_left(here, t - 60)
        lost += i == len(here) or here[i] > t + 60
    print('  of pass 1, not in this one: %d (normal if it only had what was left)' % lost)
    pos = lambda m: {info(h)[1] for _, h in m if info(h)[0] == 17}
    print('  aircraft with ADS-B: %d, with the new ones %d' % (len(pos(base)), len(pos(base + new))))
    g, b = check(new, ref); by = C.Counter(info(h)[0] for _, h in new)
    # Ghosts would repeat a removed message a little earlier or later. Overlap: with a message of pass 1
    same = near = over = 0
    for t, h in new:
        i = bisect.bisect_left(seen, t - 1500); a = info(h)[1]; sb = nb = ob = False
        while i < len(seen) and seen[i] < t + 1500:
            u, k = base[i]; i += 1
            sb |= k == h; nb |= info(k)[1] == a
            ob |= u < t + 12 * (8 + len(h) * 4) and t < u + 12 * (8 + len(k) * 4)
        same += sb; near += nb; over += ob
    n = max(1, len(new))
    print('  of the new ones: same bits within 125 us %d, same aircraft within 125 us %d, overlapping a removed message %.0f%%' % (same, near, 100 * over / n))
    print('%-10s %6d decoded, %6d new (+%.1f%%); checked %d, wrong %.2f%%; DF17 +%.1f%%; %s' % (fn, len(allm), len(new),
          100 * len(new) / len(base), g + b, 100 * b / max(1, g + b), 100 * by[17] / sum(1 for _, h in base if info(h)[0] == 17), dict(by.most_common())))
