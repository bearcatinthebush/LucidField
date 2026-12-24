"""The window's typeface: fixed weights of Noto Sans KR (SIL OFL 1.1, see assets/OFL.txt), cut out of the variable font
that comes with Windows 11, with only the characters a Korean window needs.   python tools/make_ui_fonts.py [NotoSansKR-VF.ttf]

Why not the installed font: JUCE 8 shapes text of a variable font with the widths of its thinnest weight, and not every
computer has it. Ascent and descent are set so that a line of Korean text sits in the middle of its box. No dependencies."""
import os, struct, sys

NAME = 'LucidField Sans'
HANGUL = ''.join(bytes((a, b)).decode('euc_kr') for a in range(0xB0, 0xC9) for b in range(0xA1, 0xFF))      # the 2350 of KS X 1001
LATIN = ''.join(map(chr, range(0x20, 0x7F))) + '\u00a0\u00b0\u00b1\u00b7\u00d7\u2013\u2014\u2018\u2019\u201c\u201d\u2026\u2192\u2190\u2191\u2193\u2212\u03bc'
OUT = (('Light', 300, LATIN), ('Regular', 400, LATIN + HANGUL), ('Medium', 500, LATIN + HANGUL))
ASCENT, DESCENT = 1000, 240                                                       # Hangul reaches from -120 to 880: its middle is the line's


class VariableFont:
    def __init__(self, path):
        self.d = d = open(path, 'rb').read()
        self.t = {d[12 + 16 * i:16 + 16 * i].decode(): struct.unpack('>II', d[20 + 16 * i:28 + 16 * i]) for i in range(struct.unpack('>H', d[4:6])[0])}
        o = self.t['head'][0]; self.upem = struct.unpack('>H', d[o + 18:o + 20])[0]; assert struct.unpack('>h', d[o + 50:o + 52])[0] == 1
        o, n = self.t['loca']; self.loca = struct.unpack('>%dI' % (n // 4), d[o:o + n])
        o = self.t['hhea'][0]; self.nh = struct.unpack('>H', d[o + 34:o + 36])[0]
        self.cmap = self._cmap()
        o = self.t['gvar'][0]; _, _, self.axes, ns, so, n, fl, ao = struct.unpack('>4HIHHI', d[o:o + 20]); assert self.axes == 1
        self.shared = [struct.unpack('>h', d[o + so + 2 * i:o + so + 2 * i + 2])[0] / 16384 for i in range(ns)]
        off = struct.unpack('>%dI' % (n + 1), d[o + 20:o + 24 + 4 * n]) if fl & 1 else [2 * v for v in struct.unpack('>%dH' % (n + 1), d[o + 20:o + 22 + 2 * n])]
        self.gvar = [(o + ao + off[i], off[i + 1] - off[i]) for i in range(n)]

    def _cmap(self):
        d, (o, _) = self.d, self.t['cmap']; best = {}
        for i in range(struct.unpack('>H', d[o + 2:o + 4])[0]):
            p, e, q = struct.unpack('>HHI', d[o + 4 + 8 * i:o + 12 + 8 * i]); q += o; f = struct.unpack('>H', d[q:q + 2])[0]
            if f == 12 and (p, e) in ((3, 10), (0, 4), (0, 6)):
                for g in range(struct.unpack('>I', d[q + 12:q + 16])[0]):
                    a, b, s = struct.unpack('>3I', d[q + 16 + 12 * g:q + 28 + 12 * g])
                    for c in range(a, b + 1): best[c] = s + c - a
        return best

    def at(self, weight):                                                         # user weight -> place on the normalised axis
        d = self.d; o = self.t['fvar'][0]; lo, de, hi = (v / 65536 for v in struct.unpack('>3i', d[o + 20:o + 32]))
        v = (weight - de) / (hi - de if weight >= de else de - lo) if weight != de else 0.0
        o = self.t['avar'][0]; n = struct.unpack('>H', d[o + 8:o + 10])[0]; m = struct.unpack('>%dh' % (2 * n), d[o + 10:o + 10 + 4 * n]); m = [(m[2 * i] / 16384, m[2 * i + 1] / 16384) for i in range(n)]
        for (a, x), (b, y) in zip(m, m[1:]):
            if a <= v <= b: return x + (y - x) * (v - a) / (b - a)

    def advance(self, g):
        o = self.t['hmtx'][0]; g = min(g, self.nh - 1); return struct.unpack('>H', self.d[o + 4 * g:o + 4 * g + 2])[0]

    def widths(self, v):                                                          # advance of every glyph at v (HVAR; gvar leaves out the empty ones)
        d = self.d; o = self.t['HVAR'][0]; so, mo = struct.unpack('>II', d[o + 4:o + 12]); s = o + so; ro, n = struct.unpack('>IH', d[s + 2:s + 8]); r = s + ro
        reg = [[x / 16384 for x in struct.unpack('>3h', d[r + 4 + 6 * i:r + 10 + 6 * i])] for i in range(struct.unpack('>H', d[r + 2:r + 4])[0])]
        w = [1. if v == p or p == 0 else 0. if v <= a or v >= b else (v - a) / (p - a) if v < p else (b - v) / (b - p) for a, p, b in reg]; sets = []
        for i in range(n):
            q = s + struct.unpack('>I', d[s + 8 + 4 * i:s + 12 + 4 * i])[0]; items, wc, k = struct.unpack('>3H', d[q:q + 6]); assert not wc & 0x8000
            ix = struct.unpack('>%dH' % k, d[q + 6:q + 6 + 2 * k]); q += 6 + 2 * k; size = wc + k; f = '>%dh%db' % (wc, k - wc)
            sets.append([sum(x * w[j] for x, j in zip(struct.unpack(f, d[q + size * m:q + size * (m + 1)]), ix)) for m in range(items)])
        G = len(self.loca) - 1
        if mo == 0: return [self.advance(g) + sets[0][g] for g in range(G)]
        m = o + mo; form, ef = d[m], d[m + 1]; cnt = struct.unpack('>I', d[m + 2:m + 6])[0] if form else struct.unpack('>H', d[m + 2:m + 4])[0]; m += 6 if form else 4; es, ib = (ef >> 4 & 3) + 1, (ef & 15) + 1
        out = []
        for g in range(G): e = int.from_bytes(d[m + es * min(g, cnt - 1):m + es * min(g, cnt - 1) + es], 'big'); out.append(self.advance(g) + sets[e >> ib][e & (1 << ib) - 1])
        return out

    def raw(self, g):                                                             # contour ends, points (x, y, on), components
        d = self.d; o = self.t['glyf'][0] + self.loca[g]
        if self.loca[g] == self.loca[g + 1]: return [], [], None
        n = struct.unpack('>h', d[o:o + 2])[0]; p = o + 10
        if n < 0:
            c = []
            while True:
                f, sub = struct.unpack('>2H', d[p:p + 4]); p += 4
                if f & 1: a, b = struct.unpack('>2h', d[p:p + 4]); p += 4
                else: a, b = struct.unpack('>2b', d[p:p + 2]); p += 2
                m = [1., 0., 0., 1.]; assert f & 2
                if f & 8: s = struct.unpack('>h', d[p:p + 2])[0] / 16384; p += 2; m = [s, 0., 0., s]
                elif f & 0x40: s = struct.unpack('>2h', d[p:p + 4]); p += 4; m = [s[0] / 16384, 0., 0., s[1] / 16384]
                elif f & 0x80: s = struct.unpack('>4h', d[p:p + 8]); p += 8; m = [v / 16384 for v in s]
                c.append((sub, a, b, m))
                if not f & 0x20: return [], [], c
        ends = struct.unpack('>%dH' % n, d[p:p + 2 * n]); p += 2 * n; p += 2 + struct.unpack('>H', d[p:p + 2])[0]; N = ends[-1] + 1; fl = []
        while len(fl) < N:
            f = d[p]; p += 1; fl.append(f)
            if f & 8: fl += [f] * d[p]; p += 1
        xy = []
        for short, same in ((2, 16), (4, 32)):
            v, out = 0, []
            for f in fl:
                if f & short: v += d[p] if f & same else -d[p]; p += 1
                elif not f & same: v += struct.unpack('>h', d[p:p + 2])[0]; p += 2
                out.append(v)
            xy.append(out)
        return list(ends), [(x, y, f & 1) for x, y, f in zip(*xy, fl)], None

    def _points(self, p):
        d = self.d; n = d[p]; p += 1
        if n == 0: return None, p
        if n & 0x80: n = (n & 0x7F) << 8 | d[p]; p += 1
        out, v = [], 0
        while len(out) < n:
            c = d[p]; p += 1
            for _ in range((c & 0x7F) + 1):
                if c & 0x80: v += struct.unpack('>H', d[p:p + 2])[0]; p += 2
                else: v += d[p]; p += 1
                out.append(v)
        return out, p

    def _deltas(self, p, n):
        d, out = self.d, []
        while len(out) < n:
            c = d[p]; p += 1; k = (c & 0x3F) + 1
            if c & 0x80: out += [0] * k
            elif c & 0x40: out += struct.unpack('>%dh' % k, d[p:p + 2 * k]); p += 2 * k
            else: out += struct.unpack('>%db' % k, d[p:p + k]); p += k
        return out, p

    def moves(self, g, v, xy, ends):                                              # how far each point (and the four phantom ones) moves
        N = len(xy) + 4; dx, dy = [0.] * N, [0.] * N; o, size = self.gvar[g]
        if size == 0: return dx, dy
        d = self.d; cnt, off = struct.unpack('>2H', d[o:o + 4]); p = o + 4; q = o + off; shared = None
        if cnt & 0x8000: shared, q = self._points(q)
        for _ in range(cnt & 0x0FFF):
            size, idx = struct.unpack('>2H', d[p:p + 4]); p += 4
            if idx & 0x8000: peak = struct.unpack('>h', d[p:p + 2])[0] / 16384; p += 2
            else: peak = self.shared[idx & 0x0FFF]
            lo, hi = min(0., peak), max(0., peak)
            if idx & 0x4000: lo, hi = (s / 16384 for s in struct.unpack('>2h', d[p:p + 4])); p += 4
            r = q; q += size
            s = 1. if v == peak or peak == 0 else 0. if v <= lo or v >= hi else (v - lo) / (peak - lo) if v < peak else (hi - v) / (hi - peak)
            if s == 0: continue
            pts = shared
            if idx & 0x2000: pts, r = self._points(r)
            n = N if pts is None else len(pts); X, r = self._deltas(r, n); Y, r = self._deltas(r, n)
            if pts is None:
                for i in range(N): dx[i] += s * X[i]; dy[i] += s * Y[i]
                continue
            for D, dst, ax in ((dict(zip(pts, X)), dx, 0), (dict(zip(pts, Y)), dy, 1)):
                for i in range(N - 4, N): dst[i] += s * D.get(i, 0)
                a = 0
                for e in ends:                                                    # untouched points follow their neighbours
                    got = [i for i in range(a, e + 1) if i in D]
                    for k, i in enumerate(got):
                        j = got[(k + 1) % len(got)]; dst[i] += s * D[i]; t = i + 1 if i < e else a
                        while t != j:
                            c, c0, c1, d0, d1 = xy[t][ax], xy[i][ax], xy[j][ax], D[i], D[j]
                            if c0 > c1: c0, c1, d0, d1 = c1, c0, d1, d0
                            dst[t] += s * ((d0 if d0 == d1 else 0) if c0 == c1 else d0 if c <= c0 else d1 if c >= c1 else d0 + (d1 - d0) * (c - c0) / (c1 - c0))
                            t = t + 1 if t < e else a
                    a = e + 1
                if not ends:
                    for i in range(N - 4): dst[i] += s * D.get(i, 0)              # components
        return dx, dy

    def outline(self, g, v):
        ends, pts, comp = self.raw(g)
        if comp is None:
            dx, dy = self.moves(g, v, pts, ends); N = len(pts)                    # phantom point N is the origin
            return ends, [(x + dx[i] - dx[N], y + dy[i], on) for i, (x, y, on) in enumerate(pts)]
        dx, dy = self.moves(g, v, comp, []); E, P = [], []
        for i, (sub, a, b, m) in enumerate(comp):
            e, p = self.outline(sub, v); E += [k + len(P) for k in e]; a += dx[i]; b += dy[i]
            P += [(m[0] * x + m[2] * y + a, m[1] * x + m[3] * y + b, on) for x, y, on in p]
        return E, P


def packed(ends, pts):
    if not pts: return b'', (0, 0, 0, 0)
    P = [(round(x), round(y), on) for x, y, on in pts]; xs, ys = [p[0] for p in P], [p[1] for p in P]; box = (min(xs), min(ys), max(xs), max(ys)); fl, X, Y = [], b'', b''; px = py = 0
    for i, (x, y, on) in enumerate(P):
        f = 1 if on else 0
        if i == 0: f |= 0x40                                                      # overlapping contours: fill them as one
        for v, short, same, ax in ((x - px, 2, 16, 0), (y - py, 4, 32, 1)):
            b = b''
            if v == 0: f |= same
            elif -256 < v < 256: f |= short | (same if v > 0 else 0); b = bytes((abs(v),))
            else: b = struct.pack('>h', v)
            if ax: Y += b
            else: X += b
        fl.append(f); px, py = x, y
    F = b''; i = 0
    while i < len(fl):
        k = 1
        while i + k < len(fl) and fl[i + k] == fl[i] and k < 256: k += 1
        F += bytes((fl[i] | 8, k - 1)) if k > 2 else bytes((fl[i],)) * k; i += k
    b = struct.pack('>5h', len(ends), *box) + struct.pack('>%dH' % len(ends), *ends) + b'\0\0' + F + X + Y
    return b + b'\0' * (-len(b) % 4), box


def build(font, style, weight, chars):
    v = font.at(weight); W = font.widths(v); codes = sorted(c for c in {ord(c) for c in chars} if c in font.cmap); missing = sorted({ord(c) for c in chars} - set(codes))
    glyf, loca, hm, boxes = b'', [0], [], []; order = [None] + codes
    parts = []; size = 0; mp = mc = 0
    for c in order:
        g = 0 if c is None else font.cmap[c]; e, p = font.outline(g, v); b, box = packed(e, p); parts.append(b); size += len(b); loca.append(size); hm.append((round(W[g]), box[0])); mp = max(mp, len(p)); mc = max(mc, len(e))
        if p: boxes.append(box)
    n = len(order); B = (min(b[0] for b in boxes), min(b[1] for b in boxes), max(b[2] for b in boxes), max(b[3] for b in boxes)); T = {}
    T['glyf'] = b''.join(parts); T['loca'] = struct.pack('>%dI' % (n + 1), *loca); T['hmtx'] = b''.join(struct.pack('>Hh', *h) for h in hm)
    T['head'] = struct.pack('>IIIIHHqqhhhhHHhhh', 0x10000, 0x10000, 0, 0x5F0F3CF5, 3, font.upem, 3840000000, 3840000000, *B, 0, 6, 2, 1, 0)
    T['hhea'] = struct.pack('>IhhhHhhhhhhhhhhhH', 0x10000, ASCENT, -DESCENT, 0, max(h[0] for h in hm), min(h[1] for h in hm), 0, B[2], 1, 0, 0, 0, 0, 0, 0, 0, n)
    T['maxp'] = struct.pack('>IHHHHHHHHHHHHHH', 0x10000, n, mp, mc, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0)
    T['OS/2'] = struct.pack('>HhHHHhhhhhhhhhhh10sIIII4sHHHhhhHHIIhhHHH', 4, 560, weight, 5, 0, 650, 600, 0, 75, 650, 600, 0, 350, 50, 325, 0, bytes(10), 1, 1 << 24, 0, 0, b'LUCF', 0x40, codes[0], min(codes[-1], 0xFFFF),
                             ASCENT, -DESCENT, 0, ASCENT, DESCENT, 1 | (1 << 19), 0, 543, 733, 0, 32, 2)
    S = [(0, '\u00a9 2014-2021 Adobe (http://www.adobe.com/), with Reserved Font Name \'Source\'. Subset of Noto Sans KR.'), (1, NAME if weight == 400 else NAME + ' ' + style), (2, 'Regular'), (3, 'LucidFieldSans-%s 2.004' % style),
         (4, NAME + ' ' + style), (5, 'Version 2.004'), (6, 'LucidFieldSans-' + style), (13, 'This Font Software is licensed under the SIL Open Font License, Version 1.1.'), (14, 'http://scripts.sil.org/OFL'), (16, NAME), (17, style)]
    body, rec = b'', b''
    for i, s in S: s = s.encode('utf-16-be'); rec += struct.pack('>6H', 3, 1, 0x409, i, len(s), len(body)); body += s
    T['name'] = struct.pack('>3H', 0, len(S), 6 + len(rec)) + rec + body; T['post'] = struct.pack('>IihhIIIII', 0x30000, 0, -100, 50, 0, 0, 0, 0, 0)
    seg = []
    for g, c in enumerate(codes, 1):
        if seg and seg[-1][1] == c - 1 and seg[-1][2] + c - seg[-1][0] == g: seg[-1][1] = c
        else: seg.append([c, c, g])
    seg.append([0xFFFF, 0xFFFF, 0]); k = len(seg); r = 1
    while 2 * r <= k: r *= 2
    sub = struct.pack('>7H', 4, 16 + 8 * k, 0, 2 * k, 2 * r, r.bit_length() - 1, 2 * k - 2 * r) + b''.join(struct.pack('>H', s[1]) for s in seg) + b'\0\0' + b''.join(struct.pack('>H', s[0]) for s in seg)
    sub += b''.join(struct.pack('>H', (s[2] - s[0] if s[0] != 0xFFFF else 1) & 0xFFFF) for s in seg) + bytes(2 * k)
    T['cmap'] = struct.pack('>HHHHI', 0, 1, 3, 1, 12) + sub; T['gasp'] = struct.pack('>4H', 1, 1, 0xFFFF, 0x000F)
    chk = lambda b: sum(struct.unpack('>%dI' % ((len(b) + 3) // 4), b + b'\0' * (-len(b) % 4))) & 0xFFFFFFFF
    m = len(T); r = 1
    while 2 * r <= m: r *= 2
    head = struct.pack('>IHHHH', 0x10000, m, 16 * r, r.bit_length() - 1, 16 * m - 16 * r); pos = 12 + 16 * m; dirs, data = b'', b''; ho = 0
    for t in sorted(T):
        if t == 'head': ho = pos + len(data)
        dirs += struct.pack('>4sIII', t.encode(), chk(T[t]), pos + len(data), len(T[t])); data += T[t] + b'\0' * (-len(T[t]) % 4)
    out = bytearray(head + dirs + data); out[ho + 8:ho + 12] = struct.pack('>I', (0xB1B0AFBA - chk(bytes(out))) & 0xFFFFFFFF)
    return bytes(out), n, missing


if __name__ == '__main__':
    font = VariableFont(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.environ.get('WINDIR', 'C:/Windows'), 'Fonts', 'NotoSansKR-VF.ttf')); to = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'assets')
    for style, weight, chars in OUT:
        b, n, missing = build(font, style, weight, chars); p = os.path.join(to, 'LucidFieldSans-%s.ttf' % style); open(p, 'wb').write(b); print('%s: %d glyphs, %d KB%s' % (os.path.basename(p), n, len(b) // 1024, ', missing ' + ' '.join('%04X' % c for c in missing) if missing else ''))
