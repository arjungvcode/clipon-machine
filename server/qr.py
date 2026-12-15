"""Minimal QR Code generator: byte mode, error correction level M, versions 1-10 (up to 213
bytes). Standard library only. Returns an SVG string so a label can be printed from the
browser. Written from the ISO/IEC 18004 algorithm; test_qr.py decodes the output with OpenCV
when it is installed (it is not needed to run the server)."""

# version -> (EC codewords per block, [(blocks, data codewords per block), ...]), level M
_M = {
    1: (10, [(1, 16)]), 2: (16, [(1, 28)]), 3: (26, [(1, 44)]), 4: (18, [(2, 32)]),
    5: (24, [(2, 43)]), 6: (16, [(4, 27)]), 7: (18, [(4, 31)]), 8: (22, [(2, 38), (2, 39)]),
    9: (22, [(3, 36), (2, 37)]), 10: (26, [(4, 43), (1, 44)]),
}
_ALIGN = {1: [], 2: [6, 18], 3: [6, 22], 4: [6, 26], 5: [6, 30], 6: [6, 34], 7: [6, 22, 38],
          8: [6, 24, 42], 9: [6, 26, 46], 10: [6, 28, 50]}
MAX_BYTES = 213


def _gf_tables():
    exp, log = [0] * 512, [0] * 256
    x = 1
    for i in range(255):
        exp[i], log[x] = x, i
        x <<= 1
        if x & 0x100:
            x ^= 0x11D
    for i in range(255, 512):
        exp[i] = exp[i - 255]
    return exp, log


_EXP, _LOG = _gf_tables()


def _mul(a, b):
    return 0 if a == 0 or b == 0 else _EXP[_LOG[a] + _LOG[b]]


def _rs_generator(degree):
    poly = [1]
    for i in range(degree):
        nxt = [0] * (len(poly) + 1)
        for j, c in enumerate(poly):
            nxt[j] ^= c
            nxt[j + 1] ^= _mul(c, _EXP[i])
        poly = nxt
    return poly


def rs_remainder(data, degree):
    """Reed-Solomon parity bytes for `data` (list of ints)."""
    gen = _rs_generator(degree)
    rem = [0] * degree
    for b in data:
        factor = b ^ rem[0]
        rem = rem[1:] + [0]
        if factor:
            for i in range(degree):
                rem[i] ^= _mul(gen[i + 1], factor)
    return rem


def _bch(value, poly, bits_total, data_bits):
    v = value << (bits_total - data_bits)
    for i in range(data_bits - 1, -1, -1):
        if v >> (i + bits_total - data_bits) & 1:
            v ^= poly << i
    return (value << (bits_total - data_bits)) | v


def format_bits(mask):
    """15 format bits for level M (00) and the mask number."""
    return _bch((0 << 3) | mask, 0x537, 15, 5) ^ 0x5412


def version_bits(version):
    return _bch(version, 0x1F25, 18, 6)


def _data_codewords(version):
    return sum(n * k for n, k in _M[version][1])


def _pick_version(n_bytes):
    for v in range(1, 11):
        if 4 + (8 if v <= 9 else 16) + 8 * n_bytes <= _data_codewords(v) * 8:
            return v
    raise ValueError(f"too long for this QR encoder ({n_bytes} bytes, max {MAX_BYTES})")


def _bytes_to_codewords(data, version):
    bits = []

    def put(value, n):
        bits.extend((value >> i) & 1 for i in range(n - 1, -1, -1))

    put(0b0100, 4)
    put(len(data), 8 if version <= 9 else 16)
    for b in data:
        put(b, 8)
    cap = _data_codewords(version) * 8
    put(0, min(4, cap - len(bits)))
    while len(bits) % 8:
        bits.append(0)
    words = [int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8)]
    pad = (0xEC, 0x11)
    i = 0
    while len(words) < _data_codewords(version):
        words.append(pad[i % 2])
        i += 1
    return words


def _interleave(words, version):
    ec_len, groups = _M[version]
    blocks, pos = [], 0
    for count, size in groups:
        for _ in range(count):
            blocks.append(words[pos:pos + size])
            pos += size
    ecs = [rs_remainder(b, ec_len) for b in blocks]
    out = []
    for i in range(max(len(b) for b in blocks)):
        out.extend(b[i] for b in blocks if i < len(b))
    for i in range(ec_len):
        out.extend(e[i] for e in ecs)
    return out


class _Grid:
    def __init__(self, version):
        self.n = 17 + 4 * version
        self.v = version
        self.m = [[False] * self.n for _ in range(self.n)]
        self.fn = [[False] * self.n for _ in range(self.n)]
        self._patterns()

    def _set(self, x, y, dark):
        self.m[y][x] = dark
        self.fn[y][x] = True

    def _patterns(self):
        n = self.n
        for i in range(n):  # timing
            self._set(6, i, i % 2 == 0)
            self._set(i, 6, i % 2 == 0)
        for cx, cy in ((3, 3), (n - 4, 3), (3, n - 4)):  # finders with separators
            for dy in range(-4, 5):
                for dx in range(-4, 5):
                    x, y = cx + dx, cy + dy
                    if 0 <= x < n and 0 <= y < n:
                        d = max(abs(dx), abs(dy))
                        self._set(x, y, d not in (2, 4))
        pos = _ALIGN[self.v]
        for i, cy in enumerate(pos):
            for j, cx in enumerate(pos):
                if (i == 0 and j == 0) or (i == 0 and j == len(pos) - 1) or (i == len(pos) - 1 and j == 0):
                    continue
                for dy in range(-2, 3):
                    for dx in range(-2, 3):
                        self._set(cx + dx, cy + dy, max(abs(dx), abs(dy)) != 1)
        self.draw_format(0)  # reserve
        if self.v >= 7:
            bits = version_bits(self.v)
            for i in range(18):
                bit = bits >> i & 1 == 1
                a, b = n - 11 + i % 3, i // 3
                self._set(a, b, bit)
                self._set(b, a, bit)

    def draw_format(self, mask):
        bits = format_bits(mask)
        n = self.n
        for i in range(6):
            self._set(8, i, bits >> i & 1 == 1)
        self._set(8, 7, bits >> 6 & 1 == 1)
        self._set(8, 8, bits >> 7 & 1 == 1)
        self._set(7, 8, bits >> 8 & 1 == 1)
        for i in range(9, 15):
            self._set(14 - i, 8, bits >> i & 1 == 1)
        for i in range(8):
            self._set(n - 1 - i, 8, bits >> i & 1 == 1)
        for i in range(8, 15):
            self._set(8, n - 15 + i, bits >> i & 1 == 1)
        self._set(8, n - 8, True)  # the always-dark module

    def place(self, codewords):
        bits = [(w >> i) & 1 for w in codewords for i in range(7, -1, -1)]
        n, k = self.n, 0
        x = n - 1
        while x > 0:
            if x == 6:
                x -= 1
            for vert in range(n):
                for j in range(2):
                    xx = x - j
                    up = ((x + 1) & 2) == 0
                    yy = n - 1 - vert if up else vert
                    if not self.fn[yy][xx] and k < len(bits):
                        self.m[yy][xx] = bits[k] == 1
                        k += 1
            x -= 2


_MASKS = (
    lambda x, y: (x + y) % 2 == 0, lambda x, y: y % 2 == 0, lambda x, y: x % 3 == 0,
    lambda x, y: (x + y) % 3 == 0, lambda x, y: (x // 3 + y // 2) % 2 == 0,
    lambda x, y: x * y % 2 + x * y % 3 == 0, lambda x, y: (x * y % 2 + x * y % 3) % 2 == 0,
    lambda x, y: ((x + y) % 2 + x * y % 3) % 2 == 0,
)


def _penalty(m):
    n = len(m)
    score = 0
    for lines in (m, [list(c) for c in zip(*m)]):
        for row in lines:
            run, prev = 1, row[0]
            for c in row[1:]:
                if c == prev:
                    run += 1
                else:
                    score += run - 2 if run >= 5 else 0
                    run, prev = 1, c
            score += run - 2 if run >= 5 else 0
            s = "".join("1" if c else "0" for c in row)
            score += 40 * (s.count("10111010000") + s.count("00001011101"))
    for y in range(n - 1):
        for x in range(n - 1):
            if m[y][x] == m[y][x + 1] == m[y + 1][x] == m[y + 1][x + 1]:
                score += 3
    dark = sum(sum(r) for r in m)
    score += 10 * (abs(dark * 20 - n * n * 10) // (n * n))
    return score


def encode(text):
    """Returns the module matrix (list of rows of bools) for `text`."""
    data = text.encode("utf-8")
    if len(data) > MAX_BYTES:
        raise ValueError(f"too long for this QR encoder ({len(data)} bytes, max {MAX_BYTES})")
    version = _pick_version(len(data))
    codewords = _interleave(_bytes_to_codewords(data, version), version)
    best = None
    for mask in range(8):
        g = _Grid(version)
        g.place(codewords)
        for y in range(g.n):
            for x in range(g.n):
                if not g.fn[y][x] and _MASKS[mask](x, y):
                    g.m[y][x] = not g.m[y][x]
        g.draw_format(mask)
        p = _penalty(g.m)
        if best is None or p < best[0]:
            best = (p, g.m)
    return best[1]


def to_svg(text, scale=6, quiet=4, dark="#000", light="#fff"):
    m = encode(text)
    n = len(m)
    size = (n + 2 * quiet) * scale
    cells = []
    for y, row in enumerate(m):
        x = 0
        while x < n:  # merge horizontal runs
            if row[x]:
                x0 = x
                while x < n and row[x]:
                    x += 1
                cells.append(f"M{(x0 + quiet) * scale} {(y + quiet) * scale}h{(x - x0) * scale}v{scale}h-{(x - x0) * scale}z")
            else:
                x += 1
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {size} {size}" width="{size}" '
            f'height="{size}" role="img" aria-label="QR code"><rect width="{size}" height="{size}" '
            f'fill="{light}"/><path d="{"".join(cells)}" fill="{dark}"/></svg>')
