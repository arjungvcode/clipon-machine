"""Run from the server folder:  python3 -m unittest -v"""
import random
import unittest

import qr

try:
    import cv2
    import numpy as np
except ImportError:      # OpenCV is only a test-time convenience, never needed to run the server
    cv2 = None


class Structure(unittest.TestCase):
    def test_reed_solomon_known_vector(self):
        # ISO 18004 annex I: "01234567" at version 1-M gives these 10 error-correction bytes.
        data = [0x10, 0x20, 0x0C, 0x56, 0x61, 0x80, 0xEC, 0x11, 0xEC, 0x11, 0xEC, 0x11, 0xEC, 0x11, 0xEC, 0x11]
        self.assertEqual(qr.rs_remainder(data, 10), [0xA5, 0x24, 0xD4, 0xC1, 0xED, 0x36, 0xC7, 0x87, 0x2C, 0x55])

    def test_format_and_version_bits(self):
        self.assertEqual(qr.format_bits(0), 0b101010000010010)     # level M, mask 0
        self.assertEqual(qr.format_bits(5), 0b100000011001110)
        self.assertEqual(qr.version_bits(7), 0b000111110010010100)
        self.assertEqual(qr.version_bits(10), 0b001010010011010011)

    def test_sizes_and_finder_patterns(self):
        for text, version in (("a" * 14, 1), ("a" * 15, 2), ("a" * 62, 4), ("a" * 106, 6), ("a" * 213, 10)):
            m = qr.encode(text)
            self.assertEqual(len(m), 17 + 4 * version, text[:3] + str(len(text)))
            n = len(m)
            for cx, cy in ((3, 3), (n - 4, 3), (3, n - 4)):    # the three 7x7 finder squares
                self.assertTrue(m[cy][cx] and not m[cy][cx + 2] and m[cy][cx + 3])
        with self.assertRaises(ValueError):
            qr.encode("a" * 214)

    def test_svg(self):
        svg = qr.to_svg("http://x/m/a?t=1")
        self.assertTrue(svg.startswith("<svg") and svg.endswith("</svg>") and "<path" in svg)


@unittest.skipIf(cv2 is None, "OpenCV not installed: structural checks only")
class Decoded(unittest.TestCase):
    def decode(self, text):
        m = qr.encode(text)
        n, sc, q = len(m), 8, 4
        img = np.full(((n + 2 * q) * sc,) * 2, 255, np.uint8)
        for y in range(n):
            for x in range(n):
                if m[y][x]:
                    img[(y + q) * sc:(y + q + 1) * sc, (x + q) * sc:(x + q + 1) * sc] = 0
        for det in (cv2.QRCodeDetector(), cv2.QRCodeDetectorAruco()):
            val, _, _ = det.detectAndDecode(img)
            if val == text:
                return val
        return val

    def test_labels_decode(self):
        rng = random.Random(4)
        urls = ["http://192.168.1.20:8000/m/press-02?t=" + "".join(rng.choice("0123456789abcdef") for _ in range(20))]
        for n in (1, 14, 15, 26, 27, 44, 63, 85, 107, 123, 153, 181, 213):
            urls.append("".join(rng.choice("abcdefghijklmnopqrstuvwxyz0123456789:/.?=-_") for _ in range(n)))
        for u in urls:
            self.assertEqual(self.decode(u), u, len(u))


if __name__ == "__main__":
    unittest.main()
