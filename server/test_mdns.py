"""Run from the server folder:  python3 -m unittest -v"""
import struct
import unittest

import mdns


def query(name, qtype=12, qclass=1, flags=0):
    return struct.pack(">HHHHHH", 0, flags, 1, 0, 0, 0) + mdns.encode_name(name) + struct.pack(">HH", qtype, qclass)


def parse_records(data):
    """[(name, type, rdata_start, rdata)] of every answer and additional record."""
    _id, flags, qd, an, ns, ar = struct.unpack(">HHHHHH", data[:12])
    pos, out = 12, []
    for _ in range(an + ns + ar):
        name, pos = mdns.decode_name(data, pos)
        rtype, rclass, ttl, rdlen = struct.unpack(">HHIH", data[pos:pos + 10])
        pos += 10
        out.append((name, rtype, rclass, ttl, data[pos:pos + rdlen], pos))
        pos += rdlen
    return flags, an, ar, out


class Packets(unittest.TestCase):
    def test_name_bytes(self):
        self.assertEqual(mdns.encode_name("_clipon._tcp.local"),
                         b"\x07_clipon\x04_tcp\x05local\x00")
        self.assertEqual(mdns.decode_name(b"\x03abc\x05local\x00", 0), ("abc.local", 11))
        with self.assertRaises(ValueError):
            mdns.encode_name("a" * 64 + ".local")
        with self.assertRaises(ValueError):
            mdns.decode_name(b"\xc0\x00", 0)             # a pointer to itself

    def test_service_query_gets_ptr_srv_txt_a(self):
        r = mdns.Responder("clipon-server", "192.168.1.20", 8000)
        data = r.answer(query("_clipon._tcp.local"))
        flags, an, ar, rr = parse_records(data)
        self.assertEqual(flags, 0x8400)
        self.assertEqual((an, ar), (1, 3))
        by_type = {t: (name, rdata) for name, t, _, _, rdata, _ in rr}
        self.assertEqual(rr[0][0], "_clipon._tcp.local")
        self.assertEqual(mdns.decode_name(by_type[12][1], 0)[0], "clipon-server._clipon._tcp.local")
        srv = by_type[33][1]
        self.assertEqual(struct.unpack(">HHH", srv[:6]), (0, 0, 8000))
        self.assertEqual(mdns.decode_name(srv, 6)[0], "clipon-server.local")
        self.assertIn(b"\x13path=/api/telemetry", by_type[16][1])
        self.assertEqual(by_type[1][1], bytes([192, 168, 1, 20]))
        self.assertTrue(all(c & 0x8000 for _, t, c, _, _, _ in rr if t != 12))   # unique records: cache flush
        self.assertTrue(all(ttl == 120 for _, _, _, ttl, _, _ in rr))

    def test_host_query_gets_only_the_address(self):
        r = mdns.Responder("clipon-server", "10.0.0.7", 8000)
        flags, an, ar, rr = parse_records(r.answer(query("Clipon-Server.local", 1)))
        self.assertEqual((an, ar, rr[0][1], rr[0][4]), (1, 0, 1, bytes([10, 0, 0, 7])))

    def test_instance_srv_query(self):
        r = mdns.Responder("clipon-server", "10.0.0.7", 8000)
        flags, an, ar, rr = parse_records(r.answer(query("clipon-server._clipon._tcp.local", 33)))
        self.assertEqual([t for _, t, *_ in rr], [33, 16, 1])
        self.assertEqual(an, 2)

    def test_ignores_everything_else(self):
        r = mdns.Responder("clipon-server", "10.0.0.7", 8000)
        self.assertIsNone(r.answer(query("_http._tcp.local")))
        self.assertIsNone(r.answer(query("other.local", 1)))
        self.assertIsNone(r.answer(query("_clipon._tcp.local", flags=0x8400)))   # someone else's response
        self.assertIsNone(r.answer(b""))
        self.assertIsNone(r.answer(b"\x00" * 12 + b"\xff"))
        self.assertIsNone(r.answer(struct.pack(">HHHHHH", 0, 0, 1, 0, 0, 0) + b"\x05ab"))   # truncated

    def test_compressed_question_is_understood(self):
        # two questions, the second uses a pointer back to "local"
        pkt = struct.pack(">HHHHHH", 0, 0, 2, 0, 0, 0)
        pkt += mdns.encode_name("_clipon._tcp.local") + struct.pack(">HH", 12, 1)
        pkt += b"\x04host\xc0" + bytes([12 + 13]) + struct.pack(">HH", 1, 1)
        names = [q[0] for q in mdns.parse_questions(pkt)]
        self.assertEqual(names, ["_clipon._tcp.local", "host.local"])


if __name__ == "__main__":
    unittest.main()
