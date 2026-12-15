"""Tiny mDNS responder so the monitors find the server without an IP address.

The firmware setting `server auto` asks the network for the service _clipon._tcp
(Arduino ESPmDNS queryService). This answers that question with the PTR, SRV, TXT and A
records, and also answers `<host>.local` for monitors set to http://<host>.local:8000.
Standard library only. The packet code is separate from the socket so test_mdns.py can
check the bytes."""
import socket
import struct
import threading

GROUP, PORT = "224.0.0.251", 5353
SERVICE = "_clipon._tcp.local"
TYPE_A, TYPE_PTR, TYPE_TXT, TYPE_SRV, TYPE_ANY = 1, 12, 16, 33, 255
CLASS_IN, CACHE_FLUSH, TTL = 1, 0x8000, 120


def encode_name(name):
    out = b""
    for label in name.strip(".").split("."):
        raw = label.encode("utf-8")
        if not 0 < len(raw) < 64:
            raise ValueError("bad label in " + name)
        out += bytes([len(raw)]) + raw
    return out + b"\0"


def decode_name(data, pos):
    """Returns (name, position after it). Follows compression pointers (RFC 1035)."""
    labels, end, hops = [], None, 0
    while True:
        if pos >= len(data):
            raise ValueError("truncated name")
        n = data[pos]
        if n & 0xC0 == 0xC0:
            if pos + 1 >= len(data):
                raise ValueError("truncated pointer")
            if end is None:
                end = pos + 2
            pos = ((n & 0x3F) << 8) | data[pos + 1]
            hops += 1
            if hops > 10:
                raise ValueError("pointer loop")
            continue
        pos += 1
        if n == 0:
            return ".".join(labels), (end if end is not None else pos)
        labels.append(data[pos:pos + n].decode("utf-8", "replace"))
        pos += n


def parse_questions(data):
    """[(name, qtype, qclass)] of a query packet. Raises ValueError on garbage."""
    if len(data) < 12:
        raise ValueError("short packet")
    _id, flags, qd = struct.unpack(">HHH", data[:6])
    if flags & 0x8000:
        return []                      # a response, not a question
    pos, out = 12, []
    for _ in range(min(qd, 16)):
        name, pos = decode_name(data, pos)
        if pos + 4 > len(data):
            raise ValueError("truncated question")
        qtype, qclass = struct.unpack(">HH", data[pos:pos + 4])
        pos += 4
        out.append((name.lower(), qtype, qclass & 0x7FFF))
    return out


def _rr(name, rtype, rclass, rdata):
    return encode_name(name) + struct.pack(">HHIH", rtype, rclass, TTL, len(rdata)) + rdata


class Responder:
    def __init__(self, host, ip, port, txt=("path=/api/telemetry", "v=3")):
        self.host = host.lower()
        self.ip = ip
        self.port = port
        self.txt = tuple(txt)
        self.instance = f"{self.host}._clipon._tcp.local"

    def records(self):
        txt = b"".join(bytes([len(t)]) + t.encode() for t in self.txt)
        return {
            "ptr": _rr(SERVICE, TYPE_PTR, CLASS_IN, encode_name(self.instance)),
            "srv": _rr(self.instance, TYPE_SRV, CLASS_IN | CACHE_FLUSH,
                       struct.pack(">HHH", 0, 0, self.port) + encode_name(f"{self.host}.local")),
            "txt": _rr(self.instance, TYPE_TXT, CLASS_IN | CACHE_FLUSH, txt),
            "a": _rr(f"{self.host}.local", TYPE_A, CLASS_IN | CACHE_FLUSH, socket.inet_aton(self.ip)),
        }

    def answer(self, data):
        """Response packet for a query we know the answer to, else None."""
        try:
            questions = parse_questions(data)
        except ValueError:
            return None
        rr = self.records()
        want = set()
        for name, qtype, _ in questions:
            if name == SERVICE and qtype in (TYPE_PTR, TYPE_ANY):
                want |= {"ptr", "srv", "txt", "a"}
            elif name == self.instance and qtype in (TYPE_SRV, TYPE_TXT, TYPE_ANY):
                want |= {"srv", "txt", "a"}
            elif name == f"{self.host}.local" and qtype in (TYPE_A, TYPE_ANY):
                want |= {"a"}
        if not want:
            return None
        order = [k for k in ("ptr", "srv", "txt", "a") if k in want]
        answers = [rr[k] for k in order if k in ("ptr", "a") and (k == "ptr" or want == {"a"})]
        extra = [rr[k] for k in order if rr[k] not in answers]
        if not answers:                       # SRV/TXT questions: they are the answers
            answers, extra = [rr[k] for k in order if k != "a"], [rr["a"]]
        header = struct.pack(">HHHHHH", 0, 0x8400, 0, len(answers), 0, len(extra))
        return header + b"".join(answers) + b"".join(extra)


def local_ip():
    """The address other machines can reach this one on (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.0.2.1", 9))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def serve(responder, stop=None):
    """Blocking loop: join the mDNS group and answer questions."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    sock.bind(("", PORT))
    mreq = struct.pack("4s4s", socket.inet_aton(GROUP), socket.inet_aton(responder.ip))
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    sock.settimeout(1.0)
    while not (stop and stop.is_set()):
        try:
            data, _ = sock.recvfrom(1500)
        except socket.timeout:
            continue
        except OSError:
            break
        reply = responder.answer(data)
        if reply:
            sock.sendto(reply, (GROUP, PORT))


def start(host, port, ip=None):
    """Start the responder in a thread. Returns the Responder, or None if it cannot run."""
    r = Responder(host, ip or local_ip(), port)
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.close()
        t = threading.Thread(target=_guarded, args=(r,), daemon=True)
        t.start()
    except OSError:
        return None
    return r


def _guarded(r):
    try:
        serve(r)
    except OSError as ex:
        print("mDNS responder stopped:", ex, flush=True)
