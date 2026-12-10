"""IPv4 rules for the mobile interface in a table of ip_tables, set through its socket options without the program
iptables (the kernel of the Tron has the mangle table and the matches tcp, udp and icmp, but no connection tracking).

The rules keep anything from opening a connection to the mower over the interface: TCP only with ACK or RST (an
answer; SYN, FIN, NULL and Xmas probes are dropped), UDP only as an answer of DNS, NTP or DHCP to a port the kernel
hands out for outgoing sockets (nothing listens there), ICMP only as echo reply, unreachable or time exceeded; every
other protocol is dropped. Fragments are put together before this hook and then checked like any packet. The table
belongs to this service: rules of an older version for the same interface are replaced, a table with rules of
someone else is left alone and counts as no protection.

Layouts of the structures as in linux/netfilter_ipv4/ip_tables.h and linux/netfilter/x_tables.h for a 64-bit kernel
with a 64-bit user space.
"""
import ctypes
import re
import socket
import struct

SOL_IP = 0
SO_SET_REPLACE = 64
SO_GET_INFO = 64
SO_GET_ENTRIES = 65
# Hooks: prerouting, input, forward, output, postrouting.
INPUT, FORWARD = 1, 2
VALID_HOOKS = {"mangle": 0b11111, "filter": 0b01110}
ACCEPT, DROP = -2, -1
TCP, UDP, ICMP = 6, 17, 1
RST, ACK = 0x04, 0x10
# Outgoing sockets get ports from here up; below lie the services of the mower (5353, 8189, ...).
EPHEMERAL_LOW = 32768
ENTRY = 112
INFO = 84
GET_ENTRIES = 40
REPLACE = 96
INTERFACE = re.compile(r"[a-z][a-z0-9]{0,14}")
# Sources whose answers come in over UDP: DNS, NTP, DHCP (server port 67 to the client port 68).
UDP_ANSWERS = (53, 123)
ICMP_TYPES = (0, 3, 11)


class Unavailable(Exception):
    """No ip_tables, no such table or no right to change it."""


class Foreign(Exception):
    """The table holds rules that are not those of this service."""


def _align(size):
    return (size + 7) & ~7


def _match(name, data):
    size = _align(32 + len(data))
    return struct.pack("<H29sB", size, name.encode(), 0) + data + bytes(size - 32 - len(data))


def _standard(verdict):
    return struct.pack("<H29sBi", 40, b"", 0, verdict) + bytes(4)


def _error(name):
    return struct.pack("<H29sB30s", 64, b"ERROR", 0, name.encode()) + bytes(2)


def _entry(target, matches=b"", interface=None, proto=0, flags=0):
    name = (interface or "").encode()
    mask = b"\xff" * (len(name) + 1) if interface else b""
    ip = struct.pack("<16x16s16s16s16sHBB", name, b"", mask, b"", proto, flags, 0)
    start = ENTRY + len(matches)
    return ip + struct.pack("<IHHI16x", 0, start, start + len(target), 0) + matches + target


def _tcp(flag_mask, flag_cmp):
    return _match("tcp", struct.pack("<HHHHBBBB", 0, 0xFFFF, 0, 0xFFFF, 0, flag_mask, flag_cmp, 0))


def _udp(sports, dports):
    return _match("udp", struct.pack("<HHHHBx", *sports, *dports, 0))


def _icmp(kind):
    return _match("icmp", struct.pack("<BBBB", kind, 0, 0xFF, 0))


def rules(net, ports):
    """{hook: [entry]} for the interface net; ports: the range of the kernel for outgoing sockets."""
    if not INTERFACE.fullmatch(net):
        raise ValueError(net)
    low, high = ports
    if not EPHEMERAL_LOW <= low <= high <= 65535:
        raise ValueError(ports)
    accept, drop = _standard(ACCEPT), _standard(DROP)
    entries = [_entry(drop, _tcp(ACK | RST, 0), net, TCP),
               _entry(accept, _tcp(0, 0), net, TCP)]
    entries += [_entry(accept, _udp((port, port), (low, high)), net, UDP) for port in UDP_ANSWERS]
    entries.append(_entry(accept, _udp((67, 67), (68, 68)), net, UDP))
    entries += [_entry(accept, _icmp(kind), net, ICMP) for kind in ICMP_TYPES]
    entries.append(_entry(drop, interface=net))
    return {INPUT: entries, FORWARD: [_entry(drop, interface=net)]}


def build(table, chains):
    """(hook_entry, underflow, number of entries, entries) of a whole table with the given rules before the policy
    ACCEPT of each built-in chain."""
    valid = VALID_HOOKS[table]
    hook_entry, underflow = [0] * 5, [0] * 5
    blob, count = b"", 0
    for hook in range(5):
        if not valid >> hook & 1:
            continue
        hook_entry[hook] = len(blob)
        for entry in chains.get(hook, []):
            blob += entry
            count += 1
        underflow[hook] = len(blob)
        blob += _entry(_standard(ACCEPT))
        count += 1
    blob += _entry(_error("ERROR"))
    return hook_entry, underflow, count + 1, blob


def _walk(blob):
    """(offset, entry) of each entry."""
    offset = 0
    while offset < len(blob):
        next_offset = struct.unpack_from("<H", blob, offset + 90)[0]
        if next_offset < ENTRY or offset + next_offset > len(blob):
            raise ValueError("broken entry")
        yield offset, blob[offset:offset + next_offset]
        offset += next_offset


def own(blob, net):
    """Whether a table holds only rules of this service for net: every rule on that interface, policies ACCEPT."""
    unconditional = bytes(84)
    name = net.encode().ljust(16, b"\0")
    for _, entry in _walk(blob):
        target = struct.unpack_from("<H", entry, 88)[0]
        kind = entry[target + 2:target + 31].rstrip(b"\0")
        if kind == b"ERROR":
            continue
        if entry[:84] == unconditional:
            if kind != b"" or struct.unpack_from("<i", entry, target + 32)[0] != ACCEPT:
                return False
        elif entry[16:32] != name:
            return False
    return True


def normalized(blob):
    """The entries without what the kernel fills in itself (counters and the chain marks)."""
    out = bytearray(blob)
    for offset, _ in _walk(blob):
        out[offset + 92:offset + ENTRY] = bytes(ENTRY - 92)
    return bytes(out)


class Socket:
    """The socket options of ip_tables on a raw socket."""

    def __init__(self):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_RAW, socket.IPPROTO_RAW)
        except PermissionError as error:
            raise Unavailable(f"no raw socket: {error}") from None
        self.libc = ctypes.CDLL(None, use_errno=True)

    def close(self):
        self.sock.close()

    def get(self, option, request, size):
        buf = ctypes.create_string_buffer(request, max(size, len(request)))
        length = ctypes.c_uint32(len(buf))
        if self.libc.getsockopt(self.sock.fileno(), SOL_IP, option, buf, ctypes.byref(length)) != 0:
            raise OSError(ctypes.get_errno(), "getsockopt")
        return buf.raw[:length.value]

    def set(self, option, data):
        self.sock.setsockopt(SOL_IP, option, data)


class Table:
    def __init__(self, name="mangle", opener=Socket):
        if name not in VALID_HOOKS:
            raise ValueError(name)
        self.name, self.opener = name, opener

    def _info(self, sock):
        try:
            raw = sock.get(SO_GET_INFO, self.name.encode().ljust(32, b"\0"), INFO)
        except OSError as error:
            raise Unavailable(f"no table {self.name}: {error.strerror or error}") from None
        valid, *rest = struct.unpack_from("<I5I5III", raw, 32)
        return valid, rest[10], rest[11]

    def entries(self, sock):
        valid, count, size = self._info(sock)
        if valid != VALID_HOOKS[self.name]:
            raise Unavailable(f"table {self.name} has hooks {valid:#x}")
        raw = sock.get(SO_GET_ENTRIES, struct.pack("<32sI4x", self.name.encode(), size), GET_ENTRIES + size)
        return count, raw[GET_ENTRIES:GET_ENTRIES + size]

    def hold(self, net, ports):
        """Loads the rules for the interface net (rules()) unless they are there already; True when it loaded them.
        Raises Unavailable, Foreign or ValueError."""
        hook_entry, underflow, count, blob = build(self.name, rules(net, ports))
        sock = self.opener()
        try:
            current_count, current = self.entries(sock)
            if normalized(current) == normalized(blob):
                return False
            try:
                mine = own(current, net)
            except ValueError:
                mine = False
            if not mine:
                raise Foreign(f"table {self.name} holds other rules")
            counters = ctypes.create_string_buffer(16 * current_count)
            head = struct.pack("<32sIII5I5IIQ", self.name.encode(), VALID_HOOKS[self.name], count, len(blob),
                               *hook_entry, *underflow, current_count, ctypes.addressof(counters))
            try:
                sock.set(SO_SET_REPLACE, head + blob)
            except OSError as error:
                raise Unavailable(f"rules refused: {error.strerror or error}") from None
            if normalized(self.entries(sock)[1]) != normalized(blob):
                raise Unavailable("the rules read back differ")
            return True
        finally:
            sock.close()
