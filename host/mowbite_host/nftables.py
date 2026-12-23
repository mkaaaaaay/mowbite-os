"""The rules of the host in a table of its own in nf_tables (inet mowbite), set through libnftables by the program
programs/nft_json.py, without the program nft.

Over the mobile interface nothing opens a connection to the mower: IPv4 only, TCP only with ACK or RST (an answer;
SYN, FIN, NULL and Xmas probes are dropped), UDP only as an answer of DNS, NTP or DHCP to a port the kernel hands out
for outgoing sockets (nothing listens there), ICMP only as echo reply, unreachable or time exceeded; everything else
that comes in there is dropped, and nothing from there is forwarded. Fragments are put together before the hook and
then checked like any packet.

Devices at the repeater (hotspot.py) are in the home WLAN through the mower: IPv4 between the access point and the
home WLAN, and between two devices of the access point, each only from an address the helper of the unit took for a
device; nothing over the mobile interface. While the repeater is off nothing is forwarded from or to its interface.

From the tunnel (remote.py) a device reaches over IPv4 the ports for away from home and nothing else of the mower, and
nothing is forwarded from or to it.

The table belongs to this service and is always set as a whole in one transaction: the kernel holds the old rules or
the new ones, never a part. Its rules come in parts (mobile, repeater, tunnel), each held by the thread that needs it; a
part that changes sets the whole table anew. After setting, and at every later check, it is read back and compared with
what was asked for; anything else in it is replaced. Tables of others stay as they are: a rule of theirs cannot let
through what a chain here drops.
"""
import json
import os
import re
import sys
import threading

from mowbite_host import command

FAMILY, NAME = "inet", "mowbite"
PROGRAM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "programs", "nft_json.py")
# Outgoing sockets get ports from here up; below lie the services of the mower (5353, 8189, ...).
EPHEMERAL_LOW = 32768
INTERFACE = re.compile(r"[a-z][a-z0-9]{0,14}")
# Sources whose answers come in over UDP: DNS, NTP, DHCP (server port 67 to the client port 68).
UDP_ANSWERS = (53, 123)
ICMP_TYPES = ("echo-reply", "destination-unreachable", "time-exceeded")
# Base chains, each a filter at its hook of the same name, priority 0; packets pass unless a rule drops them. A table
# holds those that have rules.
BASE = ("input", "forward")
MOBILE, REPEATER, TUNNEL = "mobile", "repeater", "tunnel"
# The parts of the table in the order of their rules in a base chain; a part is {chain: [rule]}, each rule the list of
# its expressions as libnftables prints them.
PARTS = (MOBILE, REPEATER, TUNNEL)
ACCEPT, DROP = {"accept": None}, {"drop": None}


class Unavailable(Exception):
    """No libnftables, no nf_tables, no right to change it, or the rules read back are not the ones asked for."""


def _match(left, right, op="=="):
    return {"match": {"op": op, "left": left, "right": right}}


def _meta(key):
    return {"meta": {"key": key}}


def _payload(protocol, field):
    return {"payload": {"protocol": protocol, "field": field}}


def _jump(chain):
    return {"jump": {"target": chain}}


def _interface(name):
    if not isinstance(name, str) or not INTERFACE.fullmatch(name):
        raise ValueError(name)
    return name


def mobile(net, ports):
    """The part for the mobile interface net; ports: the range of the kernel for outgoing sockets."""
    _interface(net)
    low, high = ports
    if not EPHEMERAL_LOW <= low <= high <= 65535:
        raise ValueError(ports)
    answers = low if low == high else {"range": [low, high]}
    from_net = _match(_meta("iifname"), net)
    # A rule accepts what it names; a packet too short for its header matches none and meets the last drop.
    chain = [[_match(_meta("nfproto"), "ipv4", "!="), DROP],
             [_match(_payload("tcp", "flags"), ["rst", "ack"], "in"), ACCEPT]]
    chain += [[_match(_payload("udp", "sport"), port), _match(_payload("udp", "dport"), answers), ACCEPT]
              for port in UDP_ANSWERS]
    chain.append([_match(_payload("udp", "sport"), 67), _match(_payload("udp", "dport"), 68), ACCEPT])
    chain += [[_match(_payload("icmp", "type"), kind), ACCEPT] for kind in ICMP_TYPES]
    chain.append([DROP])
    return {"input": [[from_net, _jump(MOBILE)]],
            "forward": [[from_net, DROP], [_match(_meta("oifname"), net), DROP]], MOBILE: chain}


def repeater_off(iface):
    """The part for the interface of the repeater while it is off (the setup WLAN may use the interface: what comes in
    from it stays free): nothing is forwarded from or to it."""
    _interface(iface)
    return {"forward": [[_match(_meta("iifname"), iface), DROP], [_match(_meta("oifname"), iface), DROP]]}


def repeater_on(iface, way):
    """The part while the repeater is on. iface: its access point; way: the home WLAN. Forwarded is IPv4 between the
    two and between two devices of the access point, nothing else from or to iface; no NAT. A packet from iface counts
    only when the route back to its source leads over iface: the helper of the unit sets such a route for each device
    it took (fib, strict like rp_filter 1), so an address no device of the list holds goes nowhere, not to the mower
    either. Of the mower a device reaches what a device in the home WLAN reaches."""
    _interface(iface)
    _interface(way)
    if iface == way:
        raise ValueError((iface, way))
    from_ap, to_ap = _match(_meta("iifname"), iface), _match(_meta("oifname"), iface)
    from_way, to_way = _match(_meta("iifname"), way), _match(_meta("oifname"), way)
    ipv4 = _match(_meta("nfproto"), "ipv4")
    # The chain of the access point drops what is not IPv4 and, as "fib saddr . iif oif missing", what has no route
    # back to its source over the interface it came in by; the rest returns.
    checks = [[_match(_meta("nfproto"), "ipv4", "!="), DROP],
              [_match({"fib": {"result": "oif", "flags": ["saddr", "iif"]}}, False), DROP]]
    return {"input": [[from_ap, _jump(REPEATER)]],
            "forward": [[from_ap, _jump(REPEATER)], [from_ap, to_way, ACCEPT], [from_ap, to_ap, ACCEPT],
                        [from_ap, DROP], [from_way, to_ap, ipv4, ACCEPT], [to_ap, DROP], [from_way, to_way, DROP]],
            REPEATER: checks}


def tunnel(net, tcp, udp):
    """The part for the interface net of the tunnel. tcp, udp: the ports a device away from home reaches. The mower
    opens no connection there itself, so no answers come in."""
    _interface(net)
    if not tcp or any(isinstance(port, bool) or not isinstance(port, int) or not 0 < port < EPHEMERAL_LOW
                      for port in (*tcp, *udp)):
        raise ValueError((tcp, udp))
    from_net = _match(_meta("iifname"), net)
    chain = [[_match(_meta("nfproto"), "ipv4", "!="), DROP]]
    chain += [[_match(_payload("tcp", "dport"), port), ACCEPT] for port in tcp]
    chain += [[_match(_payload("udp", "dport"), port), ACCEPT] for port in udp]
    # Without destination-unreachable a path with a smaller MTU swallows what the mower sends.
    chain += [[_match(_payload("icmp", "type"), kind), ACCEPT] for kind in ("echo-request", "destination-unreachable")]
    chain.append([DROP])
    return {"input": [[from_net, _jump(TUNNEL)]],
            "forward": [[from_net, DROP], [_match(_meta("oifname"), net), DROP]], TUNNEL: chain}


def merged(parts):
    """One part of {name: part}: the base chains first, each with the rules of the parts in the order of PARTS; a
    chain of a part's own belongs to that part alone."""
    chains = {}
    held = [parts[name] for name in PARTS if name in parts]
    for base in BASE:
        entries = [rule for part in held for rule in part.get(base, ())]
        if entries:
            chains[base] = entries
    for part in held:
        for name, entries in part.items():
            if name not in BASE:
                if name in chains:
                    raise ValueError(name)
                chains[name] = list(entries)
    return chains


def _chain(name):
    chain = {"family": FAMILY, "table": NAME, "name": name}
    if name in BASE:
        chain.update(type="filter", hook=name, prio=0, policy="accept")
    return chain


def commands(part):
    """The commands that put the table with the chains of part in the place of whatever it holds."""
    table = {"table": {"family": FAMILY, "name": NAME}}
    # Deleting needs a table that is there; all of this is one transaction.
    out = [{"add": table}, {"delete": table}, {"add": table}]
    out += [{"add": {"chain": _chain(name)}} for name in part]
    out += [{"add": {"rule": {"family": FAMILY, "table": NAME, "chain": name, "expr": expr}}}
            for name, entries in part.items() for expr in entries]
    return out


def expected(part):
    """What normalized() makes of the listing of a table that holds part and nothing else."""
    return {"table": {"family": FAMILY, "name": NAME}, "chains": {name: _chain(name) for name in part},
            "rules": {name: list(entries) for name, entries in part.items()}, "other": []}


def normalized(listing):
    """A listing of the table without what the kernel and the library add (handles, the version), in the form of
    expected(); what is neither a chain nor a rule (a set, say) stays in "other" and so counts as a difference."""
    out = {"table": None, "chains": {}, "rules": {}, "other": []}
    for item in listing:
        kind, value = next(iter(item.items())) if isinstance(item, dict) and len(item) == 1 else (None, None)
        if kind == "metainfo":
            continue
        if not isinstance(value, dict):
            out["other"].append(item)
            continue
        value = {key: entry for key, entry in value.items() if key != "handle"}
        if kind == "table" and out["table"] is None:
            out["table"] = value
        elif kind == "chain" and value.get("name") not in out["chains"]:
            out["chains"][value.get("name")] = value
            out["rules"].setdefault(value.get("name"), [])
        elif kind == "rule" and set(value) == {"family", "table", "chain", "expr"} \
                and (value["family"], value["table"]) == (FAMILY, NAME):
            out["rules"].setdefault(value["chain"], []).append(value["expr"])
        else:
            out["other"].append(item)
    return out


class Program:
    """libnftables through the program beside this package: the commands in, the listing out."""

    def __init__(self, run=command.run, argv=None):
        self.run = run
        self.argv = argv or [sys.executable, "-I", PROGRAM]

    def __call__(self, cmds):
        try:
            code, out, message = self.run(self.argv, timeout=10, input=json.dumps({"nftables": cmds}))
        except OSError as error:
            raise Unavailable(f"no program for libnftables: {error}") from None
        if code != 0:
            raise Unavailable(f"libnftables ({code}): {message[:200]}")
        if not out.strip():
            return []
        try:
            listing = json.loads(out)["nftables"]
        except (ValueError, KeyError, TypeError):
            raise Unavailable("libnftables answered no listing") from None
        if not isinstance(listing, list):
            raise Unavailable("libnftables answered no listing")
        return listing


class Table:
    """The table and the parts it holds now; one for the whole service, its threads share it. always: parts that are in
    it from the first time it is set, whoever sets it."""

    def __init__(self, nft=None, always=None):
        self.nft = nft or Program()
        self._lock = threading.Lock()
        self._parts = dict(always or {})

    # The table as it is now in the form of expected(); None when it cannot be read (as before the first load).
    def _current(self):
        try:
            return normalized(self.nft([{"list": {"table": {"family": FAMILY, "name": NAME}}}]))
        except Unavailable:
            return None

    def hold(self, name, part):
        """Sets the table with part as its part name (of PARTS) and the other parts as they were held last, unless
        it holds exactly that; True when it set it. Raises Unavailable or ValueError; the part counts as held only
        once the table was read back with it."""
        if name not in PARTS:
            raise ValueError(name)
        with self._lock:
            parts = {**self._parts, name: part}
            whole = merged(parts)
            wanted = expected(whole)
            if self._current() == wanted:
                self._parts = parts
                return False
            self.nft(commands(whole))
            if self._current() != wanted:
                raise Unavailable("the rules read back differ")
            self._parts = parts
            return True
