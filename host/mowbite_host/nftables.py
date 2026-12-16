"""The rules of the host in a table of its own in nf_tables (inet mowbite), set through libnftables by the program
programs/nft_json.py, without the program nft.

Over the mobile interface nothing opens a connection to the mower: IPv4 only, TCP only with ACK or RST (an answer;
SYN, FIN, NULL and Xmas probes are dropped), UDP only as an answer of DNS, NTP or DHCP to a port the kernel hands out
for outgoing sockets (nothing listens there), ICMP only as echo reply, unreachable or time exceeded; everything else
that comes in there is dropped, and nothing from there is forwarded. Fragments are put together before the hook and
then checked like any packet.

Devices in the WLAN the mower opens (guests, hotspot.py) reach the internet over the WLAN of the mower and nothing
else: of the mower only DHCP, DNS and, where the owner allows it, the guest listeners of the broker, which take no
client without an account; no private address behind the mower, no other guest, nothing over the mobile interface.
Only answers come back to them. While that WLAN is off nothing is forwarded from or to its interface.

The table belongs to this service and is always set as a whole in one transaction: the kernel holds the old rules or
the new ones, never a part. Its rules come in parts (mobile, guests), each held by the thread that needs it; a part
that changes sets the whole table anew. After setting, and at every later check, it is read back and compared with
what was asked for; anything else in it is replaced. Tables of others stay as they are: a rule of theirs cannot let
through what a chain here drops.
"""
import collections
import ipaddress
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
# Base chains: (type, hook, priority); packets pass unless a rule drops them. A table holds those that have rules.
BASE = {"input": ("filter", "input", 0), "forward": ("filter", "forward", 0),
        "prerouting": ("nat", "prerouting", -100), "postrouting": ("nat", "postrouting", 100)}
MOBILE = "mobile"
# The parts of the table in the order of their rules in a base chain.
PARTS = ("mobile", "guests")
GUESTS, GUESTS_OUT, GUESTS_BACK = "guests", "guests_out", "guests_back"
# Where no guest may go behind the mower: private, link-local and carrier NAT addresses, in the order of the listing.
PRIVATE = ("10.0.0.0/8", "100.64.0.0/10", "169.254.0.0/16", "172.16.0.0/12", "192.168.0.0/16")
ACCESS = ("app", "internet")
# New connections of one guest address to the guest listeners: this many at once, then one per 6 s. The set has
# room for every address of the guests' network, so it never runs full (a full set would let the rule pass).
TRIES = "tries"
TRIES_PER_MINUTE, TRIES_BURST = 10, 5
ACCEPT, DROP = {"accept": None}, {"drop": None}

# chains: {chain: [rule]}, each rule the list of its expressions as libnftables prints them; sets: {name: fields}.
Part = collections.namedtuple("Part", "chains sets")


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


def _prefix(net):
    net = ipaddress.ip_network(net)
    return {"prefix": {"addr": str(net.network_address), "len": net.prefixlen}}


# One value as it is, several as a set in the order of the listing.
def _any(values):
    values = sorted(set(values))
    return values[0] if len(values) == 1 else {"set": values}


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
    return Part({"input": [[from_net, _jump(MOBILE)]],
                 "forward": [[from_net, DROP], [_match(_meta("oifname"), net), DROP]], MOBILE: chain}, {})


def _doors(doors):
    if not doors or any(type(port) is not int or not 1 <= port <= 65535 for pair in doors.items() for port in pair):
        raise ValueError(doors)
    return _match(_payload("tcp", "dport"), _any(doors.values()))


def guests_off(iface, doors):
    """The part for the interface of the guests' WLAN while that WLAN is off (the setup WLAN may use the interface:
    what comes in from it stays free): nothing is forwarded from or to it, and nobody reaches the guest listeners.
    doors: {port of the app: port of its guest listener}."""
    _interface(iface)
    return Part({"input": [[_doors(doors), DROP]],
                 "forward": [[_match(_meta("iifname"), iface), DROP], [_match(_meta("oifname"), iface), DROP]]}, {})


def guests_on(iface, way, net, access, rate, doors):
    """The part while the guests' WLAN is on. way: the interface their packets leave by; net: their network, the only
    source taken; access "app" also lets them to the guest listeners, with the ports of the app redirected there;
    rate: kbytes/s each way, more is dropped."""
    _interface(iface)
    _interface(way)
    network = ipaddress.ip_network(net)
    if iface == way or network.version != 4 or network.prefixlen != 24 or not network.is_private:
        raise ValueError((iface, way, net))
    if access not in ACCESS:
        raise ValueError(access)
    if type(rate) is not int or not 1 <= rate <= 1000000 or rate % 1024 == 0:
        # A multiple of 1024 would be listed in another unit and never compare equal.
        raise ValueError(rate)
    to_doors = _doors(doors)
    from_guests, to_guests = _match(_meta("iifname"), iface), _match(_meta("oifname"), iface)
    from_way, to_way = _match(_meta("iifname"), way), _match(_meta("oifname"), way)
    not_ipv4 = [_match(_meta("nfproto"), "ipv4", "!="), DROP]
    over = [{"limit": {"rate": rate, "rate_unit": "kbytes", "per": "second", "burst": rate, "burst_unit": "kbytes",
                       "inv": True}}, DROP]
    # As in the chain of the mobile interface: a rule accepts what it names, the last one drops the rest. DHCP comes
    # first, a device that asks for its address has none yet.
    guests = [not_ipv4,
              [_match(_payload("udp", "sport"), 68), _match(_payload("udp", "dport"), 67), ACCEPT],
              [_match(_payload("ip", "saddr"), _prefix(net), "!="), DROP],
              [_match(_payload("udp", "dport"), 53), ACCEPT],
              [_match(_payload("tcp", "dport"), 53), ACCEPT]]
    chains = {"input": [[from_guests, _jump(GUESTS)], [to_doors, DROP]]}
    sets = {}
    if access == "app":
        tries = {"limit": {"rate": TRIES_PER_MINUTE, "per": "minute", "burst": TRIES_BURST, "inv": True}}
        guests += [[to_doors, _match({"ct": {"key": "state"}}, "new", "in"),
                    {"set": {"op": "update", "elem": _payload("ip", "saddr"), "set": "@" + TRIES, "stmt": [tries]}},
                    DROP],
                   [to_doors, ACCEPT]]
        sets[TRIES] = {"family": FAMILY, "table": NAME, "name": TRIES, "type": "ipv4_addr",
                       "size": network.num_addresses, "flags": ["timeout", "dynamic"], "timeout": 120}
        chains["prerouting"] = [[from_guests, _match(_payload("tcp", "dport"), port), {"redirect": {"port": door}}]
                                for port, door in sorted(doors.items())]
    guests.append([DROP])
    chains[GUESTS] = guests
    chains["forward"] = [[from_guests, to_way, _jump(GUESTS_OUT)], [from_way, to_guests, _jump(GUESTS_BACK)],
                         [from_guests, DROP], [to_guests, DROP], [from_way, to_way, DROP]]
    chains[GUESTS_OUT] = [not_ipv4,
                          [_match(_payload("ip", "daddr"), {"set": [_prefix(n) for n in PRIVATE]}), DROP],
                          over,
                          [_match(_payload("ip", "saddr"), _prefix(net)),
                           _match({"ct": {"key": "state"}}, ["established", "new"], "in"), ACCEPT],
                          [DROP]]
    chains[GUESTS_BACK] = [not_ipv4, over,
                           [_match({"ct": {"key": "state"}}, ["established", "related"], "in"), ACCEPT],
                           [DROP]]
    chains["postrouting"] = [[to_way, _match(_payload("ip", "saddr"), _prefix(net)), {"masquerade": None}]]
    return Part(chains, sets)


def merged(parts):
    """One Part of {name: Part}: the base chains first, each with the rules of the parts in the order of PARTS; a
    chain of a part's own belongs to that part alone."""
    chains, sets = {}, {}
    held = [parts[name] for name in PARTS if name in parts]
    for base in BASE:
        entries = [rule for part in held for rule in part.chains.get(base, ())]
        if entries:
            chains[base] = entries
    for part in held:
        for name, entries in part.chains.items():
            if name not in BASE:
                if name in chains:
                    raise ValueError(name)
                chains[name] = list(entries)
        for name, fields in part.sets.items():
            if name in sets:
                raise ValueError(name)
            sets[name] = dict(fields)
    return Part(chains, sets)


def _chain(name):
    chain = {"family": FAMILY, "table": NAME, "name": name}
    if name in BASE:
        kind, hook, prio = BASE[name]
        chain.update(type=kind, hook=hook, prio=prio, policy="accept")
    return chain


def commands(part):
    """The commands that put the table with the chains and sets of part in the place of whatever it holds."""
    table = {"table": {"family": FAMILY, "name": NAME}}
    # Deleting needs a table that is there; all of this is one transaction.
    out = [{"add": table}, {"delete": table}, {"add": table}]
    out += [{"add": {"set": fields}} for fields in part.sets.values()]
    out += [{"add": {"chain": _chain(name)}} for name in part.chains]
    out += [{"add": {"rule": {"family": FAMILY, "table": NAME, "chain": name, "expr": expr}}}
            for name, entries in part.chains.items() for expr in entries]
    return out


def expected(part):
    """What normalized() makes of the listing of a table that holds part and nothing else."""
    return {"table": {"family": FAMILY, "name": NAME}, "chains": {name: _chain(name) for name in part.chains},
            "rules": {name: list(entries) for name, entries in part.chains.items()},
            "sets": {name: dict(fields) for name, fields in part.sets.items()}, "other": []}


def normalized(listing):
    """A listing of the table without what the kernel and the library add (handles, the version, the addresses a set
    holds at the moment), in the form of expected(); what is neither a chain, a rule nor a set stays in "other" and
    so counts as a difference."""
    out = {"table": None, "chains": {}, "rules": {}, "sets": {}, "other": []}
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
        elif kind == "set" and value.get("name") not in out["sets"]:
            value.pop("elem", None)
            out["sets"][value.get("name")] = value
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
    """The table and the parts it holds now; one for the whole service, its threads share it."""

    def __init__(self, nft=None):
        self.nft = nft or Program()
        self._lock = threading.Lock()
        self._parts = {}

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
