"""The rules of the host in a table of its own in nf_tables (inet mowbite), set through libnftables by the program
programs/nft_json.py, without the program nft.

Over the mobile interface nothing opens a connection to the mower: IPv4 only, TCP only with ACK or RST (an answer;
SYN, FIN, NULL and Xmas probes are dropped), UDP only as an answer of DNS, NTP or DHCP to a port the kernel hands out
for outgoing sockets (nothing listens there), ICMP only as echo reply, unreachable or time exceeded; everything else
that comes in there is dropped, and nothing from there is forwarded. Fragments are put together before the hook and
then checked like any packet.

The table belongs to this service and is always set as a whole in one transaction: the kernel holds the old rules or
the new ones, never a part. After setting, and at every later check, it is read back and compared with what was
asked for; anything else in it is replaced. Tables of others stay as they are: a rule of theirs cannot let through
what a chain here drops.
"""
import json
import os
import re
import sys

from mowbite_host import command

FAMILY, NAME = "inet", "mowbite"
PROGRAM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "programs", "nft_json.py")
# Outgoing sockets get ports from here up; below lie the services of the mower (5353, 8189, ...).
EPHEMERAL_LOW = 32768
INTERFACE = re.compile(r"[a-z][a-z0-9]{0,14}")
# Sources whose answers come in over UDP: DNS, NTP, DHCP (server port 67 to the client port 68).
UDP_ANSWERS = (53, 123)
ICMP_TYPES = ("echo-reply", "destination-unreachable", "time-exceeded")
# Base chains: the hook each one hangs on, at the priority of a filter, packets pass unless a rule drops them.
BASE = {"input": "input", "forward": "forward"}
MOBILE = "mobile"
ACCEPT, DROP = {"accept": None}, {"drop": None}


class Unavailable(Exception):
    """No libnftables, no nf_tables, no right to change it, or the rules read back are not the ones asked for."""


def _match(left, right, op="=="):
    return {"match": {"op": op, "left": left, "right": right}}


def _meta(key):
    return {"meta": {"key": key}}


def _payload(protocol, field):
    return {"payload": {"protocol": protocol, "field": field}}


def rules(net, ports):
    """{chain: [rule]} for the mobile interface net, each rule the list of its expressions as libnftables prints
    them; ports: the range of the kernel for outgoing sockets."""
    if not INTERFACE.fullmatch(net):
        raise ValueError(net)
    low, high = ports
    if not EPHEMERAL_LOW <= low <= high <= 65535:
        raise ValueError(ports)
    answers = low if low == high else {"range": [low, high]}
    from_net = _match(_meta("iifname"), net)
    # A rule accepts what it names; a packet too short for its header matches none and meets the last drop.
    mobile = [[_match(_meta("nfproto"), "ipv4", "!="), DROP],
              [_match(_payload("tcp", "flags"), ["rst", "ack"], "in"), ACCEPT]]
    mobile += [[_match(_payload("udp", "sport"), port), _match(_payload("udp", "dport"), answers), ACCEPT]
               for port in UDP_ANSWERS]
    mobile.append([_match(_payload("udp", "sport"), 67), _match(_payload("udp", "dport"), 68), ACCEPT])
    mobile += [[_match(_payload("icmp", "type"), kind), ACCEPT] for kind in ICMP_TYPES]
    mobile.append([DROP])
    return {"input": [[from_net, {"jump": {"target": MOBILE}}]], "forward": [[from_net, DROP]], MOBILE: mobile}


def _chain(name):
    chain = {"family": FAMILY, "table": NAME, "name": name}
    if name in BASE:
        chain.update(type="filter", hook=BASE[name], prio=0, policy="accept")
    return chain


def commands(chains):
    """The commands that put the table with these chains in the place of whatever it holds."""
    table = {"table": {"family": FAMILY, "name": NAME}}
    # Deleting needs a table that is there; all of this is one transaction.
    out = [{"add": table}, {"delete": table}, {"add": table}]
    out += [{"add": {"chain": _chain(name)}} for name in chains]
    out += [{"add": {"rule": {"family": FAMILY, "table": NAME, "chain": name, "expr": expr}}}
            for name, entries in chains.items() for expr in entries]
    return out


def expected(chains):
    """What normalized() makes of the listing of a table that holds these chains and nothing else."""
    return {"table": {"family": FAMILY, "name": NAME}, "chains": {name: _chain(name) for name in chains},
            "rules": {name: list(entries) for name, entries in chains.items()}, "other": []}


def normalized(listing):
    """A listing of the table without what the kernel and the library add (handles, the version), in the form of
    expected(); what is neither a chain nor a rule stays in "other" and so counts as a difference."""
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
    def __init__(self, nft=None):
        self.nft = nft or Program()

    # The table as it is now in the form of expected(); None when it cannot be read (as before the first load).
    def _current(self):
        try:
            return normalized(self.nft([{"list": {"table": {"family": FAMILY, "name": NAME}}}]))
        except Unavailable:
            return None

    def hold(self, net, ports):
        """Sets the rules for the mobile interface net (rules()) unless the table holds exactly them; True when it
        set them. Raises Unavailable or ValueError."""
        chains = rules(net, ports)
        wanted = expected(chains)
        if self._current() == wanted:
            return False
        self.nft(commands(chains))
        if self._current() != wanted:
            raise Unavailable("the rules read back differ")
        return True
