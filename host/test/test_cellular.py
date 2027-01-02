"""Tests of the mobile modem service: parsers, pins, AT port against a fake modem on a pseudo terminal, firewall, data,
watchdog, eSIM over a fake lpac, SMS and the data used.

  python3 -I host/test/test_cellular.py
"""
import json
import os
import select
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest
from unittest import mock

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "boot"))

from mowbite_host import Refused, alerts, cellular, modem, nftables  # noqa: E402
from mowbite_host.modem import AtError, AtPort, AtTimeout  # noqa: E402
from mowbite_host.paths import Paths  # noqa: E402

CODE = "LPA:1$smdp.example.net$ABCD-1234-EFGH-5678"
ICCID_OPERATOR = "89490200001234567890"
ICCID_MAKER = "89320400001234567891"


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds

    def wall(self):
        return 1_765_000_000.0 + self.now


class FakeModem:
    """Answers AT commands on a pseudo terminal; calls: what it received; the port path exists only while it is on."""

    def __init__(self, link):
        self.link = link
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.target = os.ttyname(self.slave)
        self.calls = []
        self.registered = "+CEREG: 0,1"
        # Registered in GSM or UMTS: for data and for SMS.
        self.gsm_data = "+CGREG: 0,2"
        self.gsm = "+CREG: 0,2"
        self.silent = False
        self.inbox = []
        self.sms = []
        self.stop = False
        self.active = False
        self._text = None
        self.pdp = "10.170.3.4"
        self.bearer = None
        self.apn = ""
        self.override = {}
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def appear(self):
        if not os.path.lexists(self.link):
            os.makedirs(os.path.dirname(self.link), exist_ok=True)
            os.symlink(self.target, self.link)

    def vanish(self):
        if os.path.lexists(self.link):
            os.remove(self.link)

    def close(self):
        self.stop = True
        self.thread.join(2)
        for fd in (self.master, self.slave):
            os.close(fd)

    def _send(self, text):
        os.write(self.master, text.replace("\n", "\r\n").encode())

    def _answer(self, command):
        table = {
            "AT": [], "ATE0": [], "AT+CMEE=1": [], "AT+CFUN=1": [], "AT+CMGF=1": [], "AT+CMGF=0": [],
            'AT+CSCS="IRA"': [],
            "AT+CGDCONT?": [f'+CGDCONT: 1,"IPV4V6","{self.apn}","0.0.0.0",0,0,0,0',
                            '+CGDCONT: 2,"IPV4V6","INTERNET.TELEKOM","0.0.0.0",0,0,0,0',
                            '+CGDCONT: 3,"IPV4V6","ims","0.0.0.0",0,0,0,0'],
            "AT+CEREG?": [self.registered], "AT+CGREG?": [self.gsm_data], "AT+CREG?": [self.gsm],
            'AT+COPS?': ['+COPS: 0,0,"Telekom.de Telekom.de",7'],
            "AT+QCSQ": ['+QCSQ: "LTE",72,-105,75,-13'], "AT+QIACT?": [], "AT+QIACT=1": [], "AT+QIDEACT=1": [],
            "AT+CMGL=4": self.inbox_lines(),
            "AT+CGPADDR": [f'+CGPADDR: 1,"{self.pdp if self.active else "0.0.0.0"}"', f'+CGPADDR: 2,"{self.bearer or "0.0.0.0"},0.0.0.0.0.0.0.0.0.0.0.0.0.0.0.0"',
                           f'+CGPADDR: 3,"42.1.5.159.160.97.170.184.196.232.204.250.250.48.115.132"'],
        }
        if command in ("AT+QIACT=1", "AT+QIDEACT=1"):
            self.active = command == "AT+QIACT=1"
        table.update(self.override)
        if command in table:
            return table[command]
        if command.startswith("AT+CGDCONT=1"):
            self.apn = command.split(",")[2].strip('"')
            return []
        if command.startswith("AT+CMGD="):
            return []
        if command == "AT+QPOWD=1":
            return []
        return None

    # PDU mode: the sender and the text only as hex digits.
    def inbox_lines(self):
        lines = []
        for index, (sender, text) in enumerate(self.inbox, 1):
            pdu = (sender + text).encode().hex().upper()
            lines += [f"+CMGL: {index},0,,{len(pdu) // 2}", pdu]
        return lines

    def _loop(self):
        buffer = b""
        while not self.stop:
            ready, _, _ = select.select([self.master], [], [], 0.05)
            if not ready:
                continue
            buffer += os.read(self.master, 4096)
            while self._text is not None and b"\x1a" in buffer:
                text, _, buffer = buffer.partition(b"\x1a")
                self.sms.append((self._text, text.decode()))
                self._text = None
                self._send("\n+CMGS: 7\n\nOK\n")
            while b"\r" in buffer and self._text is None:
                raw, _, buffer = buffer.partition(b"\r")
                command = raw.decode(errors="replace").strip()
                if not command:
                    continue
                self.calls.append(command)
                if self.silent:
                    continue
                if command.startswith("AT+CMGS="):
                    self._text = command[len('AT+CMGS="'):-1]
                    self._send("\n> ")
                    continue
                lines = self._answer(command)
                if lines is None:
                    self._send("\nERROR\n")
                    continue
                # Before the answer: the clock of the tests runs on at once, a port that goes later is the next start's.
                if command == "AT+QPOWD=1":
                    self.vanish()
                self._send("".join(f"\n{line}\n" for line in lines) + "\nOK\n")


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="cellular-test-")
        self.paths = Paths(self.tmp)
        os.makedirs(self.paths.nm_connections)
        os.makedirs(os.path.join(self.tmp, "run"))
        os.makedirs(self.paths.gpio)
        self.clock = Clock()
        self.modem = FakeModem(self.tmp + modem.TRON.at_port)
        self.writes = []
        self.commands = []
        self.profiles = [self.profile(ICCID_MAKER, "provisioning", False), self.profile(ICCID_OPERATOR, "operational", True)]
        self.lpac_fail = None
        self.firewall_ok = True
        self.nmcli_code = 0
        self.usb0 = "connected"
        self.address = "10.74.1.2"
        self.routes = []
        self.events = []
        self.wifi = True
        self.may_change = True
        self.limits = []
        self.flags = []
        # The default route of the kernel goes over the modem unless a test puts the WLAN before it.
        self.default_routes(("usb0", 900))
        self.cell = cellular.Cellular(self.paths, self.execute, modem.TRON, lambda: self.wifi, lambda: self.may_change,
                                      self.clock.sleep, self.clock, self.clock.wall, self.gpio_write, at_scale=0.1,
                                      on_change=self.events.append, on_route=self.routes.append, firewall=self,
                                      on_limit=lambda *a: self.limits.append(a), on_cellular=self.flags.append)
        self.addCleanup(self.cleanup)

    # /proc/net/route with a default route per (interface, metric).
    def default_routes(self, *routes):
        lines = ["Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT"]
        for net, metric in routes:
            lines.append(f"{net}\t00000000\t0100A8C0\t0003\t0\t0\t{metric}\t00000000\t0\t0\t0")
            lines.append(f"{net}\t0000A8C0\t00000000\t0001\t0\t0\t{metric}\t00FFFFFF\t0\t0\t0")
        os.makedirs(os.path.join(self.tmp, "proc/net"), exist_ok=True)
        with open(os.path.join(self.tmp, "proc/net/route"), "w") as f:
            f.write("\n".join(lines) + "\n")

    # The firewall (nftables.Table.hold) as the service sees it.
    def hold(self, name, part):
        self.commands.append((["firewall", "hold"], None, None))
        if not self.firewall_ok:
            raise nftables.Unavailable("libnftables (2): no libnftables.so.1")
        return True

    def cleanup(self):
        self.modem.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    @staticmethod
    def profile(iccid, cls, enabled):
        return {"iccid": iccid, "isdpAid": "a0", "profileState": "enabled" if enabled else "disabled",
                "profileNickname": None, "serviceProviderName": "X", "profileName": "Name" + iccid[-2:],
                "profileClass": cls}

    # What the kernel does with the files of sysfs.
    def gpio_write(self, path, value):
        self.writes.append((os.path.relpath(path, self.paths.gpio), str(value)))
        root = self.paths.gpio
        if path == os.path.join(root, "export"):
            os.makedirs(os.path.join(root, f"gpio{value}"), exist_ok=True)
        elif path == os.path.join(root, "unexport"):
            shutil.rmtree(os.path.join(root, f"gpio{value}"), ignore_errors=True)
        elif path.endswith("gpio139/value") and str(value) == "1":
            # a power cycle brings a hanging modem back
            self.modem.silent = False
            self.modem.appear()

    def execute(self, argv, timeout=30, input=None, env=None):
        self.commands.append((list(argv), input, env))
        if argv[0] == "nmcli":
            if argv[1:3] == ["-g", "IP4.ADDRESS,IP4.GATEWAY"]:
                return 0, f"{self.address}/24\n10.74.0.1\n" if self.address else "\n\n", ""
            if argv[1:3] == ["-g", "IP4.DNS"]:
                return 0, "10.74.0.53 | 10.74.0.54\n", ""
            if "device" in argv:
                return 0, f"wlan0:connected\nusb0:{self.usb0}\n", ""
            return self.nmcli_code, "", "" if self.nmcli_code == 0 else "no carrier"
        if argv[0].endswith("/lpac"):
            return self.lpac(argv[1:], input)
        raise AssertionError(argv)

    def lpac(self, args, stdin):
        if self.lpac_fail:
            return 1, json.dumps({"type": "lpa", "payload": {"code": -1, "message": "es10b_failed",
                                                              "data": self.lpac_fail}}) + "\n", ""
        ok = {"type": "lpa", "payload": {"code": 0, "message": "success", "data": None}}
        if args[:2] == ["profile", "list"]:
            ok["payload"]["data"] = self.profiles
        elif args[:2] == ["notification", "list"]:
            ok["payload"]["data"] = [{"seqNumber": int(p["iccid"][-2:]), "profileManagementOperation": "x",
                                      "notificationAddress": "smdp.example.net", "iccid": p["iccid"]}
                                     for p in self.profiles]
        elif args[:2] == ["profile", "enable"] or args[:2] == ["profile", "disable"]:
            for p in self.profiles:
                if p["iccid"] == args[2]:
                    p["profileState"] = "enabled" if args[1] == "enable" else "disabled"
                elif args[1] == "enable":
                    p["profileState"] = "disabled"
        elif args[:2] == ["profile", "delete"]:
            self.profiles = [p for p in self.profiles if p["iccid"] != args[2]]
        elif args[:2] == ["profile", "download"]:
            self.profiles.append(self.profile("89490200009999999999", "operational", False))
        return 0, "\n".join([json.dumps({"type": "progress", "payload": {"message": "x"}}), json.dumps(ok)]) + "\n", ""

    def lpac_calls(self):
        return [(argv, stdin, env) for argv, stdin, env in self.commands if argv[0].endswith("/lpac")]

    # The fake modem removes its port on its own thread after AT+QPOWD=1.
    def port_gone(self):
        end = time.monotonic() + 2
        while os.path.exists(self.cell.port_path) and time.monotonic() < end:
            time.sleep(0.01)
        return not os.path.exists(self.cell.port_path)

    def pump(self, seconds=0, step=1.0):
        end = self.clock.now + seconds
        self.cell.tick()
        while self.clock.now < end:
            self.clock.sleep(step)
            self.cell.tick()

    def all_text(self):
        found = []
        for base, _, names in os.walk(self.tmp):
            for name in names:
                path = os.path.join(base, name)
                if os.path.isfile(path) and not os.path.islink(path):
                    with open(path, "rb") as f:
                        found.append((path, f.read().decode(errors="replace")))
        return found


class Parsers(unittest.TestCase):
    def test_registration(self):
        self.assertEqual(modem.parse_registration(["+CEREG: 0,1"], "CEREG"), 1)
        self.assertEqual(modem.parse_registration(["+CEREG: 2,5,\"1A2B\",\"01\",7"], "CEREG"), 5)
        self.assertEqual(modem.parse_registration(["+CEREG: 3"], "CEREG"), 3)
        self.assertIsNone(modem.parse_registration([], "CEREG"))
        self.assertTrue(modem.registered(1) and modem.registered(5))
        self.assertFalse(modem.registered(0) or modem.registered(2) or modem.registered(3) or modem.registered(None))

    def test_operator_and_signal(self):
        self.assertEqual(modem.parse_cops(['+COPS: 0,0,"Telekom.de Telekom.de",7']),
                         {"operator": "Telekom.de", "tech": "LTE"})
        self.assertEqual(modem.parse_cops(['+COPS: 0,0,"Vodafone DE",7'])["operator"], "Vodafone DE")
        self.assertEqual(modem.parse_cops(["+COPS: 0"]), {})
        self.assertEqual(modem.parse_qcsq(['+QCSQ: "LTE",72,-105,75,-13']),
                         {"tech": "LTE", "rssi": -72, "rsrp": -105, "rsrq": -13})
        self.assertEqual(modem.parse_qcsq(['+QCSQ: "NOSERVICE"']), {})
        self.assertEqual(modem.parse_csq(["+CSQ: 21,99"]), -71)
        self.assertIsNone(modem.parse_csq(["+CSQ: 99,99"]))

    def test_apn(self):
        rows = modem.parse_cgdcont(['+CGDCONT: 1,"IPV4V6","","0.0.0.0",0', '+CGDCONT: 2,"IPV4V6","INTERNET.TELEKOM","x"',
                                    '+CGDCONT: 3,"IPV4V6","ims","x"'])
        self.assertEqual(rows[1], (2, "IPV4V6", "INTERNET.TELEKOM"))
        self.assertEqual(modem.auto_apn(rows), "INTERNET.TELEKOM")
        self.assertEqual(modem.auto_apn([(1, "IP", "ims"), (2, "IP", "SOS")]), "")
        # as the Tron answered 16.12.: the default bearer of the network on context 2, IMS on 3 with IPv6 only
        tron = ['+CGPADDR: 1,"0.0.0.0"', '+CGPADDR: 2,"10.128.24.118,42.1.5.153.6.69.4.46.93.9.158.224.51.57.132.22"',
                '+CGPADDR: 3,"42.1.5.159.160.97.170.184.196.232.204.250.250.48.115.132"']
        cids = modem.data_cids(modem.parse_cgdcont(['+CGDCONT: 1,"IP","internet.telekom","0.0.0.0"',
                                                    '+CGDCONT: 2,"IPV4V6","INTERNET.TELEKOM","x"',
                                                    '+CGDCONT: 3,"IPV4V6","ims","x"']))
        self.assertEqual(cids, {1, 2})
        self.assertEqual(modem.data_cids([(1, "IP", ""), (2, "IP", "")]), {1})
        self.assertEqual(modem.parse_cgpaddr(tron, cids), "10.128.24.118")
        self.assertIsNone(modem.parse_cgpaddr(tron))
        self.assertIsNone(modem.parse_cgpaddr(['+CGPADDR: 3,"10.9.9.9"'], cids))
        self.assertEqual(modem.parse_cgpaddr(['+CGPADDR: 1,10.1.2.3']), "10.1.2.3")
        self.assertIsNone(modem.parse_cgpaddr([]))

    def test_inbox_keeps_no_text(self):
        got = modem.parse_cmgl(["+CMGL: 1,0,,24", "0791947106004034040D91", "+CMGL: 2,1,,5", "4F4B"])
        self.assertEqual(got, [{"index": 1, "length": 24}, {"index": 2, "length": 5}])

    def test_numbers_and_text(self):
        self.assertEqual(modem.check_number("+4915112345678"), "+4915112345678")
        for bad in ("015112345678", "+49 151", "+49151123456789012", "+4915112345678\n", None, "+0123456789"):
            with self.assertRaises(Refused):
                modem.check_number(bad)
        self.assertEqual(modem.sms_text("Müller, äöü ß 5€"), "Mueller, aeoeue ss 5EUR")
        self.assertEqual(modem.sms_text("a\x1ab\x1bc[d]"), "a?b?c?d?")
        self.assertEqual(len(modem.sms_text("x" * 500)), 160)
        with self.assertRaises(Refused):
            modem.sms_text("  ")
        self.assertEqual(modem.tail("+4915112345678"), "***678")


class LogTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="cellular-log-")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.now = 1_765_000_000.0
        self.log = modem.Log(os.path.join(self.tmp, "d", "cellular.log"), lambda: self.now)

    def test_codes_never_get_in(self):
        self.log.line(f"error: {CODE} was refused, again 1$other.server$ID-9")
        with self.log.hiding("SECRET-WORD"):
            self.log.line("the confirmation SECRET-WORD is wrong")
        self.log.line("SECRET-WORD later")
        text = self.log.read()
        self.assertNotIn("smdp.example", text)
        self.assertNotIn("ABCD-1234", text)
        self.assertNotIn("other.server", text)
        self.assertIn("confirmation *** is wrong", text)
        self.assertIn("SECRET-WORD later", text)

    def test_days_and_bytes(self):
        self.log.line("old")
        self.now += 8 * 86400
        self.log.line("fresh")
        self.now += 3601
        self.log.line("fresher")
        self.assertEqual([row[21:] for row in self.log.read().splitlines()], ["fresh", "fresher"])
        mode = os.stat(self.log.path).st_mode & 0o777
        self.assertEqual(mode, 0o600)
        for _ in range(6000):
            self.log.line("x" * 290)
        self.assertLess(os.path.getsize(self.log.path), modem.LOG_BYTES)
        self.assertTrue(self.log.read().rstrip().endswith("x" * 290))


class PortAndPower(Base):
    def test_command_answers(self):
        with AtPort(self.modem.target, self.cell.log, scale=0.2) as at:
            self.assertEqual(at.command("AT+CEREG?", 3), ["+CEREG: 0,1"])
            with self.assertRaises(AtError) as error:
                at.command("AT+NOPE", 3)
            self.assertEqual(error.exception.answer, "ERROR")
            self.modem.silent = True
            with self.assertRaises(AtTimeout):
                at.command("AT", 3)
        log = self.cell.log.read()
        self.assertIn("at AT+CEREG -> OK (1 lines)", log)
        self.assertNotIn("+CEREG: 0,1", log)

    def test_a_result_code_counts_only_as_a_whole_line(self):
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        tty.setraw(slave)

        def answer():
            select.select([master], [], [], 2)
            os.read(master, 100)
            os.write(master, b"\r\n+CSQ: 21,99\r\nO")
            time.sleep(0.3)
            os.write(master, b"K\r\n")
        threading.Thread(target=answer, daemon=True).start()
        with AtPort(os.ttyname(slave), self.cell.log) as at:
            self.assertEqual(at.command("AT+CSQ", 3), ["+CSQ: 21,99"])

    def text_modem(self, after_prompt, result):
        """A port that answers the first command with after_prompt and the text with result (None: silent); what the
        mower wrote after the prompt is in the returned list."""
        master, slave = os.openpty()
        tty.setraw(slave)
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        written = []
        done = threading.Event()

        def answer():
            select.select([master], [], [], 2)
            os.read(master, 100)
            os.write(master, after_prompt)
            while not done.is_set():
                if select.select([master], [], [], 0.05)[0]:
                    data = os.read(master, 100)
                    written.append(data)
                    if b"\x1a" in data and result is not None:
                        os.write(master, result)
        thread = threading.Thread(target=answer, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(done.set)
        return os.ttyname(slave), written

    def test_send_text_finds_a_prompt_followed_by_a_message(self):
        port, _ = self.text_modem(b"\r\n> \r\n+CMTI: \"ME\",3\r\n", b"\r\n+CMGS: 7\r\n\r\nOK\r\n+CMTI: \"ME\",4\r\n")
        with AtPort(port, self.cell.log, scale=0.2) as at:
            self.assertEqual(at.send_text('AT+CMGS="+491"', "hi"), ["+CMGS: 7"])

    def test_send_text_without_a_result_sends_escape(self):
        port, written = self.text_modem(b"\r\n> ", None)
        with AtPort(port, self.cell.log, scale=0.02) as at:
            with self.assertRaises(AtTimeout):
                at.send_text('AT+CMGS="+491"', "hi", timeout=20)
        time.sleep(0.2)
        self.assertIn(b"\x1b", b"".join(written))

    def test_missing_port(self):
        with self.assertRaises(AtTimeout):
            AtPort(self.tmp + "/nothing", self.cell.log).open()

    def test_sequence_and_release(self):
        self.cell._power_on()
        order = [w for w in self.writes if w[0] != "export"]
        self.assertEqual([w[0] for w in self.writes[:4]], ["export"] * 4)
        self.assertEqual([w[1] for w in self.writes[:4]], ["130", "59", "142", "139"])
        self.assertEqual(order[:2], [("gpio130/direction", "high"), ("gpio59/direction", "high")])
        self.assertEqual(order[2:6], [("gpio142/direction", "low"), ("gpio142/value", "1"), ("gpio142/value", "0"),
                                      ("gpio139/direction", "high")])
        self.assertIn(("gpio139/value", "0"), order)
        self.assertEqual(order[-1], ("gpio139/value", "1"))
        self.assertTrue(os.path.exists(self.cell.port_path))
        self.cell._powered = True
        self.cell._power_off()
        self.assertIn("AT+QPOWD=1", self.modem.calls)
        self.assertTrue(self.port_gone())
        self.assertFalse([n for n in os.listdir(self.paths.gpio) if n.startswith("gpio")])
        self.assertIn(("gpio130/direction", "in"), self.writes)

    def test_pin_in_use_frees_the_rest(self):
        os.makedirs(os.path.join(self.paths.gpio, "gpio142"))
        with self.assertRaises(Refused) as why:
            self.cell._power_on()
        self.assertEqual(why.exception.reason, "BUSY")
        self.assertFalse(os.path.isdir(os.path.join(self.paths.gpio, "gpio130")))
        self.assertTrue(os.path.isdir(os.path.join(self.paths.gpio, "gpio142")))

    def test_no_port_frees_the_pins(self):
        self.modem.appear = lambda: None
        with self.assertRaises(Refused):
            self.cell._power_on()
        self.assertFalse([n for n in os.listdir(self.paths.gpio) if n.startswith("gpio")])

    def test_without_firewall_no_power(self):
        self.firewall_ok = False
        with self.assertRaises(Refused) as why:
            self.cell._power_on()
        self.assertEqual(why.exception.reason, "UNSUPPORTED")
        self.assertEqual(self.writes, [])

    def test_adopt(self):
        for pin in (130, 59, 142, 139):
            os.makedirs(os.path.join(self.paths.gpio, f"gpio{pin}"))
        self.modem.appear()
        self.cell.adopt()
        self.assertTrue(self.cell._powered)
        # half of the pins and no port: all freed
        self.cell._powered = False
        self.modem.vanish()
        self.cell.adopt()
        self.assertFalse([n for n in os.listdir(self.paths.gpio) if n.startswith("gpio")])


class FakeNft:
    """libnftables for the table of the host as nftables.Program hands it on: commands in, the listing out."""

    def __init__(self):
        self.table = None
        self.loads = []
        self.handle = 0
        self.down = False
        self.forgets = None

    def _item(self, kind, value):
        self.handle += 1
        return {kind: dict(value, handle=self.handle)}

    def __call__(self, cmds):
        if self.down:
            raise nftables.Unavailable("libnftables (2): libnftables.so.1: cannot open shared object file")
        name = {"family": "inet", "name": "mowbite"}
        if cmds == [{"list": {"table": name}}]:
            if self.table is None:
                raise nftables.Unavailable("libnftables (1): internal:0:0-0: Error: No such file or directory")
            return [{"metainfo": {"version": "1.0.9", "json_schema_version": 1}}] + json.loads(json.dumps(self.table))
        # One transaction: the table changes only when every command fits.
        table = None if self.table is None else list(self.table)
        for cmd in cmds:
            (verb, what), = cmd.items()
            (kind, value), = what.items()
            if kind == "table":
                assert value == name, value
                if verb == "delete":
                    assert table is not None
                    table = None
                elif table is None:
                    table = [self._item("table", value)]
            else:
                assert verb == "add" and table is not None, cmd
                if kind == "rule":
                    assert any(item.get("chain", {}).get("name") == value["chain"] for item in table), cmd
                    if value["expr"] == self.forgets:
                        continue
                table.append(self._item(kind, value))
        self.table = table
        self.loads.append(cmds)
        return []


class Firewall(unittest.TestCase):
    def test_rules(self):
        chains = nftables.mobile("usb0", (32768, 60999))
        self.assertEqual(sorted(chains), ["forward", "input", "mobile"])
        from_net = {"match": {"op": "==", "left": {"meta": {"key": "iifname"}}, "right": "usb0"}}
        to_net = {"match": {"op": "==", "left": {"meta": {"key": "oifname"}}, "right": "usb0"}}
        self.assertEqual(chains["input"], [[from_net, {"jump": {"target": "mobile"}}]])
        # nothing is forwarded from the mobile network nor into it
        self.assertEqual(chains["forward"], [[from_net, {"drop": None}], [to_net, {"drop": None}]])
        mobile = chains["mobile"]
        self.assertEqual(len(mobile), 9)
        # the last rule drops everything else; no rule accepts without naming what
        self.assertEqual([list(rule[-1]) for rule in mobile], [["drop"]] + [["accept"]] * 7 + [["drop"]])
        self.assertEqual(mobile[-1], [{"drop": None}])
        self.assertTrue(all(len(rule) >= 2 for rule in mobile[:-1]))
        # IPv4 only, TCP only with ACK or RST (not SYN, FIN, NULL, Xmas)
        self.assertEqual(mobile[0][0]["match"], {"op": "!=", "left": {"meta": {"key": "nfproto"}}, "right": "ipv4"})
        self.assertEqual(mobile[1][0]["match"], {"op": "in", "left": {"payload": {"protocol": "tcp", "field": "flags"}},
                                                 "right": ["rst", "ack"]})
        ports = [[m["match"]["right"] for m in rule[:-1]] for rule in mobile[2:5]]
        self.assertEqual(ports, [[53, {"range": [32768, 60999]}], [123, {"range": [32768, 60999]}], [67, 68]])
        self.assertEqual([rule[0]["match"]["right"] for rule in mobile[5:8]],
                         ["echo-reply", "destination-unreachable", "time-exceeded"])
        # a range of one port is the port, as the library lists it
        self.assertEqual(nftables.mobile("usb0", (40000, 40000))["mobile"][2][1]["match"]["right"], 40000)

    def test_bad_values(self):
        for net, ports in (('usb0" -j ACCEPT', (32768, 60999)), ("usb0", (1024, 60999)), ("usb0", (60999, 32768)),
                           ("usb0", (32768, 65536))):
            with self.assertRaises(ValueError):
                nftables.mobile(net, ports)

    def test_commands_replace_the_table_in_one_go(self):
        cmds = nftables.commands(nftables.mobile("usb0", (32768, 60999)))
        table = {"table": {"family": "inet", "name": "mowbite"}}
        self.assertEqual(cmds[:3], [{"add": table}, {"delete": table}, {"add": table}])
        kinds = [next(iter(cmd["add"])) for cmd in cmds[3:]]
        self.assertEqual(kinds, ["chain"] * 3 + ["rule"] * 12)
        hooks = {cmd["add"]["chain"]["name"]: cmd["add"]["chain"] for cmd in cmds[3:6]}
        for name in ("input", "forward"):
            self.assertEqual({key: hooks[name][key] for key in ("type", "hook", "prio", "policy")},
                             {"type": "filter", "hook": name, "prio": 0, "policy": "accept"})
        self.assertNotIn("hook", hooks["mobile"])

    def test_hold_loads_once_and_replaces_what_differs(self):
        ports = (32768, 60999)
        nft = FakeNft()
        table = nftables.Table(nft)

        def hold(net="usb0", ports=ports):
            return table.hold("mobile", nftables.mobile(net, ports))
        self.assertTrue(hold())
        self.assertFalse(hold())
        self.assertEqual(len(nft.loads), 1)
        # other ports or another interface: the table is set anew
        self.assertTrue(hold(ports=(40000, 50000)))
        self.assertTrue(hold("usb1"))
        self.assertTrue(hold())
        self.assertEqual(len(nft.loads), 4)
        # handles and the version of the library do not count as a difference
        for item in nft.table:
            next(iter(item.values()))["handle"] += 100
        self.assertFalse(hold())
        held = json.dumps(nft.table)
        rule = {"family": "inet", "table": "mowbite", "chain": "mobile", "handle": 900}
        foreign = (
            # a rule of someone else in a chain, at its end or its start
            lambda items: items.append({"rule": dict(rule, expr=[{"accept": None}])}),
            lambda items: items.insert(1, {"rule": dict(rule, expr=[{"accept": None}])}),
            # a rule gone, two rules swapped, a comment on a rule
            lambda items: items.pop(),
            lambda items: items.__setitem__(slice(-2, None), items[:-3:-1]),
            lambda items: items[-1]["rule"].update(comment="x"),
            # a chain without its hook or with another policy, one chain more, a set
            lambda items: [item["chain"].pop("hook") for item in items
                           if item.get("chain", {}).get("name") == "input"],
            lambda items: [item["chain"].update(policy="drop") for item in items
                           if item.get("chain", {}).get("name") == "forward"],
            lambda items: items.append({"chain": {"family": "inet", "table": "mowbite", "name": "more",
                                                  "handle": 901}}),
            lambda items: items.append({"set": {"family": "inet", "table": "mowbite", "name": "s", "type": "ipv4_addr",
                                                "handle": 902}}),
            # no rules at all, the table switched off
            lambda items: items.__delitem__(slice(1, None)),
            lambda items: items[0]["table"].update(flags="dormant"),
        )
        for change in foreign:
            nft.table = json.loads(held)
            change(nft.table)
            self.assertTrue(hold(), nft.table)
            self.assertEqual(nftables.normalized(nft.table), nftables.normalized(json.loads(held)))
        # the table gone (someone flushed the rules): loaded again
        nft.table = None
        self.assertTrue(hold())

    def test_hold_fails_closed(self):
        part = nftables.mobile("usb0", (32768, 60999))
        nft = FakeNft()
        table = nftables.Table(nft)
        # the kernel holds something else than asked for after the load
        nft.forgets = [{"drop": None}]
        with self.assertRaisesRegex(nftables.Unavailable, "read back differ"):
            table.hold("mobile", part)
        nft.forgets = None
        self.assertTrue(table.hold("mobile", part))
        # no library: not even rules that were right before count
        nft.down = True
        with self.assertRaisesRegex(nftables.Unavailable, "libnftables"):
            table.hold("mobile", part)
        with self.assertRaises(ValueError):
            table.hold("other", part)

    def test_program(self):
        calls = []
        answers = []

        def run(argv, timeout=30, input=None, env=None):  # noqa: A002 - as command.run
            calls.append((argv, input))
            answer = answers.pop(0)
            if isinstance(answer, Exception):
                raise answer
            return answer

        program = nftables.Program(run)
        listing = [{"metainfo": {"version": "1.0.9"}}, {"table": {"family": "inet", "name": "mowbite", "handle": 1}}]
        answers.append((0, json.dumps({"nftables": listing}), ""))
        self.assertEqual(program([{"list": {"table": {"family": "inet", "name": "mowbite"}}}]), listing)
        argv, sent = calls[0]
        self.assertEqual(argv[:2], [sys.executable, "-I"])
        self.assertTrue(os.path.isfile(argv[2]) and argv[2].endswith("programs/nft_json.py"))
        self.assertEqual(json.loads(sent), {"nftables": [{"list": {"table": {"family": "inet", "name": "mowbite"}}}]})
        answers.append((0, "", ""))
        self.assertEqual(program([]), [])
        for answer in ((1, "", "internal:0:0-0: Error: Operation not permitted"), (2, "", "no libnftables.so.1"),
                       (124, "", "python3 did not end within 10 s"), (0, "not json", ""), (0, "[]", ""),
                       (0, '{"nftables": {}}', ""), FileNotFoundError("python3")):
            answers.append(answer)
            with self.assertRaises(nftables.Unavailable):
                program([])

    def test_rules_hold_against_packets(self):
        # Real packets between network namespaces of this test, with the rules set through libnftables.
        probe = os.path.join(os.path.dirname(os.path.realpath(__file__)), "firewall_probe.py")
        try:
            done = subprocess.run(["unshare", "-rn", sys.executable, "-I", probe], capture_output=True, text=True,
                                  timeout=120)
        except (FileNotFoundError, subprocess.TimeoutExpired) as error:
            self.skipTest(f"no unshare: {error}")
        if done.returncode == 3 or done.stderr.startswith("unshare:"):
            self.skipTest(done.stderr.strip().splitlines()[-1])
        self.assertEqual(done.returncode, 0, done.stderr)
        result = json.loads(done.stdout)
        self.assertEqual(result["loaded"], [True, False])
        # without the rules every probe gets through; a closed port answers each segment with RST
        closed = {name for name in result["open"] if name.endswith("closed port")}
        self.assertEqual(len(closed), 5)
        if not result["forwarding"]:
            print("the namespace does not forward: forwarding not probed", file=sys.stderr)
            for answers in (result["open"], result["held"]):
                del answers["forward from outside"], answers["forward to outside"]
        self.assertEqual(result["open"], {name: "refused" if name in closed else "open" for name in result["open"]})
        still_open = {"tcp out", "tcp in from home", "udp dns answer", "udp dns answer, lowest port",
                      "udp dns answer, highest port", "udp ntp answer", "udp dhcp answer", "ping out"}
        # an ACK counts as an answer and passes; the kernel refuses it
        wanted = {name: "open" if name in still_open else "silent" for name in result["held"]}
        wanted["tcp ack to a closed port"] = "refused"
        self.assertEqual(result["held"], wanted)
        self.assertEqual(len(wanted), 26 if result["forwarding"] else 24)

    def test_profile(self):
        text = cellular.connection_profile("usb0")
        self.assertIn("interface-name=usb0", text)
        self.assertIn("route-metric=900", text)
        self.assertIn("autoconnect=false", text)
        self.assertIn("[ipv6]\nmethod=disabled", text)


class DataAndModes(Base):
    def test_always_brings_up_data_behind_wifi(self):
        self.cell.set(mode="always")
        self.pump(5)
        status = self.cell.get()
        self.assertEqual((status["state"], status["route"]), ("data", True))
        self.assertEqual((status["operator"], status["tech"], status["signal"]["rsrp"]), ("Telekom.de", "LTE", -105))
        self.assertEqual(status["usage"]["rx"], 0)
        names = [c[0][0] + " " + " ".join(c[0][1:3]) for c in self.commands]
        self.assertLess(names.index("firewall hold"), names.index("nmcli --wait 45"))
        profile = os.path.join(self.paths.nm_connections, "mowbite-cellular.nmconnection")
        self.assertEqual(os.stat(profile).st_mode & 0o777, 0o600)
        self.assertIn("route-metric=900", open(profile).read())
        self.assertIn("AT+QIACT=1", self.modem.calls)
        self.assertIn('AT+CGDCONT=1,"IP","INTERNET.TELEKOM"', self.modem.calls)

    def test_public_address_keeps_data_off(self):
        self.modem.pdp = "80.187.1.2"
        self.cell.set(mode="always")
        self.pump(5)
        status = self.cell.get()
        self.assertEqual((status["state"], status["route"]), ("registered", False))
        self.assertIn("80.187.1.2, reachable from the internet", status["message"])
        self.assertIn(["nmcli", "connection", "down", "id", "mowbite-cellular"], [c[0] for c in self.commands])
        # not dialed again within the hour
        ups = lambda: sum(1 for c in self.commands if c[0][1:3] == ["--wait", "45"])  # noqa: E731
        before = ups()
        self.pump(cellular.EXPOSED_RETRY - 120, 10.0)
        self.assertEqual(ups(), before)

    def test_address_turning_public_takes_data_down(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        self.modem.pdp = "80.187.1.2"
        self.pump(cellular.WATCH_EVERY + 1)
        self.assertFalse(self.cell.get()["route"])
        self.assertIn("reachable from the internet", self.cell.get()["message"])

    def test_ipv6_is_switched_off_or_no_data(self):
        conf = os.path.join(self.tmp, "proc/sys/net/ipv6/conf/usb0")
        os.makedirs(conf)
        flag = os.path.join(conf, "disable_ipv6")
        with open(flag, "w") as f:
            f.write("0\n")
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        with open(flag) as f:
            self.assertEqual(f.read(), "1")

    def test_ipv6_that_stays_on_keeps_data_off(self):
        # a flag that cannot be read or written
        os.makedirs(os.path.join(self.tmp, "proc/sys/net/ipv6/conf/usb0/disable_ipv6"))
        self.cell.set(mode="always")
        self.pump(5)
        self.assertFalse(self.cell.get()["route"])
        self.assertIn("IPv6", self.cell.get()["message"])

    def test_unknown_address_of_the_network_keeps_data_off(self):
        self.modem.pdp = ""
        self.cell.set(mode="always")
        self.pump(5)
        self.assertFalse(self.cell.get()["route"])
        self.assertIn("did not tell the address", self.cell.get()["message"])

    def test_address_not_yet_there_is_tried_again_soon(self):
        self.modem.pdp = "0.0.0.0"
        self.cell.set(mode="always")
        self.pump(5)
        self.assertFalse(self.cell.get()["route"])
        self.modem.pdp = "10.170.3.4"
        self.pump(cellular.DATA_RETRY + 5)
        self.assertTrue(self.cell.get()["route"])

    def test_default_bearer_of_the_network_is_taken_without_dialing(self):
        self.modem.pdp, self.modem.bearer = "0.0.0.0", "10.128.24.118"
        self.cell.set(mode="always")
        self.pump(5)
        self.assertTrue(self.cell.get()["route"])
        self.assertNotIn("AT+QIACT=1", self.modem.calls)

    def test_only_the_internet_context_counts_for_the_address(self):
        # IMS with a private address on a lower context than the internet bearer with a public one
        self.modem.override = {
            "AT+CGDCONT?": ['+CGDCONT: 1,"IP","INTERNET.TELEKOM","0.0.0.0"', '+CGDCONT: 2,"IPV4V6","ims","0.0.0.0"',
                            '+CGDCONT: 3,"IPV4V6","internet.telekom","0.0.0.0"'],
            "AT+CGPADDR": ['+CGPADDR: 1,"0.0.0.0"', '+CGPADDR: 2,"10.1.1.1"', '+CGPADDR: 3,"80.187.1.2"']}
        self.cell.set(mode="always")
        self.pump(5)
        self.assertFalse(self.cell.get()["route"])
        self.assertIn("80.187.1.2, reachable from the internet", self.cell.get()["message"])

    def test_missing_address_waits_longer_and_leaves_networkmanager_alone(self):
        self.modem.pdp = "0.0.0.0"
        self.cell.set(mode="always")
        dials = lambda: self.modem.calls.count("AT+QIACT=1")  # noqa: E731
        self.pump(5)
        self.assertEqual(dials(), 1)
        self.assertIn("did not tell the address", self.cell.get()["message"])
        self.pump(2 * cellular.DATA_RETRY + 10, 5.0)
        self.assertEqual(dials(), 2)
        self.pump(cellular.NO_ADDRESS_RETRY_MAX * 3, 10.0)
        self.assertLessEqual(dials(), 10)
        self.assertFalse([c for c in self.commands if c[0][:1] == ["nmcli"] and "up" in c[0]])
        # a valid address after the hour of waiting brings the data up and the wait back to the start
        self.modem.pdp = "10.170.3.4"
        self.pump(cellular.NO_ADDRESS_RETRY_MAX + 10, 10.0)
        self.assertTrue(self.cell.get()["route"])
        self.assertEqual(self.cell._no_address_wait, cellular.DATA_RETRY)

    def test_a_cause_that_stays_ends_in_a_fault(self):
        self.cell.set(mode="always")
        self.pump(3)
        os.makedirs(os.path.join(self.tmp, "proc/sys/net/ipv6/conf/usb0/disable_ipv6"))
        self.pump(cellular.RESTARTS_PER_HOUR * 200, 5.0)
        status = self.cell.get()
        self.assertEqual(status["state"], "fault")
        self.assertIn("IPv6 stays on", status["message"])
        powered_on = self.cell.log.read().count("power on: pins set")
        self.pump(600, 5.0)
        self.assertEqual(self.cell.log.read().count("power on: pins set"), powered_on)

    def test_without_apn_still_ipv4_only(self):
        with mock.patch.object(modem, "auto_apn", return_value=None):
            self.cell.set(mode="always")
            self.pump(3)
        self.assertIn('AT+CGDCONT=1,"IP",""', self.modem.calls)

    def test_guard_watches_ipv6_without_data(self):
        self.nmcli_code = 1
        self.cell.set(mode="always")
        self.pump(5)
        self.assertEqual(self.cell.get()["state"], "registered")
        os.makedirs(os.path.join(self.tmp, "proc/sys/net/ipv6/conf/usb0/disable_ipv6"))
        self.pump(cellular.GUARD_EVERY + 1)
        status = self.cell.get()
        self.assertEqual(status["state"], "off")
        self.assertIn("IPv6 stays on over usb0", status["message"])

    def test_modem_interface_under_another_name_turns_it_off(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        driver = os.path.join(self.tmp, "drivers/rndis_host")
        os.makedirs(driver)
        os.makedirs(os.path.join(self.tmp, "sys/class/net/usb1/device"))
        os.symlink(driver, os.path.join(self.tmp, "sys/class/net/usb1/device/driver"))
        self.pump(cellular.GUARD_EVERY + 1)
        status = self.cell.get()
        self.assertEqual(status["state"], "off")
        self.assertIn("called usb1", status["message"])

    def test_ports_for_answers_from_the_kernel(self):
        path = os.path.join(self.tmp, "proc/sys/net/ipv4")
        os.makedirs(path)
        with open(os.path.join(path, "ip_local_port_range"), "w") as f:
            f.write("40000\t50000\n")
        self.assertEqual(self.cell._ports(), (40000, 50000))
        os.remove(os.path.join(path, "ip_local_port_range"))
        self.assertEqual(self.cell._ports(), cellular.PORTS)

    def test_not_ready_before_the_profiles_are_read(self):
        self.assertFalse(self.cell.get()["esim_ready"])
        self.assertIsNone(self.cell.get()["profile"])

    def test_off_and_no_wifi(self):
        self.pump(3)
        self.assertEqual(self.cell.get()["state"], "off")
        self.cell.set(mode="no_wifi", ntrip="wifi")
        self.pump(200)
        self.assertEqual(self.cell.get()["state"], "off")
        self.wifi = False
        self.pump(30)
        self.assertEqual(self.cell.get()["state"], "off")
        self.pump(60)
        self.assertEqual(self.cell.get()["state"], "data")
        self.wifi = True
        self.pump(60)
        self.assertEqual(self.cell.get()["state"], "data")
        self.pump(80)
        self.assertEqual(self.cell.get()["state"], "off")
        self.assertIn("AT+QPOWD=1", self.modem.calls)
        self.assertTrue(self.port_gone())
        self.assertIn(["nmcli", "connection", "down", "id", "mowbite-cellular"],
                      [c[0] for c in self.commands])

    def test_an_alarm_brings_the_modem_up_beside_the_wlan(self):
        self.cell.set(mode="no_wifi", ntrip="wifi")
        self.pump(200)
        self.assertEqual(self.cell.get()["state"], "off")
        self.cell.need(60)
        self.pump(5)
        self.assertEqual(self.cell.get()["state"], "data")
        self.cell.need(60)
        self.pump(50)
        self.assertEqual(self.cell.get()["state"], "data")
        # Nobody asks any more.
        self.pump(15)
        self.assertEqual(self.cell.get()["state"], "off")
        self.cell.need(1e9)
        self.pump(cellular.NEED_MAX - 10)
        self.assertEqual(self.cell.get()["state"], "data")
        self.pump(20)
        self.assertEqual(self.cell.get()["state"], "off")
        self.cell.need(60)
        self.pump(5)
        self.cell.need(0)
        self.pump(5)
        self.assertEqual(self.cell.get()["state"], "off")

    def test_an_alarm_leaves_a_modem_that_is_off_alone(self):
        self.cell.set(mode="off", ntrip="wifi")
        self.cell.need(60)
        self.pump(30)
        self.assertEqual(self.cell.get()["state"], "off")
        self.assertFalse(self.cell._powered)

    def test_lost_data_is_noticed_and_dialed_again(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        self.usb0 = "disconnected"
        self.pump(cellular.WATCH_EVERY + 1)
        self.assertFalse(self.cell.get()["route"])
        self.usb0 = "connected"
        self.pump(cellular.DATA_RETRY + cellular.WATCH_EVERY)
        self.assertTrue(self.cell.get()["route"])

    def test_list_is_queued_once(self):
        for _ in range(20):
            self.cell.esim_list(refresh=True)
        self.assertEqual(self.cell._jobs.qsize(), 1)

    def test_no_data_without_nm_address(self):
        self.nmcli_code = 1
        self.cell.set(mode="always")
        self.pump(5)
        status = self.cell.get()
        self.assertEqual((status["state"], status["route"]), ("registered", False))
        self.assertIn("no address over usb0", status["message"])

    def test_mode_is_kept(self):
        self.assertEqual({k: self.cell.get()[k] for k in cellular.SWITCHES},
                         {"updates_cellular": False, "live_cellular": False, "roaming": False})
        self.cell.set(mode="always", apn="internet.example", live_cellular=True)
        again = cellular.Cellular(self.paths, self.execute, modem.TRON, lambda: True, lambda: True, self.clock.sleep,
                                  self.clock, self.clock.wall, self.gpio_write)
        self.assertEqual(again.config(), {"mode": "always", "apn": "internet.example", "limit_mb": None,
                                          "ntrip": "auto", "updates_cellular": False, "live_cellular": True,
                                          "roaming": False})
        for bad in ({"roaming": 1}, {"live_cellular": "true"}, {"updates_cellular": None}, {"other": True}):
            with self.assertRaises(cellular.Invalid):
                self.cell.set(**bad)
        with self.assertRaises(cellular.Invalid):
            self.cell.set(mode="sometimes")
        with self.assertRaises(cellular.Invalid):
            self.cell.set(apn='x"; AT+QPOWD=1')

    def test_without_firewall_no_modem(self):
        self.firewall_ok = False
        self.cell.set(mode="always")
        self.pump(5)
        self.assertEqual(self.cell.get()["state"], "off")
        self.assertIn("no firewall", self.cell.get()["message"])
        self.assertEqual(self.cell.get()["reason"], "NO_FIREWALL")
        self.assertEqual(self.writes, [])

    def test_a_modem_that_cannot_run_says_so_while_it_is_off(self):
        self.firewall_ok = False
        self.assertEqual(self.cell.get()["mode"], "off")
        self.cell.tick()
        self.assertEqual((self.cell.get()["state"], self.cell.get()["reason"]), ("off", "NO_FIREWALL"))
        self.assertEqual(self.events[-1]["reason"], "NO_FIREWALL")
        self.assertEqual(self.writes, [])
        # Tried again after a while, not at every round.
        tried = len(self.commands)
        self.cell.tick()
        self.assertEqual(len(self.commands), tried)
        self.firewall_ok = True
        self.clock.sleep(cellular.FIREWALL_RETRY)
        self.cell.tick()
        self.assertIsNone(self.cell.get()["reason"])
        self.assertIsNone(self.events[-1]["reason"])


class Watchdog(Base):
    def test_three_silences_restart_then_fault(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell._powered)
        for round_ in range(4):
            self.modem.silent = True
            for _ in range(3):
                self.clock.sleep(cellular.WATCH_EVERY)
                self.cell.tick()
            if round_ < 3:
                self.assertTrue(self.cell._powered, round_)
                self.assertEqual(len(self.cell._restarts), round_ + 1)
        status = self.cell.get()
        self.assertEqual(status["state"], "fault")
        self.assertIn("3 times within an hour", status["message"])
        self.assertEqual(len(self.cell._restarts), 3)
        self.assertFalse([n for n in os.listdir(self.paths.gpio) if n.startswith("gpio")])
        # stays off until set() again
        self.modem.silent = False
        self.pump(100)
        self.assertFalse(self.cell._powered)
        self.cell.set(mode="always")
        self.pump(5)
        self.assertEqual(self.cell.get()["state"], "data")

    def test_fault_of_restarts_is_tried_anew_after_an_hour(self):
        self.cell.set(mode="always")
        self.pump(3)
        for _ in range(4):
            self.modem.silent = True
            for _ in range(3):
                self.clock.sleep(cellular.WATCH_EVERY)
                self.cell.tick()
        self.assertEqual(self.cell.get()["state"], "fault")
        self.modem.silent = False
        self.pump(cellular.FAULT_RETRY - 60, step=30)
        self.assertEqual(self.cell.get()["state"], "fault")
        self.pump(120, step=5)
        self.assertEqual(self.cell.get()["state"], "data")

    # Without a network the modem is restarted until the fault; the wait left until its next try.
    def _until_fault(self):
        for _ in range(int(4 * cellular.UNREGISTERED_RESTART / 15) + 100):
            if self.cell.get()["state"] == "fault":
                return self.cell._fault_retry_at - self.clock()
            self.pump(15, 15.0)
        self.fail("no fault")

    def test_the_wait_after_a_fault_doubles_up_to_a_day(self):
        self.modem.registered = "+CEREG: 0,2"
        self.cell.set(mode="always")
        waits = []
        for _ in range(7):
            waits.append(self._until_fault())
            self.pump(waits[-1] + 15, 15.0)
        for got, want in zip(waits, [3600, 7200, 14400, 28800, 57600, 86400, 86400]):
            self.assertAlmostEqual(got, want, delta=60)

    def test_the_wait_after_a_fault_starts_anew_with_a_network(self):
        self.modem.registered = "+CEREG: 0,2"
        self.cell.set(mode="always")
        self.pump(self._until_fault() + 15, 15.0)
        self.assertAlmostEqual(self._until_fault(), 2 * cellular.FAULT_RETRY, delta=60)
        self.modem.registered = "+CEREG: 0,1"
        self.pump(2 * cellular.FAULT_RETRY + 120, 15.0)
        self.assertEqual(self.cell.get()["state"], "data")
        self.modem.registered = "+CEREG: 0,2"
        self.assertAlmostEqual(self._until_fault(), cellular.FAULT_RETRY, delta=60)

    def test_the_owner_trying_again_starts_the_wait_anew(self):
        self.modem.registered = "+CEREG: 0,2"
        self.cell.set(mode="always")
        self.pump(self._until_fault() + 15, 15.0)
        self.assertAlmostEqual(self._until_fault(), 2 * cellular.FAULT_RETRY, delta=60)
        self.cell.restart()
        self.pump(15, 15.0)
        self.assertAlmostEqual(self._until_fault(), cellular.FAULT_RETRY, delta=60)

    def test_without_lte_an_sms_goes_over_gsm(self):
        self.modem.registered = "+CEREG: 0,0"
        for gsm in ("+CREG: 0,1", "+CREG: 0,5", "+CREG: 0,6"):
            self.modem.gsm = gsm
            self.cell.sms_send("+4915112345678", gsm, "emergency")
            self.cell.tick()
            self.assertEqual(self.modem.sms[-1:], [("+4915112345678", gsm)])

    def test_data_only_where_the_network_has_it(self):
        self.modem.registered = "+CEREG: 0,0"
        self.modem.gsm = "+CREG: 0,1"
        self.cell.set(mode="always")
        self.pump(4 * cellular.UNREGISTERED_RESTART, 15.0)
        self.assertEqual(self.cell.get()["state"], "registered")
        self.assertNotIn("AT+QIACT=1", self.modem.calls)
        self.modem.gsm_data = "+CGREG: 0,1"
        self.pump(120, 15.0)
        self.assertEqual(self.cell.get()["state"], "data")

    def test_an_sms_in_the_wait_of_a_fault_goes_out_and_ends_it_with_a_network(self):
        self.modem.registered = "+CEREG: 0,2"
        self.cell.set(mode="always")
        self.pump(self._until_fault() + 15, 15.0)
        self._until_fault()
        self.modem.registered = "+CEREG: 0,1"
        self.cell.sms_send("+4915112345678", "Angehoben", "emergency")
        self.cell.tick()
        self.assertEqual(self.modem.sms, [("+4915112345678", "Angehoben")])
        self.assertNotEqual(self.cell.get()["state"], "fault")
        self.assertEqual(self.cell._fault_wait, cellular.FAULT_RETRY)
        self.assertIn("fault: ended, the modem found a network", self.cell.log.read())

    def test_an_sms_in_the_wait_of_a_fault_without_a_network_leaves_the_wait(self):
        self.modem.registered = "+CEREG: 0,2"
        self.cell.set(mode="always")
        self._until_fault()
        retry_at, wait = self.cell._fault_retry_at, self.cell._fault_wait
        self.cell.sms_send("+4915112345678", "Angehoben", "emergency")
        self.cell.tick()
        self.assertEqual(self.modem.sms, [])
        self.assertEqual(self.cell.get()["state"], "fault")
        self.assertEqual((self.cell._fault_retry_at, self.cell._fault_wait), (retry_at, wait))
        self.pump(60, 15.0)
        self.assertFalse(self.cell._powered)

    def test_an_sms_does_not_start_the_modem_in_a_fault_of_the_protection(self):
        with self.cell._lock:
            self.cell._fault = "the modem was turned off 3 times within an hour: no rules"
        self.cell.sms_send("+4915112345678", "Angehoben", "emergency")
        self.cell.tick()
        self.assertEqual(self.modem.sms, [])
        self.assertFalse(self.cell._powered)
        self.assertIn("sms: failed", self.cell.log.read())

    def test_restart_after_a_fault_tries_again(self):
        self.cell.set(mode="always")
        self.pump(3)
        for _ in range(4):
            self.modem.silent = True
            for _ in range(3):
                self.clock.sleep(cellular.WATCH_EVERY)
                self.cell.tick()
        self.assertEqual(self.cell.get()["state"], "fault")
        self.modem.silent = False
        self.cell.restart()
        self.pump(5)
        self.assertEqual(self.cell.get()["state"], "data")
        self.assertEqual(self.cell.get()["mode"], "always")

    def test_the_thread_runs(self):
        self.cell.set(mode="always")
        self.cell.start()
        try:
            end = time.monotonic() + 10
            while time.monotonic() < end and self.cell.get()["state"] != "data":
                time.sleep(0.05)
            self.assertEqual(self.cell.get()["state"], "data")
            self.assertTrue(self.cell._thread.is_alive())
        finally:
            self.cell.stop()
        self.assertFalse(self.cell._thread.is_alive())

    def test_a_broken_log_loses_lines_not_pins(self):
        os.makedirs(self.paths.cellular_dir, exist_ok=True)
        self.cell.log.path = os.path.join(self.paths.cellular_dir, "config.json", "x.log")
        with open(os.path.join(self.paths.cellular_dir, "config.json"), "w") as f:
            f.write("{}")
        self.cell.log.line("nothing")
        self.modem.appear = lambda: None
        self.assertFalse(self.cell._bring_up())
        self.assertFalse([n for n in os.listdir(self.paths.gpio) if n.startswith("gpio")])

    def test_apn_of_the_profile_is_null(self):
        self.assertIsNone(self.cell.get()["apn"])
        self.cell.set(apn="a.b")
        self.assertEqual(self.cell.get()["apn"], "a.b")
        self.cell.set(apn=None)
        self.assertIsNone(self.cell.get()["apn"])
        self.cell.set(apn="a.b")
        self.cell.set(apn="")
        self.assertIsNone(self.cell.get()["apn"])
        self.cell.set(mode="off")
        self.assertEqual(self.cell.config()["apn"], "")

    def test_settings_do_not_reset_the_budget(self):
        self.cell._restarts = [self.clock.now - 10, self.clock.now - 5]
        self.cell.set(apn="")
        self.cell.set(mode="off")
        self.assertEqual(len(self.cell._recent()), 2)
        self.cell._fault = "x"
        self.cell.set(apn="a.b")
        self.assertEqual(self.cell._fault, "x")
        self.cell.set(mode="off")
        self.assertIsNone(self.cell._fault)
        self.assertEqual(self.cell._recent(), [])

    def test_restart_waits_for_mowing_and_has_a_budget(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.may_change = False
        with self.assertRaises(Refused):
            self.cell.restart()
        self.may_change = True
        self.cell.restart()
        self.may_change = False
        before = self.modem.calls.count("AT+QPOWD=1")
        self.cell.tick()
        self.assertEqual(self.modem.calls.count("AT+QPOWD=1"), before)
        self.may_change = True
        self.cell._restarts = [self.clock.now] * 3
        self.cell.restart()
        self.cell.tick()
        self.assertEqual(self.modem.calls.count("AT+QPOWD=1"), before)
        job = self.cell.get()["job"]
        self.assertEqual((job["op"], job["state"], job["reason"]), ("restart", "failed", "BUSY"))
        self.cell._restarts = []
        self.cell.restart()
        self.cell.tick()
        self.assertEqual(self.modem.calls.count("AT+QPOWD=1"), before + 1)
        self.assertEqual(len(self.cell._recent()), 1)
        job = self.cell.get()["job"]
        self.assertEqual((job["op"], job["state"], job["reason"]), ("restart", "done", None))

    def test_apn_waits_for_rest_and_goes_in_with_the_new_dial(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.may_change = False
        self.cell.set(apn="other.apn")
        self.pump(5)
        self.assertNotIn('AT+CGDCONT=1,"IP","other.apn"', self.modem.calls)
        self.assertTrue(self.cell.get()["route"])
        downs = [c for c in self.commands if c[0][:2] == ["nmcli", "connection"] and "down" in c[0]]
        self.assertEqual(downs, [])
        self.may_change = True
        self.pump(cellular.DATA_RETRY + 5)
        downs = [c for c in self.commands if c[0][:2] == ["nmcli", "connection"] and "down" in c[0]]
        self.assertEqual(len(downs), 1)
        calls = self.modem.calls
        self.assertLess(calls.index("AT+QIDEACT=1"), calls.index('AT+CGDCONT=1,"IP","other.apn"'))
        self.assertTrue(self.cell.get()["route"])

    def test_firewall_gone_turns_the_modem_off(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        self.firewall_ok = False
        self.pump(cellular.WATCH_EVERY + 1)
        status = self.cell.get()
        self.assertEqual((status["state"], status["route"]), ("off", False))
        self.assertIn("no firewall", status["message"])
        self.assertTrue(self.port_gone())

    def test_adopt_without_firewall_turns_off(self):
        for pin in (130, 59, 142, 139):
            os.makedirs(os.path.join(self.paths.gpio, f"gpio{pin}"))
        self.modem.appear()
        self.firewall_ok = False
        self.cell.adopt()
        self.assertFalse(self.cell._powered)
        self.assertFalse([n for n in os.listdir(self.paths.gpio) if n.startswith("gpio")])

    def test_restart_budget_is_per_hour(self):
        self.cell._restarts = [self.clock.now - 3000, self.clock.now - 2000]
        self.assertEqual(len(self.cell._recent()), 2)
        self.clock.sleep(1500)
        self.assertEqual(len(self.cell._recent()), 1)

    def test_no_network_for_long_restarts(self):
        self.modem.registered = "+CEREG: 0,2"
        self.cell.set(mode="always")
        self.pump(cellular.UNREGISTERED_RESTART + 200, 15.0)
        self.assertGreaterEqual(self.modem.calls.count("AT+QPOWD=1"), 1)

    def test_start_failure_waits_and_gives_up(self):
        self.modem.appear = lambda: None
        self.cell.set(mode="always")
        for _ in range(3):
            self.cell.tick()
            self.clock.sleep(1000)
        self.assertEqual(self.cell.get()["state"], "fault")


class ESim(Base):
    def setUp(self):
        super().setUp()
        self.cell.set(mode="off")

    def job(self, call, *args):
        call(*args)
        self.cell.tick()

    def test_list_reads_and_shows_no_full_id_in_status(self):
        self.assertIsNone(self.cell.esim_list()["profiles"])
        self.cell.tick()
        profiles = self.cell.esim_list()["profiles"]
        self.assertEqual([p["class"] for p in profiles], ["provisioning", "operational"])
        self.assertEqual([p["deletable"] for p in profiles], [False, False])
        self.assertEqual(sorted(profiles[0]), ["class", "deletable", "enabled", "iccid", "name", "provider"])
        self.assertTrue(profiles[1]["enabled"])
        self.assertEqual(self.cell.get()["profile"]["iccid_tail"], ICCID_OPERATOR[-4:])
        self.assertTrue(self.cell.get()["esim_ready"])
        self.assertNotIn(ICCID_OPERATOR, json.dumps(self.cell.get()))
        # the modem was on for it and is off again (mode off)
        self.assertEqual(self.cell.get()["state"], "off")
        self.assertIn("AT+QPOWD=1", self.modem.calls)
        env = self.lpac_calls()[0][2]
        self.assertEqual(env["LPAC_APDU"], "at_csim")
        self.assertEqual(env["LPAC_APDU_AT_DEVICE"], self.cell.port_path)

    def test_lpac_of_the_running_os_before_the_one_of_the_base(self):
        self.cell.esim_list()
        self.cell.tick()
        argv, _, env = self.lpac_calls()[-1]
        self.assertEqual((argv[0], env["LD_LIBRARY_PATH"]), (self.paths.lpac + "/bin/lpac", self.paths.lpac + "/lib"))
        bundled = os.path.join(self.paths.os.current, "lpac")
        os.makedirs(os.path.join(bundled, "bin"))
        open(os.path.join(bundled, "bin", "lpac"), "w").close()
        self.cell.esim_list(True)
        self.cell.tick()
        argv, _, env = self.lpac_calls()[-1]
        self.assertEqual((argv[0], env["LD_LIBRARY_PATH"]), (bundled + "/bin/lpac", bundled + "/lib"))

    def test_download_keeps_the_code_out_of_everything(self):
        self.job(self.cell.esim_add, CODE, "pw-1234")
        status = self.cell.get()["job"]
        self.assertEqual((status["op"], status["state"], status["reason"]), ("add", "done", None))
        argv, stdin, _ = [c for c in self.lpac_calls() if c[0][1:3] == ["profile", "download"]][0]
        self.assertEqual(argv[1:], ["profile", "download", "-a", "-", "-c", "-"])
        self.assertEqual(stdin, CODE + "\npw-1234\n")
        everything = json.dumps([c[0] for c in self.commands]) + json.dumps(self.cell.get()) + self.cell.log.read()
        for secret in ("smdp.example", "ABCD-1234", "pw-1234"):
            self.assertNotIn(secret, everything)
        for path, text in self.all_text():
            for secret in ("ABCD-1234", "pw-1234"):
                self.assertNotIn(secret, text, path)
        notes = [c[0][1:] for c in self.lpac_calls() if c[0][1:3] == ["notification", "process"]]
        self.assertEqual(notes, [["notification", "process", "-r", "99"]])
        self.assertEqual(len(self.cell.esim_list()["profiles"]), 3)

    def test_failed_download_does_not_repeat_the_code(self):
        self.lpac_fail = f"cannot use {CODE} here, id ABCD-1234-EFGH-5678"
        self.job(self.cell.esim_add, CODE)
        status = self.cell.get()["job"]
        self.assertEqual((status["state"], status["reason"]), ("failed", "ESIM_FAILED"))
        self.assertNotIn("ABCD", json.dumps(status) + self.cell.log.read())
        self.assertNotIn("-c", [a for c in self.lpac_calls() for a in c[0]])

    def test_codes_are_checked(self):
        for bad in ("hello", CODE + "\n$extra", "LPA:1$a b$c", "", None, CODE + "\npw"):
            with self.assertRaises(cellular.Invalid):
                self.cell.esim_add(bad)
        with self.assertRaises(cellular.Invalid):
            self.cell.esim_add(CODE, "pw\nmore")
        self.assertEqual(cellular.check_code("1$smdp.example.net$ABCD$$1")[0], "1$smdp.example.net$ABCD$$1")

    def test_delete_rules(self):
        self.cell.tick()
        self.job(self.cell.esim_delete, ICCID_MAKER)
        self.assertEqual(self.cell.get()["job"]["reason"], "PROTECTED")
        self.assertIn("stays", self.cell.get()["job"]["message"])
        self.profiles[0]["profileState"] = "enabled"
        self.job(self.cell.esim_delete, ICCID_OPERATOR)
        self.assertIn("switch it off first", self.cell.get()["job"]["message"])
        self.assertEqual(self.cell.get()["job"]["reason"], "INVALID")
        self.profiles[1]["profileState"] = "disabled"
        self.job(self.cell.esim_delete, ICCID_OPERATOR)
        self.assertEqual(self.cell.get()["job"]["state"], "done")
        self.assertEqual([p["iccid"] for p in self.profiles], [ICCID_MAKER])
        self.assertIn(["profile", "delete", ICCID_OPERATOR], [c[0][1:] for c in self.lpac_calls()])
        with self.assertRaises(cellular.Invalid):
            self.cell.esim_delete("1234")

    def test_unknown_profile(self):
        self.job(self.cell.esim_delete, "89490200000000000000")
        self.assertEqual(self.cell.get()["job"]["state"], "failed")
        self.assertEqual(self.cell.get()["job"]["reason"], "NOT_FOUND")

    def test_enable_restarts_the_modem_and_forgets_the_apn(self):
        self.cell.set(apn="old.example")
        self.job(self.cell.esim_enable, ICCID_MAKER)
        self.assertEqual(self.cell.get()["job"]["state"], "done")
        self.assertIsNone(self.cell.get()["apn"])
        self.assertEqual(self.cell.config()["apn"], "")
        self.assertEqual([p["profileState"] for p in self.profiles], ["enabled", "disabled"])
        order = [c for c in self.modem.calls if c in ("AT+QPOWD=1", "AT+CFUN=1")]
        self.assertEqual(order.count("AT+CFUN=1"), 2)
        self.assertGreaterEqual(order.count("AT+QPOWD=1"), 2)
        self.assertEqual(self.cell.get()["profile"]["iccid_tail"], ICCID_MAKER[-4:])
        # only the maker's profile on: nothing to offer in the app
        self.assertFalse(self.cell.get()["esim_ready"])
        # only the notifications of the profile switched on go out, none for the one switched off
        notes = [c[0][1:] for c in self.lpac_calls() if c[0][1:3] == ["notification", "process"]]
        self.assertEqual(notes, [["notification", "process", "-r", ICCID_MAKER[-2:]]])

    def test_switch_with_failing_notification_still_restarts_the_modem(self):
        self.cell.set(apn="old.example")
        fake = self.lpac

        def lpac(args, stdin):
            if args[:2] == ["notification", "process"]:
                return 1, "", "no answer of the server"
            return fake(args, stdin)
        self.lpac = lpac
        self.job(self.cell.esim_enable, ICCID_MAKER)
        job = self.cell.get()["job"]
        self.assertEqual(job["state"], "done")
        self.assertIn("tried again", job["message"])
        self.assertEqual(self.cell.config()["apn"], "")
        order = [c for c in self.modem.calls if c in ("AT+QPOWD=1", "AT+CFUN=1")]
        self.assertEqual(order.count("AT+CFUN=1"), 2)
        # The next change sends the one left over as well.
        self.lpac = fake
        self.job(self.cell.esim_delete, ICCID_OPERATOR)
        self.assertEqual(self.cell.get()["job"]["state"], "done")
        notes = [c[0][4] for c in self.lpac_calls() if c[0][1:3] == ["notification", "process"]]
        self.assertEqual(notes, [ICCID_MAKER[-2:], ICCID_MAKER[-2:]])

    def test_nothing_that_cuts_while_mowing(self):
        self.may_change = False
        for call in (self.cell.esim_enable, self.cell.esim_disable, self.cell.esim_delete):
            with self.assertRaises(Refused) as why:
                call(ICCID_OPERATOR)
            self.assertEqual(why.exception.reason, "NOT_AT_REST")
        self.assertEqual(self.cell.esim_rename(ICCID_OPERATOR, "Home")["accepted"], True)
        self.assertEqual(self.cell.esim_add(CODE)["accepted"], True)

    def test_a_change_that_became_unwanted_waits_in_the_job_too(self):
        self.cell.esim_enable(ICCID_MAKER)
        self.may_change = False
        self.cell.tick()
        self.assertEqual(self.cell.get()["job"]["state"], "failed")
        self.assertEqual(self.lpac_calls(), [])

    def test_mowing_started_during_the_job(self):
        calls = []

        def may_change():
            calls.append(1)
            return len(calls) < 3
        self.cell.may_change = may_change
        self.job(self.cell.esim_enable, ICCID_MAKER)
        self.assertEqual(self.cell.get()["job"]["state"], "failed")
        self.assertNotIn(["profile", "enable", ICCID_MAKER], [c[0][1:] for c in self.lpac_calls()])

    def test_lpac_gets_a_fixed_environment(self):
        os.environ["LIBEUICC_DEBUG_HTTP"] = "1"
        self.addCleanup(os.environ.pop, "LIBEUICC_DEBUG_HTTP", None)
        self.cell.esim_list()
        self.cell.tick()
        env = self.lpac_calls()[0][2]
        self.assertEqual(sorted(env), ["LD_LIBRARY_PATH", "LPAC_APDU", "LPAC_APDU_AT_DEVICE", "PATH"])

    def test_nickname(self):
        self.job(self.cell.esim_rename, ICCID_OPERATOR, "Telekom Zuhause")
        self.assertIn(["profile", "nickname", ICCID_OPERATOR, "Telekom Zuhause"], [c[0][1:] for c in self.lpac_calls()])
        self.job(self.cell.esim_rename, ICCID_OPERATOR, "")
        self.assertIn(["profile", "nickname", ICCID_OPERATOR], [c[0][1:] for c in self.lpac_calls()])
        for bad in ("a\nb", "-x", "x" * 33, None):
            with self.assertRaises(cellular.Invalid):
                self.cell.esim_rename(ICCID_OPERATOR, bad)

    def test_without_lpac(self):
        def run(argv, timeout=30, input=None, env=None):
            if argv[0].endswith("/lpac"):
                raise FileNotFoundError
            return self.execute(argv, timeout, input, env)
        self.cell.command = run
        self.job(self.cell.esim_rename, ICCID_OPERATOR, "x")
        self.assertIn("not on this mower", self.cell.get()["job"]["message"])

    def test_only_one_esim_job_at_a_time(self):
        self.cell._op = {"op": "add", "state": "running", "message": None, "t": 0}
        with self.assertRaises(Refused):
            self.cell.esim_rename(ICCID_OPERATOR, "x")


class Sms(Base):
    def test_send(self):
        self.cell.sms_send("+4915112345678", "Notaus: Tron steht bei 12 Uhr. Müller", "emergency")
        self.cell.tick()
        self.assertEqual(self.modem.sms, [("+4915112345678", "Notaus: Tron steht bei 12 Uhr. Mueller")])
        log = self.cell.log.read()
        self.assertIn("sms emergency to ***678: sent", log)
        self.assertNotIn("4915112345678", log)
        self.assertNotIn("Mueller", log)
        self.assertEqual(self.cell.get()["state"], "off")

    def test_no_network_no_sms(self):
        self.modem.registered = "+CEREG: 0,3"
        self.cell.sms_send("+4915112345678", "hi")
        self.cell.tick()
        self.assertEqual(self.modem.sms, [])
        self.assertIn("sms: failed", self.cell.log.read())

    def test_bad_input(self):
        with self.assertRaises(Refused):
            self.cell.sms_send("015112345678", "hi")
        with self.assertRaises(Refused):
            self.cell.sms_send("+4915112345678", "")

    def test_incoming_is_read_deleted_never_acted_on(self):
        self.modem.inbox = [("+4915100000001", "STOP"), ("+4915100000002", "OK"), ("+4915100000003", "ERROR")]
        self.cell.set(mode="always")
        self.pump(3)
        for index in (1, 2, 3):
            self.assertIn(f"AT+CMGD={index}", self.modem.calls)
        log = self.cell.log.read()
        self.assertIn("3 received and deleted", log)
        self.assertNotIn("STOP", log)
        self.assertNotIn("4915100000001", log)
        # no command from a message: nothing but the known AT commands and the programs of the service
        self.assertFalse([c for c in self.commands if c[0][0] not in ("firewall", "nmcli")])


class Usage(Base):
    def counters(self, rx, tx):
        base = os.path.join(self.tmp, "sys/class/net/usb0/statistics")
        os.makedirs(base, exist_ok=True)
        for name, value in (("rx_bytes", rx), ("tx_bytes", tx)):
            with open(os.path.join(base, name), "w") as f:
                f.write(str(value))

    def usage(self):
        return self.cell.get()["usage"]

    def test_counting(self):
        self.counters(0, 0)
        self.cell.set(mode="always")
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        self.counters(1000, 200)
        self.pump(11)
        self.assertEqual((self.usage()["rx"], self.usage()["tx"]), (1000, 200))
        # the interface starts again at 0
        self.counters(50, 10)
        self.pump(11)
        self.assertEqual((self.usage()["rx"], self.usage()["tx"]), (1050, 210))
        self.counters(150, 10)
        self.pump(11)
        self.assertEqual(self.usage()["rx"], 1150)
        self.pump(70)
        saved = json.load(open(os.path.join(self.paths.cellular_dir, "usage.json")))
        self.assertEqual(saved["rx"], 1150)

    def test_month_rolls(self):
        self.counters(0, 0)
        self.cell.set(mode="always")
        self.pump(3)
        self.counters(500, 0)
        self.pump(11)
        self.cell._usage["month"] = "2026-11"
        self.counters(700, 0)
        self.pump(11)
        self.assertEqual(self.usage()["rx"], 200)
        self.assertNotEqual(self.usage()["month"], "2026-11")

    def test_new_month_resets_usage_without_data(self):
        os.makedirs(self.paths.cellular_dir, exist_ok=True)
        with open(os.path.join(self.paths.cellular_dir, "usage.json"), "w") as f:
            json.dump({"month": "2026-11", "rx": 2_000_000, "tx": 0}, f)
        self.counters(0, 0)
        self.cell = cellular.Cellular(self.paths, self.execute, modem.TRON, lambda: self.wifi, lambda: self.may_change,
                                      self.clock.sleep, self.clock, self.clock.wall, self.gpio_write, at_scale=0.1,
                                      firewall=self)
        self.cell.set(mode="always", limit_mb=1)
        self.pump(3)
        self.assertEqual(self.usage()["rx"], 0)
        self.assertNotEqual(self.usage()["month"], "2026-11")
        self.assertTrue(self.cell.get()["route"])

    def test_survives_a_restart_of_the_service(self):
        self.counters(0, 0)
        self.cell.set(mode="always")
        self.pump(3)
        self.counters(400, 40)
        self.pump(80)
        again = cellular.Cellular(self.paths, self.execute, modem.TRON, lambda: True, lambda: True, self.clock.sleep,
                                  self.clock, self.clock.wall, self.gpio_write)
        self.assertEqual(again.get()["usage"]["rx"], 400)

    def test_limit_stops_data_not_sms(self):
        self.counters(0, 0)
        self.cell.set(mode="always", limit_mb=1)
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])
        self.counters(800_000, 300_000)
        self.pump(11)
        status = self.cell.get()
        self.assertEqual((status["route"], status["usage"]["over"], status["usage"]["limit_mb"]), (False, True, 1))
        self.assertEqual(status["state"], "registered")
        self.pump(cellular.DATA_RETRY * 2)
        self.assertFalse(self.cell.get()["route"])
        self.cell.sms_send("+4915112345678", "Notaus")
        self.cell.tick()
        self.assertEqual(len(self.modem.sms), 1)
        # a new month or no limit: data again
        self.cell.set(limit_mb=None)
        self.pump(cellular.DATA_RETRY + 1)
        self.assertTrue(self.cell.get()["route"])
        with self.assertRaises(cellular.Invalid):
            self.cell.set(limit_mb=0)


class StayAlive(Base):
    """The EC200A starts anew by itself while nothing comes in."""

    counters = Usage.counters

    def setUp(self):
        super().setUp()
        self.asked, self.rx = [], 0
        self.cell.ask = self.answer
        self.counters(0, 0)

    def answer(self, net, server):
        self.assertEqual((net, server), ("usb0", "10.74.0.53"))
        self.asked.append(self.clock.now)
        self.came(120)

    def came(self, size):
        self.rx += size
        self.counters(self.rx, 0)

    def plug(self, product):
        for name, ids in (("usb5", ("1d6b", "0002")), ("5-1", ("2c7c", product))):
            base = os.path.join(self.tmp, "sys/bus/usb/devices", name)
            os.makedirs(base, exist_ok=True)
            for key, value in zip(("idVendor", "idProduct"), ids):
                with open(os.path.join(base, key), "w") as f:
                    f.write(value + "\n")

    def test_asks_at_once_and_while_nothing_else_comes_in(self):
        self.plug("6005")
        self.cell.set(mode="always")
        self.pump(3)
        self.assertEqual(len(self.asked), 1)
        self.pump(95)
        self.assertEqual(len(self.asked), 4)
        self.assertLessEqual(max(b - a for a, b in zip(self.asked, self.asked[1:])), cellular.ALIVE_EVERY + 2)
        # Corrections come in: no question, until a while after they end.
        for _ in range(100):
            self.came(300)
            self.pump(1)
        self.assertLessEqual(len(self.asked), 5)
        asked = len(self.asked)
        self.pump(2 * cellular.ALIVE_EVERY + 2)
        self.assertGreater(len(self.asked), asked)

    def test_only_with_data_and_this_modem(self):
        self.plug("0125")
        self.cell.set(mode="always")
        self.pump(95)
        self.assertTrue(self.cell.get()["route"])
        self.assertEqual(self.asked, [])
        self.plug("6005")
        self.cell.set(limit_mb=1)
        self.came(2_000_000)
        self.pump(12)
        self.asked.clear()
        self.pump(95)
        self.assertEqual(self.asked, [])

    def test_the_question(self):
        with mock.patch.object(cellular.socket, "socket") as made:
            wire = made.return_value.__enter__.return_value
            wire.recv.side_effect = OSError("timed out")
            cellular.ask_network("usb0", "10.74.0.53")
        wire.setsockopt.assert_called_once_with(cellular.socket.SOL_SOCKET, cellular.socket.SO_BINDTODEVICE, b"usb0")
        wire.connect.assert_called_once_with(("10.74.0.53", 53))
        self.assertEqual(wire.send.call_args[0][0][2:], bytes.fromhex("01000001000000000000 0000060001"))


class Api98(Base):
    """EID, the switches for the modem, the way of the default route and the warnings of the data limit."""

    def lpac(self, args, stdin):
        if args[:2] == ["chip", "info"] and not self.lpac_fail:
            return 0, json.dumps({"type": "lpa", "payload": {"code": 0, "message": "success", "data": {
                "eidValue": "89049032000001000000123456789012", "EUICCInfo2": {}}}}) + "\n", ""
        return super().lpac(args, stdin)

    def counters(self, rx, tx):
        base = os.path.join(self.tmp, "sys/class/net/usb0/statistics")
        os.makedirs(base, exist_ok=True)
        for name, value in (("rx_bytes", rx), ("tx_bytes", tx)):
            with open(os.path.join(base, name), "w") as f:
                f.write(str(value))

    def test_eid_read_once_and_never_logged(self):
        self.assertEqual(self.cell.esim_list(), {"eid": None, "profiles": None})
        self.pump(5)
        listed = self.cell.esim_list()
        self.assertEqual(listed["eid"], "89049032000001000000123456789012")
        self.assertEqual(len(listed["profiles"]), 2)
        self.cell.esim_list(refresh=True)
        self.pump(5)
        self.assertEqual(sum(1 for argv, _, _ in self.lpac_calls() if argv[1:3] == ["chip", "info"]), 1)
        for path, text in self.all_text():
            self.assertNotIn("123456789012", text, path)
        for event in self.events:
            self.assertNotIn("123456789012", json.dumps(event))

    def test_eid_failure_keeps_the_list(self):
        self.lpac_fail = "no chip"
        self.cell.esim_list()
        self.pump(5)
        self.lpac_fail = None
        self.cell.esim_list()
        self.pump(5)
        self.assertEqual(self.cell.esim_list()["eid"], "89049032000001000000123456789012")

    def test_route_only_with_the_default_over_the_modem(self):
        self.default_routes(("wlan0", 600), ("usb0", 900))
        self.cell.set(mode="always")
        self.pump(3)
        status = self.cell.get()
        self.assertEqual((status["state"], status["route"]), ("data", False))
        self.assertTrue(self.cell.downloads_allowed())
        self.assertEqual(self.flags, [{"route": False, "live_cellular": False}])
        # the WLAN goes: the default takes the modem
        self.default_routes(("usb0", 900))
        self.pump(2)
        self.assertTrue(self.cell.get()["route"])
        self.assertFalse(self.cell.downloads_allowed())
        self.assertEqual(self.flags[-1], {"route": True, "live_cellular": False})
        self.assertTrue(self.events[-1]["route"])
        self.cell.set(updates_cellular=True, live_cellular=True)
        self.pump(1)
        self.assertTrue(self.cell.downloads_allowed())
        self.assertEqual(self.flags[-1], {"route": True, "live_cellular": True})
        self.assertTrue(self.events[-1]["live_cellular"])
        # a route that is down does not count
        self.default_routes(("wlan0", 600), ("usb0", 900))
        self.pump(2)
        self.assertEqual(self.flags[-1], {"route": False, "live_cellular": True})
        # no data, no route, whatever the table says
        self.default_routes(("usb0", 900))
        self.cell.set(mode="off")
        self.pump(3)
        self.assertFalse(self.cell.get()["route"])

    def test_default_over(self):
        table = "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\n"
        self.assertFalse(cellular.default_over(table, "usb0"))
        down = table + "wlan0\t00000000\t0100A8C0\t0002\t0\t0\t600\t00000000\n"
        self.assertTrue(cellular.default_over(down + "usb0\t00000000\t0100A8C0\t0003\t0\t0\t900\t00000000\n",
                                              "usb0"))
        self.assertFalse(cellular.default_over(table + "eth0\t00000000\t01\t0003\t0\t0\t100\t00000000\n"
                                               "usb0\t00000000\t01\t0003\t0\t0\t900\t00000000\n", "usb0"))

    def test_roaming_goes_into_the_modem(self):
        self.cell.set(mode="always")
        self.pump(3)
        self.assertIn('AT+QCFG="roamservice",1,1', self.modem.calls)
        self.cell.set(roaming=True)
        self.pump(1)
        self.assertEqual(self.modem.calls[-1], 'AT+QCFG="roamservice",2,1')
        self.assertTrue(self.cell.get()["roaming"])
        # the fake modem refuses it: logged, and the modem still comes up with data
        self.cell.set(mode="off")
        self.pump(3)
        self.cell.set(mode="always")
        self.pump(cellular.DATA_RETRY + 1)
        self.assertEqual(self.cell.get()["state"], "data")
        self.assertIn("roaming not set", self.cell.log.read())

    def test_limit_warns_at_80_and_100_once_a_month(self):
        self.counters(0, 0)
        self.cell.set(mode="always", limit_mb=10)
        self.pump(3)
        self.counters(7_000_000, 500_000)
        self.pump(11)
        self.assertEqual(self.limits, [])
        self.counters(7_500_000, 600_000)
        self.pump(11)
        month = self.cell.get()["usage"]["month"]
        self.assertEqual(self.limits, [(80, month, 8, 10)])
        self.counters(7_900_000, 700_000)
        self.pump(11)
        self.assertEqual(len(self.limits), 1)
        self.counters(9_000_000, 1_000_000)
        self.pump(11)
        self.assertEqual(self.limits[-1], (100, month, 10, 10))
        self.assertFalse(self.cell.get()["route"])
        # a service started again does not warn twice
        again = cellular.Cellular(self.paths, self.execute, modem.TRON, lambda: True, lambda: True, self.clock.sleep,
                                  self.clock, self.clock.wall, self.gpio_write, on_limit=lambda *a: self.limits.append(a))
        again._check_limit()
        self.assertEqual(len(self.limits), 2)
        # a higher limit arms both again
        self.cell.set(limit_mb=100)
        self.pump(1)
        self.assertEqual(self.cell._usage["warned"], [])
        self.cell.set(limit_mb=10)
        self.pump(1)
        self.assertEqual([level for level, *_ in self.limits[2:]], [80, 100])

    def test_new_month_warns_again(self):
        self.counters(0, 0)
        self.cell.set(mode="always", limit_mb=1)
        self.pump(3)
        self.counters(850_000, 0)
        self.pump(11)
        self.assertEqual([level for level, *_ in self.limits], [80])
        self.cell._usage["month"] = "2026-11"
        self.counters(1_700_000, 0)
        self.pump(11)
        self.assertEqual([level for level, *_ in self.limits], [80, 80])


class Ntrip(Base):
    def up(self, ntrip="auto"):
        self.cell.set(mode="always", ntrip=ntrip)
        self.pump(3)
        self.assertTrue(self.cell.get()["route"])

    def test_interface_only_with_an_address(self):
        self.up("cellular")
        self.assertEqual(self.routes, ["usb0"])
        # no routing of its own: NTRIP binds to the interface
        self.assertFalse([c for c in self.commands if c[0][0] == "ip"])
        # the address gone while the link stays: back to the WLAN until it returns
        self.address = None
        self.pump(cellular.WATCH_EVERY + 1)
        self.assertEqual((self.cell.get()["ntrip_via"], self.routes[-1]), ("wifi", None))
        self.address = "10.74.9.9"
        self.pump(cellular.WATCH_EVERY + 1)
        self.assertEqual((self.cell.get()["ntrip_via"], self.routes[-1]), ("cellular", "usb0"))

    def test_auto_goes_over_the_modem_when_wifi_corrections_stall(self):
        self.up()
        self.assertEqual(self.cell.get()["ntrip_via"], "wifi")
        self.assertEqual(self.routes, [])
        self.cell.corrections(False)
        self.pump(5)
        self.assertEqual(self.cell.get()["ntrip_via"], "wifi")
        self.pump(6)
        self.assertEqual((self.cell.get()["ntrip"], self.cell.get()["ntrip_via"]), ("auto", "cellular"))
        self.assertEqual(self.routes, ["usb0"])
        self.cell.corrections(True)
        # back after 5 min of WLAN
        self.pump(cellular.NTRIP_BACK - 20, 5.0)
        self.assertEqual(self.cell.get()["ntrip_via"], "cellular")
        self.pump(40, 5.0)
        self.assertEqual(self.cell.get()["ntrip_via"], "wifi")
        self.assertEqual(self.routes, ["usb0", None])
        # failing again soon: it stays twice as long on the modem
        self.cell.corrections(False)
        self.pump(11)
        self.assertEqual(self.cell.get()["ntrip_via"], "cellular")
        self.assertEqual(self.cell._back_after, 2 * cellular.NTRIP_BACK)

    def test_auto_stays_on_the_modem_without_wifi(self):
        self.up()
        self.cell.corrections(False)
        self.pump(11)
        self.wifi = False
        self.pump(cellular.NTRIP_BACK + 60, 5.0)
        self.assertEqual(self.cell.get()["ntrip_via"], "cellular")

    def test_fixed_ways(self):
        self.up("cellular")
        self.assertEqual(self.cell.get()["ntrip_via"], "cellular")
        self.assertEqual(self.routes, ["usb0"])
        self.cell.set(ntrip="wifi")
        self.pump(1)
        self.assertEqual(self.cell.get()["ntrip_via"], "wifi")
        self.assertEqual(self.routes[-1], None)
        with self.assertRaises(cellular.Invalid):
            self.cell.set(ntrip="lora")

    def test_no_data_no_cellular_way(self):
        self.up("cellular")
        self.usb0 = "disconnected"
        self.nmcli_code = 1
        self.pump(cellular.WATCH_EVERY + 1)
        self.assertEqual(self.cell.get()["ntrip_via"], "wifi")
        self.assertEqual(self.routes[-1], None)

    def test_ntrip_keeps_the_modem_on_but_off_is_off(self):
        self.cell.set(mode="no_wifi", ntrip="auto")
        self.pump(3)
        self.assertTrue(self.cell._powered)
        self.cell.set(mode="off")
        self.pump(3)
        self.assertFalse(self.cell._powered)
        self.assertEqual(self.cell.get()["ntrip_via"], "wifi")

    def test_events_on_changes(self):
        self.up()
        states = [e["state"] for e in self.events]
        self.assertIn("data", states)
        self.assertEqual(len(states), len(set(states)))
        count = len(self.events)
        self.pump(5)
        self.assertEqual(len(self.events), count)
        self.cell.corrections(False)
        self.pump(11)
        self.assertEqual(self.events[-1]["ntrip_via"], "cellular")


class Gate(unittest.TestCase):
    OWNER = "+4915111111111"
    OTHER = "+4915122222222"

    def setUp(self):
        self.now = 1_765_350_000.0
        self.sent = []
        self.refuse = False
        self.done = []
        self.gate = alerts.SmsGate(self.send, lambda: self.now)

    def send(self, number, text, kind, done):
        if self.refuse:
            raise Refused("BUSY", "full")
        self.sent.append((number, text, kind))
        self.done.append(done)

    def test_position_only_to_the_owner(self):
        where = {"lat": 52.123456789, "lon": 8.5}
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "Tron weg!", where, owner=True), "queued")
        self.assertEqual(self.gate.sms(self.OTHER, "alarm", "Tron weg!", where), "queued")
        owner, other = self.sent
        self.assertTrue(owner[1].endswith("52.123457,8.500000 https://maps.google.com/?q=52.123457,8.500000"))
        self.assertEqual(other[1], "Tron weg!")

    def test_long_text_keeps_the_place_whole(self):
        self.gate.sms(self.OWNER, "alarm", "x" * 300, {"lat": -33.5, "lon": 151.25}, owner=True)
        text = self.sent[0][1]
        self.assertEqual(len(text), modem.SMS_MAX)
        self.assertTrue(text.endswith("?q=-33.500000,151.250000"))

    def test_cooldown_per_recipient_and_kind_and_day_limit(self):
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "a"), "queued")
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "b"), "waiting")
        # Another phase of the same kind is not held back: taken after moved, the clear of an emergency.
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "b", phase="again"), "queued")
        self.assertEqual(self.gate.sms(self.OWNER, "emergency", "c", phase="new"), "queued")
        self.assertEqual(self.gate.sms(self.OWNER, "emergency", "c", phase="clear"), "queued")
        with self.assertRaises(alerts.Invalid):
            self.gate.sms(self.OWNER, "alarm", "x", phase="later")
        self.assertEqual(self.gate.sms(self.OWNER, "emergency", "c"), "queued")
        self.assertEqual(self.gate.sms(self.OTHER, "alarm", "d"), "queued")
        self.now += alerts.COOLDOWN["alarm"]
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "e"), "queued")
        for _ in range(60):
            self.now += 301
            self.gate.sms(self.OWNER, "alarm", "f")
        self.assertEqual(len(self.sent), alerts.MAX_PER_DAY - alerts.RESERVED)
        self.assertEqual(self.gate.sms(self.OTHER, "rain", "g"), "limit")
        # The rest of the day is kept for an emergency and the clear of a problem.
        self.assertEqual(self.gate.sms(self.OTHER, "emergency", "g", phase="new"), "queued")
        self.assertEqual(self.gate.sms(self.OTHER, "alarm", "g", phase="clear"), "queued")
        self.now += 86400
        self.assertEqual(self.gate.sms(self.OTHER, "rain", "h"), "queued")

    def test_an_sms_that_did_not_go_out_gives_back_cooldown_and_day(self):
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "a"), "queued")
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "a"), "waiting")
        self.done[-1](False)
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "a"), "queued")
        self.done[-1](True)
        self.assertEqual(self.gate.sms(self.OWNER, "alarm", "a"), "waiting")
        # A day of SMS that all failed leaves the day free.
        for _ in range(alerts.MAX_PER_DAY):
            self.now += alerts.DEFAULT_COOLDOWN + 1
            self.gate.sms(self.OWNER, "rain", "b")
        self.assertEqual(self.gate.sms(self.OTHER, "rain", "c"), "limit")
        for done in self.done[2:]:
            done(False)
        self.assertEqual(self.gate.sms(self.OTHER, "rain", "c"), "queued")

    def test_what_became_of_an_sms_is_told_once(self):
        told = []

        def sms(kind):
            return self.gate.sms(self.OWNER, kind, "a", tell=lambda *what: told.append(what))
        sms("alarm")
        self.assertEqual(told, [])
        self.done[-1](False, "SMS_REJECTED", "+CMS ERROR: 350")
        sms("alarm")
        self.done[-1](True)
        sms("alarm")
        self.refuse = True
        sms("rain")
        self.assertEqual(told, [("failed", "SMS_REJECTED", "+CMS ERROR: 350"), ("sent", None, None),
                                ("held", "SMS_COOLDOWN", None), ("failed", "BUSY", None)])
        self.refuse = False
        self.gate._sent = [self.now] * alerts.MAX_PER_DAY
        sms("rain")
        self.assertEqual(told[-1], ("held", "SMS_LIMIT", None))

    def test_refused_and_checks(self):
        self.refuse = True
        self.assertEqual(self.gate.sms(self.OWNER, "emergency", "x"), "refused")
        self.refuse = False
        self.assertEqual(self.gate.sms(self.OWNER, "emergency", "x"), "queued")
        with self.assertRaises(Refused):
            self.gate.sms("0151", "emergency", "x")
        with self.assertRaises(alerts.Invalid):
            self.gate.sms(self.OWNER, "Theft!", "x")
        with self.assertRaises(alerts.Invalid):
            self.gate.sms(self.OWNER, "alarm", "x", {"lat": 91, "lon": 0}, owner=True)


if __name__ == "__main__":
    unittest.main()
