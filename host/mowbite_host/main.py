"""mowbite-host (mowbite-host.service): updates of MowBite OS, its app and of itself over the app and how
the OS is, beside the OS as root.

It answers update.* and host.* on the broker of the OS, keeps mowbite/host/status and mowbite/update/status retained,
looks for updates in the inbox every 6 h and on update.check, and installs at night when auto is on. Without the
broker it goes on and reconnects; the gate and the state of the OS come from files only. A new host confirms itself
after mowbite_boot.SETTLE s of its main loop, once connected when the host before it was.
"""
import fcntl
import json
import os
import signal
import socket
import sys
import time

import mowbite_boot
from mowbite_host import (auth, broker, carrier, cellular, command, gate, hotspot, installer, modem, net, nftables,
                          origin, os_state, paths, remote, service, updater, wifi)


# The socket of systemd for this service (Type=notify, WatchdogSec), none outside one. Taken out of the environment:
# a child that inherits NOTIFY_SOCKET reports there too (systemctl its exit status), and systemd logs each message.
NOTIFY_SOCKET = os.environ.pop("NOTIFY_SOCKET", None)


# A message to systemd; nothing without its socket.
def notify(text):
    address = NOTIFY_SOCKET
    if not address:
        return
    if address.startswith("@"):
        address = "\0" + address[1:]
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
        try:
            sock.sendto(text.encode(), address)
        except OSError:
            pass


class Settle:
    """Called from the main loop: after SETTLE s this start counts as good and a new host confirms itself. Until then
    update.status tells how far its trial is."""

    def __init__(self, tool, client):
        self.tool, self.client = tool, client
        # MOWBITE_HOST_SETTLE (s) shortens it for tests.
        self.after = float(os.environ.get("MOWBITE_HOST_SETTLE", mowbite_boot.SETTLE))
        self.began = time.monotonic()
        # This start ran long enough: from here on ending it by itself counts against no new host.
        self.over = self.done = False

    def __call__(self):
        if self.done:
            return
        ran = time.monotonic() - self.began
        self.tool.check_progress("host", ran, self.after)
        if ran < self.after:
            return
        self.over = True
        if self.tool.host_needs_broker() and not self.client.connected:
            return
        self.done = True
        mowbite_boot.settled()
        if self.tool.confirm_host():
            mowbite_boot.confirmed()


def mobile_of(where, platform, publish, at_rest, table=None):
    """The modem service of a platform with a modem, else None: its events CELLULAR and CELLULAR_LIMIT, the way of NTRIP
    and host/cellular go out on the broker; profile changes and restarts only at rest."""
    hardware = modem.HARDWARE.get(platform)
    if hardware is None:
        return None

    def changed(status):
        severity = "warning" if status["state"] == "fault" else "info"
        publish(auth.EVENT, json.dumps({"type": "CELLULAR", "severity": severity, "resume": "auto",
                                                  "cellular": status}), False)
    def limit(percent, month, used_mb, limit_mb):
        publish(auth.EVENT, json.dumps({"type": "CELLULAR_LIMIT", "percent": percent, "month": month,
                                        "used_mb": used_mb, "limit_mb": limit_mb,
                                        "severity": "warning" if percent >= 100 else "info", "resume": "auto"}), False)
    return cellular.Cellular(where, hardware=hardware, wifi_up=lambda: wifi.link_up(where), may_change=at_rest,
                             on_change=changed, firewall=table,
                             on_route=lambda net: publish(service.HOST_ROUTE, json.dumps({"interface": net}), True),
                             on_limit=limit,
                             on_cellular=lambda flags: publish(service.HOST_CELLULAR, json.dumps(flags), True))


def run():
    # Started by hand it would wait for the lock and take over from the service at its next restart. The program in the
    # rootfs checks this as well, before the start counts as a try of a new host.
    if sys.argv[1:] or not NOTIFY_SOCKET:
        print("mowbite-host is run by mowbite-host.service only; by hand: mowbite-update", file=sys.stderr)
        return 2
    return serve()


def serve():
    stopping = []
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))
    signal.signal(signal.SIGINT, lambda *_: stopping.append(True))
    where = paths.Paths(os.environ.get("MOWBITE_UPDATE_PREFIX", ""))
    notify("READY=1")
    # mowbite-update by hand or at boot holds the lock while it works.
    os.makedirs(os.path.dirname(where.lock), exist_ok=True)
    lock = open(where.lock, "w")
    waiting, trial = False, 0
    while True:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            break
        except BlockingIOError:
            if not waiting:
                print(f"another program holds {where.lock}: waiting for it", flush=True)
                waiting = True
                # The time a new host has to confirm itself (mowbite_boot.TRIAL) stands still until the lock is free.
                trial = signal.alarm(0)
            if stopping:
                return 0
            notify("WATCHDOG=1")
            time.sleep(1)
    if trial:
        signal.alarm(trial)
    for place in (*where.places.values(), where.host):
        os.makedirs(place.opt, exist_ok=True)

    host = None
    rpc = None
    # What the platform says about a repeater of the home WLAN, None without one.
    repeats = hotspot.platform(where)
    sound = auth.OsSound(lambda: rpc)
    # The login plays on the speaker of the host where it has one (Tron), else on the one of the OS (xCore board).
    def host_speaker():
        return bool(host and host.gesture.config)

    login = auth.Auth(where, command.run, at_rest=lambda: host.login_rest() if host else "the host starts",
                      quiet=sound.quiet, info=lambda: {"name": None, "platform": tool.platform()},
                      speaker=lambda: host_speaker() or sound.speaker(),
                      play=lambda notes: host and (host.gesture.play(notes) if host_speaker() else sound.play(notes)))
    try:
        session = gate.session_of_this_boot(where)
        login.prepare(at_rest=session is None or (session.get("clean") is False and session.get("state") == "IDLE"))
    except Exception as error:  # noqa: BLE001 - without the login the host still answers update.* and host.*
        print(f"login: {type(error).__name__}: {error}", flush=True)
        login.mode = "none"
    # The topics of the modem also where there is none: the platform is known only after the attach.
    client, rpc, check = broker.attach(where, "mowbite-host",
                                       [("rpc/request", 1), (service.REMOTE_CALL, 1),
                                        *((t, 1) for t in service.CELLULAR_TOPICS),
                                        *login.subscriptions()],
                                       other=lambda m: host and host.on_message(m),
                                       on_connect=lambda: host and host.connected(),
                                       will=(service.HOST_STATUS, service.OFFLINE), connection=login.connection())
    login.publish, login.rpc = client.publish, rpc
    login.connected = lambda: client.connected
    login.os_ready = lambda since: host is not None and (host.watch.read()["state"] != "running"
                                                          or check.seen_since(since))
    service_os = carrier.of(where)
    inbox = origin.Inbox(where, alive=lambda: notify("WATCHDOG=1"))
    tool = updater.Updater(where, service_os, installer.health_of(where, service_os, check), inbox, rpc,
                           net=net.of(where))
    check.api_of_running = tool.running_api
    # A switch of the host ends this process; systemd starts the new one.
    tool.restart_self = lambda: stopping.append(True)
    tool.connected = lambda: client.connected
    tool.judges_by_broker = True
    tool.power, tool.boards_heard = check.power, check.boards_heard
    tool.on_event = lambda event: client.publish(auth.EVENT, json.dumps(event), False)
    # A failure here (a full rootfs, a stop that was refused) is logged; the loop recovers again and host.* answers.
    for name, step in (("host_went_back", tool.host_went_back), ("recover", lambda: tool.recover(start_stopped=True)),
                       ("settle", lambda: installer.settle(where))):
        try:
            step()
        except Exception as error:  # noqa: BLE001
            print(f"{name}: {type(error).__name__}: {error}", flush=True)
    tool.login_needs = login.target_refusal
    login.files.on_change = tool.base_changed
    # One table of rules for the service: the modem, the repeater and the tunnel each hold their part of it.
    table = nftables.Table(always={nftables.TUNNEL: nftables.tunnel(remote.INTERFACE, remote.TCP, remote.UDP)})
    mobile = mobile_of(where, tool.platform(), client.publish, lambda: host.login_rest() is None, table)
    if mobile and tool.net:
        tool.net.may_download = mobile.downloads_allowed
    repeater = None
    if repeats is not None:
        repeater = hotspot.Hotspot(where, repeats, table,
                                   login_state=lambda: login.login.state if login.mode == "login" else None,
                                   at_rest=lambda: host.login_rest() is None,
                                   setup_open=lambda: host.gesture.until() is not None)
    away = None
    if login.mode != "none":
        away = remote.Remote(where, table, ready=lambda: login.mode == "login", event=tool.on_event)
    host = service.Host(where, tool, os_state.OsWatch(where, service_os, tool), service_os, client.publish,
                        auth=login if login.mode != "none" else None, cellular=mobile, hotspot=repeater,
                        remote=away, login_failed=login.mode == "none" and login.files.available())
    host.restart_self = lambda: stopping.append(True)
    settle = Settle(tool, client)
    host.login_again = lambda at_rest: settle.over and login.prepare_again(at_rest)
    client.start()
    if mobile:
        mobile.start()
    if repeater:
        repeater.start()
    if away:
        away.start()

    def alive():
        notify("WATCHDOG=1")
        settle()
    try:
        host.run(alive=alive, stop=lambda: bool(stopping))
    finally:
        notify("STOPPING=1")
        if away:
            away.stop()
        if repeater:
            repeater.stop()
        if mobile:
            mobile.stop()
        client.publish(service.HOST_STATUS, service.OFFLINE, True)
        time.sleep(0.2)
        client.stop()
    return 0
