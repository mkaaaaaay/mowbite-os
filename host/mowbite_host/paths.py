"""Where mowbite-host finds and keeps its files; tests give a prefix, on the mower it is empty."""
import os

import mowbite_boot

from mowbite_host import files

# The folder of this package, where pack.sh puts the kernel rules of the Tron.
PACKAGE = os.path.dirname(os.path.abspath(__file__))

# The OS reads these files from the environment of its service, the last one winning.
ENV_FILES = ("/usr/lib/mowbite/os.defaults", "/etc/mowbite/os.conf")


# The folder of each component and whether its installations lie over the one the OS brings along.
PLACES = {"os": ("/opt/mowbite", False), "app": ("/opt/mowbite-app", True)}


class Place:
    """The installations of a component: <opt>/<revision>, current, previous, before_previous, pending. overlay: the
    OS brings one along as <os>/<component>, and the link active names the own one while it is the one to use."""

    def __init__(self, component, opt, overlay):
        self.component, self.opt, self.overlay = component, opt, overlay
        self.current = self.of("current")
        self.previous = self.of("previous")
        self.before_previous = self.of("before_previous")
        self.pending = self.of("pending")
        self.active = self.of("active")

    def of(self, name):
        return os.path.join(self.opt, name)


class Paths:
    def __init__(self, prefix="", data_dir="/userdata/mowbite"):
        p = prefix
        self.prefix = prefix
        self.places = {component: Place(component, p + opt, overlay) for component, (opt, overlay) in PLACES.items()}
        self.os = self.places["os"]
        # Where hosts from before kept a planner of its own beside the OS (installer.drop_own_planner).
        self.own_planner = p + "/opt/mowbite-planner"
        self.signers = p + "/etc/mowbite/allowed_signers"
        # The version of the rootfs or base image, an integer; a bundle names the oldest it runs on.
        self.base = p + "/usr/lib/mowbite/base"
        self.os_setup = p + "/usr/lib/mowbite/os-setup"
        self.env_files = [p + path for path in ENV_FILES]
        self.inbox = p + "/userdata/mowbite-update/inbox"
        # Filled by mowbite-host from the net (net.py), root only.
        self.net = p + "/userdata/mowbite-update/net"
        # The installations of the host itself and the seed in the rootfs; mowbite_boot chooses between them.
        self.host = Place("host", p + mowbite_boot.OPT, False)
        self.host_seed = p + mowbite_boot.SEED
        self.host_back = p + mowbite_boot.BACK
        # State of the host and the root-owned copies it checks and unpacks.
        self.var = p + mowbite_boot.VAR
        self.state = self.var + "/update.json"
        self.stage = self.var + "/stage"
        # Held by mowbite-host while it runs, by mowbite-update while it works and by a tool of the rootfs that stops
        # the OS itself (mowbite-measure): the path stays.
        self.lock = p + "/run/mowbite-host.lock"
        self.crash = p + "/run/mowbite/crash"
        self.boot_id = p + "/proc/sys/kernel/random/boot_id"
        self.device_tree = p + "/proc/device-tree/compatible"
        # The trial period of a newly written rootfs (Tron): its mark and its tool.
        self.trial = p + "/etc/mowbite/probezeit"
        self.trial_tool = p + "/usr/lib/mowbite/probezeit"
        # Runs at the end of a power off and cuts the power of the boards too; only where the base brings it.
        self.power_off_tool = p + "/usr/lib/systemd/system-shutdown/mowbite-power-off"
        # A random id from the pack of the installer, the key of the proof in host.confirm_start.
        self.install_id = p + "/etc/mowbite/install-id"
        # The kernel (kernel.py): what runs, the kernel the installer wrote to recovery for one trial start, and the
        # rules of platform/tron/kernel that come with the host.
        self.osrelease = p + "/proc/sys/kernel/osrelease"
        self.kernel_trial = p + "/etc/mowbite/kernel-trial.json"
        self.recovery = p + "/dev/disk/by-partlabel/recovery"
        self.kernel_checks = os.path.join(PACKAGE, "kernel", "checks.json")
        self.kernel_features = os.path.join(PACKAGE, "kernel", "features.json")
        # Kernel updates over the app (kernel.py, updater.py): the tool of the rootfs that alone writes recovery, its
        # note of a kernel its deadline sent back, the limits of the platform that come with the host, and the update
        # that waits for its result over the restarts (root only, there only meanwhile) beside the host's own note of
        # a kernel it sent back.
        self.kernel_write = p + "/usr/lib/mowbite/kernel-write"
        self.kernel_fallback = p + "/userdata/mowbite-kernel/fallback.json"
        # Written by the starter while the selected kernel runs unconfirmed: {release}.
        self.kernel_trial_mark = p + "/run/mowbite/kernel-trial"
        # The same while the kernel of the installer runs in its trial start.
        self.kernel_probe_mark = p + "/run/mowbite/kernel-probe"
        # There while the mower leaves its station to go off (leaving.py).
        self.leaving = p + "/run/mowbite/leaving"
        self.kernel_update = os.path.join(PACKAGE, "kernel", "update.json")
        self.kernel_pending = p + mowbite_boot.VAR + "/kernel.json"
        self.kernel_unhealthy = p + mowbite_boot.VAR + "/kernel-unhealthy.json"
        self.uptime = p + "/proc/uptime"
        # Base systems over the app (base.py, base_update.py): the program that alone writes them, the folders of the
        # systems as seen from the partition and from inside a second one, the update that waits for its result over the
        # restarts and the note of a system the host sent back.
        self.base_write = os.path.join(PACKAGE, "programs", "base_write.py")
        self.systems = (p + "/systems", p + "/.partition/systems")
        self.base_pending = p + mowbite_boot.VAR + "/base.json"
        self.base_unhealthy = p + mowbite_boot.VAR + "/base-unhealthy.json"
        # The firmware of the boards (firmware_update.py): the program that alone writes it, the state it keeps, and the
        # job of the host.
        self.mcu_flash = os.path.join(PACKAGE, "programs", "mcu_flash.py")
        self.mcu_state = p + "/userdata/mowbite-mcu/state.json"
        self.firmware_pending = p + mowbite_boot.VAR + "/firmware.json"
        # Profiles of NetworkManager; the host writes its WLAN profiles there as mowbite-wifi-*.nmconnection.
        self.nm_connections = p + "/etc/NetworkManager/system-connections"
        # A change of the WLAN that was not confirmed yet (wifi.py), there only meanwhile.
        self.wifi_change = self.var + "/wifi-change.json"
        # The mobile modem (cellular.py): its pins, its settings and log (root only), the lock of its AT port, lpac.
        self.gpio = p + "/sys/class/gpio"
        self.cellular_dir = p + "/userdata/mowbite-cellular"
        self.cellular_lock = p + "/run/mowbite-cellular.lock"
        self.lpac = p + "/usr/lib/mowbite/lpac"
        # The repeater of the home WLAN (hotspot.py): what the platform can, the settings (root only), the lease the
        # service writes for the unit of the platform and the state that unit writes.
        self.hotspot_conf = p + "/usr/lib/mowbite/hotspot.conf"
        self.hotspot_dir = p + "/userdata/mowbite-hotspot"
        self.hotspot_lease = p + "/run/mowbite/hotspot.lease"
        self.hotspot_state = p + "/run/mowbite/hotspot.state"
        # The tunnel for away from home (remote.py): its settings and the key of the mower (root only), the folder of its
        # socket, what the kernel needs for it.
        self.remote_dir = p + "/userdata/mowbite-remote"
        self.remote_run = p + "/run/mowbite-remote"
        self.tun = p + "/dev/net/tun"
        # SSH of the owner (ssh.py): only where MowBite's sshd_config.d is; the password of root in shadow.
        self.sshd_mowbite = p + "/etc/ssh/sshd_config.d/mowbite.conf"
        self.shadow = p + "/etc/shadow"
        # The setup WLAN of the first start, opened on a gesture of the buttons after the trial period (gesture.py).
        self.wifi_gesture = p + "/usr/lib/mowbite/wifi-gesture"
        self.input_devices = p + "/proc/bus/input/devices"
        self.dev_input = p + "/dev/input"
        self.setup_ap_until = p + "/run/mowbite/setup-ap.until"
        self.tone_opened = p + "/run/mowbite/tone-opened.wav"
        self.tone_refused = p + "/run/mowbite/tone-refused.wav"
        # The login (login.py, auth.py): its list outside the data of the OS, root only; the broker's configuration and
        # the files it names; the key of the bridge, readable by the OS; a press at the mower by a command as root.
        self.login = p + "/userdata/mowbite-login/login.json"
        # Whether the login came on by itself once (login_default.py).
        self.login_default = p + "/userdata/mowbite-login/login-default.json"
        # The encrypted door (door.py): its key and certificate (root only) and the host's copy of its program.
        self.tls_key = p + "/userdata/mowbite-login/tls.key"
        self.tls_cert = p + "/userdata/mowbite-login/tls.crt"
        self.door_dir = p + "/userdata/mowbite-door"
        self.mosquitto_conf = p + "/etc/mosquitto/mosquitto.conf"
        self.mosquitto_unit = p + "/usr/lib/systemd/system/mosquitto.service"
        self.broker_files = p + "/etc/mosquitto/mowbite"
        # There while the broker runs an older configuration than the one written; gone with a boot, as that broker is.
        self.broker_due = p + "/run/mowbite/broker.due"
        self.bridge_key = p + "/etc/mowbite/broker/bridge.key"
        self.login_press = p + "/run/mowbite-host/login-press"
        # Written by MowBite OS in its data_dir (mowbite_hold, stack.py).
        data = p + data_dir
        self.data = data
        self.session = data + "/os-session.json"
        self.restart_hold = data + "/restart-hold.json"
        self.hold = data + "/hold.json"
        # The firmware hold and what the OS saw of the boards for it (firmware_hold.py); the host writes the hold.
        self.firmware_hold = data + "/firmware-hold.json"
        self.firmware_proof = data + "/firmware-proof.json"
        self.data_switch = data + "/backup-switch.json"
        self.exit_note = data + "/container_exit.json"
        self.checkpoint = data + "/checkpoint.json"
        # The platform the setup program chose (stack.py, PLATFORM_NOTE), where the device does not fix one.
        self.platform_note = data + "/platform.json"
        self.halt = p + (self.env().get("MOWBITE_HALT_FILE") or "/run/mowbite-os/halt")

    # KEY=value of the environment files of the OS service, the last one winning.
    def env(self):
        env = {}
        for path in self.env_files:
            env.update(files.read_env(path) or {})
        return env
