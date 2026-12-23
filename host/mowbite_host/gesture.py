"""The setup WLAN on a gesture of the mower's buttons, once the trial period is over: PRESSES short presses of the key
of the platform within WINDOW_S open the access point of the first start for OPEN_S, only at rest (an OS that runs
idles; without a running OS always) and while the mower has no WLAN connection; the gesture again while it is open
gives it OPEN_S from then. A tone tells whether it opened. The access point closes earlier once the mower's WLAN is
connected again, by host.wifi_set or because a known network is back.

The platform names all of it in /usr/lib/mowbite/wifi-gesture (KEY=value): device, the name of the input device in
/proc/bus/input/devices; code, the key code (a press counts when let go within LONG_PRESS_S); tone_device, the ALSA
device for aplay; unit, the systemd unit of the access point, which reads the deadline (unix s) the host writes to
/run/mowbite/setup-ap.until and removes it when it closes; profile, its NetworkManager profile; optional button, the id
of the key for the app (the Tron: on_ok). Without the file there is no gesture.
"""
import array
import collections
import io
import math
import os
import struct
import sys
import threading
import time
import wave

from mowbite_host import files, gate, wifi

PRESSES = 5
WINDOW_S = 5.0
# A press with no other within this time before and after is a single press (the window of the login).
SINGLE_GAP_S = 1.5
OPEN_S = 30 * 60
# struct input_event of a 64-bit kernel: time (two longs), type, code, value.
EVENT = struct.Struct("llHHi")
EV_KEY = 1
KEY_UP = 0
KEY_DOWN = 1
# Holding the key this long switches the Tron off: such a press never counts. The vendor's key module sends only short
# presses (down and up at once), gpio-keys of the MowBite kernel sends every press as it happens.
LONG_PRESS_S = 3.0
# A device that is missing or cannot be read is looked for again this often.
RETRY_S = 10.0
TONE_RATE = 16000
# The peak of the tones, of 32767.
TONE_LEVEL = 4000
# (Hz, s) of the tones: rising when the access point opens, low when the gesture is refused.
OPENED = ((660, 0.15), (880, 0.15), (1320, 0.3))
REFUSED = ((440, 0.25), (330, 0.4))
KEYS = ("device", "code", "tone_device", "unit", "profile")
# A sound of sine notes that ring out: name (of its file) and notes ((start s, Hz, Hz it glides to, time of its
# decay s, share), ...).
Chime = collections.namedtuple("Chime", "name notes")
# A note of a chime sets in within the first time and reaches its second pitch within the other (s).
CHIME_ATTACK = 0.002
CHIME_GLIDE = 0.05


# The file of the platform, None without it or with a key missing.
def read_config(path):
    config = files.read_env(path)
    if config is None or not all(config.get(key) for key in KEYS):
        return None
    try:
        config["code"] = int(config["code"])
    except ValueError:
        return None
    return config


# /dev/input/eventN of the input device with this name, None when there is none.
def find_device(paths, name):
    for block in (files.read_text(paths.input_devices) or "").split("\n\n"):
        lines = block.splitlines()
        if f'N: Name="{name}"' not in lines:
            continue
        handlers = next((line.split("=", 1)[1].split() for line in lines if line.startswith("H: Handlers=")), [])
        event = next((handler for handler in handlers if handler.startswith("event")), None)
        return os.path.join(paths.dev_input, event) if event else None
    return None


class Counter:
    """Short presses of one key; True once PRESSES came within WINDOW_S, then it counts anew."""

    def __init__(self):
        self.times = []

    def press(self, now):
        self.times = [t for t in self.times if now - t < WINDOW_S] + [now]
        if len(self.times) < PRESSES:
            return False
        self.times = []
        return True


def tone_wav(notes):
    samples = array.array("h")
    for frequency, seconds in notes:
        count = int(TONE_RATE * seconds)
        # A short fade at both ends keeps the speaker from clicking.
        samples.extend(int(TONE_LEVEL * min(1.0, i / 200, (count - i) / 200) *
                           math.sin(2 * math.pi * frequency * i / TONE_RATE)) for i in range(count))
        samples.extend([0] * int(TONE_RATE * 0.05))
    return _wav(samples)


# The notes of a drop of water at a start (s): the bubble that rises from low to high (Hz) and rings out with decay
# (s), with splash the short bright one before it, and a smaller bubble after it.
def drop(at, low, high, decay, splash=True):
    notes = [(at, low, high, decay, 1.0)]
    if splash:
        notes.append((at, high * 1.1, high * 1.9, decay * 0.22, 0.45))
    notes.append((at + decay * 1.7, low * 0.62, high * 0.6, decay * 0.7, 0.3))
    return tuple(notes)


def chime_wav(chime):
    mix = []
    for at, pitch, glide_to, decay, share in chime.notes:
        first = int(TONE_RATE * at)
        # After five times its decay a note is below a hundredth; the fade at its end keeps the speaker from clicking.
        count = int(TONE_RATE * decay * 5)
        mix.extend([0.0] * (first + count - len(mix)))
        phase = 0.0
        for i in range(count):
            t = i / TONE_RATE
            phase += 2 * math.pi * pitch * (glide_to / pitch) ** min(1.0, t / CHIME_GLIDE) / TONE_RATE
            mix[first + i] += (share * min(1.0, t / CHIME_ATTACK, (count - i) / 200) * math.exp(-t / decay) *
                               math.sin(phase))
    peak = max(map(abs, mix), default=0.0) or 1.0
    return _wav(array.array("h", (int(TONE_LEVEL * value / peak) for value in mix)))


def _wav(samples):
    if sys.byteorder == "big":
        samples.byteswap()
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(TONE_RATE)
        w.writeframes(samples.tobytes())
    return out.getvalue()


def _holds(path, data):
    try:
        with open(path, "rb") as f:
            return f.read(len(data) + 1) == data
    except OSError:
        return False


class Gesture:
    """reader() runs in a thread of its own and only marks the gesture; take() and the rest are for the main loop.
    run: command.run."""

    def __init__(self, paths, run):
        self.paths, self.run = paths, run
        # The file of the platform, read by start().
        self.config = None
        self._asked = threading.Event()
        self._downs = []
        self._lock = threading.Lock()
        self._thread = None
        # The thread that plays the last tone.
        self.player = None
        # The wav of each sound played, made once.
        self._wavs = {}

    def start(self):
        self.config = read_config(self.paths.wifi_gesture)
        if self.config and self._thread is None:
            self._thread = threading.Thread(target=self.reader, daemon=True)
            self._thread.start()

    def reader(self):
        counter = Counter()
        while True:
            self.read(counter)
            time.sleep(RETRY_S)

    # The events of the input device until it ends or cannot be read; clock: when each came.
    def read(self, counter, clock=time.monotonic):
        device = find_device(self.paths, self.config["device"])
        if device is None:
            return
        try:
            with open(device, "rb", buffering=0) as f:
                down = None
                while True:
                    chunk = f.read(EVENT.size)
                    if len(chunk) < EVENT.size:
                        return
                    _, _, kind, code, value = EVENT.unpack(chunk)
                    if kind != EV_KEY or code != self.config["code"]:
                        continue
                    if value == KEY_DOWN:
                        down = clock()
                    elif value == KEY_UP and down is not None:
                        start, down = down, None
                        if clock() - start >= LONG_PRESS_S:
                            continue
                        with self._lock:
                            self._downs.append(start)
                        if counter.press(start):
                            self._asked.set()
        except OSError:
            return

    # The gesture as host/status and system.info give it to the app, None without one.
    def key_there(self):
        """Whether the input device of the key is there now."""
        return self.config is not None and find_device(self.paths, self.config["device"]) is not None

    def describe(self):
        if not self.config:
            return None
        return {"button": self.config.get("button") or None, "presses": PRESSES, "within_s": WINDOW_S,
                "open_s": OPEN_S}

    # Whether a single press came: one with no other press SINGLE_GAP_S before or after it, judged once that time is
    # over; bursts of more presses are dropped.
    def take_single(self, clock=time.monotonic):
        now = clock()
        single = False
        with self._lock:
            while self._downs:
                burst = 1
                while burst < len(self._downs) and self._downs[burst] - self._downs[burst - 1] <= SINGLE_GAP_S:
                    burst += 1
                if now - self._downs[burst - 1] <= SINGLE_GAP_S:
                    break
                single = single or burst == 1
                del self._downs[:burst]
        return single

    def take(self):
        if not self._asked.is_set():
            return False
        self._asked.clear()
        return True

    # Why the access point does not open now, None when it may: the WLAN of the mower is not connected (next to it the
    # access point would take the channel of that network), and an OS that runs idles.
    def refusal(self, os_now):
        if not os.path.lexists(self.config["profile"]):
            return "no setup profile"
        # Once open, the access point itself is a connected WLAN device.
        if self.until() is None and not wifi.problems(self.run):
            return "the mower has a WLAN connection"
        if (os_now or {}).get("state") != "running":
            return None
        why = gate.unrest(gate.session_of_this_boot(self.paths))
        return None if why is None else f"the OS is not at rest: {why.why}"

    # Opens the access point for OPEN_S, or gives an open one OPEN_S from now; why not, None when it did.
    def open(self):
        was_open = self.until() is not None
        os.makedirs(os.path.dirname(self.paths.setup_ap_until), exist_ok=True)
        files.write_new(self.paths.setup_ap_until, f"{int(time.time() + OPEN_S)}\n")
        if was_open:
            return None
        try:
            code, _, err = self.run(["systemctl", "--no-block", "restart", self.config["unit"]])
        except FileNotFoundError:
            code, err = 1, "no systemctl"
        if code == 0:
            return None
        files.remove(self.paths.setup_ap_until)
        return f"systemctl: {err or code}"

    # The deadline while the access point is open on the gesture, else None; the unit removes the file when it closes.
    def until(self):
        text = files.read_text(self.paths.setup_ap_until) or ""
        until = int(text.strip()) if text.strip().isdigit() else 0
        if until > time.time():
            return until
        files.remove(self.paths.setup_ap_until)
        return None

    def tone(self, opened):
        self.play(OPENED if opened else REFUSED, self.paths.tone_opened if opened else self.paths.tone_refused)

    # Notes ((Hz, s), ...) or a Chime on the speaker, kept as a wav file (path, else named after the notes or the
    # chime next to the tones of the gesture); a file with other content, as of a host with another level, is written
    # anew.
    def play(self, notes, path=None):
        if not notes or not self.config:
            return
        chime = isinstance(notes, Chime)
        name = notes.name if chime else "-".join(f"{hz}x{int(s * 1000)}" for hz, s in notes)
        path = path or os.path.join(os.path.dirname(self.paths.tone_opened), f"tone-{name}.wav")
        if notes not in self._wavs:
            self._wavs[notes] = chime_wav(notes) if chime else tone_wav(notes)
        wav = self._wavs[notes]
        try:
            if not (files.regular(path) and _holds(path, wav)):
                os.makedirs(os.path.dirname(path), exist_ok=True)
                files.write_new(path, wav)
        except OSError:
            return
        argv = ["aplay", "-q", "-D", self.config["tone_device"], path]
        self.player = threading.Thread(target=self._play, args=(argv,), daemon=True)
        self.player.start()

    def _play(self, argv):
        try:
            self.run(argv, timeout=10)
        except FileNotFoundError:
            pass
