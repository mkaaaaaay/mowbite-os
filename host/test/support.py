"""Helpers of the tests of mowbite-host and mowbite-update: keys and signatures, a free port, a private mosquitto."""
import os
import random
import socket
import subprocess
import time


def keygen(path):
    subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "", "-f", path], check=True)
    return path


# "ssh-ed25519 AAAA..." of the key at path, for allowed_signers.
def public(path):
    with open(path + ".pub") as f:
        return " ".join(f.read().split()[:2])


# Signs path into path.sig, replacing an older one.
def sign(path, key, namespace):
    if os.path.exists(path + ".sig"):
        os.remove(path + ".sig")
    subprocess.run(["ssh-keygen", "-q", "-Y", "sign", "-f", key, "-n", namespace, path], check=True,
                   capture_output=True, stdin=subprocess.DEVNULL, timeout=30)


# Different ports free on every address, below those the kernel hands to connections: one of those could be taken again
# before the test uses it.
def free_ports(count):
    ports = set()
    while len(ports) < count:
        port = random.randrange(10000, 32000)
        with socket.socket() as s:
            try:
                s.bind(("", port))
            except OSError:
                continue
        ports.add(port)
    return tuple(ports)


def free_port():
    return free_ports(1)[0]


# A mosquitto with this configuration once it takes connections on port.
def broker(conf, port):
    process = subprocess.Popen(["mosquitto", "-c", conf], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.time() + 15
    while time.time() < deadline and process.poll() is None:
        try:
            socket.create_connection(("127.0.0.1", port), 0.2).close()
            return process
        except OSError:
            time.sleep(0.05)
    code = process.poll()
    end(process)
    raise AssertionError(f"the broker does not run: exit code {code}")


# A mosquitto on 127.0.0.1:port with its configuration in folder, once it takes connections.
def mosquitto(folder, port):
    conf = os.path.join(folder, "mosquitto.conf")
    with open(conf, "w") as f:
        f.write(f"listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\n")
    return broker(conf, port)


# Ends a mosquitto: it can miss a signal that comes right before it waits for the next message.
def end(process):
    process.terminate()
    try:
        process.wait(5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
