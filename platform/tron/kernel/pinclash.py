#!/usr/bin/env python3
"""Fails on pins of the compiled tree (dtc -s output) that one enabled device muxes to a function in its default or
init state while another enabled device names them as a GPIO, or that two devices mux. Rockchip's pinctrl of this
source switches the mux to GPIO when the GPIO is requested; the vendor kernel left it. A device that names its own
muxed pin (I2S LRCK, Bluetooth RTS) switches states itself and passes.
A GPIO is every pin of a bank in a property with gpio or irq in its name (also Rockchip's own like BT,reset_gpio and
WIFI,host_wake_irq), an interrupt of a bank, and a hog of a bank.
Usage: pinclash.py tron-dtb.dts"""
import re
import sys


def parse(text):
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
    root = {'name': '', 'props': {}, 'kids': [], 'parent': None}
    cur = root
    for m in re.finditer(r'\s*([^{};=]+?)\s*\{|\s*\};|\s*([^{};=]+?)\s*=\s*(.*?);|\s*([^{};=]+?)\s*;', text, re.S):
        if m.group(0).strip() == '};':
            cur = cur['parent']
        elif m.group(1) is not None:
            node = {'name': m.group(1).split(':')[-1].strip(), 'props': {}, 'kids': [], 'parent': cur}
            cur['kids'].append(node)
            cur = node
        elif m.group(2) is not None:
            cur['props'][m.group(2).strip()] = m.group(3).strip()
        else:
            cur['props'][m.group(4).strip()] = ''
    return root


def walk(node, path):
    node['path'] = path or '/'
    yield node
    for kid in node['kids']:
        yield from walk(kid, path.rstrip('/') + '/' + kid['name'] if kid['name'] != '/' else '')


def cells(value):
    return [int(x, 0) for group in re.findall(r'<([^>]*)>', value) for x in group.split()]


def strings(value):
    return [s for q in re.findall(r'"([^"]*)"', value) for s in q.split('\\0')]


def enabled(node):
    while node:
        status = strings(node['props'].get('status', '"okay"'))
        if status and status[0] not in ('okay', 'ok'):
            return False
        node = node['parent']
    return True


nodes = list(walk(parse(open(sys.argv[1]).read()), ''))
by_phandle = {cells(n['props']['phandle'])[0]: n for n in nodes if 'phandle' in n['props']}
aliases = next(n for n in nodes if n['path'] == '/aliases')
bank_of_path = {strings(v)[0]: int(k[4:]) for k, v in aliases['props'].items() if re.fullmatch(r'gpio\d+', k)}
bank_of_phandle = {ph: bank_of_path[n['path']] for ph, n in by_phandle.items() if n['path'] in bank_of_path}


# The bank whose interrupts a node asks for: its interrupt-parent or that of the nearest node above with one.
def interrupt_bank(node):
    while node:
        if 'interrupt-parent' in node['props']:
            return bank_of_phandle.get(cells(node['props']['interrupt-parent'])[0])
        node = node['parent']
    return None


muxed, gpio = {}, {}
for n in filter(enabled, nodes):
    names = strings(n['props'].get('pinctrl-names', ''))
    hog_bank = bank_of_path.get(n['parent']['path']) if n['parent'] and 'gpio-hog' in n['props'] else None
    for key, value in n['props'].items():
        m = re.fullmatch(r'pinctrl-(\d+)', key)
        if m and int(m.group(1)) < len(names) and names[int(m.group(1))] in ('default', 'init'):
            for ph in cells(value):
                group = by_phandle[ph]
                pins = cells(group['props'].get('rockchip,pins', ''))
                for i in range(0, len(pins) - 3, 4):
                    if pins[i + 2]:
                        muxed.setdefault((pins[i], pins[i + 1]), set()).add(n['path'])
        elif key == 'gpios' and hog_bank is not None:
            # A hog names its pins without the bank: <pin flags> each.
            for pin in cells(value)[::2]:
                gpio.setdefault((hog_bank, pin), set()).add(n['path'])
        elif key == 'interrupts':
            # <pin type> each, of the bank that is the interrupt parent.
            bank = interrupt_bank(n)
            if bank is not None:
                for pin in cells(value)[::2]:
                    gpio.setdefault((bank, pin), set()).add(n['path'])
        elif re.search(r'gpio|irq|interrupts-extended', key, re.I):
            spec = cells(value)
            for i, c in enumerate(spec[:-1]):
                if c in bank_of_phandle:
                    gpio.setdefault((bank_of_phandle[c], spec[i + 1]), set()).add(n['path'])

bad = 0
for pin in sorted(muxed):
    owners = muxed[pin]
    others = gpio.get(pin, set()) - owners
    if len(owners) > 1 or others:
        bad += 1
        print(f"GPIO{pin[0]}_{'ABCD'[pin[1] // 8]}{pin[1] % 8}: muxed by {sorted(owners)}, GPIO of {sorted(others)}")
sys.exit(1 if bad else 0)
