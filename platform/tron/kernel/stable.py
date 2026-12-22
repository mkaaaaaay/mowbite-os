#!/usr/bin/env python3
"""Merges the stable releases of kernel.org into Rockchip's tree, which lags behind them.

  stable.py <base> <rockchip> <stable>    commits: the release Rockchip's tree stands on, its head, the newer release

Prints the id of the merged tree; build.sh knows the one it wants. Runs on the repository, the object folders and the
empty index of the GIT_* environment. Where both sides changed the same lines, the rules below decide; a conflict
without a rule, or a rule that does not fit any more, stops the merge. What a merge without a conflict got wrong is
repaired by a patch beside this script.
"""
import re
import subprocess
import sys
import textwrap

# Rockchip's device trees belong to its drivers: the folder stays as it is there.
DEVICE_TREES = 'arch/arm64/boot/dts/'

# Files that stay Rockchip's as a whole: rewritten there (with the fixes that matter), or not built for the Tron.
WHOLE = {
    'drivers/clk/rockchip/clk-rk3288.c',
    'drivers/gpio/gpio-rockchip.c',
    'drivers/gpu/drm/rockchip/rockchip_drm_vop2.c',
    'drivers/phy/rockchip/phy-rockchip-naneng-combphy.c',
    'drivers/phy/rockchip/phy-rockchip-snps-pcie3.c',
    'drivers/phy/rockchip/phy-rockchip-usbdp.c',
    'sound/soc/rockchip/Kconfig',
    'sound/soc/rockchip/rockchip_i2s_tdm.c',
    'sound/soc/rockchip/rockchip_pdm.c',
    'Documentation/trace/index.rst',
    'drivers/hwmon/pwm-fan.c',
    'drivers/media/i2c/dw9714.c',
    'drivers/media/i2c/ov08d10.c',
    'drivers/media/i2c/ov5648.c',
    'drivers/media/i2c/ov8856.c',
    'drivers/media/i2c/ov8865.c',
    'drivers/mmc/host/dw_mmc-rockchip.c',
    'drivers/mtd/nand/spi/winbond.c',
    'drivers/perf/dwc_pcie_pmu.c',
    'drivers/rtc/rtc-s35390a.c',
    'drivers/usb/gadget/function/u_audio.c',
}


def once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f'{text.count(old)} times instead of once: {old.strip()[:80]!r}')
    return text.replace(old, new)


def rockchip(ours, theirs):
    return ours


def stable(ours, theirs):
    return theirs


def both(ours, theirs):
    return ours + theirs


# One rule for all conflicts of a file, or one for each.
RULES = {
    'arch/arm64/Kconfig': stable,
    'arch/arm64/kernel/cpu_errata.c': stable,
    'drivers/clk/rockchip/clk-pll.c': [stable, rockchip],
    # Rockchip's allocation for other drivers stays; its ioctl path is stable's, which hands out the fd last.
    'drivers/dma-buf/dma-heap.c': [
        lambda ours, theirs: ours[:ours.index('static int dma_heap_bufferfd_alloc(')], stable],
    'drivers/gpu/Makefile': [lambda ours, theirs: theirs + 'obj-y\t\t\t+= arm/\n'],
    'drivers/gpu/drm/Makefile': [lambda ours, theirs: ours.split('\n')[0] + '\n'],
    'drivers/gpu/drm/bridge/analogix/analogix_dp_core.c': both,
    'drivers/gpu/drm/rockchip/dw_hdmi-rockchip.c': [
        lambda ours, theirs: '\tif (hdmi) {\n' + textwrap.indent(ours, '\t') + '\t}\n',
        lambda ours, theirs: '\tSET_SYSTEM_SLEEP_PM_OPS(dw_hdmi_rockchip_suspend, NULL)\n' + theirs],
    'drivers/i2c/i2c-core-base.c': both,
    # A stale page fault is acknowledged before the stall; IOMMUs that must not be read jump over it.
    'drivers/iommu/rockchip-iommu.c': [rockchip, lambda ours, theirs: theirs + ours, rockchip, rockchip],
    # Rockchip only kept the tables of the RK356x below 4 GB here.
    'drivers/irqchip/irq-gic-v3-its.c': stable,
    'drivers/mmc/host/sdhci-of-dwcmshc.c': stable,
    'drivers/mtd/ubi/io.c': stable,
    'drivers/net/ethernet/stmicro/stmmac/common.h': [lambda ours, theirs: '#endif\n' + theirs],
    'drivers/net/ethernet/stmicro/stmmac/dwmac-rk.c': rockchip,
    'drivers/nvmem/rockchip-otp.c': [
        both,
        lambda ours, theirs: ours[:ours.index('\totp = devm_kzalloc(')] + theirs,
        lambda ours, theirs: ours[:ours.index('\totp->clks = devm_kcalloc(')]],
    # Rockchip's check of the link stays, its step to the second speed goes as in the stable release.
    'drivers/pci/controller/pcie-rockchip-host.c': [
        lambda ours, theirs: ours[:ours.index('\tif (rockchip->link_gen == 2)')] + theirs, both],
    'drivers/pmdomain/rockchip/pm-domains.c': [
        lambda ours, theirs: once(ours, '\t\trockchip_pm_add_subdomain(pmu, np);\n', theirs)],
    'drivers/regulator/rk808-regulator.c': rockchip,
    'drivers/soc/rockchip/grf.c': [lambda ours, theirs: ours[:ours.index('\tnp = of_find_matching_node')] + theirs],
    'drivers/spi/spi-rockchip.c': stable,
    'drivers/tty/serial/8250/8250_core.c': stable,
    'drivers/usb/core/quirks.c': both,
    'drivers/usb/dwc3/core.h': [lambda ours, theirs: ours + theirs.split('\n', 1)[1]],
    'drivers/usb/typec/tcpm/tcpci.c': [
        lambda ours, theirs: once(ours, '\t\tu16 header', '\t\tenum tcpm_transmit_type rx_type;\n\t\tu16 header')],
    'drivers/usb/typec/tcpm/tcpm.c': stable,
}

CONFLICT = re.compile(r'^<<<<<<< [^\n]*\n(.*?)^\|{7} [^\n]*\n.*?^=======\n(.*?)^>>>>>>> [^\n]*\n', re.S | re.M)


def git(*args, stdin='', ok=(0,)):
    run = subprocess.run(['git', *args], input=stdin.encode('utf-8', 'surrogateescape'), capture_output=True)
    if run.returncode not in ok:
        raise SystemExit(f'git: {run.stderr.decode().strip()}')
    return run.stdout.decode('utf-8', 'surrogateescape')


def files(tree, *paths):
    """The files of a tree as ls-tree prints them, which update-index --index-info reads."""
    return git('ls-tree', '-r', '--full-tree', tree, '--', *paths).splitlines(keepends=True)


def resolve(path, text):
    rules = RULES[path]
    count = len(CONFLICT.findall(text))
    rules = rules if isinstance(rules, list) else [rules] * count
    if len(rules) != count:
        raise ValueError(f'{count} conflicts, {len(rules)} rules')
    left = iter(rules)
    text = CONFLICT.sub(lambda m: next(left)(m[1], m[2]), text)
    if re.search(r'^(<<<<<<<|>>>>>>>|\|{7}) ', text, re.M):
        raise ValueError('a conflict is left')
    return text


def main():
    base, ours, theirs = sys.argv[1:]
    # Commits of their own on one parent: the shallow repository knows no history to find the base in, and the git of
    # the build image takes no --merge-base.
    commit = ('-c', 'user.name=build', '-c', 'user.email=build', 'commit-tree', '-m', 'side')
    root = git(*commit, f'{base}^{{tree}}').strip()
    sides = [git(*commit, '-p', root, f'{side}^{{tree}}').strip() for side in (ours, theirs)]
    out = git('-c', 'merge.conflictStyle=diff3', 'merge-tree', '--write-tree', '--name-only', '--no-messages', *sides,
              ok=(0, 1)).split('\n')
    merged = out[0]
    conflicts = {path for path in out[1:] if path and not path.startswith(DEVICE_TREES)}
    known = WHOLE | RULES.keys()
    if conflicts != known:
        raise SystemExit(f'conflicts without a rule: {sorted(conflicts - known)}, '
                         f'rules without a conflict: {sorted(known - conflicts)}')
    index = [line for line in files(merged) if not line.split('\t')[1].startswith(DEVICE_TREES)]
    index += files(ours, DEVICE_TREES, *WHOLE)
    for path in RULES:
        try:
            text = resolve(path, git('cat-file', 'blob', f'{merged}:{path}'))
        except ValueError as error:
            raise SystemExit(f'{path}: {error}') from None
        index.append(f'100644 {git("hash-object", "-w", "--stdin", stdin=text).strip()}\t{path}\n')
    git('update-index', '--index-info', stdin=''.join(index))
    print(git('write-tree').strip())


if __name__ == '__main__':
    main()
