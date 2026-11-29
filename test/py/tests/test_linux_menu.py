# SPDX-License-Identifier: GPL-2.0+
"""Test Linux menu command-line editing and boot-device iteration in sandbox."""

from copy import copy
from pathlib import Path
import shutil

import pytest

from fs_helper import DiskHelper, FsHelper
import utils


pytestmark = [
    pytest.mark.boardspec('sandbox'),
    pytest.mark.buildconfigspec('cmd_bootflow_full'),
    pytest.mark.buildconfigspec('bootmeth_pmon'),
    pytest.mark.buildconfigspec('bootmeth_grub'),
]


def make_menu_disk(config, devnum, pmon):
    """Make a partitioned MMC image with a PMON menu and a flat GRUB menu."""
    disk = DiskHelper(config, devnum, 'mmc')
    with FsHelper(config, 'ext4', 8, f'menu{devnum}') as fs:
        boot = Path(fs.srcdir) / 'boot'
        (boot / 'grub').mkdir(parents=True)
        (boot / 'boot.cfg').write_text(pmon, encoding='ascii')
        (boot / 'grub/grub.cfg').write_text(
            'menuentry Linux {\nlinux /boot/kernel root=original quiet\n'
            'initrd /boot/rd\n}\n', encoding='ascii')
        (boot / 'kernel').write_bytes(b'kernel fixture\n')
        (boot / 'rd').write_bytes(b'initrd fixture\n')
        fs.mk_fs()
        disk.add_fs(fs, DiskHelper.EXT4, bootable=True)
        return disk.create()


@pytest.fixture
def menu_console(ubman, tmp_path):
    """Use private disks and DT so other bootstd fixtures survive a restart."""
    config = copy(ubman.config)
    config.persistent_data_dir = str(tmp_path)
    dtb = str(tmp_path / 'menu.dtb')
    shutil.copyfile(config.dtb, dtb)
    entry = 'kernel /boot/kernel\ninitrd /boot/rd\nargs root=$volid quiet\n'
    menus = {
        1: ('title Bad selector\nkernel (unknown0,0)/boot/kernel\nargs bad\n'
            'title Bad path\nkernel /dev/unknown\nargs bad\n'),
        4: ('title Good\n' + entry + 'title Other\n' + entry +
            'title Incomplete\nkernel /boot/kernel\ninitrd /missing\n'
            'args $undefined\n'),
    }
    for devnum, menu in menus.items():
        image = make_menu_disk(config, devnum, menu)
        node = f'/mmc{devnum}'
        utils.run_and_log(ubman, ['fdtput', '-t', 's', dtb, node, 'filename', image])
        utils.run_and_log(ubman, ['fdtput', '-t', 's', dtb, node, 'status', 'okay'])
    for method in ('pmon', 'grub'):
        node = f'/bootstd/{method}'
        utils.run_and_log(ubman, ['fdtput', '-c', dtb, node])
        utils.run_and_log(ubman, ['fdtput', '-t', 's', dtb, node, 'compatible',
                                  f'u-boot,{method}'])

    try:
        ubman.restart_uboot_with_flags(['-d', dtb, '-L', '7'], use_dtb=False)
        yield ubman
    finally:
        ubman.restart_uboot()


def select_flow(console, method):
    console.run_command('setenv boot_targets mmc4')
    console.run_command(f'bootmeth order {method}')
    console.run_command('bootflow scan')
    console.run_command('bootflow select 0')


def test_linux_menu_grub_cmdline(menu_console):
    """Edits to the selected GRUB flow reach the boot method."""
    run = menu_console.run_command
    select_flow(menu_console, 'grub')
    assert 'Cmdline:   root=original quiet' in run('bootflow info')
    run('bootflow cmdline set root edited')
    assert 'Cmdline:   root=edited quiet' in run('bootflow info')
    assert 'Kernel command line: root=edited quiet' in run('bootflow boot')


def test_linux_menu_pmon_cmdline(menu_console):
    """PMON expands the edited template against the environment on each try."""
    run = menu_console.run_command
    run('setenv volid BEFORE')
    select_flow(menu_console, 'pmon')
    assert 'Cmdline:   root=$volid quiet' in run('bootflow info')
    run('bootflow cmdline set mode edited')
    assert 'Cmdline:   root=$volid quiet mode=edited' in run('bootflow info')
    for label in ('AFTER', 'RETRY'):
        run(f'setenv volid {label}')
        out = run('bootflow boot')
        assert f'Kernel command line: root={label} quiet mode=edited' in out


def test_linux_menu_missing_initrd(menu_console):
    """Check the initrd before expanding undefined variables."""
    run = menu_console.run_command
    run('setenv boot_targets mmc4')
    run('bootmeth order pmon')
    run('bootmeth set pmon entry 2')
    out = run('bootflow scan -b')
    assert 'cannot load /missing' in out
    assert 'undefined variable' not in out


@pytest.mark.parametrize('index', [0, 1], ids=['selector', 'path'])
def test_linux_menu_next_disk(menu_console, index):
    """An unsupported path on MMC1 must not disable PMON for MMC4."""
    run = menu_console.run_command
    run("setenv boot_targets 'mmc1 mmc4'")
    run("bootmeth order 'pmon grub'")
    run(f'bootmeth set pmon entry {index}')
    run('setenv volid SECOND')
    out = run('bootflow scan -b')
    first = "** Booting bootflow 'mmc1.bootdev.part_1' with pmon"
    second = "** Booting bootflow 'mmc4.bootdev.part_1' with pmon"
    assert first in out and second in out
    assert out.index(first) < out.index(second)
    assert 'will not be retried' not in out
    assert 'Kernel command line: root=SECOND quiet' in out
