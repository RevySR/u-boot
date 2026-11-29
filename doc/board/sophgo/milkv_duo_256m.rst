.. SPDX-License-Identifier: GPL-2.0+

Milk-V Duo 256M
===============

SG2002 RISC-V SoC
------------------
The SG2002 is a high-performance, low-power 64-bit RISC-V/ARM SoC from Sophgo.

Mainline support
----------------
The support for following drivers are already enabled:

1. ns16550 UART Driver.
2. Synopsys Designware MSHC Driver.
3. Synopsys Designware Ethernet Controller.

Building
~~~~~~~~
Put the RISC-V cross compiler on your PATH. Place an OpenSBI source tree
next to the U-Boot source tree with the directory name ``opensbi``.
From the U-Boot directory, run:

.. code-block:: console

   export CROSS_COMPILE=riscv64-linux-gnu-
   make milkv_duo_256m_defconfig
   make -j8

The build compiles OpenSBI FW_DYNAMIC and generates ``fip.bin``. Binman
packs the native SPL, OpenSBI, U-Boot proper, and the board device tree.
The build also supports ``O=<output-directory>``. In that case, use the same
output directory for both commands and find ``fip.bin`` there.

Set ``OPENSBI_SRC`` to use an OpenSBI source tree at another location.
Set ``OPENSBI`` to the absolute path of a prebuilt FW_DYNAMIC binary to
use it instead. The binary must load at ``0x80000000`` and use the device
tree from SPL. For JTAG boot, use UART output with semihosting disabled.

Booting
~~~~~~~
Copy ``fip.bin`` to the FAT partition of the microSD card. Insert the
card and power on the board. The BootROM loads SPL, which starts
OpenSBI and U-Boot proper.

Sample boot log from Milk-V 256M Duo board
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
.. code-block:: none

  U-Boot 2026.07-00002-g0b690770386f-dirty (Jul 07 2026 - 13:33:36 -0300)milkv_duo_256m

  DRAM:  256 MiB
  Core:  20 devices, 13 uclasses, devicetree: separate
  MMC:   mmc@4310000: 0
  Loading Environment from nowhere... OK
  In:    serial@4140000
  Out:   serial@4140000
  Err:   serial@4140000
  Net:
  Warning: ethernet@4070000 (eth0) using random MAC address - 0a:f3:23:40:7e:55
  eth0: ethernet@4070000
  Hit any key to stop autoboot: 0
  milkv_duo_256m#
