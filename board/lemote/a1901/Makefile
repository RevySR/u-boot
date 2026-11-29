# SPDX-License-Identifier: GPL-2.0+
ifdef CONFIG_XPL_BUILD
obj-y += lowlevel_init.o core_power.o core_pll.o spd.o ddr_params.o ddr.o ddr_train.o ddr_vref.o ls7a.o pcie.o gmem.o gmem-train.o spl.o
obj-y += ddr_wrlat.o ddr_bist.o ddr_read_bits.o ddr_write_bits.o
else
obj-$(CONFIG_OF_CONTROL) += board.o initrd.o lefi.o lefi_runtime.o
obj-$(CONFIG_BOOTMETH_LINUX_MENU) += bootmenu.o
endif
