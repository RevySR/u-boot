# SPDX-License-Identifier: GPL-2.0+
#
# Copyright (c) 2026, Hiago De Franco <hfranco@baylibre.com>

obj-y += ../milkv_duo/board.o
obj-$(CONFIG_NET_LEGACY) += ../common/ethernet.o
obj-$(CONFIG_SPL_BUILD) += spl.o ddr.o
ifndef CONFIG_SPL_BUILD
obj-$(CONFIG_BOARD_LATE_INIT) += boot_source.o
endif
