/* SPDX-License-Identifier: GPL-2.0+ */

#ifndef A1901_DDR4_H
#define A1901_DDR4_H

/* PMON lm-a1901 uses a 400 MHz controller clock and 800 MHz DRAM CK. */
#define A1901_DDR4_TCK_PS	1250
#define A1901_DDR4_CWL		9

/* SPD timing word, one byte per field. */
#define DDR_TIMING_CL_SHIFT	0
#define DDR_TIMING_TFAW_SHIFT	8
#define DDR_TIMING_TRRD_S_SHIFT	16
#define DDR_TIMING_TRRD_L_SHIFT	24
#define DDR_TIMING_TCCD_L_SHIFT	32
#define DDR_TIMING_TWR_SHIFT	40
#define DDR_TIMING_TWTR_S_SHIFT	48
#define DDR_TIMING_TWTR_L_SHIFT	56

/* 3A4000 chip configuration registers, sections 4.5 and 4.13. */
#define LS3A_DDR_FEATURES	0x900000003ff00180
#define LS3A_DDR_ROUTE		0x900000001fe00400

/* PMON bonito.h DIMM records in the locked 4 KiB secondary cache page. */
#define A1901_DIMM_CACHE	0x9800000010000000
#define A1901_DIMM_SDRAM	0xffffffff8fff0000
#define A1901_MC_INFO_SIZE	304
#define A1901_DIMM_VREF		24
#define A1901_SCACHE_LOCK	0x900000003ff00200

/* Normal DDR map and a scratch range below Linux's first usable page. */
#define DDR_HIGH_BASE		0x80000000
#define DDR_CHECK_LOW		0x00100000
#define DDR_CHECK_SIZE		0x1000

/* Controller register offsets shared by initialization and training. */
#define MC_INIT			0x0010
#define MC_RANKS_READY		(MC_INIT + 1)
#define MC_RANKS_ENABLED	0x1100
#define MC_DDR4_MR1		0x1182
#define MC_DDR4_MR3		0x1186
#define MC_DDR4_MR4		0x1188

#endif
