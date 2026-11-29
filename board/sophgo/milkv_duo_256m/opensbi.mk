# SPDX-License-Identifier: GPL-2.0+
#
# Build the board's FW_DYNAMIC when no external binary was supplied.

ifeq ($(strip $(OPENSBI)),)
OPENSBI_SRC ?= $(abspath $(srctree)/../opensbi)
DUO256M_OPENSBI_BUILD_DIR ?= $(abspath $(objtree)/duo256m-opensbi)
duo256m_sbi_config := $(DUO256M_OPENSBI_BUILD_DIR)/platform/generic/kconfig/.config
duo256m_sbi_firmware := $(DUO256M_OPENSBI_BUILD_DIR)/platform/generic/firmware/fw_dynamic.bin
override OPENSBI := $(duo256m_sbi_firmware)

CLEAN_FILES += duo256m-opensbi

$(duo256m_sbi_firmware): FORCE
	@test -f "$(OPENSBI_SRC)/platform/generic/configs/defconfig" || { \
		echo "Duo 256M: set OPENSBI_SRC to an OpenSBI source tree or OPENSBI to fw_dynamic.bin" >&2; \
		exit 1; \
	}
	@mkdir -p "$(dir $(duo256m_sbi_config))"
	@sed 's/^CONFIG_SERIAL_SEMIHOSTING=y$$/# CONFIG_SERIAL_SEMIHOSTING is not set/' \
		"$(OPENSBI_SRC)/platform/generic/configs/defconfig" > "$(duo256m_sbi_config).tmp"
	@if ! cmp -s "$(duo256m_sbi_config).tmp" "$(duo256m_sbi_config)"; then \
		mv "$(duo256m_sbi_config).tmp" "$(duo256m_sbi_config)"; \
	else \
		rm "$(duo256m_sbi_config).tmp"; \
	fi
	$(MAKE) -C "$(OPENSBI_SRC)" O="$(DUO256M_OPENSBI_BUILD_DIR)" \
		PLATFORM=generic FW_FDT_PATH= FW_TEXT_START=0x80000000 \
		CROSS_COMPILE="$(CROSS_COMPILE)"
	@test -s "$@"
endif

.binman_stamp: $(OPENSBI)
