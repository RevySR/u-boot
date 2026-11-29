# SPDX-License-Identifier: GPL-2.0+

"""Sophgo CV181x BootROM header and U-Boot SPL."""

import binascii
import struct

from binman.etype.blob import Entry_blob


PARAM1_SIZE = 0x1000
PARAM1_CHECKSUM_END = 0x800
SPL_MAX_SIZE = 0x37000
BLOCK_SIZE = 512

# The BootROM can enter BL2 at offset zero or at the end of this header.
# 'jal zero, 32' reaches the same entry point in the first case.
BL2_HEADER = struct.pack('<8I', 0x0200006f, 0, 0, 0, 0, 0, 0, 0)

# CV181x chip configuration from the Sophgo FIP reference.
CHIP_CONFIG = struct.pack('<6I', 0x0e00000c, 0xa0000001,
                          0x0e00000c, 0xa0000002, 0xffffffa0, 0xffffffff)


def _rom_checksum(data):
    return 0xcafe0000 | binascii.crc_hqx(data, 0)


class Entry_sophgo_spl(Entry_blob):
    """Unsigned CV181x BootROM image containing a RISC-V U-Boot SPL

    Properties / Entry arguments:
        - filename: SPL binary, default 'spl/u-boot-spl.bin'

    Link SPL at 0x0c000020 for a CV181x RISC-V core. The entry includes
    the 4 KiB Param1 block, 32-byte BL2 header and block-aligned SPL.
    Param1 records the first byte after SPL as the next-stage offset.
    Place the next stage immediately after this entry in the image.
    """

    def GetDefaultFilename(self):
        return self._filename if self._filename != self.etype else (
            'spl/u-boot-spl.bin')

    def ReadBlobContents(self):
        spl = self.ReadFileContents(self._pathname)
        if not spl:
            self.Raise('SPL is empty')

        bl2 = BL2_HEADER + spl
        bl2 += bytes(-len(bl2) % BLOCK_SIZE)
        if len(bl2) > SPL_MAX_SIZE:
            self.Raise('Padded SPL exceeds the CV181x BootROM SRAM allocation')

        header = bytearray(PARAM1_SIZE)
        header[:8] = b'CVBL01\n\0'
        header[0x90:0xb4] = b'\xff' * 36
        struct.pack_into('<10I', header, 0xbc, 760, _rom_checksum(b''),
                         0, 0x05200200, 0, 0, _rom_checksum(bl2), len(bl2),
                         0, PARAM1_SIZE + len(bl2))
        header[0xe8:0xe8 + len(CHIP_CONFIG)] = CHIP_CONFIG
        struct.pack_into('<I', header, 12,
                         _rom_checksum(header[16:PARAM1_CHECKSUM_END]))
        self.SetContents(bytes(header) + bl2)
        return True
