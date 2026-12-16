MEMORY
{
    /*
     * RP2040 2 MB (2048 KB) QSPI Flash Partitioning — Bootloader View:
     *   0x10000000 .. 0x10000100 : BOOT2            (256 bytes, RP2040 stage-2 QSPI XIP setup)
     *   0x10000100 .. 0x10006000 : FLASH            (24 KB - 256 B, embassy-boot-rp bootloader)
     *   0x10006000 .. 0x10008000 : BOOTLOADER_STATE (8 KB)
     *   0x10008000 .. 0x100F8000 : ACTIVE           (960 KB)
     *   0x100F8000 .. 0x101E9000 : DFU              (964 KB)
     */
    BOOT2            : ORIGIN = 0x10000000, LENGTH = 0x100
    FLASH            : ORIGIN = 0x10000100, LENGTH = 24K - 0x100
    BOOTLOADER_STATE : ORIGIN = 0x10006000, LENGTH = 8K
    ACTIVE           : ORIGIN = 0x10008000, LENGTH = 960K
    DFU              : ORIGIN = 0x100F8000, LENGTH = 964K
    CONFIG           : ORIGIN = 0x101E9000, LENGTH = 4K

    RAM              : ORIGIN = 0x20000000, LENGTH = 264K
}

__bootloader_state_start = ORIGIN(BOOTLOADER_STATE) - ORIGIN(BOOT2);
__bootloader_state_end   = ORIGIN(BOOTLOADER_STATE) + LENGTH(BOOTLOADER_STATE) - ORIGIN(BOOT2);

__bootloader_active_start = ORIGIN(ACTIVE) - ORIGIN(BOOT2);
__bootloader_active_end   = ORIGIN(ACTIVE) + LENGTH(ACTIVE) - ORIGIN(BOOT2);

__bootloader_dfu_start = ORIGIN(DFU) - ORIGIN(BOOT2);
__bootloader_dfu_end   = ORIGIN(DFU) + LENGTH(DFU) - ORIGIN(BOOT2);
