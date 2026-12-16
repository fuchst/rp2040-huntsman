MEMORY
{
    /*
     * RP2040 2 MB (2048 KB) QSPI Flash Partitioning for embassy-boot-rp + Live A/B DFU:
     *   0x10000000 .. 0x10006000 : BOOTLOADER       (24 KB, includes 256-byte BOOT2 at 0x10000000)
     *   0x10006000 .. 0x10008000 : BOOTLOADER_STATE (8 KB, 2 x 4 KB sectors for swap/revert metadata)
     *   0x10008000 .. 0x100F8000 : ACTIVE (FLASH)   (960 KB, 240 x 4 KB pages)
     *   0x100F8000 .. 0x101E9000 : DFU staging      (964 KB, 241 x 4 KB pages; +4 KB required by embassy-boot swap)
     *   0x101E9000 .. 0x101EA000 : CONFIG           (4 KB, persistent effect settings; preserved across A/B updates)
     *   0x101EA000 .. 0x10200000 : Reserved/Unused  (88 KB)
     */
    BOOTLOADER_STATE : ORIGIN = 0x10006000, LENGTH = 8K
    FLASH            : ORIGIN = 0x10008000, LENGTH = 960K
    DFU              : ORIGIN = 0x100F8000, LENGTH = 964K
    CONFIG           : ORIGIN = 0x101E9000, LENGTH = 4K

    /* 264 KB SRAM (striped 256 KB + two 4 KB banks) */
    RAM              : ORIGIN = 0x20000000, LENGTH = 264K
}

/* Partition offsets relative to XIP flash base (0x10000000) for embassy-boot-rp */
__bootloader_state_start = ORIGIN(BOOTLOADER_STATE) - 0x10000000;
__bootloader_state_end   = ORIGIN(BOOTLOADER_STATE) + LENGTH(BOOTLOADER_STATE) - 0x10000000;

__bootloader_active_start = ORIGIN(FLASH) - 0x10000000;
__bootloader_active_end   = ORIGIN(FLASH) + LENGTH(FLASH) - 0x10000000;

__bootloader_dfu_start = ORIGIN(DFU) - 0x10000000;
__bootloader_dfu_end   = ORIGIN(DFU) + LENGTH(DFU) - 0x10000000;

__config_start = ORIGIN(CONFIG) - 0x10000000;
__config_end   = ORIGIN(CONFIG) + LENGTH(CONFIG) - 0x10000000;
