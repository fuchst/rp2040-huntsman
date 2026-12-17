#!/usr/bin/env python3
"""Package RP2040 bootloader + active app ELFs into a combined UF2 and DFU .bin."""

from pathlib import Path
import struct
import sys
import zlib

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID = 0x00002000
RP2040_FAMILY_ID = 0xE48BFF56

FLASH_START = 0x10000000
FLASH_END = 0x10200000
PAGE_SIZE = 256
SECTOR_SIZE = 4096


def extract_flash_image(elf_path: Path) -> tuple[int, bytes]:
    data = elf_path.read_bytes()
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError(f"{elf_path}: expected 32-bit little-endian ELF")

    e_phoff, = struct.unpack_from("<I", data, 28)
    e_phentsize, e_phnum = struct.unpack_from("<HH", data, 42)

    segments: list[tuple[int, bytes]] = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, _p_vaddr, p_paddr, p_filesz, _p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<IIIIIIII", data, off)
        )
        if p_type == 1 and p_filesz > 0 and FLASH_START <= p_paddr < FLASH_END:
            segments.append((p_paddr, data[p_offset : p_offset + p_filesz]))

    if not segments:
        raise ValueError(f"{elf_path}: no flash PT_LOAD segments found")

    base = min(addr for addr, _ in segments)
    end = max(addr + len(seg) for addr, seg in segments)
    if base % PAGE_SIZE != 0:
        raise ValueError(f"{elf_path}: base 0x{base:08x} is not 256-byte aligned")

    padded_len = ((end - base) + PAGE_SIZE - 1) // PAGE_SIZE * PAGE_SIZE
    image = bytearray([0xFF] * padded_len)
    for addr, seg in segments:
        rel = addr - base
        image[rel : rel + len(seg)] = seg

    return base, bytes(image)


def encode_contiguous_uf2(boot_addr: int, boot_bin: bytes, app_addr: int, app_bin: bytes) -> bytes:
    """Build a single contiguous, 4 KB-sector-aligned UF2 image.

    Filling gaps (such as BOOTLOADER_STATE with 0xFF erased bytes) and trailing
    partial 4 KB sectors avoids RP2040-E14 / early B0/B1 bootrom UF2 sector-erase
    issues on sparse multi-region UF2 files.
    """
    boot_end = boot_addr + len(boot_bin)
    if boot_addr != FLASH_START or app_addr < boot_end:
        raise ValueError(
            f"invalid layout: boot 0x{boot_addr:08x}..0x{boot_end:08x}, app 0x{app_addr:08x}"
        )

    total_end = ((app_addr + len(app_bin)) + SECTOR_SIZE - 1) // SECTOR_SIZE * SECTOR_SIZE
    full_image = bytearray([0xFF] * (total_end - boot_addr))
    full_image[0 : len(boot_bin)] = boot_bin
    app_rel = app_addr - boot_addr
    full_image[app_rel : app_rel + len(app_bin)] = app_bin

    total = len(full_image) // PAGE_SIZE
    out = bytearray()
    for idx in range(total):
        offset = idx * PAGE_SIZE
        chunk = full_image[offset : offset + PAGE_SIZE]
        addr = boot_addr + offset
        header = struct.pack(
            "<IIIIIIII",
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            UF2_FLAG_FAMILY_ID,
            addr,
            PAGE_SIZE,
            idx,
            total,
            RP2040_FAMILY_ID,
        )
        out.extend(header)
        out.extend(chunk)
        out.extend(b"\x00" * (476 - PAGE_SIZE))
        out.extend(struct.pack("<I", UF2_MAGIC_END))
    return bytes(out)


def append_dfu_suffix(
    payload: bytes,
    vid: int = 0x2E8A,
    pid: int = 0x4226,
    bcd_device: int = 0xFFFF,
) -> bytes:
    """Append a 16-byte USB DFU 1.1 suffix (stripped by dfu-util before upload)."""
    # USB DFU 1.1 spec section 4.1.2: CRC-32 with initial 0xFFFFFFFF and no final XOR.
    suffix_head = struct.pack(
        "<HHHH3sB",
        bcd_device,
        pid,
        vid,
        0x0100,
        b"UFD",
        16,
    )
    crc = (~zlib.crc32(payload + suffix_head)) & 0xFFFFFFFF
    return payload + suffix_head + struct.pack("<I", crc)


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    boot_elf = root / "bootloader/target/thumbv6m-none-eabi/release/bootloader"
    app_elf = root / "target/thumbv6m-none-eabi/release/rp2040-huntsman"

    for p in (boot_elf, app_elf):
        if not p.exists():
            print(f"missing ELF: {p}", file=sys.stderr)
            return 1

    boot_addr, boot_bin = extract_flash_image(boot_elf)
    app_addr, app_bin = extract_flash_image(app_elf)

    out_dir = root / "target"
    out_dir.mkdir(exist_ok=True)

    uf2_path = out_dir / "initial.uf2"
    bin_path = out_dir / "app.bin"

    uf2_bytes = encode_contiguous_uf2(boot_addr, boot_bin, app_addr, app_bin)
    dfu_bytes = append_dfu_suffix(app_bin)
    uf2_path.write_bytes(uf2_bytes)
    bin_path.write_bytes(dfu_bytes)

    print(
        f"wrote {uf2_path} ({len(uf2_bytes) // 512} UF2 blocks: "
        f"boot 0x{boot_addr:08x}+{len(boot_bin)}, app 0x{app_addr:08x}+{len(app_bin)})"
    )
    print(f"wrote {bin_path} ({len(dfu_bytes)} bytes with DFU suffix for dfu-util)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
