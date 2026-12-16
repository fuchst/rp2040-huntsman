//! Run-from-RAM QSPI flash driver for RP2040.
//!
//! Because all code, vector tables, constants, and data execute from SRAM
//! (`0x2000_0000..`), Core 1 and Core 0 interrupts never touch XIP flash
//! (`0x1000_0000..`). Flash erase/program operations therefore run safely via the
//! RP2040 bootrom without pausing Core 1 or disabling USB/PIO interrupts—keeping
//! PIO-USB `1 ms` SOF keep-alives uninterrupted during live DFU uploads.

use core::marker::PhantomData;

use embassy_rp::peripherals::FLASH;
use embassy_rp::{Peri, rom_data};
use embedded_storage::nor_flash::{
    ErrorType, MultiwriteNorFlash, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
    check_erase, check_read, check_write,
};

const FLASH_BASE: u32 = 0x1000_0000;
const SIO_CPUID_ADDR: *const u32 = 0xD000_0000 as *const u32;
const XIP_CTRL_STREAM_CTR_ADDR: *const u32 = 0x1400_0018 as *const u32;
const PAGE_SIZE: usize = 256;
const WRITE_SIZE: usize = 1;
const READ_SIZE: usize = 1;
const ERASE_SIZE: usize = 4096;

#[derive(Debug, Copy, Clone, PartialEq, Eq, defmt::Format)]
pub enum RamFlashError {
    OutOfBounds,
    Unaligned,
    InvalidCore,
    Other,
}

impl From<NorFlashErrorKind> for RamFlashError {
    fn from(e: NorFlashErrorKind) -> Self {
        match e {
            NorFlashErrorKind::OutOfBounds => Self::OutOfBounds,
            NorFlashErrorKind::NotAligned => Self::Unaligned,
            _ => Self::Other,
        }
    }
}

impl NorFlashError for RamFlashError {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            Self::Unaligned => NorFlashErrorKind::NotAligned,
            Self::InvalidCore | Self::Other => NorFlashErrorKind::Other,
        }
    }
}

/// Core-0 QSPI flash driver safe for SRAM-resident dual-core operation without halting Core 1.
pub struct RamFlash<'d, const FLASH_SIZE: usize> {
    _flash: PhantomData<&'d mut FLASH>,
}

impl<'d, const FLASH_SIZE: usize> RamFlash<'d, FLASH_SIZE> {
    pub fn new(_flash: Peri<'d, FLASH>) -> Self {
        Self {
            _flash: PhantomData,
        }
    }

    fn ensure_core0() -> Result<(), RamFlashError> {
        let cpuid = unsafe { core::ptr::read_volatile(SIO_CPUID_ADDR) };
        if cpuid != 0 {
            Err(RamFlashError::InvalidCore)
        } else {
            Ok(())
        }
    }

    fn wait_xip_idle() {
        while unsafe { core::ptr::read_volatile(XIP_CTRL_STREAM_CTR_ADDR) } > 0 {}
    }

    fn erase_range(&mut self, from: u32, to: u32) -> Result<(), RamFlashError> {
        Self::ensure_core0()?;
        check_erase(self, from, to)?;
        Self::wait_xip_idle();

        unsafe {
            rom_data::connect_internal_flash();
            rom_data::flash_exit_xip();
            rom_data::flash_range_erase(from, (to - from) as usize, 1 << 31, 0);
            rom_data::flash_flush_cache();
            rom_data::flash_enter_cmd_xip();
        }
        Ok(())
    }

    fn program_pages(&mut self, offset: u32, ram_data: &[u8]) {
        debug_assert!(offset % PAGE_SIZE as u32 == 0);
        debug_assert!(ram_data.len() % PAGE_SIZE == 0);
        debug_assert!(ram_data.as_ptr() as u32 >= 0x2000_0000);
        Self::wait_xip_idle();

        unsafe {
            rom_data::connect_internal_flash();
            rom_data::flash_exit_xip();
            rom_data::flash_range_program(offset, ram_data.as_ptr(), ram_data.len());
            rom_data::flash_flush_cache();
            rom_data::flash_enter_cmd_xip();
        }
    }

    fn write_bytes(&mut self, offset: u32, bytes: &[u8]) -> Result<(), RamFlashError> {
        Self::ensure_core0()?;
        check_write(self, offset, bytes.len())?;

        let end_offset = offset as usize + bytes.len();
        let start_in_page = (offset as usize) % PAGE_SIZE;
        let first_pad = if start_in_page != 0 {
            (PAGE_SIZE - start_in_page).min(bytes.len())
        } else {
            0
        };

        if first_pad > 0 {
            let mut pad_buf = [0xFFu8; PAGE_SIZE];
            pad_buf[start_in_page..start_in_page + first_pad].copy_from_slice(&bytes[..first_pad]);
            let page_offset = offset as usize - start_in_page;
            self.program_pages(page_offset as u32, &pad_buf);
        }

        let remaining = bytes.len() - first_pad;
        let full_end = first_pad + PAGE_SIZE * (remaining / PAGE_SIZE);
        if full_end > first_pad {
            let aligned_offset = offset as usize + first_pad;
            if bytes.as_ptr() as u32 >= 0x2000_0000 {
                self.program_pages(aligned_offset as u32, &bytes[first_pad..full_end]);
            } else {
                let mut cur = aligned_offset;
                for chunk in bytes[first_pad..full_end].chunks_exact(PAGE_SIZE) {
                    let mut ram_buf = [0xFFu8; PAGE_SIZE];
                    ram_buf.copy_from_slice(chunk);
                    self.program_pages(cur as u32, &ram_buf);
                    cur += PAGE_SIZE;
                }
            }
        }

        let tail = bytes.len() - full_end;
        if tail > 0 {
            let mut pad_buf = [0xFFu8; PAGE_SIZE];
            pad_buf[..tail].copy_from_slice(&bytes[full_end..]);
            let page_offset = end_offset - tail;
            self.program_pages(page_offset as u32, &pad_buf);
        }

        Ok(())
    }
}

impl<'d, const FLASH_SIZE: usize> ErrorType for RamFlash<'d, FLASH_SIZE> {
    type Error = RamFlashError;
}

impl<'d, const FLASH_SIZE: usize> ReadNorFlash for RamFlash<'d, FLASH_SIZE> {
    const READ_SIZE: usize = READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        Self::ensure_core0()?;
        check_read(self, offset, bytes.len())?;
        let src = unsafe {
            core::slice::from_raw_parts((FLASH_BASE + offset) as *const u8, bytes.len())
        };
        bytes.copy_from_slice(src);
        Ok(())
    }

    fn capacity(&self) -> usize {
        FLASH_SIZE
    }
}

impl<'d, const FLASH_SIZE: usize> MultiwriteNorFlash for RamFlash<'d, FLASH_SIZE> {}

impl<'d, const FLASH_SIZE: usize> NorFlash for RamFlash<'d, FLASH_SIZE> {
    const WRITE_SIZE: usize = WRITE_SIZE;
    const ERASE_SIZE: usize = ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.erase_range(from, to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.write_bytes(offset, bytes)
    }
}
