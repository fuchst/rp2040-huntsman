#![no_std]
#![no_main]

use core::cell::RefCell;

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_boot_rp::{BootLoader, BootLoaderConfig, State, WatchdogFlash};
use embassy_rp::flash::FLASH_BASE;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::Duration;
use panic_probe as _;

/// RP2040 Pico total QSPI flash size: 2 MiB.
const FLASH_SIZE: usize = 2 * 1024 * 1024;

/// Watchdog timeout during bank swap and trial boot before automatic rollback.
const WATCHDOG_TIMEOUT: Duration = Duration::from_secs(8);

#[entry]
fn main() -> ! {
    let p = embassy_rp::init(Default::default());

    // Start the hardware watchdog wrapped around QSPI flash so sector erases/writes
    // feed the timer while unconfirmed trial boots trigger automatic rollback on reset.
    let flash = WatchdogFlash::<FLASH_SIZE>::start(p.FLASH, p.WATCHDOG, WATCHDOG_TIMEOUT);
    let flash = Mutex::<NoopRawMutex, _>::new(RefCell::new(flash));

    let config = BootLoaderConfig::from_linkerfile_blocking(&flash, &flash, &flash);
    let bl = BootLoader::<4096>::prepare(config);

    match bl.state {
        State::Boot => defmt::info!("embassy-boot-rp: booting active bank"),
        State::Swap => defmt::info!("embassy-boot-rp: swapped DFU -> active (trial boot)"),
        State::Revert => defmt::warn!("embassy-boot-rp: reverted failed update to previous bank"),
        State::DfuDetach => defmt::info!("embassy-boot-rp: DFU detach state, booting active bank"),
    }

    unsafe extern "C" {
        static __bootloader_active_start: u32;
    }

    let active_offset = core::ptr::addr_of!(__bootloader_active_start) as u32;
    let active_addr = FLASH_BASE as u32 + active_offset;

    // Clear all NVIC enables and pending flags set by bootloader init before jumping.
    unsafe {
        let cp = cortex_m::Peripherals::steal();
        cp.NVIC.icer[0].write(u32::MAX);
        cp.NVIC.icpr[0].write(u32::MAX);
        bl.load(active_addr)
    }
}
