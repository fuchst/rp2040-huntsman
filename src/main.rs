#![no_std]
#![no_main]

mod config;
mod effect;
mod hid_consumer;
mod marquee;
mod ram_flash;
mod razer_protocol;

core::arch::global_asm!(
    ".section .flash_boot,\"ax\"",
    ".global _flash_ram_boot",
    ".type _flash_ram_boot,%function",
    ".thumb_func",
    "_flash_ram_boot:",
    "    cpsid i",
    "    ldr r0, =__sram_vma",
    "    ldr r1, =__eram_vma",
    "    ldr r2, =__sram_lma",
    "0:",
    "    cmp r0, r1",
    "    bhs 1f",
    "    ldm r2!, {{r3}}",
    "    stm r0!, {{r3}}",
    "    b 0b",
    "1:",
    "    ldr r0, =0xE000ED08",
    "    ldr r1, =__sram_vma",
    "    str r1, [r0]",
    "    dsb",
    "    isb",
    "    ldr r0, [r1, #0]",
    "    msr msp, r0",
    "    ldr r0, [r1, #4]",
    "    cpsie i",
    "    bx r0",
    "    .ltorg",
);

use core::cell::RefCell;
use core::fmt::Write as _;
use core::ptr::addr_of_mut;

use cortex_m_rt::entry;
use defmt::{error, info, warn};
use defmt_rtt as _;
use embassy_boot_rp::{BlockingFirmwareUpdater, FirmwareUpdaterConfig};
use embassy_embedded_hal::flash::partition::BlockingPartition;
use embassy_executor::{Executor, Spawner};
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_rp::clocks::ClockConfig;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::interrupt::typelevel::{
    Binding, Handler, PIO0_IRQ_0 as Pio0Irq0, USBCTRL_IRQ as UsbCtrlIrq,
};
use embassy_rp::multicore::{Stack, spawn_core1};
use embassy_rp::peripherals::{
    PIO0, PIN_0, PIN_1, PIN_2, PIN_3, PIN_4, PIN_5, PIN_6, PIN_7, PIN_8, PIN_9, PIN_10, PIN_11,
    PIN_12, PIN_13, PIN_14, PIN_15, PIN_16, PIN_17, PIN_18, PIN_19, PIN_20, PIN_21, PIN_22, USB,
};
use embassy_rp::watchdog::Watchdog;
use embassy_rp::{Peri, pio, usb};
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State as CdcState};
use embassy_usb::class::hid::{
    Config as HidConfig, HidBootProtocol, HidReader, HidReaderWriter, HidSubclass, HidWriter,
    ReportId, RequestHandler, State as HidState,
};
use embassy_usb::control::OutResponse;
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config as UsbConfig, Handler as UsbHandler, UsbDevice};
use embassy_usb::class::dfu::consts::Status as DfuStatus;
use embassy_usb::class::dfu::dfu_mode::{
    DfuState, Handler as DfuHandler, usb_dfu as usb_dfu_mode,
};
use embassy_usb_dfu::consts::DfuAttributes;
use embassy_usb_dfu::{FirmwareHandler, Reset as DfuReset};
use embassy_usb_driver::host::{
    TimeoutConfig, UsbHostAllocator, UsbHostController, UsbPipe, pipe,
};
use embassy_usb_driver::{Direction as UsbDirection, EndpointAddress, EndpointInfo, EndpointType, Speed};
use embassy_usb_host::EnumerationError;
use embassy_usb_host::class::hid::{HidHost, PROTOCOL_BOOT, find_hid};
use embassy_usb_host::control::SetupPacket;
use embassy_usb_host::{BusController, BusHandle, BusRoute, BusState};
use panic_probe as _;
use rp_pio_usb_host::{
    Bus as PioBus, PioUsbAllocator, PioUsbController, Pulldown, wire_debug_snapshot,
};
use static_cell::StaticCell;
use usbd_hid::descriptor::{KeyboardReport, SerializedDescriptor};

use crate::config::{
    DEFAULT_PIN_DM, DEFAULT_PIN_DP, EffectConfig, LedMode, config_flash_offset, parse_usb_pins,
    write_duration_secs,
};
use crate::effect::ReactiveMatrix;
use crate::hid_consumer::{
    CONSUMER_REPORT_DESC, ConsumerReportSpec, find_extra_hid_interfaces, parse_consumer_report_spec,
};
use crate::marquee::{DEFAULT_STEP_MS, MAX_TEXT_LEN, Marquee, MarqueeRequest};
use crate::ram_flash::RamFlash;
use crate::razer_protocol::{
    MATRIX_COLS, MATRIX_ROWS, RAZER_VID, SET_REPORT_W_INDEX, build_custom_frame_row,
    build_disable_custom_frame, build_enable_custom_frame, build_init_normal_mode,
    hid_keycode_to_coord, is_huntsman_pid, modifier_bit_to_coord, set_report_setup_bytes_with_index,
};

/// RP2040 total QSPI flash size: 2 MiB.
const FLASH_SIZE: usize = 2 * 1024 * 1024;
/// DFU transfer block size (matches RP2040 256-byte flash program page).
const DFU_BLOCK_SIZE: usize = 256;
/// Hardware watchdog timeout (must stay <= 8.38 s on RP2040).
const WATCHDOG_TIMEOUT: Duration = Duration::from_secs(8);

type AppFlash = RamFlash<'static, FLASH_SIZE>;
type AppFlashPartition = BlockingPartition<'static, NoopRawMutex, AppFlash>;
type SharedFlash = BlockingMutex<NoopRawMutex, RefCell<AppFlash>>;

/// Interrupt bindings placed in SRAM (`.data.ram_func`) so time-critical USB/PIO
/// interrupt vectors remain executable even while QSPI XIP is paused for flash writes.
#[derive(Copy, Clone)]
struct RamIrqs;

#[allow(non_snake_case)]
#[unsafe(no_mangle)]
#[unsafe(link_section = ".data.ram_func")]
unsafe extern "C" fn USBCTRL_IRQ() {
    unsafe {
        <usb::InterruptHandler<USB> as Handler<UsbCtrlIrq>>::on_interrupt();
    }
}

#[allow(non_snake_case)]
#[unsafe(no_mangle)]
#[unsafe(link_section = ".data.ram_func")]
unsafe extern "C" fn PIO0_IRQ_0() {
    unsafe {
        <pio::InterruptHandler<PIO0> as Handler<Pio0Irq0>>::on_interrupt();
    }
}

unsafe impl Binding<UsbCtrlIrq, usb::InterruptHandler<USB>> for RamIrqs {}
unsafe impl Binding<Pio0Irq0, pio::InterruptHandler<PIO0>> for RamIrqs {}

/// Core 1 -> Core 0: raw 8-byte HID boot keyboard reports for immediate forwarding to PC.
static KEY_REPORT_CHANNEL: Channel<CriticalSectionRawMutex, [u8; 8], 16> = Channel::new();
/// Core 1 -> Core 0: 2-byte LE USB HID Consumer Control usage reports (multimedia keys).
static MEDIA_REPORT_CHANNEL: Channel<CriticalSectionRawMutex, [u8; 2], 16> = Channel::new();
/// Core 0 HID / serial -> Core 0 effect engine: key trigger coordinates `(row, col)`.
static KEY_EVENT_CHANNEL: Channel<CriticalSectionRawMutex, (u8, u8), 32> = Channel::new();
/// Core 0 effect engine -> Core 1 PIO-USB host: latest rendered 6x22 RGB matrix.
static RGB_FRAME_SIGNAL: Signal<CriticalSectionRawMutex, [[[u8; 3]; MATRIX_COLS]; MATRIX_ROWS]> =
    Signal::new();
/// Core 0 PC HID OUT -> Core 1 keyboard: LED lock-key bitmask (Num/Caps/Scroll Lock).
static LED_REPORT_SIGNAL: Signal<CriticalSectionRawMutex, u8> = Signal::new();
/// Core 0 CDC-ACM serial -> Core 0 effect engine: validated runtime config updates.
static CONFIG_SIGNAL: Signal<CriticalSectionRawMutex, EffectConfig> = Signal::new();
/// Core 0 CDC / Core 1 Fn x4 -> Core 0 effect engine: right-to-left scrolling text marquee.
static MARQUEE_SIGNAL: Signal<CriticalSectionRawMutex, MarqueeRequest> = Signal::new();
static MARQUEE_ACTIVE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Core 0 DFU handler -> dfu_reset_task: defer soft reset until GetStatus reply completes.
static DFU_RESET_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Core 0 dfu_reset_task -> hid_forward_task: flush an empty all-keys-released report before reset.
static RELEASE_KEYS_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static DFU_REBOOTING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static PC_CONFIGURED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static PC_SUSPENDED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static USER_LEDS_OFF: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static LAST_ACTIVITY_SECS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[inline]
fn touch_activity() {
    LAST_ACTIVITY_SECS.store(
        Instant::now().as_secs() as u32,
        core::sync::atomic::Ordering::Release,
    );
}
static PC_WAKE_ENABLED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static WAKE_SET_CNT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static WAKE_ATTEMPTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static WAKE_OK: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static WAKE_ERR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static ACTIVE_PIN_DM: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(DEFAULT_PIN_DM);
static ACTIVE_PIN_DP: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(DEFAULT_PIN_DP);
/// Core 1 -> Core 0 usb_device_task: trigger USB remote wakeup on keypress while suspended.
static REMOTE_WAKEUP_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

#[inline]
fn pc_host_active() -> bool {
    PC_CONFIGURED.load(core::sync::atomic::Ordering::Acquire)
        && !PC_SUSPENDED.load(core::sync::atomic::Ordering::Acquire)
}
/// Bitmask of currently held keys per matrix row (`bit c` set = key `(r, c)` is pressed).
static HELD_KEY_MASK: [core::sync::atomic::AtomicU32; MATRIX_ROWS] = [
    core::sync::atomic::AtomicU32::new(0),
    core::sync::atomic::AtomicU32::new(0),
    core::sync::atomic::AtomicU32::new(0),
    core::sync::atomic::AtomicU32::new(0),
    core::sync::atomic::AtomicU32::new(0),
    core::sync::atomic::AtomicU32::new(0),
];

struct NoopReset;

impl DfuReset for NoopReset {
    fn sys_reset(&self) {}
}

struct CleanDfuHandler<'d> {
    inner: FirmwareHandler<'d, AppFlashPartition, AppFlashPartition, NoopReset, DFU_BLOCK_SIZE>,
}

impl<'d> DfuHandler for CleanDfuHandler<'d> {
    fn start(&mut self) -> Result<(), DfuStatus> {
        self.inner.start()
    }

    fn write(&mut self, data: &[u8]) -> Result<(), DfuStatus> {
        self.inner.write(data)
    }

    fn finish(&mut self) -> Result<(), DfuStatus> {
        self.inner.finish()?;
        DFU_RESET_SIGNAL.signal(());
        Ok(())
    }

    fn system_reset(&mut self) {
        self.inner.system_reset();
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
enum HostStage {
    Waiting,
    Connected,
    EnumFailed,
    NoHid,
    Running,
    Disconnected,
}

impl HostStage {
    const fn as_str(self) -> &'static str {
        match self {
            Self::Waiting => "waiting_for_attach",
            Self::Connected => "enumerating",
            Self::EnumFailed => "enum_failed",
            Self::NoHid => "no_hid_interface",
            Self::Running => "running_hid",
            Self::Disconnected => "disconnected",
        }
    }
}

#[derive(Copy, Clone, Eq, PartialEq)]
enum DiagErr {
    None,
    EnumTimeout,
    EnumBadResponse,
    EnumStall,
    EnumInvalidDesc,
    EnumNoPipe,
    EnumReqFailed,
    EnumOther,
    NoHid,
    HidReadErr,
    InitReportErr,
    CustomFrameErr,
    RgbErr,
}

impl DiagErr {
    const fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::EnumTimeout => "enum_timeout",
            Self::EnumBadResponse => "enum_bad_response_crc",
            Self::EnumStall => "enum_stall",
            Self::EnumInvalidDesc => "enum_invalid_desc",
            Self::EnumNoPipe => "enum_no_pipe",
            Self::EnumReqFailed => "enum_req_failed",
            Self::EnumOther => "enum_other",
            Self::NoHid => "no_hid_iface",
            Self::HidReadErr => "hid_read_err",
            Self::InitReportErr => "razer_init_set_report_err",
            Self::CustomFrameErr => "razer_custom_frame_err",
            Self::RgbErr => "razer_rgb_row_err",
        }
    }

    fn from_enum_error(err: &EnumerationError) -> Self {
        match err {
            EnumerationError::Transfer(p) => match p {
                embassy_usb_driver::host::PipeError::Timeout => Self::EnumTimeout,
                embassy_usb_driver::host::PipeError::BadResponse => Self::EnumBadResponse,
                embassy_usb_driver::host::PipeError::Stall => Self::EnumStall,
                _ => Self::EnumOther,
            },
            EnumerationError::InvalidDescriptor => Self::EnumInvalidDesc,
            EnumerationError::NoPipe => Self::EnumNoPipe,
            EnumerationError::RequestFailed => Self::EnumReqFailed,
            _ => Self::EnumOther,
        }
    }
}

#[derive(Copy, Clone)]
struct HostDiag {
    stage: HostStage,
    speed: Option<Speed>,
    vid: u16,
    pid: u16,
    is_huntsman: bool,
    hid_iface: u8,
    hid_ep: u8,
    hid_mps: u16,
    media_iface: u8,
    media_ep: u8,
    media_rid: i16,
    ep0_mps: u8,
    razer_windex: u16,
    connects: u32,
    enum_ok: u32,
    enum_err: u32,
    reports_in: u32,
    reports_sent: u32,
    media_in: u32,
    media_sent: u32,
    media_other_cnt: u32,
    media_other_len: u8,
    media_other_bytes: [u8; 8],
    init_ok: bool,
    rgb_ok: u32,
    rgb_err: u32,
    last_err: DiagErr,
}

impl HostDiag {
    const fn new() -> Self {
        Self {
            stage: HostStage::Waiting,
            speed: None,
            vid: 0,
            pid: 0,
            is_huntsman: false,
            hid_iface: 0,
            hid_ep: 0,
            hid_mps: 0,
            media_iface: 0xFF,
            media_ep: 0,
            media_rid: -1,
            ep0_mps: 0,
            razer_windex: SET_REPORT_W_INDEX,
            connects: 0,
            enum_ok: 0,
            enum_err: 0,
            reports_in: 0,
            reports_sent: 0,
            media_in: 0,
            media_sent: 0,
            media_other_cnt: 0,
            media_other_len: 0,
            media_other_bytes: [0; 8],
            init_ok: false,
            rgb_ok: 0,
            rgb_err: 0,
            last_err: DiagErr::None,
        }
    }
}

static HOST_DIAG: CriticalSectionMutex<RefCell<HostDiag>> =
    CriticalSectionMutex::new(RefCell::new(HostDiag::new()));

fn update_diag(f: impl FnOnce(&mut HostDiag)) {
    HOST_DIAG.lock(|cell| f(&mut cell.borrow_mut()));
}

/// Read true electrical pad levels of D+ and D- before PIO INOVER.
#[inline]
fn read_usb_pad_levels(pin_dp: u8, pin_dm: u8) -> (bool, bool) {
    // RP2040 IO_BANK0 GPIO_STATUS registers sit at 0x4001_4000 + 8 * gpio; bit 17 is INFROMPAD.
    unsafe {
        let dp = core::ptr::read_volatile((0x4001_4000u32 + (pin_dp as u32) * 8) as *const u32);
        let dm = core::ptr::read_volatile((0x4001_4000u32 + (pin_dm as u32) * 8) as *const u32);
        ((dp & (1 << 17)) != 0, (dm & (1 << 17)) != 0)
    }
}

/// Set 8 mA drive strength and fast slew rate on D-/D+ for cleaner 12 Mbps edges over long cables.
fn configure_usb_pad_drive(pin_dp: u8, pin_dm: u8) {
    // RP2040 PADS_BANK0 GPIO(n) sits at 0x4001_c000 + 4 + 4 * n; DRIVE[5:4]=0b10 (8mA), SLEWFAST[0]=1.
    for gpio in [pin_dm as u32, pin_dp as u32] {
        let addr = (0x4001_c000u32 + 4 + 4 * gpio) as *mut u32;
        unsafe {
            let mut val = core::ptr::read_volatile(addr);
            val = (val & !(0b11 << 4)) | (0b10 << 4) | 1;
            core::ptr::write_volatile(addr, val);
        }
    }
}

struct UsbPinBank {
    p0: Peri<'static, PIN_0>,
    p1: Peri<'static, PIN_1>,
    p2: Peri<'static, PIN_2>,
    p3: Peri<'static, PIN_3>,
    p4: Peri<'static, PIN_4>,
    p5: Peri<'static, PIN_5>,
    p6: Peri<'static, PIN_6>,
    p7: Peri<'static, PIN_7>,
    p8: Peri<'static, PIN_8>,
    p9: Peri<'static, PIN_9>,
    p10: Peri<'static, PIN_10>,
    p11: Peri<'static, PIN_11>,
    p12: Peri<'static, PIN_12>,
    p13: Peri<'static, PIN_13>,
    p14: Peri<'static, PIN_14>,
    p15: Peri<'static, PIN_15>,
    p16: Peri<'static, PIN_16>,
    p17: Peri<'static, PIN_17>,
    p18: Peri<'static, PIN_18>,
    p19: Peri<'static, PIN_19>,
    p20: Peri<'static, PIN_20>,
    p21: Peri<'static, PIN_21>,
    p22: Peri<'static, PIN_22>,
}

static mut CORE1_STACK: Stack<16384> = Stack::new();
static EXECUTOR0: StaticCell<Executor> = StaticCell::new();
static EXECUTOR1: StaticCell<Executor> = StaticCell::new();

static FLASH_CELL: StaticCell<SharedFlash> = StaticCell::new();
static BOOT_ALIGNED: StaticCell<[u8; 1]> = StaticCell::new();
static DFU_ALIGNED: StaticCell<[u8; 1]> = StaticCell::new();
static DFU_STATE: StaticCell<DfuState<CleanDfuHandler<'static>>> = StaticCell::new();

static HID_STATE: StaticCell<HidState<'static>> = StaticCell::new();
static MEDIA_HID_STATE: StaticCell<HidState<'static>> = StaticCell::new();
static HID_REQ_HANDLER: StaticCell<ProxyHidRequestHandler> = StaticCell::new();
static USB_HANDLER: StaticCell<ProxyUsbHandler> = StaticCell::new();

struct ProxyUsbHandler;

impl UsbHandler for ProxyUsbHandler {
    fn enabled(&mut self, enabled: bool) {
        if !enabled {
            PC_CONFIGURED.store(false, core::sync::atomic::Ordering::Release);
            PC_SUSPENDED.store(false, core::sync::atomic::Ordering::Release);
            USER_LEDS_OFF.store(false, core::sync::atomic::Ordering::Release);
        }
    }

    fn reset(&mut self) {
        PC_CONFIGURED.store(false, core::sync::atomic::Ordering::Release);
        PC_SUSPENDED.store(false, core::sync::atomic::Ordering::Release);
        USER_LEDS_OFF.store(false, core::sync::atomic::Ordering::Release);
    }

    fn configured(&mut self, configured: bool) {
        PC_CONFIGURED.store(configured, core::sync::atomic::Ordering::Release);
        if configured {
            PC_SUSPENDED.store(false, core::sync::atomic::Ordering::Release);
        } else {
            USER_LEDS_OFF.store(false, core::sync::atomic::Ordering::Release);
        }
    }

    fn suspended(&mut self, suspended: bool) {
        PC_SUSPENDED.store(suspended, core::sync::atomic::Ordering::Release);
        if suspended {
            REMOTE_WAKEUP_SIGNAL.reset();
            USER_LEDS_OFF.store(false, core::sync::atomic::Ordering::Release);
        }
    }

    fn remote_wakeup_enabled(&mut self, enabled: bool) {
        PC_WAKE_ENABLED.store(enabled, core::sync::atomic::Ordering::Release);
        if enabled {
            WAKE_SET_CNT.store(
                WAKE_SET_CNT
                    .load(core::sync::atomic::Ordering::Relaxed)
                    .wrapping_add(1),
                core::sync::atomic::Ordering::Relaxed,
            );
        }
    }
}
static CDC_STATE: StaticCell<CdcState<'static>> = StaticCell::new();
static CONFIG_DESC: StaticCell<[u8; 512]> = StaticCell::new();
static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; DFU_BLOCK_SIZE]> = StaticCell::new();

static PIO_BUS: StaticCell<PioBus<'static, PIO0>> = StaticCell::new();
static HOST_BUS_STATE: BusState = BusState::new();

struct ProxyHidRequestHandler;

impl RequestHandler for ProxyHidRequestHandler {
    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        if let ReportId::Out(_) = id {
            if let Some(&leds) = data.first() {
                LED_REPORT_SIGNAL.signal(leds);
                return OutResponse::Accepted;
            }
        }
        OutResponse::Rejected
    }
}

struct StackText<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackText<N> {
    const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> core::fmt::Write for StackText<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let avail = N.saturating_sub(self.len);
        let n = bytes.len().min(avail);
        self.buf[self.len..self.len + n].copy_from_slice(&bytes[..n]);
        self.len += n;
        Ok(())
    }
}

#[entry]
fn main() -> ! {
    // 192 MHz system clock gives exact integer dividers (/4 -> 48 MHz TX, /2 -> 96 MHz RX)
    // for jitter-free Full-Speed PIO USB while keeping the native USB peripheral at 48 MHz.
    let clocks = ClockConfig::system_freq(192_000_000).expect("valid 192 MHz clock config");
    let p = embassy_rp::init(embassy_rp::config::Config::new(clocks));

    // Turn on onboard LED (GP25) immediately as a boot-stage indicator;
    // once the main loop starts, rgb_effect_task drives it according to EffectConfig::led.
    let mut led = Output::new(p.PIN_25, Level::High);

    // Initialize SRAM-safe QSPI flash controller (Core 0 only) for bootloader, DFU, and config.
    let flash = AppFlash::new(p.FLASH);
    let flash_mutex = FLASH_CELL.init(BlockingMutex::new(RefCell::new(flash)));

    let config_offset = config_flash_offset();
    let (initial_config, loaded_from_flash) =
        flash_mutex.lock(|f| EffectConfig::load_from_flash(&mut *f.borrow_mut(), config_offset));
    if initial_config.led == LedMode::Off {
        led.set_low();
    }
    info!(
        "EffectConfig loaded (from_flash={}): {:?}",
        loaded_from_flash, initial_config
    );

    let mut boot_updater = BlockingFirmwareUpdater::new(
        FirmwareUpdaterConfig::from_linkerfile_blocking(flash_mutex, flash_mutex),
        BOOT_ALIGNED.init([0; 1]),
    );
    let boot_state = boot_updater.get_state();

    // Confirm the active image before starting Core 1 or USB so initial flash
    // state writes never stall USB enumeration or pause Core 1 mid-init.
    match boot_updater.mark_booted() {
        Ok(()) => info!("Boot confirmed (previous state: {:?})", boot_state),
        Err(e) => error!("mark_booted failed: {:?}", e),
    }

    let pio0 = p.PIO0;
    let pin_dm = initial_config.pin_dm;
    let pin_dp = initial_config.pin_dp;
    ACTIVE_PIN_DM.store(pin_dm, core::sync::atomic::Ordering::Release);
    ACTIVE_PIN_DP.store(pin_dp, core::sync::atomic::Ordering::Release);
    let pin_bank = UsbPinBank {
        p0: p.PIN_0,
        p1: p.PIN_1,
        p2: p.PIN_2,
        p3: p.PIN_3,
        p4: p.PIN_4,
        p5: p.PIN_5,
        p6: p.PIN_6,
        p7: p.PIN_7,
        p8: p.PIN_8,
        p9: p.PIN_9,
        p10: p.PIN_10,
        p11: p.PIN_11,
        p12: p.PIN_12,
        p13: p.PIN_13,
        p14: p.PIN_14,
        p15: p.PIN_15,
        p16: p.PIN_16,
        p17: p.PIN_17,
        p18: p.PIN_18,
        p19: p.PIN_19,
        p20: p.PIN_20,
        p21: p.PIN_21,
        p22: p.PIN_22,
    };

    // Launch Core 1 for bit-banged Full-Speed PIO-USB Host on configured (D-, D+) pins.
    spawn_core1(
        p.CORE1,
        unsafe { &mut *addr_of_mut!(CORE1_STACK) },
        move || {
            let executor1 = EXECUTOR1.init(Executor::new());
            executor1.run(|spawner| {
                core1_init(spawner, pio0, pin_bank, pin_dm, pin_dp);
            });
        },
    );

    // Build Core 0 Composite USB Device:
    // - Interface 0: Boot HID Keyboard
    // - Interface 1: Live DFU 1.1
    // - Interfaces 2-3: CDC-ACM Serial (config CLI with validation)
    let driver = usb::Driver::new(p.USB, RamIrqs);
    let mut usb_config = UsbConfig::new(0x2E8A, 0x4226);
    usb_config.manufacturer = Some("rp2040-huntsman");
    usb_config.product = Some("Huntsman HID Proxy + DFU + CDC");
    usb_config.serial_number = Some("RH-RP2040-001");
    usb_config.max_power = 500;
    usb_config.max_packet_size_0 = 64;
    usb_config.supports_remote_wakeup = true;

    let mut builder = Builder::new(
        driver,
        usb_config,
        CONFIG_DESC.init([0; 512]),
        BOS_DESC.init([0; 256]),
        MSOS_DESC.init([0; 256]),
        CONTROL_BUF.init([0; DFU_BLOCK_SIZE]),
    );
    builder.handler(USB_HANDLER.init(ProxyUsbHandler));

    let hid_req = HID_REQ_HANDLER.init(ProxyHidRequestHandler);
    let hid_state = HID_STATE.init(HidState::new());
    let hid_config = HidConfig {
        report_descriptor: KeyboardReport::desc(),
        request_handler: Some(hid_req),
        poll_ms: 1,
        max_packet_size: 8,
        hid_subclass: HidSubclass::Boot,
        hid_boot_protocol: HidBootProtocol::Keyboard,
    };
    let hid = HidReaderWriter::<_, 1, 8>::new(&mut builder, hid_state, hid_config);
    let (hid_reader, hid_writer) = hid.split();

    let media_hid_state = MEDIA_HID_STATE.init(HidState::new());
    let media_hid_config = HidConfig {
        report_descriptor: CONSUMER_REPORT_DESC,
        request_handler: None,
        poll_ms: 1,
        max_packet_size: 2,
        hid_subclass: HidSubclass::No,
        hid_boot_protocol: HidBootProtocol::None,
    };
    let media_writer = HidWriter::<_, 2>::new(&mut builder, media_hid_state, media_hid_config);

    let dfu_updater = BlockingFirmwareUpdater::new(
        FirmwareUpdaterConfig::from_linkerfile_blocking(flash_mutex, flash_mutex),
        DFU_ALIGNED.init([0; 1]),
    );
    let dfu_handler = CleanDfuHandler {
        inner: FirmwareHandler::new(dfu_updater, NoopReset),
    };
    let dfu_state = DFU_STATE.init(DfuState::new(
        dfu_handler,
        DfuAttributes::CAN_DOWNLOAD | DfuAttributes::MANIFESTATION_TOLERANT,
    ));
    usb_dfu_mode(&mut builder, dfu_state, DFU_BLOCK_SIZE, |_| {});

    let cdc = CdcAcmClass::new(&mut builder, CDC_STATE.init(CdcState::new()), 64);

    let usb_dev = builder.build();

    let mut watchdog = Watchdog::new(p.WATCHDOG);
    watchdog.start(WATCHDOG_TIMEOUT);

    let executor0 = EXECUTOR0.init(Executor::new());
    executor0.run(|spawner| {
        spawner.spawn(usb_device_task(usb_dev).unwrap());
        spawner.spawn(dfu_reset_task().unwrap());
        spawner.spawn(hid_forward_task(hid_writer).unwrap());
        spawner.spawn(media_forward_task(media_writer).unwrap());
        spawner.spawn(hid_out_task(hid_reader).unwrap());
        spawner.spawn(cdc_serial_task(cdc, flash_mutex, initial_config).unwrap());
        spawner.spawn(rgb_effect_task(watchdog, led, initial_config).unwrap());
    })
}

fn init_pio_bus_for_pins(
    pio0: Peri<'static, PIO0>,
    pins: UsbPinBank,
    pin_dm: u8,
    pin_dp: u8,
) -> PioBus<'static, PIO0> {
    macro_rules! match_pin_pairs {
        ($(($dm:expr, $dp:expr, $pdm:expr, $pdp:expr)),* $(,)?) => {
            match (pin_dm, pin_dp) {
                $(($dm, $dp) => PioBus::new(pio0, $pdp, $pdm, RamIrqs, Pulldown::External),)*
                _ => PioBus::new(pio0, pins.p15, pins.p14, RamIrqs, Pulldown::External),
            }
        };
    }
    // Hardware has external 22-33 ohm series + 15k pulldown resistors;
    // change to Pulldown::Internal only if testing without external pulldowns.
    match_pin_pairs![
        (0, 1, pins.p0, pins.p1),
        (1, 0, pins.p1, pins.p0),
        (1, 2, pins.p1, pins.p2),
        (2, 1, pins.p2, pins.p1),
        (2, 3, pins.p2, pins.p3),
        (3, 2, pins.p3, pins.p2),
        (3, 4, pins.p3, pins.p4),
        (4, 3, pins.p4, pins.p3),
        (4, 5, pins.p4, pins.p5),
        (5, 4, pins.p5, pins.p4),
        (5, 6, pins.p5, pins.p6),
        (6, 5, pins.p6, pins.p5),
        (6, 7, pins.p6, pins.p7),
        (7, 6, pins.p7, pins.p6),
        (7, 8, pins.p7, pins.p8),
        (8, 7, pins.p8, pins.p7),
        (8, 9, pins.p8, pins.p9),
        (9, 8, pins.p9, pins.p8),
        (9, 10, pins.p9, pins.p10),
        (10, 9, pins.p10, pins.p9),
        (10, 11, pins.p10, pins.p11),
        (11, 10, pins.p11, pins.p10),
        (11, 12, pins.p11, pins.p12),
        (12, 11, pins.p12, pins.p11),
        (12, 13, pins.p12, pins.p13),
        (13, 12, pins.p13, pins.p12),
        (13, 14, pins.p13, pins.p14),
        (14, 13, pins.p14, pins.p13),
        (14, 15, pins.p14, pins.p15),
        (15, 14, pins.p15, pins.p14),
        (15, 16, pins.p15, pins.p16),
        (16, 15, pins.p16, pins.p15),
        (16, 17, pins.p16, pins.p17),
        (17, 16, pins.p17, pins.p16),
        (17, 18, pins.p17, pins.p18),
        (18, 17, pins.p18, pins.p17),
        (18, 19, pins.p18, pins.p19),
        (19, 18, pins.p19, pins.p18),
        (19, 20, pins.p19, pins.p20),
        (20, 19, pins.p20, pins.p19),
        (20, 21, pins.p20, pins.p21),
        (21, 20, pins.p21, pins.p20),
        (21, 22, pins.p21, pins.p22),
        (22, 21, pins.p22, pins.p21),
    ]
}

fn core1_init(
    spawner: Spawner,
    pio0: Peri<'static, PIO0>,
    pins: UsbPinBank,
    pin_dm: u8,
    pin_dp: u8,
) {
    let bus = PIO_BUS.init(init_pio_bus_for_pins(pio0, pins, pin_dm, pin_dp));
    configure_usb_pad_drive(pin_dp, pin_dm);

    let controller = bus.controller();
    let (bus_ctrl, bus_handle) = embassy_usb_host::bus(controller, &HOST_BUS_STATE);

    spawner.spawn(pio_usb_idle_task(bus).unwrap());
    spawner.spawn(pio_usb_host_task(bus_ctrl, bus_handle).unwrap());
}

#[embassy_executor::task]
async fn usb_device_task(mut usb: UsbDevice<'static, usb::Driver<'static, USB>>) {
    loop {
        usb.run_until_suspend().await;
        match select(usb.wait_resume(), REMOTE_WAKEUP_SIGNAL.wait()).await {
            Either::First(()) => {}
            Either::Second(()) => {
                WAKE_ATTEMPTS.store(
                    WAKE_ATTEMPTS
                        .load(core::sync::atomic::Ordering::Relaxed)
                        .wrapping_add(1),
                    core::sync::atomic::Ordering::Relaxed,
                );
                if usb.remote_wakeup().await.is_ok() {
                    WAKE_OK.store(
                        WAKE_OK
                            .load(core::sync::atomic::Ordering::Relaxed)
                            .wrapping_add(1),
                        core::sync::atomic::Ordering::Relaxed,
                    );
                } else {
                    // embassy-rp's Bus::remote_wakeup() returns Err(Unsupported);
                    // set RP2040 USBCTRL_REGS.SIE_CTRL.RESUME (bit 12) via atomic SET alias (0x5011_204C).
                    unsafe { core::ptr::write_volatile(0x5011_204Cu32 as *mut u32, 1 << 12) };
                    WAKE_OK.store(
                        WAKE_OK
                            .load(core::sync::atomic::Ordering::Relaxed)
                            .wrapping_add(1),
                        core::sync::atomic::Ordering::Relaxed,
                    );
                    Timer::after_millis(200).await;
                }
            }
        }
    }
}

/// Defers the DFU reboot briefly so `dfuMANIFEST` -> `dfuIDLE` completes cleanly,
/// flushes an all-keys-released HID report so held keys don't auto-repeat across reboot,
/// and then resets into the bootloader to swap banks.
#[embassy_executor::task]
async fn dfu_reset_task() {
    DFU_RESET_SIGNAL.wait().await;
    Timer::after_millis(80).await;
    DFU_REBOOTING.store(true, core::sync::atomic::Ordering::Release);
    while KEY_REPORT_CHANNEL.try_receive().is_ok() {}
    while MEDIA_REPORT_CHANNEL.try_receive().is_ok() {}
    let _ = MEDIA_REPORT_CHANNEL.try_send([0, 0]);
    RELEASE_KEYS_SIGNAL.signal(());
    Timer::after_millis(25).await;
    cortex_m::peripheral::SCB::sys_reset();
}

/// Immediately forwards incoming 8-byte keyboard reports from Core 1 to the host PC,
/// and extracts newly pressed key coordinates for the RGB ripple engine.
#[embassy_executor::task]
async fn hid_forward_task(mut writer: HidWriter<'static, usb::Driver<'static, USB>, 8>) {
    writer.ready().await;

    let mut prev_modifiers = 0u8;
    let mut prev_keys = [0u8; 6];

    loop {
        let report = match select(KEY_REPORT_CHANNEL.receive(), RELEASE_KEYS_SIGNAL.wait()).await {
            Either::Second(()) => {
                for slot in HELD_KEY_MASK.iter() {
                    slot.store(0, core::sync::atomic::Ordering::Relaxed);
                }
                let _ = writer.write(&[0u8; 8]).await;
                continue;
            }
            Either::First(report) => {
                if DFU_REBOOTING.load(core::sync::atomic::Ordering::Acquire) {
                    continue;
                }
                report
            }
        };

        if let Err(e) = writer.write(&report).await {
            warn!("USB HID IN write failed: {:?}", e);
            writer.ready().await;
        } else {
            update_diag(|d| d.reports_sent = d.reports_sent.wrapping_add(1));
        }

        // Update held-key bitmask (so pressed keys stay lit without decaying),
        // and detect rising edges (so ripples only emit once per press).
        let mut held = [0u32; MATRIX_ROWS];
        for bit in 0..8u8 {
            if (report[0] & (1 << bit)) != 0 {
                if let Some((r, c)) = modifier_bit_to_coord(bit) {
                    held[r as usize] |= 1u32 << c;
                    if (prev_modifiers & (1 << bit)) == 0 {
                        let _ = KEY_EVENT_CHANNEL.try_send((r, c));
                    }
                }
            }
        }
        prev_modifiers = report[0];

        let curr_keys: [u8; 6] = [
            report[2], report[3], report[4], report[5], report[6], report[7],
        ];
        for &k in curr_keys.iter() {
            if k > 0x03 {
                if let Some((r, c)) = hid_keycode_to_coord(k) {
                    held[r as usize] |= 1u32 << c;
                    if !prev_keys.contains(&k) {
                        let _ = KEY_EVENT_CHANNEL.try_send((r, c));
                    }
                }
            }
        }
        prev_keys = curr_keys;
        for r in 0..MATRIX_ROWS {
            HELD_KEY_MASK[r].store(held[r], core::sync::atomic::Ordering::Relaxed);
        }
    }
}

/// Forwards 2-byte Consumer Control (multimedia key) reports from Core 1 to the host PC.
#[embassy_executor::task]
async fn media_forward_task(mut writer: HidWriter<'static, usb::Driver<'static, USB>, 2>) {
    writer.ready().await;
    loop {
        let report = MEDIA_REPORT_CHANNEL.receive().await;
        if DFU_REBOOTING.load(core::sync::atomic::Ordering::Acquire) && report != [0, 0] {
            continue;
        }
        if let Err(e) = writer.write(&report).await {
            warn!("USB Media HID IN write failed: {:?}", e);
            writer.ready().await;
        } else {
            update_diag(|d| d.media_sent = d.media_sent.wrapping_add(1));
        }
    }
}

/// Reads 1-byte HID keyboard LED reports (Caps/Num/Scroll Lock) from the host PC.
#[embassy_executor::task]
async fn hid_out_task(mut reader: HidReader<'static, usb::Driver<'static, USB>, 1>) {
    let mut buf = [0u8; 1];
    loop {
        reader.ready().await;
        match reader.read(&mut buf).await {
            Ok(n) if n > 0 => LED_REPORT_SIGNAL.signal(buf[0]),
            Ok(_) => {}
            Err(_) => Timer::after_millis(10).await,
        }
    }
}

/// Interactive CDC-ACM serial CLI for validating, live-previewing, and persisting effect settings.
#[embassy_executor::task]
async fn cdc_serial_task(
    mut cdc: CdcAcmClass<'static, usb::Driver<'static, USB>>,
    flash: &'static SharedFlash,
    initial_config: EffectConfig,
) {
    let config_offset = config_flash_offset();
    let mut live_cfg = initial_config;
    let mut rx_buf = [0u8; 64];
    let mut line_buf = [0u8; 128];

    loop {
        cdc.wait_connection().await;
        let mut line_len = 0usize;

        'connected: loop {
            match cdc.read_packet(&mut rx_buf).await {
                Ok(n) => {
                    for &b in &rx_buf[..n] {
                        match b {
                            b'\r' | b'\n' => {
                                let line = core::str::from_utf8(&line_buf[..line_len])
                                    .unwrap_or("")
                                    .trim();
                                line_len = 0;
                                if line.is_empty() {
                                    continue;
                                }
                                let reply = handle_cdc_command(
                                    line,
                                    &mut live_cfg,
                                    flash,
                                    config_offset,
                                );
                                if write_cdc_bytes(&mut cdc, reply.as_str().as_bytes())
                                    .await
                                    .is_err()
                                {
                                    break 'connected;
                                }
                            }
                            0x08 | 0x7F => {
                                line_len = line_len.saturating_sub(1);
                            }
                            b if (0x20..=0x7E).contains(&b) => {
                                if line_len < line_buf.len() {
                                    line_buf[line_len] = b;
                                    line_len += 1;
                                }
                            }
                            _ => {}
                        }
                    }
                }
                Err(EndpointError::Disabled) => break 'connected,
                Err(_) => Timer::after_millis(5).await,
            }
        }
    }
}

fn handle_cdc_command(
    line: &str,
    live_cfg: &mut EffectConfig,
    flash: &'static SharedFlash,
    config_offset: u32,
) -> StackText<1024> {
    let mut out = StackText::<1024>::new();

    if line == "help" {
        let _ = writeln!(
            out,
            concat!(
                "Commands:\r\n",
                "  status              compact USB/HID/RGB summary\r\n",
                "  debug               full USB pins, endpoints, and wire counters\r\n",
                "  version             firmware git version\r\n",
                "  show                active parameters\r\n",
                "  set <key> <val>     set parameter (or <key>=<val>)\r\n",
                "  led <mode>          onboard LED: off | on | status\r\n",
                "  rgb [on|off|toggle] keyboard LEDs (or tap Fn 3x to turn off)\r\n",
                "  led_timer [<dur>]   auto-off idle timer (0, 300s, 5m, 1h; max 24h)\r\n",
                "  text <msg|stop>     scroll text right-to-left (or tap Fn 4x for WOLOLO)\r\n",
                "  pins [<dm>,<dp>]    USB host D-,D+ GPIOs (0..=22, adj); saves & reboots\r\n",
                "  save                persist settings to flash\r\n",
                "  reset               load defaults (keeps pins; not saved)\r\n",
                "  test                trigger center ripple\r\n",
                "Keys:\r\n",
                "  base|flash|ripple   R,G,B or #RRGGBB\r\n",
                "  flash_ms            150..=26500 (fade ms)\r\n",
                "  ripple_ms           150..=23600 (fade ms)\r\n",
                "  speed               3.8..=240.0 (keys/s)\r\n",
                "  width               0.5..=16.0 (keys wide)\r\n",
                "  ripple_falloff      smooth | linear | gamma\r\n",
                "  fps                 10..=120\r\n",
                "  led                 off | on | status\r\n",
                "  (raw keys: flash_decay, ripple_decay, ripple_speed, ripple_band)"
            )
        );
        return out;
    }

    if line == "version" {
        let _ = writeln!(out, "version: {}", env!("FW_VERSION"));
        return out;
    }

    if line == "status" {
        let diag = HOST_DIAG.lock(|cell| *cell.borrow());
        let speed_str = match diag.speed {
            Some(Speed::Full) => "Full",
            Some(Speed::Low) => "Low",
            _ => "None",
        };
        let _ = writeln!(
            out,
            "stage: {} ({}, pc={})",
            diag.stage.as_str(),
            speed_str,
            if pc_host_active() { "up" } else { "down" }
        );
        let _ = writeln!(
            out,
            "device: {:04x}:{:04x} huntsman={} rgb={}",
            diag.vid, diag.pid, diag.is_huntsman, diag.init_ok
        );
        let _ = writeln!(
            out,
            "counts: hid={}/{} media={}/{} rgb={} err={} last_err={}",
            diag.reports_in,
            diag.reports_sent,
            diag.media_in,
            diag.media_sent,
            diag.rgb_ok,
            diag.rgb_err,
            diag.last_err.as_str()
        );
        let rgb_off = USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire);
        let _ = writeln!(
            out,
            "led: {} | rgb: {}",
            live_cfg.led.as_str(),
            if rgb_off { "off" } else { "on" }
        );
        return out;
    }

    if line == "debug" {
        let diag = HOST_DIAG.lock(|cell| *cell.borrow());
        let pin_dm = ACTIVE_PIN_DM.load(core::sync::atomic::Ordering::Acquire);
        let pin_dp = ACTIVE_PIN_DP.load(core::sync::atomic::Ordering::Acquire);
        let (dp_pad, dm_pad) = read_usb_pad_levels(pin_dp, pin_dm);
        let line_hint = match (dp_pad, dm_pad) {
            (false, false) => "SE0 (no device, missing VBUS/GND, or open D+/D-)",
            (true, false) => "FS J-state (D+ pulled high)",
            (false, true) => "LS J / swapped D+/D- (D- high!)",
            (true, true) => "BOTH HIGH (check 15k pulldowns to GND)",
        };
        let speed_str = match diag.speed {
            Some(Speed::Full) => "Full",
            Some(Speed::Low) => "Low",
            _ => "None",
        };
        let _ = writeln!(out, "stage: {}", diag.stage.as_str());
        let _ = writeln!(
            out,
            "pins: GP{}(D+)={} GP{}(D-)={} -> {}",
            pin_dp, dp_pad as u8, pin_dm, dm_pad as u8, line_hint
        );
        let _ = writeln!(
            out,
            "clk_sys: {} Hz | speed: {}",
            embassy_rp::clocks::clk_sys_freq(),
            speed_str
        );
        let _ = writeln!(
            out,
            "device: {:04x}:{:04x} huntsman={} mps0={} hid_if={} ep=0x{:02x} mps={} widx={}",
            diag.vid,
            diag.pid,
            diag.is_huntsman,
            diag.ep0_mps,
            diag.hid_iface,
            diag.hid_ep,
            diag.hid_mps,
            diag.razer_windex
        );
        let _ = writeln!(
            out,
            "counts: conn={} enum_ok={} enum_err={} hid_in={} hid_pc={} media_if={} media_ep=0x{:02x} rid={} media_in={} media_pc={}",
            diag.connects,
            diag.enum_ok,
            diag.enum_err,
            diag.reports_in,
            diag.reports_sent,
            diag.media_iface,
            diag.media_ep,
            diag.media_rid,
            diag.media_in,
            diag.media_sent
        );
        let _ = writeln!(
            out,
            "media_other: cnt={} len={} data={:02x?}",
            diag.media_other_cnt,
            diag.media_other_len,
            &diag.media_other_bytes[..(diag.media_other_len as usize).min(8)]
        );
        let _ = writeln!(
            out,
            "razer: init_ok={} rgb_ok={} rgb_err={} last_err={}",
            diag.init_ok,
            diag.rgb_ok,
            diag.rgb_err,
            diag.last_err.as_str()
        );
        let w = wire_debug_snapshot();
        let _ = writeln!(
            out,
            "wire_tx: ack={} norep={} stall={} other={} last=0x{:08x}",
            w.tx_ok, w.tx_no_reply, w.tx_stall, w.tx_other, w.last_tx_word
        );
        let _ = writeln!(
            out,
            "wire_in: ok={} norep={} nak={} crc={} other={} last=0x{:08x}",
            w.in_ok, w.in_no_reply, w.in_nak, w.in_bad_crc, w.in_other, w.last_in_word
        );
        let _ = writeln!(
            out,
            "wake: enabled={} set_cnt={} attempts={} ok={} err={}",
            PC_WAKE_ENABLED.load(core::sync::atomic::Ordering::Relaxed),
            WAKE_SET_CNT.load(core::sync::atomic::Ordering::Relaxed),
            WAKE_ATTEMPTS.load(core::sync::atomic::Ordering::Relaxed),
            WAKE_OK.load(core::sync::atomic::Ordering::Relaxed),
            WAKE_ERR.load(core::sync::atomic::Ordering::Relaxed),
        );
        return out;
    }

    if line == "show" {
        let _ = live_cfg.write_summary(&mut out);
        return out;
    }

    if line == "led" {
        let _ = writeln!(out, "led={}", live_cfg.led.as_str());
        return out;
    }

    if let Some(mode) = line.strip_prefix("led ") {
        match live_cfg.set_key_value("led", mode) {
            Ok(()) => {
                CONFIG_SIGNAL.signal(*live_cfg);
                let _ = writeln!(out, "OK: led={}", live_cfg.led.as_str());
            }
            Err(e) => {
                let _ = writeln!(out, "ERR: {}", e);
            }
        }
        return out;
    }

    if line == "rgb" {
        let off = USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire);
        let _ = writeln!(out, "rgb={}", if off { "off" } else { "on" });
        return out;
    }

    if let Some(mode) = line.strip_prefix("rgb ") {
        let val = mode.trim();
        let next_off = match val {
            "off" => Some(true),
            "on" => Some(false),
            "toggle" => Some(!USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire)),
            _ => None,
        };
        match next_off {
            Some(off) => {
                USER_LEDS_OFF.store(off, core::sync::atomic::Ordering::Release);
                if !off {
                    touch_activity();
                }
                let _ = writeln!(out, "OK: rgb={}", if off { "off" } else { "on" });
            }
            None => {
                let _ = writeln!(out, "ERR: rgb must be on, off, or toggle");
            }
        }
        return out;
    }

    if line == "led_timer" {
        let _ = write!(out, "led_timer=");
        let _ = write_duration_secs(&mut out, live_cfg.led_timer_secs);
        let _ = writeln!(out);
        return out;
    }

    if let Some(val) = line.strip_prefix("led_timer ") {
        match live_cfg.set_key_value("led_timer", val) {
            Ok(()) => {
                touch_activity();
                CONFIG_SIGNAL.signal(*live_cfg);
                let _ = write!(out, "OK: led_timer=");
                let _ = write_duration_secs(&mut out, live_cfg.led_timer_secs);
                let _ = writeln!(out);
            }
            Err(e) => {
                let _ = writeln!(out, "ERR: {}", e);
            }
        }
        return out;
    }

    if line == "test" {
        touch_activity();
        let _ = KEY_EVENT_CHANNEL.try_send((2, 7));
        let _ = writeln!(out, "OK: triggered ripple at (2,7)");
        return out;
    }

    if line == "text" {
        let active = MARQUEE_ACTIVE.load(core::sync::atomic::Ordering::Acquire);
        let _ = writeln!(out, "text={}", if active { "active" } else { "idle" });
        return out;
    }

    if let Some(msg) = line.strip_prefix("text ") {
        let msg = msg.trim();
        if msg == "stop" || msg == "clear" {
            MARQUEE_SIGNAL.signal(MarqueeRequest::from_bytes(
                &[],
                live_cfg.flash,
                [0, 0, 0],
                DEFAULT_STEP_MS,
            ));
            let _ = writeln!(out, "OK: text stopped");
        } else if msg.is_empty() {
            let _ = writeln!(out, "ERR: usage: text <msg|stop>");
        } else {
            let clamped = msg.len().min(MAX_TEXT_LEN);
            touch_activity();
            USER_LEDS_OFF.store(false, core::sync::atomic::Ordering::Release);
            MARQUEE_SIGNAL.signal(MarqueeRequest::from_bytes(
                msg.as_bytes(),
                live_cfg.flash,
                [0, 0, 0],
                DEFAULT_STEP_MS,
            ));
            let _ = writeln!(out, "OK: scrolling {} chars", clamped);
        }
        return out;
    }

    if line == "pins" {
        let _ = writeln!(
            out,
            "pins={},{} (D-=GP{}, D+=GP{})",
            live_cfg.pin_dm, live_cfg.pin_dp, live_cfg.pin_dm, live_cfg.pin_dp
        );
        return out;
    }

    if let Some(args) = line.strip_prefix("pins ") {
        match parse_usb_pins(args) {
            Ok((dm, dp)) => {
                let prev = (live_cfg.pin_dm, live_cfg.pin_dp);
                live_cfg.pin_dm = dm;
                live_cfg.pin_dp = dp;
                let res =
                    flash.lock(|f| live_cfg.save_to_flash(&mut *f.borrow_mut(), config_offset));
                match res {
                    Ok(()) => {
                        let _ = writeln!(
                            out,
                            "OK: pins={},{} (D-=GP{}, D+=GP{}) saved, rebooting...",
                            dm, dp, dm, dp
                        );
                        DFU_RESET_SIGNAL.signal(());
                    }
                    Err(e) => {
                        live_cfg.pin_dm = prev.0;
                        live_cfg.pin_dp = prev.1;
                        let _ = writeln!(out, "ERR: {}", e);
                    }
                }
            }
            Err(e) => {
                let _ = writeln!(out, "ERR: {}", e);
            }
        }
        return out;
    }

    if line == "reset" {
        let (pin_dm, pin_dp) = (live_cfg.pin_dm, live_cfg.pin_dp);
        *live_cfg = EffectConfig::default();
        live_cfg.pin_dm = pin_dm;
        live_cfg.pin_dp = pin_dp;
        CONFIG_SIGNAL.signal(*live_cfg);
        let _ = writeln!(out, "OK: defaults loaded, pins kept (run 'save' to persist)");
        return out;
    }

    if line == "save" {
        let res = flash.lock(|f| live_cfg.save_to_flash(&mut *f.borrow_mut(), config_offset));
        match res {
            Ok(()) => {
                let _ = writeln!(out, "OK: saved to flash");
            }
            Err(e) => {
                let _ = writeln!(out, "ERR: {}", e);
            }
        }
        return out;
    }

    // Parse either "set <key> <val>" or "<key>=<val>".
    let kv = if let Some(rest) = line.strip_prefix("set ") {
        let rest = rest.trim();
        rest.split_once(' ').or_else(|| rest.split_once('='))
    } else {
        line.split_once('=')
    };

    if let Some((key, val)) = kv {
        match live_cfg.set_key_value(key, val) {
            Ok(()) => {
                CONFIG_SIGNAL.signal(*live_cfg);
                let _ = writeln!(out, "OK: {}={}", key.trim(), val.trim());
            }
            Err(e) => {
                let _ = writeln!(out, "ERR: {}", e);
            }
        }
    } else {
        let _ = writeln!(out, "ERR: unknown command (try 'help')");
    }

    out
}

async fn write_cdc_bytes(
    cdc: &mut CdcAcmClass<'static, usb::Driver<'static, USB>>,
    data: &[u8],
) -> Result<(), EndpointError> {
    let mut pkt = [0u8; 64];
    let mut len = 0usize;
    let mut prev = 0u8;
    let mut need_zlp = false;

    for &b in data {
        if b == b'\n' && prev != b'\r' {
            pkt[len] = b'\r';
            len += 1;
            if len == 64 {
                cdc.write_packet(&pkt).await?;
                len = 0;
            }
        }
        pkt[len] = b;
        len += 1;
        need_zlp = false;
        if len == 64 {
            cdc.write_packet(&pkt).await?;
            len = 0;
            need_zlp = true;
        }
        prev = b;
    }

    if len > 0 {
        cdc.write_packet(&pkt[..len]).await?;
    } else if need_zlp {
        cdc.write_packet(&[]).await?;
    }
    Ok(())
}

/// Runs the reactive 6x22 RGB effect simulation and feeds the hardware watchdog.
#[embassy_executor::task]
async fn rgb_effect_task(
    mut watchdog: Watchdog,
    mut led: Output<'static>,
    initial_config: EffectConfig,
) {
    let mut matrix = ReactiveMatrix::with_config(initial_config);
    let mut marquee = Marquee::new();
    let mut last_tick = Instant::now();
    let mut current_fps = initial_config.fps;
    let mut led_mode = initial_config.led;
    let mut led_timer_secs = initial_config.led_timer_secs;
    touch_activity();
    let mut prev_host_active = pc_host_active();
    let mut ticker = Ticker::every(Duration::from_micros(1_000_000 / current_fps as u64));
    let mut frame_count: u32 = 0;

    loop {
        ticker.next().await;
        let now = Instant::now();
        let dt_ms = now.duration_since(last_tick).as_millis() as u32;
        last_tick = now;

        if let Some(new_cfg) = CONFIG_SIGNAL.try_take() {
            matrix.set_config(new_cfg);
            led_mode = new_cfg.led;
            if new_cfg.led_timer_secs != led_timer_secs {
                led_timer_secs = new_cfg.led_timer_secs;
                touch_activity();
            }
            if new_cfg.fps != current_fps {
                current_fps = new_cfg.fps;
                ticker = Ticker::every(Duration::from_micros(1_000_000 / current_fps as u64));
            }
        }

        if let Some(req) = MARQUEE_SIGNAL.try_take() {
            marquee.start(req);
        }

        let host_active = pc_host_active();
        let mut user_off = USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire);
        if !host_active || !prev_host_active {
            while KEY_EVENT_CHANNEL.try_receive().is_ok() {}
            for slot in HELD_KEY_MASK.iter() {
                slot.store(0, core::sync::atomic::Ordering::Relaxed);
            }
            matrix.clear();
            marquee.stop();
            touch_activity();
        } else if user_off {
            while KEY_EVENT_CHANNEL.try_receive().is_ok() {}
            matrix.clear();
            marquee.stop();
        } else if led_timer_secs > 0 && !marquee.is_active() {
            let now_secs = now.as_secs() as u32;
            let last_secs = LAST_ACTIVITY_SECS.load(core::sync::atomic::Ordering::Acquire);
            if now_secs.wrapping_sub(last_secs) >= led_timer_secs {
                user_off = true;
                USER_LEDS_OFF.store(true, core::sync::atomic::Ordering::Release);
                while KEY_EVENT_CHANNEL.try_receive().is_ok() {}
                matrix.clear();
            }
        }
        prev_host_active = host_active;

        while let Ok((row, col)) = KEY_EVENT_CHANNEL.try_receive() {
            matrix.trigger_key(row, col);
        }

        let mut held_mask = [0u32; MATRIX_ROWS];
        for r in 0..MATRIX_ROWS {
            held_mask[r] = HELD_KEY_MASK[r].load(core::sync::atomic::Ordering::Relaxed);
        }
        let reactive_frame = *matrix.step(&held_mask);
        let frame = if let Some(marquee_frame) = marquee.step(dt_ms) {
            MARQUEE_ACTIVE.store(marquee.is_active(), core::sync::atomic::Ordering::Release);
            marquee_frame
        } else {
            MARQUEE_ACTIVE.store(false, core::sync::atomic::Ordering::Release);
            reactive_frame
        };
        RGB_FRAME_SIGNAL.signal(frame);

        frame_count = frame_count.wrapping_add(1);
        match led_mode {
            LedMode::Off => led.set_low(),
            LedMode::On => led.set_high(),
            LedMode::Status => {
                let stage = HOST_DIAG.lock(|cell| cell.borrow().stage);
                match stage {
                    HostStage::Running => {
                        // Fast ~5 Hz blink: USB keyboard detected and HID polling active.
                        let step = (current_fps as u32 / 10).max(1);
                        if frame_count % step == 0 {
                            led.toggle();
                        }
                    }
                    HostStage::EnumFailed | HostStage::NoHid => {
                        // Double-flash once per second: attach seen, enumeration/HID failed.
                        let phase = frame_count % (current_fps as u32).max(10);
                        let step = (current_fps as u32 / 10).max(1);
                        let on = phase < step || (phase >= step * 2 && phase < step * 3);
                        led.set_level(if on { Level::High } else { Level::Low });
                    }
                    _ => {
                        // Slow ~1 Hz heartbeat: waiting for keyboard attach.
                        let half_sec_frames = (current_fps as u32 / 2).max(1);
                        if frame_count % half_sec_frames == 0 {
                            led.toggle();
                        }
                    }
                }
            }
        }

        watchdog.feed(WATCHDOG_TIMEOUT);
    }
}

/// Emits 1 ms USB Full-Speed SOF / Low-Speed EOP keep-alives on the PIO USB bus.
#[embassy_executor::task]
async fn pio_usb_idle_task(bus: &'static PioBus<'static, PIO0>) {
    bus.idle_task().await;
}

/// Core 1 USB Host task: enumerates the Razer Huntsman, initializes Normal/Custom RGB mode,
/// polls 1 kHz HID keyboard reports, and streams 90-byte RGB row frames.
#[embassy_executor::task]
async fn pio_usb_host_task(
    mut bus_ctrl: BusController<'static, PioUsbController<'static, 'static, PIO0>>,
    bus_handle: BusHandle<'static, PioUsbAllocator<'static, 'static, PIO0>>,
) {
    loop {
        update_diag(|d| d.stage = HostStage::Waiting);
        let speed = bus_ctrl.wait_for_connection().await;
        info!("PIO-USB device connected at {:?}", speed);
        update_diag(|d| {
            d.stage = HostStage::Connected;
            d.speed = Some(speed);
            d.vid = 0;
            d.pid = 0;
            d.is_huntsman = false;
            d.ep0_mps = 0;
            d.hid_iface = 0;
            d.hid_ep = 0;
            d.hid_mps = 0;
            d.media_iface = 0xFF;
            d.media_ep = 0;
            d.media_rid = -1;
            d.init_ok = false;
            d.connects = d.connects.wrapping_add(1);
        });

        // Allow RGB/ARM keyboard MCUs time to cold-boot before issuing a clean post-boot USB reset.
        Timer::after_millis(250).await;
        bus_ctrl.controller_mut().bus_reset().await;

        let mut cfg_buf = [0u8; 1024];
        let mut enum_res = None;
        for attempt in 0..8u8 {
            if attempt > 0 {
                let pin_dm = ACTIVE_PIN_DM.load(core::sync::atomic::Ordering::Acquire);
                let pin_dp = ACTIVE_PIN_DP.load(core::sync::atomic::Ordering::Acquire);
                let (dp_pad, dm_pad) = read_usb_pad_levels(pin_dp, pin_dm);
                if dp_pad == dm_pad {
                    break;
                }
                Timer::after_millis(350).await;
                bus_ctrl.controller_mut().bus_reset().await;
            }
            update_diag(|d| d.stage = HostStage::Connected);
            match bus_handle
                .enumerate(BusRoute::Direct(speed), &mut cfg_buf)
                .await
            {
                Ok(res) => {
                    enum_res = Some(res);
                    break;
                }
                Err(e) => {
                    warn!("PIO-USB enumeration failed (attempt {}): {:?}", attempt, e);
                    update_diag(|d| {
                        d.stage = HostStage::EnumFailed;
                        d.enum_err = d.enum_err.wrapping_add(1);
                        d.last_err = DiagErr::from_enum_error(&e);
                    });
                }
            }
        }

        let Some((enum_info, cfg_len)) = enum_res else {
            Timer::after_millis(250).await;
            continue;
        };

        let is_huntsman = enum_info.device_desc.vendor_id == RAZER_VID
            && is_huntsman_pid(enum_info.device_desc.product_id);
        info!(
            "Enumerated VID={:04x} PID={:04x} (Huntsman={})",
            enum_info.device_desc.vendor_id,
            enum_info.device_desc.product_id,
            is_huntsman
        );

        let hid_info = find_hid(&cfg_buf[..cfg_len]);
        let hid_iface = hid_info.as_ref().map(|h| h.interface_number).unwrap_or(0);
        update_diag(|d| {
            d.enum_ok = d.enum_ok.wrapping_add(1);
            d.vid = enum_info.device_desc.vendor_id;
            d.pid = enum_info.device_desc.product_id;
            d.is_huntsman = is_huntsman;
            d.ep0_mps = enum_info.device_desc.max_packet_size0;
            d.hid_iface = hid_iface;
            d.hid_ep = hid_info.as_ref().map(|h| h.interrupt_in_ep).unwrap_or(0);
            d.hid_mps = hid_info.as_ref().map(|h| h.interrupt_in_mps).unwrap_or(0);
            d.init_ok = false;
        });

        let mut hid = match HidHost::new(&bus_handle, &cfg_buf[..cfg_len], &enum_info) {
            Ok(h) => h,
            Err(e) => {
                warn!("No HID interface on USB device: {:?}", e);
                update_diag(|d| {
                    d.stage = HostStage::NoHid;
                    d.last_err = DiagErr::NoHid;
                });
                bus_handle.free_address(enum_info.device_address);
                Timer::after_millis(250).await;
                continue;
            }
        };

        let _ = hid.set_protocol(PROTOCOL_BOOT).await;
        let _ = hid.set_idle(0, 0).await;

        let ep0_info = EndpointInfo {
            addr: EndpointAddress::from_parts(0, UsbDirection::In),
            ep_type: EndpointType::Control,
            max_packet_size: enum_info.device_desc.max_packet_size0 as u16,
            interval_ms: 0,
        };
        let mut ctrl_pipe = match bus_handle.alloc_pipe::<pipe::Control, pipe::InOut>(
            enum_info.device_address,
            &ep0_info,
            enum_info.split(),
        ) {
            Ok(p) => p,
            Err(e) => {
                warn!("EP0 pipe alloc failed: {:?}", e);
                update_diag(|d| {
                    d.stage = HostStage::EnumFailed;
                    d.last_err = DiagErr::EnumNoPipe;
                });
                bus_handle.free_address(enum_info.device_address);
                Timer::after_millis(250).await;
                continue;
            }
        };
        let mut tcfg = TimeoutConfig::default();
        tcfg.data_timeout = core::time::Duration::from_millis(25);
        tcfg.no_data_timeout = core::time::Duration::from_millis(25);
        ctrl_pipe.set_timeout(tcfg);

        // Discover any secondary HID interface carrying Consumer Control (multimedia keys).
        let mut media_pipe = None;
        let mut media_spec: Option<ConsumerReportSpec> = None;
        let (extra_hids, extra_count) = find_extra_hid_interfaces(&cfg_buf[..cfg_len], hid_iface);
        let mut desc_buf = [0u8; 256];
        for extra in extra_hids[..extra_count].iter().flatten() {
            let get_desc = [
                0x81,
                0x06,
                0x00,
                0x22,
                extra.iface_num,
                0x00,
                (desc_buf.len() & 0xFF) as u8,
                (desc_buf.len() >> 8) as u8,
            ];
            if let Ok(n) = ctrl_pipe.control_in(&get_desc, &mut desc_buf).await {
                if let Some(spec) = parse_consumer_report_spec(&desc_buf[..n]) {
                    if let Ok(pipe) = bus_handle.alloc_pipe::<pipe::Interrupt, pipe::In>(
                        enum_info.device_address,
                        &extra.ep,
                        enum_info.split(),
                    ) {
                        let set_idle = SetupPacket::class_interface_out(0x0A, 0, extra.iface_num as u16, 0);
                        let _ = ctrl_pipe.control_out(&set_idle.to_bytes(), &[]).await;
                        media_pipe = Some(pipe);
                        media_spec = Some(spec);
                        update_diag(|d| {
                            d.media_iface = extra.iface_num;
                            d.media_ep = extra.ep.addr.into();
                            d.media_rid = spec.report_id.map(|r| r as i16).unwrap_or(-1);
                        });
                        break;
                    }
                }
            }
        }

        let mut razer_setup = set_report_setup_bytes_with_index(SET_REPORT_W_INDEX);
        let mut razer_rgb_active = false;
        let mut razer_next_retry = Instant::now();
        let mut fn_held = false;
        let mut fn_combo_used = false;
        let mut fn_tap_count = 0u8;
        let mut fn_tap_deadline = Instant::now();
        let mut fn_pending_off_at: Option<Instant> = None;
        let mut wololo_blue = true;
        let mut fn_resume_at = Instant::now();
        let mut host_leds_off = false;
        let mut last_sent_frame: Option<[[[u8; 3]; MATRIX_COLS]; MATRIX_ROWS]> = None;

        if is_huntsman {
            let init_pkt = build_init_normal_mode();
            let custom_pkt = build_enable_custom_frame();
            let mut active_widx = None;
            for candidate_widx in [SET_REPORT_W_INDEX, 2u16, 0u16] {
                let setup = set_report_setup_bytes_with_index(candidate_widx);
                if ctrl_pipe.control_out(&setup, &init_pkt).await.is_ok() {
                    active_widx = Some(candidate_widx);
                    razer_setup = setup;
                    break;
                }
            }
            if let Some(widx) = active_widx {
                if ctrl_pipe.control_out(&razer_setup, &custom_pkt).await.is_ok() {
                    razer_rgb_active = true;
                    update_diag(|d| {
                        d.init_ok = true;
                        d.razer_windex = widx;
                    });
                } else {
                    update_diag(|d| {
                        d.init_ok = false;
                        d.razer_windex = widx;
                        d.last_err = DiagErr::CustomFrameErr;
                    });
                    razer_next_retry = Instant::now() + Duration::from_secs(2);
                }
            } else {
                warn!("Huntsman init SET_REPORT failed for wIndex 3/2/0");
                update_diag(|d| {
                    d.init_ok = false;
                    d.last_err = DiagErr::InitReportErr;
                });
                razer_next_retry = Instant::now() + Duration::from_secs(2);
            }
        }

        update_diag(|d| d.stage = HostStage::Running);

        let mut report_buf = [0u8; 64];
        let mut media_buf = [0u8; 64];
        let mut rgb_err_streak = 0u8;
        let w0 = wire_debug_snapshot();
        let mut prev_in_ok = w0.in_ok;
        let mut prev_in_nak = w0.in_nak;
        let mut prev_in_norep = w0.in_no_reply;
        loop {
            let media_fut = async {
                match media_pipe.as_mut() {
                    Some(p) => p.request_in(&mut media_buf).await,
                    None => core::future::pending().await,
                }
            };
            match select4(
                hid.read(&mut report_buf),
                media_fut,
                RGB_FRAME_SIGNAL.wait(),
                LED_REPORT_SIGNAL.wait(),
            )
            .await
            {
                Either4::First(Ok(n)) => {
                    update_diag(|d| d.reports_in = d.reports_in.wrapping_add(1));
                    if n >= 8 {
                        let key_pressed =
                            report_buf[0] != 0 || report_buf[2..8].iter().any(|&k| k > 0x03);
                        if key_pressed {
                            touch_activity();
                            if fn_held {
                                fn_combo_used = true;
                            }
                            fn_tap_count = 0;
                            fn_pending_off_at = None;
                        }
                        if pc_host_active() {
                            if key_pressed
                                && USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire)
                            {
                                USER_LEDS_OFF.store(false, core::sync::atomic::Ordering::Release);
                            }
                            let kbd_report: [u8; 8] = report_buf[..8].try_into().unwrap();
                            let _ = KEY_REPORT_CHANNEL.try_send(kbd_report);
                        } else if key_pressed {
                            REMOTE_WAKEUP_SIGNAL.signal(());
                        }
                    }
                }
                Either4::First(Err(e)) => {
                    warn!("HID interrupt IN error (disconnected?): {:?}", e);
                    update_diag(|d| {
                        d.stage = HostStage::Disconnected;
                        d.last_err = DiagErr::HidReadErr;
                    });
                    break;
                }
                Either4::Second(Ok(n)) => {
                    let mut handled = false;
                    if let Some(spec) = media_spec {
                        if let Some(usage) = spec.extract_usage(&media_buf[..n]) {
                            update_diag(|d| d.media_in = d.media_in.wrapping_add(1));
                            let media_pressed = usage != [0, 0];
                            if media_pressed {
                                touch_activity();
                                if fn_held {
                                    fn_combo_used = true;
                                }
                                fn_tap_count = 0;
                                fn_pending_off_at = None;
                            }
                            if pc_host_active() {
                                if media_pressed
                                    && USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire)
                                {
                                    USER_LEDS_OFF
                                        .store(false, core::sync::atomic::Ordering::Release);
                                }
                                let _ = MEDIA_REPORT_CHANNEL.try_send(usage);
                            }
                            handled = true;
                        }
                    }
                    if !handled {
                        if is_huntsman && n >= 2 && media_buf[0] == 0x04 {
                            let held = media_buf[1..n].iter().any(|&b| b != 0);
                            if held {
                                if !fn_held {
                                    touch_activity();
                                    fn_held = true;
                                    fn_combo_used = false;
                                    fn_pending_off_at = None;
                                    if pc_host_active()
                                        && USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire)
                                    {
                                        USER_LEDS_OFF
                                            .store(false, core::sync::atomic::Ordering::Release);
                                        fn_combo_used = true;
                                    }
                                }
                            } else if fn_held {
                                fn_held = false;
                                fn_resume_at = Instant::now() + Duration::from_millis(150);
                                last_sent_frame = None;
                                if !fn_combo_used
                                    && pc_host_active()
                                    && !USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire)
                                {
                                    let now = Instant::now();
                                    if fn_tap_count == 0 || now > fn_tap_deadline {
                                        fn_tap_count = 1;
                                    } else {
                                        fn_tap_count = fn_tap_count.saturating_add(1);
                                    }
                                    fn_tap_deadline = now + Duration::from_millis(1200);
                                    if fn_tap_count == 3 {
                                        // Defer blanking briefly so a 4th tap triggers WOLOLO instead.
                                        fn_pending_off_at = Some(now + Duration::from_millis(550));
                                    } else if fn_tap_count >= 4 {
                                        fn_tap_count = 0;
                                        fn_pending_off_at = None;
                                        let fg = if wololo_blue {
                                            [0, 120, 255]
                                        } else {
                                            [255, 25, 0]
                                        };
                                        wololo_blue = !wololo_blue;
                                        MARQUEE_SIGNAL.signal(MarqueeRequest::from_bytes(
                                            b"WOLOLO",
                                            fg,
                                            [0, 0, 0],
                                            DEFAULT_STEP_MS,
                                        ));
                                    }
                                }
                            }
                        }
                        update_diag(|d| {
                            d.media_other_cnt = d.media_other_cnt.wrapping_add(1);
                            d.media_other_len = n.min(255) as u8;
                            let copy_len = n.min(8);
                            d.media_other_bytes = [0; 8];
                            d.media_other_bytes[..copy_len].copy_from_slice(&media_buf[..copy_len]);
                        });
                    }
                }
                Either4::Second(Err(e)) => {
                    warn!("Media HID interrupt IN error: {:?}", e);
                    media_pipe = None;
                }
                Either4::Third(frame) => {
                    if let Some(deadline) = fn_pending_off_at {
                        if Instant::now() >= deadline {
                            fn_pending_off_at = None;
                            fn_tap_count = 0;
                            if pc_host_active() {
                                USER_LEDS_OFF.store(true, core::sync::atomic::Ordering::Release);
                            }
                        }
                    }

                    // Detect a wedged/browned-out keyboard that still holds D+ high
                    // (zero ACK/NAK replies while NoReply climbs rapidly).
                    let w = wire_debug_snapshot();
                    if w.in_ok == prev_in_ok && w.in_nak == prev_in_nak {
                        if w.in_no_reply.wrapping_sub(prev_in_norep) >= 250 {
                            warn!("Keyboard USB unresponsive (250+ norep, 0 ack/nak); resetting bus");
                            update_diag(|d| {
                                d.stage = HostStage::Disconnected;
                                d.last_err = DiagErr::HidReadErr;
                            });
                            break;
                        }
                    } else {
                        prev_in_ok = w.in_ok;
                        prev_in_nak = w.in_nak;
                        prev_in_norep = w.in_no_reply;
                    }

                    if is_huntsman {
                        if fn_held || Instant::now() < fn_resume_at {
                            continue;
                        }
                        if !pc_host_active() {
                            if !host_leds_off && razer_rgb_active {
                                let off_pkt = build_disable_custom_frame();
                                if ctrl_pipe.control_out(&razer_setup, &off_pkt).await.is_ok() {
                                    host_leds_off = true;
                                    last_sent_frame = None;
                                }
                            }
                            continue;
                        }
                        if host_leds_off {
                            let custom_pkt = build_enable_custom_frame();
                            if ctrl_pipe.control_out(&razer_setup, &custom_pkt).await.is_ok() {
                                host_leds_off = false;
                                last_sent_frame = None;
                            } else {
                                continue;
                            }
                        }
                        if !razer_rgb_active {
                            last_sent_frame = None;
                            if Instant::now() < razer_next_retry {
                                continue;
                            }
                            let init_pkt = build_init_normal_mode();
                            let custom_pkt = build_enable_custom_frame();
                            if ctrl_pipe.control_out(&razer_setup, &init_pkt).await.is_ok()
                                && ctrl_pipe.control_out(&razer_setup, &custom_pkt).await.is_ok()
                            {
                                razer_rgb_active = true;
                                rgb_err_streak = 0;
                                update_diag(|d| d.init_ok = true);
                            } else {
                                razer_next_retry = Instant::now() + Duration::from_secs(2);
                                continue;
                            }
                        }

                        const BLACK_FRAME: [[[u8; 3]; MATRIX_COLS]; MATRIX_ROWS] =
                            [[[0; 3]; MATRIX_COLS]; MATRIX_ROWS];
                        let target_frame =
                            if USER_LEDS_OFF.load(core::sync::atomic::Ordering::Acquire) {
                                &BLACK_FRAME
                            } else {
                                &frame
                            };

                        if last_sent_frame.as_ref() == Some(target_frame) {
                            continue;
                        }

                        let mut frame_ok = true;
                        for row in 0..MATRIX_ROWS {
                            if last_sent_frame
                                .as_ref()
                                .is_some_and(|prev| prev[row] == target_frame[row])
                            {
                                continue;
                            }
                            let pkt = build_custom_frame_row(row as u8, &target_frame[row]);
                            if let Err(e) = ctrl_pipe.control_out(&razer_setup, &pkt).await {
                                warn!("RGB row {} SET_REPORT error: {:?}", row, e);
                                frame_ok = false;
                                last_sent_frame = None;
                                rgb_err_streak = rgb_err_streak.saturating_add(1);
                                update_diag(|d| {
                                    d.rgb_err = d.rgb_err.wrapping_add(1);
                                    d.last_err = DiagErr::RgbErr;
                                });
                                if rgb_err_streak >= 3 {
                                    // Circuit-break failing RGB writes for 2 s so HID keypress polling stays unblocked.
                                    razer_rgb_active = false;
                                    razer_next_retry = Instant::now() + Duration::from_secs(2);
                                }
                                break;
                            }
                        }
                        if frame_ok {
                            last_sent_frame = Some(*target_frame);
                            rgb_err_streak = 0;
                            update_diag(|d| d.rgb_ok = d.rgb_ok.wrapping_add(1));
                        }
                    }
                }
                Either4::Fourth(leds) => {
                    let led_setup = SetupPacket::class_interface_out(
                        0x09, // SET_REPORT
                        0x0200,
                        hid_iface as u16,
                        1,
                    );
                    let _ = ctrl_pipe.control_out(&led_setup.to_bytes(), &[leds]).await;
                }
            }
        }

        drop(media_pipe);
        drop(ctrl_pipe);
        drop(hid);
        for slot in HELD_KEY_MASK.iter() {
            slot.store(0, core::sync::atomic::Ordering::Relaxed);
        }
        bus_handle.free_address(enum_info.device_address);
        update_diag(|d| d.stage = HostStage::Disconnected);
        Timer::after_millis(200).await;
    }
}
