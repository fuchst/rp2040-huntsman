//! Runtime-configurable, validated effect settings with persistent QSPI flash storage.

use core::fmt::Write;
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};

const RECORD_MAGIC: [u8; 4] = *b"RHC1";
const RECORD_VERSION: u8 = 1;
const RECORD_SIZE: usize = 256;
const SECTOR_SIZE: u32 = 4096;

pub const FLASH_DECAY_MIN: u16 = 500;
pub const FLASH_DECAY_MAX: u16 = 1020;
pub const RIPPLE_DECAY_MIN: u16 = 500;
pub const RIPPLE_DECAY_MAX: u16 = 1020;
pub const RIPPLE_SPEED_MIN: u16 = 16;
pub const RIPPLE_SPEED_MAX: u16 = 1024;
pub const RIPPLE_BAND_MIN: u16 = 64;
pub const RIPPLE_BAND_MAX: u16 = 2048;
pub const FPS_MIN: u8 = 10;
pub const FPS_MAX: u8 = 120;

/// Ripple wavefront falloff curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
#[repr(u8)]
pub enum RippleFalloff {
    Smooth = 0,
    Linear = 1,
    Gamma = 2,
}

impl RippleFalloff {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Smooth => "smooth",
            Self::Linear => "linear",
            Self::Gamma => "gamma",
        }
    }
}

/// Onboard LED (`GP25`) behavior mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
#[repr(u8)]
pub enum LedMode {
    Status = 0,
    Off = 1,
    On = 2,
}

impl LedMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Status => "status",
            Self::Off => "off",
            Self::On => "on",
        }
    }
}

pub const DEFAULT_PIN_DM: u8 = 14;
pub const DEFAULT_PIN_DP: u8 = 15;
pub const USB_PIN_MAX: u8 = 22;
pub const LED_TIMER_MAX_SECS: u32 = 86_400; // 24 hours

/// Tunable RGB & physics parameters for `ReactiveMatrix`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, defmt::Format)]
pub struct EffectConfig {
    /// Idle background color `[R, G, B]`.
    pub base: [u8; 3],
    /// Immediate pressed-key flash color `[R, G, B]`.
    pub flash: [u8; 3],
    /// Expanding radial ripple wave color `[R, G, B]`.
    pub ripple: [u8; 3],
    /// Key flash decay numerator over 1024 (`500..=1020`).
    pub flash_decay: u16,
    /// Ripple intensity decay numerator over 1024 (`500..=1020`).
    pub ripple_decay: u16,
    /// Ripple expansion speed in Q8 keys/frame (`16..=1024`).
    pub ripple_speed: u16,
    /// Ripple wavefront half-width in Q8 keys (`64..=2048`).
    pub ripple_band: u16,
    /// Simulation frame rate in Hz (`10..=120`).
    pub fps: u8,
    /// Onboard LED (`GP25`) mode (`off`, `on`, or `status`).
    pub led: LedMode,
    /// Ripple wavefront falloff curve (`smooth`, `linear`, or `gamma`).
    pub ripple_falloff: RippleFalloff,
    /// PIO-USB host D- GPIO number (`0..=22`, adjacent to `pin_dp`).
    pub pin_dm: u8,
    /// PIO-USB host D+ GPIO number (`0..=22`, adjacent to `pin_dm`).
    pub pin_dp: u8,
    /// Idle timeout in seconds before turning off keyboard LEDs (`0` = disabled).
    pub led_timer_secs: u32,
}

impl Default for EffectConfig {
    fn default() -> Self {
        Self {
            base: [0, 45, 0],
            flash: [255, 85, 0],
            ripple: [110, 35, 0],
            flash_decay: 989,
            ripple_decay: 990,
            ripple_speed: 16,
            ripple_band: 480,
            fps: 10,
            led: LedMode::Status,
            ripple_falloff: RippleFalloff::Smooth,
            pin_dm: DEFAULT_PIN_DM,
            pin_dp: DEFAULT_PIN_DP,
            led_timer_secs: 0,
        }
    }
}

impl EffectConfig {
    /// Validate that all fields fall within safe, bounded ranges.
    pub fn validate(&self) -> Result<(), &'static str> {
        if !(FLASH_DECAY_MIN..=FLASH_DECAY_MAX).contains(&self.flash_decay) {
            return Err("flash_decay must be 500..=1020");
        }
        if !(RIPPLE_DECAY_MIN..=RIPPLE_DECAY_MAX).contains(&self.ripple_decay) {
            return Err("ripple_decay must be 500..=1020");
        }
        if !(RIPPLE_SPEED_MIN..=RIPPLE_SPEED_MAX).contains(&self.ripple_speed) {
            return Err("ripple_speed must be 16..=1024");
        }
        if !(RIPPLE_BAND_MIN..=RIPPLE_BAND_MAX).contains(&self.ripple_band) {
            return Err("ripple_band must be 64..=2048");
        }
        if !(FPS_MIN..=FPS_MAX).contains(&self.fps) {
            return Err("fps must be 10..=120");
        }
        validate_usb_pins(self.pin_dm, self.pin_dp)?;
        if self.led_timer_secs > LED_TIMER_MAX_SECS {
            return Err("led_timer must be 0..=24h (86400s)");
        }
        Ok(())
    }

    /// Parse and validate a single `key` / `value` pair, updating `self` only on success.
    pub fn set_key_value(&mut self, key: &str, value: &str) -> Result<(), &'static str> {
        let key = key.trim();
        let value = value.trim();
        let mut next = *self;

        match key {
            "base" => next.base = parse_rgb(value)?,
            "flash" => next.flash = parse_rgb(value)?,
            "ripple" => next.ripple = parse_rgb(value)?,
            "flash_decay" => {
                next.flash_decay = parse_u16_range(
                    value,
                    FLASH_DECAY_MIN,
                    FLASH_DECAY_MAX,
                    "flash_decay must be 500..=1020",
                )?;
            }
            "ripple_decay" => {
                next.ripple_decay = parse_u16_range(
                    value,
                    RIPPLE_DECAY_MIN,
                    RIPPLE_DECAY_MAX,
                    "ripple_decay must be 500..=1020",
                )?;
            }
            "ripple_speed" => {
                next.ripple_speed = parse_u16_range(
                    value,
                    RIPPLE_SPEED_MIN,
                    RIPPLE_SPEED_MAX,
                    "ripple_speed must be 16..=1024",
                )?;
            }
            "ripple_band" => {
                next.ripple_band = parse_u16_range(
                    value,
                    RIPPLE_BAND_MIN,
                    RIPPLE_BAND_MAX,
                    "ripple_band must be 64..=2048",
                )?;
            }
            "fps" => {
                next.fps = parse_u8_range(value, FPS_MIN, FPS_MAX, "fps must be 10..=120")?;
            }
            "led" => {
                next.led = parse_led_mode(value)?;
            }
            "led_timer" => {
                next.led_timer_secs = parse_duration_secs(value)?;
            }
            "ripple_falloff" => {
                next.ripple_falloff = parse_ripple_falloff(value)?;
            }
            "flash_ms" => {
                let ms = parse_u32_range(value, 150, 26500, "flash_ms must be 150..=26500")?;
                next.flash_decay = ms_to_decay(ms, LN_FLASH_RATIO);
            }
            "ripple_ms" => {
                let ms = parse_u32_range(value, 150, 23600, "ripple_ms must be 150..=23600")?;
                next.ripple_decay = ms_to_decay(ms, LN_RIPPLE_RATIO);
            }
            "speed" => {
                let tenths = parse_tenths_range(value, 38, 2400, "speed must be 3.8..=240.0 keys/s")?;
                let raw = ((tenths * 256 + 300) / 600).clamp(RIPPLE_SPEED_MIN as u32, RIPPLE_SPEED_MAX as u32);
                next.ripple_speed = raw as u16;
            }
            "width" => {
                let tenths = parse_tenths_range(value, 5, 160, "width must be 0.5..=16.0 keys")?;
                let raw = ((tenths * 128 + 5) / 10).clamp(RIPPLE_BAND_MIN as u32, RIPPLE_BAND_MAX as u32);
                next.ripple_band = raw as u16;
            }
            _ => return Err("unknown key (try 'help')"),
        }

        next.validate()?;
        *self = next;
        Ok(())
    }

    /// Format current settings and allowed value ranges for serial display.
    pub fn write_summary<W: Write>(&self, out: &mut W) -> core::fmt::Result {
        writeln!(
            out,
            "base={},{},{} (R,G,B or #RRGGBB)",
            self.base[0], self.base[1], self.base[2]
        )?;
        writeln!(
            out,
            "flash={},{},{} (R,G,B or #RRGGBB)",
            self.flash[0], self.flash[1], self.flash[2]
        )?;
        writeln!(
            out,
            "ripple={},{},{} (R,G,B or #RRGGBB)",
            self.ripple[0], self.ripple[1], self.ripple[2]
        )?;
        let flash_ms = decay_to_ms(self.flash_decay, LN_FLASH_RATIO);
        let ripple_ms = decay_to_ms(self.ripple_decay, LN_RIPPLE_RATIO);
        let speed_tenths = (self.ripple_speed as u32 * 600 + 128) / 256;
        let width_tenths = (self.ripple_band as u32 * 10 + 64) / 128;

        writeln!(
            out,
            "flash_ms={} (150..=26500 ms, raw={})",
            flash_ms, self.flash_decay
        )?;
        writeln!(
            out,
            "ripple_ms={} (150..=23600 ms, raw={})",
            ripple_ms, self.ripple_decay
        )?;
        writeln!(
            out,
            "speed={}.{} (3.8..=240.0 keys/s, raw={})",
            speed_tenths / 10,
            speed_tenths % 10,
            self.ripple_speed
        )?;
        writeln!(
            out,
            "width={}.{} (0.5..=16.0 keys, raw={})",
            width_tenths / 10,
            width_tenths % 10,
            self.ripple_band
        )?;
        writeln!(out, "fps={} ({}..={})", self.fps, FPS_MIN, FPS_MAX)?;
        writeln!(out, "led={} (off|on|status)", self.led.as_str())?;
        writeln!(
            out,
            "ripple_falloff={} (smooth|linear|gamma)",
            self.ripple_falloff.as_str()
        )?;
        writeln!(
            out,
            "pins={},{} (D-=GP{}, D+=GP{}; adjacent 0..={})",
            self.pin_dm, self.pin_dp, self.pin_dm, self.pin_dp, USB_PIN_MAX
        )?;
        write!(out, "led_timer=")?;
        write_duration_secs(out, self.led_timer_secs)?;
        writeln!(out, " (0 disables; e.g. 300s, 5m, 1h; max 24h)")
    }

    /// Serialize to a 256-byte flash record with header and FNV-1a checksum.
    pub fn to_flash_record(&self) -> [u8; RECORD_SIZE] {
        let mut buf = [0u8; RECORD_SIZE];
        buf[0..4].copy_from_slice(&RECORD_MAGIC);
        buf[4] = RECORD_VERSION;
        buf[5..8].copy_from_slice(&self.base);
        buf[8..11].copy_from_slice(&self.flash);
        buf[11..14].copy_from_slice(&self.ripple);
        buf[14..16].copy_from_slice(&self.flash_decay.to_le_bytes());
        buf[16..18].copy_from_slice(&self.ripple_decay.to_le_bytes());
        buf[18..20].copy_from_slice(&self.ripple_speed.to_le_bytes());
        buf[20..22].copy_from_slice(&self.ripple_band.to_le_bytes());
        buf[22] = self.fps;
        buf[23] = self.led as u8;
        buf[24] = self.ripple_falloff as u8;
        buf[25] = self.pin_dp;
        buf[26] = self.pin_dm;
        buf[27..31].copy_from_slice(&self.led_timer_secs.to_le_bytes());

        let crc = fnv1a_32(&buf[..252]);
        buf[252..256].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    /// Deserialize and validate a 256-byte flash record.
    pub fn from_flash_record(buf: &[u8; RECORD_SIZE]) -> Option<Self> {
        if buf[0..4] != RECORD_MAGIC || buf[4] != RECORD_VERSION {
            return None;
        }
        let expected_crc = u32::from_le_bytes(buf[252..256].try_into().ok()?);
        if fnv1a_32(&buf[..252]) != expected_crc {
            return None;
        }

        let led = match buf[23] {
            0 => LedMode::Status,
            1 => LedMode::Off,
            2 => LedMode::On,
            _ => return None,
        };
        let ripple_falloff = match buf[24] {
            0 => RippleFalloff::Smooth,
            1 => RippleFalloff::Linear,
            2 => RippleFalloff::Gamma,
            _ => return None,
        };

        let (pin_dp, pin_dm) = if buf[25] == 0 && buf[26] == 0 {
            (DEFAULT_PIN_DP, DEFAULT_PIN_DM)
        } else {
            (buf[25], buf[26])
        };

        let cfg = Self {
            base: [buf[5], buf[6], buf[7]],
            flash: [buf[8], buf[9], buf[10]],
            ripple: [buf[11], buf[12], buf[13]],
            flash_decay: u16::from_le_bytes([buf[14], buf[15]]),
            ripple_decay: u16::from_le_bytes([buf[16], buf[17]]),
            ripple_speed: u16::from_le_bytes([buf[18], buf[19]]),
            ripple_band: u16::from_le_bytes([buf[20], buf[21]]),
            fps: buf[22],
            led,
            ripple_falloff,
            pin_dm,
            pin_dp,
            led_timer_secs: u32::from_le_bytes([buf[27], buf[28], buf[29], buf[30]]),
        };
        cfg.validate().ok()?;
        Some(cfg)
    }

    /// Load validated config from flash at `offset`, falling back to `Default` if uninitialized/corrupt.
    pub fn load_from_flash<F: ReadNorFlash>(flash: &mut F, offset: u32) -> (Self, bool) {
        let mut buf = [0u8; RECORD_SIZE];
        if flash.read(offset, &mut buf).is_ok() {
            if let Some(cfg) = Self::from_flash_record(&buf) {
                return (cfg, true);
            }
        }
        (Self::default(), false)
    }

    /// Erase the 4 KB config sector at `offset` and write the validated 256-byte record.
    pub fn save_to_flash<F: NorFlash>(&self, flash: &mut F, offset: u32) -> Result<(), &'static str> {
        self.validate()?;
        flash
            .erase(offset, offset + SECTOR_SIZE)
            .map_err(|_| "flash erase failed")?;
        let record = self.to_flash_record();
        flash
            .write(offset, &record)
            .map_err(|_| "flash write failed")?;
        Ok(())
    }
}

/// Read the `CONFIG` partition flash offset defined by `memory.x`.
pub fn config_flash_offset() -> u32 {
    unsafe extern "C" {
        static __config_start: u32;
    }
    core::ptr::addr_of!(__config_start) as u32
}

fn parse_rgb(s: &str) -> Result<[u8; 3], &'static str> {
    if let Some(hex) = s.strip_prefix('#') {
        if hex.len() != 6 {
            return Err("hex color must be #RRGGBB");
        }
        let r = u8::from_str_radix(&hex[0..2], 16).map_err(|_| "invalid hex R")?;
        let g = u8::from_str_radix(&hex[2..4], 16).map_err(|_| "invalid hex G")?;
        let b = u8::from_str_radix(&hex[4..6], 16).map_err(|_| "invalid hex B")?;
        return Ok([r, g, b]);
    }

    let mut parts = s.split(',');
    let r = parts
        .next()
        .ok_or("expected R,G,B or #RRGGBB")?
        .trim()
        .parse::<u8>()
        .map_err(|_| "R must be 0..=255")?;
    let g = parts
        .next()
        .ok_or("expected R,G,B or #RRGGBB")?
        .trim()
        .parse::<u8>()
        .map_err(|_| "G must be 0..=255")?;
    let b = parts
        .next()
        .ok_or("expected R,G,B or #RRGGBB")?
        .trim()
        .parse::<u8>()
        .map_err(|_| "B must be 0..=255")?;
    if parts.next().is_some() {
        return Err("expected exactly 3 channels R,G,B");
    }
    Ok([r, g, b])
}

fn parse_u16_range(s: &str, min: u16, max: u16, err: &'static str) -> Result<u16, &'static str> {
    let v = s.parse::<u16>().map_err(|_| err)?;
    if !(min..=max).contains(&v) {
        return Err(err);
    }
    Ok(v)
}

fn parse_ripple_falloff(s: &str) -> Result<RippleFalloff, &'static str> {
    if s.eq_ignore_ascii_case("smooth") {
        Ok(RippleFalloff::Smooth)
    } else if s.eq_ignore_ascii_case("linear") {
        Ok(RippleFalloff::Linear)
    } else if s.eq_ignore_ascii_case("gamma") {
        Ok(RippleFalloff::Gamma)
    } else {
        Err("ripple_falloff must be smooth, linear, or gamma")
    }
}

fn parse_led_mode(s: &str) -> Result<LedMode, &'static str> {
    if s.eq_ignore_ascii_case("off") {
        Ok(LedMode::Off)
    } else if s.eq_ignore_ascii_case("on") {
        Ok(LedMode::On)
    } else if s.eq_ignore_ascii_case("status") {
        Ok(LedMode::Status)
    } else {
        Err("led must be off, on, or status")
    }
}

fn parse_u32_range(s: &str, min: u32, max: u32, err: &'static str) -> Result<u32, &'static str> {
    let v = s.parse::<u32>().map_err(|_| err)?;
    if !(min..=max).contains(&v) {
        return Err(err);
    }
    Ok(v)
}

/// Parse an unsigned decimal like `"3.8"` or `"5"` into integer tenths (`38`, `50`).
fn parse_tenths_range(s: &str, min: u32, max: u32, err: &'static str) -> Result<u32, &'static str> {
    let (whole_s, frac_s) = match s.split_once('.') {
        Some((w, f)) => (w, f),
        None => (s, ""),
    };
    let whole = whole_s.parse::<u32>().map_err(|_| err)?;
    let frac = if frac_s.is_empty() {
        0
    } else {
        let first = frac_s.as_bytes()[0];
        if !first.is_ascii_digit() {
            return Err(err);
        }
        (first - b'0') as u32
    };
    let tenths = whole.saturating_mul(10).saturating_add(frac);
    if !(min..=max).contains(&tenths) {
        return Err(err);
    }
    Ok(tenths)
}

fn ln_approx(m: f32) -> f32 {
    let u = (m - 1.0) / (m + 1.0);
    let u2 = u * u;
    2.0 * u * (1.0 + u2 * (1.0 / 3.0 + u2 * (1.0 / 5.0 + u2 / 7.0)))
}

fn exp_approx(y: f32) -> f32 {
    const LN2: f32 = core::f32::consts::LN_2;
    let k_f = y / LN2;
    let k = if k_f >= 0.0 {
        (k_f + 0.5) as i32
    } else {
        (k_f - 0.5) as i32
    };
    let r = y - (k as f32) * LN2;
    let mut scale = 1.0 + r * (1.0 + r * (0.5 + r * (1.0 / 6.0 + r * (1.0 / 24.0 + r / 120.0))));
    if k < 0 {
        for _ in 0..(-k) {
            scale *= 0.5;
        }
    } else if k > 0 {
        for _ in 0..k {
            scale *= 2.0;
        }
    }
    scale
}

const LN_FLASH_RATIO: f32 = 9.0 * core::f32::consts::LN_2; // ln(4096 / 8)
const LN_RIPPLE_RATIO: f32 = 8.0 * core::f32::consts::LN_2; // ln(4096 / 16)

fn decay_to_ms(decay: u16, ln_ratio: f32) -> u32 {
    let m = (decay as f32) / 1024.0;
    let frames = ln_ratio / (-ln_approx(m));
    ((frames * (1000.0 / 60.0)) + 0.5) as u32
}

fn ms_to_decay(ms: u32, ln_ratio: f32) -> u16 {
    let frames = (ms as f32) * 0.06;
    let y = -ln_ratio / frames;
    let raw = (exp_approx(y) * 1024.0 + 0.5) as i32;
    raw.clamp(FLASH_DECAY_MIN as i32, FLASH_DECAY_MAX as i32) as u16
}

pub fn parse_duration_secs(s: &str) -> Result<u32, &'static str> {
    let s = s.trim();
    if s.is_empty() {
        return Err("led_timer must be 0 or <n>[s|m|h] (max 24h)");
    }
    let (num_str, mult) = match s.as_bytes().last() {
        Some(b's' | b'S') => (&s[..s.len() - 1], 1u32),
        Some(b'm' | b'M') => (&s[..s.len() - 1], 60u32),
        Some(b'h' | b'H') => (&s[..s.len() - 1], 3600u32),
        _ => (s, 1u32),
    };
    let val = num_str
        .trim()
        .parse::<u32>()
        .map_err(|_| "led_timer must be 0 or <n>[s|m|h] (max 24h)")?;
    let secs = val
        .checked_mul(mult)
        .ok_or("led_timer must be 0..=24h (86400s)")?;
    if secs > LED_TIMER_MAX_SECS {
        return Err("led_timer must be 0..=24h (86400s)");
    }
    Ok(secs)
}

pub fn write_duration_secs<W: Write>(out: &mut W, secs: u32) -> core::fmt::Result {
    if secs == 0 {
        write!(out, "0")
    } else if secs % 3600 == 0 {
        write!(out, "{}h", secs / 3600)
    } else if secs % 60 == 0 {
        write!(out, "{}m", secs / 60)
    } else {
        write!(out, "{}s", secs)
    }
}

pub fn validate_usb_pins(pin_dm: u8, pin_dp: u8) -> Result<(), &'static str> {
    if pin_dm > USB_PIN_MAX || pin_dp > USB_PIN_MAX {
        return Err("pins must be in 0..=22");
    }
    if pin_dm.abs_diff(pin_dp) != 1 {
        return Err("pins must be adjacent (|dm - dp| == 1)");
    }
    Ok(())
}

pub fn parse_usb_pins(s: &str) -> Result<(u8, u8), &'static str> {
    let mut parts = s.trim().split(',');
    let dm_str = parts.next().ok_or("usage: pins <dm>,<dp>")?.trim();
    let dp_str = parts.next().ok_or("usage: pins <dm>,<dp>")?.trim();
    if parts.next().is_some() {
        return Err("usage: pins <dm>,<dp>");
    }
    let dm = dm_str.parse::<u8>().map_err(|_| "pins must be in 0..=22")?;
    let dp = dp_str.parse::<u8>().map_err(|_| "pins must be in 0..=22")?;
    validate_usb_pins(dm, dp)?;
    Ok((dm, dp))
}

fn parse_u8_range(s: &str, min: u8, max: u8, err: &'static str) -> Result<u8, &'static str> {
    let v = s.parse::<u8>().map_err(|_| err)?;
    if !(min..=max).contains(&v) {
        return Err(err);
    }
    Ok(v)
}

#[inline]
fn fnv1a_32(bytes: &[u8]) -> u32 {
    let mut hash = 0x811C_9DC5u32;
    for &b in bytes {
        hash ^= b as u32;
        hash = hash.wrapping_mul(0x0100_0193);
    }
    hash
}
