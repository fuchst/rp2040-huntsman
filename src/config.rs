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
}

impl Default for EffectConfig {
    fn default() -> Self {
        Self {
            base: [0, 45, 0],
            flash: [255, 85, 0],
            ripple: [110, 35, 0],
            flash_decay: 955,
            ripple_decay: 990,
            ripple_speed: 16,
            ripple_band: 480,
            fps: 10,
            led: LedMode::Status,
            ripple_falloff: RippleFalloff::Smooth,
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
            "ripple_falloff" => {
                next.ripple_falloff = parse_ripple_falloff(value)?;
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
        writeln!(
            out,
            "flash_decay={} ({}..={})",
            self.flash_decay, FLASH_DECAY_MIN, FLASH_DECAY_MAX
        )?;
        writeln!(
            out,
            "ripple_decay={} ({}..={})",
            self.ripple_decay, RIPPLE_DECAY_MIN, RIPPLE_DECAY_MAX
        )?;
        writeln!(
            out,
            "ripple_speed={} ({}..={})",
            self.ripple_speed, RIPPLE_SPEED_MIN, RIPPLE_SPEED_MAX
        )?;
        writeln!(
            out,
            "ripple_band={} ({}..={})",
            self.ripple_band, RIPPLE_BAND_MIN, RIPPLE_BAND_MAX
        )?;
        writeln!(out, "fps={} ({}..={})", self.fps, FPS_MIN, FPS_MAX)?;
        writeln!(out, "led={} (off|on|status)", self.led.as_str())?;
        writeln!(
            out,
            "ripple_falloff={} (smooth|linear|gamma)",
            self.ripple_falloff.as_str()
        )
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
