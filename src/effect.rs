//! Dual-layer reactive RGB effect engine for the 6x22 Huntsman LED matrix.
//!
//! Uses 12-bit fixed-point arithmetic (`0..=4096`) to run cleanly on Cortex-M0+
//! without software floating-point overhead, parameterized by `EffectConfig`.

use crate::config::{EffectConfig, RippleFalloff};
use crate::razer_protocol::{MATRIX_COLS, MATRIX_ROWS};

/// Full fixed-point weight (`1.0` in Q0.12).
const WEIGHT_ONE: u16 = 4096;
/// Maximum simultaneous expanding radial ripples.
const MAX_RIPPLES: usize = 12;
/// Maximum radius before a ripple expires (`26` keys in Q8).
const RIPPLE_MAX_RADIUS_Q8: u32 = 26 * 256;

#[derive(Clone, Copy)]
struct Ripple {
    active: bool,
    origin_row: u8,
    origin_col: u8,
    radius_q8: u32,
    intensity: u16,
}

impl Ripple {
    const fn empty() -> Self {
        Self {
            active: false,
            origin_row: 0,
            origin_col: 0,
            radius_q8: 0,
            intensity: 0,
        }
    }
}

/// 6x22 RGB effect simulator combining per-key flash decay and radial waves.
pub struct ReactiveMatrix {
    config: EffectConfig,
    eff_flash_decay: u32,
    eff_ripple_decay: u32,
    eff_ripple_speed: u32,
    flash: [[u16; MATRIX_COLS]; MATRIX_ROWS],
    ripples: [Ripple; MAX_RIPPLES],
    next_ripple_slot: usize,
    frame: [[[u8; 3]; MATRIX_COLS]; MATRIX_ROWS],
}

impl ReactiveMatrix {
    pub fn with_config(config: EffectConfig) -> Self {
        let mut m = Self {
            config,
            eff_flash_decay: config.flash_decay as u32,
            eff_ripple_decay: config.ripple_decay as u32,
            eff_ripple_speed: config.ripple_speed as u32,
            flash: [[0; MATRIX_COLS]; MATRIX_ROWS],
            ripples: [Ripple::empty(); MAX_RIPPLES],
            next_ripple_slot: 0,
            frame: [[config.base; MATRIX_COLS]; MATRIX_ROWS],
        };
        m.recompute_rates();
        m
    }

    pub fn set_config(&mut self, config: EffectConfig) {
        self.config = config;
        self.recompute_rates();
    }

    /// Clear all active flashes and ripples back to the idle base state.
    pub fn clear(&mut self) {
        self.flash = [[0; MATRIX_COLS]; MATRIX_ROWS];
        self.ripples = [Ripple::empty(); MAX_RIPPLES];
        self.frame = [[self.config.base; MATRIX_COLS]; MATRIX_ROWS];
    }

    /// Precompute per-frame decay and speed normalized against a 60 FPS reference.
    fn recompute_rates(&mut self) {
        let fps = self.config.fps.max(1) as u32;
        if fps == 60 {
            self.eff_flash_decay = self.config.flash_decay as u32;
            self.eff_ripple_decay = self.config.ripple_decay as u32;
            self.eff_ripple_speed = self.config.ripple_speed as u32;
        } else {
            let dt = 60.0f32 / (fps as f32);
            self.eff_flash_decay = normalize_decay_1024(self.config.flash_decay, dt);
            self.eff_ripple_decay = normalize_decay_1024(self.config.ripple_decay, dt);
            self.eff_ripple_speed = ((self.config.ripple_speed as u32 * 60 + fps / 2) / fps).max(1);
        }
    }

    /// Trigger a bright keypress flash and spawn an expanding radial ripple at `(row, col)`.
    pub fn trigger_key(&mut self, row: u8, col: u8) {
        let r = row as usize;
        let c = col as usize;
        if r >= MATRIX_ROWS || c >= MATRIX_COLS {
            return;
        }

        self.flash[r][c] = WEIGHT_ONE;

        // Prefer an inactive slot before overwriting the oldest slot.
        let slot = self
            .ripples
            .iter()
            .position(|rip| !rip.active)
            .unwrap_or_else(|| {
                let idx = self.next_ripple_slot;
                self.next_ripple_slot = (self.next_ripple_slot + 1) % MAX_RIPPLES;
                idx
            });

        self.ripples[slot] = Ripple {
            active: true,
            origin_row: row,
            origin_col: col,
            radius_q8: 0,
            intensity: WEIGHT_ONE,
        };
    }

    /// Advance the simulation by one frame tick and return the rendered 6x22 RGB matrix.
    ///
    /// Keys whose bit is set in `held_mask[row] & (1 << col)` stay at full flash brightness
    /// without decaying until released.
    pub fn step(&mut self, held_mask: &[u32; MATRIX_ROWS]) -> &[[[u8; 3]; MATRIX_COLS]; MATRIX_ROWS] {
        let base_color = self.config.base;
        let flash_color = self.config.flash;
        let ripple_color = self.config.ripple;
        let flash_decay = self.eff_flash_decay;
        let ripple_decay = self.eff_ripple_decay;
        let ripple_speed = self.eff_ripple_speed;
        let ripple_band = self.config.ripple_band as u32;

        // 1. Keep held keys at full flash brightness; decay released keys.
        for (r, row) in self.flash.iter_mut().enumerate() {
            let row_held = held_mask[r];
            for (c, cell) in row.iter_mut().enumerate() {
                if (row_held & (1u32 << c)) != 0 {
                    *cell = WEIGHT_ONE;
                } else if *cell > 0 {
                    let decayed = ((*cell as u32) * flash_decay) >> 10;
                    *cell = if decayed < 8 { 0 } else { decayed as u16 };
                }
            }
        }

        // 2. Render composite frame from base + ripples + key flash.
        for (r, row_out) in self.frame.iter_mut().enumerate() {
            for (c, px) in row_out.iter_mut().enumerate() {
                let mut ripple_w = 0u32;

                for rip in self.ripples.iter() {
                    if !rip.active {
                        continue;
                    }
                    let dr = (r as i32) - (rip.origin_row as i32);
                    let dc = (c as i32) - (rip.origin_col as i32);
                    // Distance in Q8: sqrt((dr^2 + dc^2) * 65536).
                    let dist_sq_q16 = ((dr * dr + dc * dc) as u32) << 16;
                    let dist_q8 = isqrt_u32(dist_sq_q16);
                    let diff = dist_q8.abs_diff(rip.radius_q8);

                    if diff < ripple_band {
                        let t_q12 = ((ripple_band - diff) << 12) / ripple_band;
                        let curve_q12 = match self.config.ripple_falloff {
                            RippleFalloff::Linear => t_q12,
                            RippleFalloff::Smooth => {
                                let t2 = (t_q12 * t_q12) >> 12;
                                let t3 = (t2 * t_q12) >> 12;
                                (3 * t2).saturating_sub(2 * t3)
                            }
                            RippleFalloff::Gamma => {
                                let t2 = (t_q12 * t_q12) >> 12;
                                let t3 = (t2 * t_q12) >> 12;
                                let s = (3 * t2).saturating_sub(2 * t3);
                                (s * s) >> 12
                            }
                        };
                        let falloff = (curve_q12 * (rip.intensity as u32)) >> 12;
                        ripple_w = ripple_w.saturating_add(falloff).min(WEIGHT_ONE as u32);
                    }
                }

                let flash_w = self.flash[r][c] as u32;
                let with_ripple = lerp_rgb(base_color, ripple_color, ripple_w as u16);
                *px = lerp_rgb(with_ripple, flash_color, flash_w as u16);
            }
        }

        // 3. Advance and decay active ripples after rendering so t=0 origin gets full crest.
        for rip in self.ripples.iter_mut() {
            if !rip.active {
                continue;
            }
            rip.radius_q8 += ripple_speed;
            let decayed = ((rip.intensity as u32) * ripple_decay) >> 10;
            if decayed < 16 || rip.radius_q8 > RIPPLE_MAX_RADIUS_Q8 {
                rip.active = false;
            } else {
                rip.intensity = decayed as u16;
            }
        }

        &self.frame
    }
}

/// Linear interpolation between two RGB colors using a Q0.12 weight (`0..=4096`).
#[inline]
fn normalize_decay_1024(decay: u16, dt: f32) -> u32 {
    let m = (decay as f32) / 1024.0;
    // ln(m) via u = (m - 1) / (m + 1), accurate for m in [0.48, 1.0).
    let u = (m - 1.0) / (m + 1.0);
    let u2 = u * u;
    let ln_m = 2.0 * u * (1.0 + u2 * (1.0 / 3.0 + u2 * (1.0 / 5.0 + u2 / 7.0)));
    let y = ln_m * dt;

    // Range-reduce y = k * ln(2) + r so |r| <= ln(2)/2.
    const LN2: f32 = core::f32::consts::LN_2;
    let k_f = y / LN2;
    let k = if k_f >= 0.0 {
        (k_f + 0.5) as i32
    } else {
        (k_f - 0.5) as i32
    };
    let r = y - (k as f32) * LN2;
    let exp_r = 1.0 + r * (1.0 + r * (0.5 + r * (1.0 / 6.0 + r * (1.0 / 24.0 + r / 120.0))));

    let mut scale = exp_r;
    if k < 0 {
        let mut shift = (-k) as u32;
        while shift > 0 {
            scale *= 0.5;
            shift -= 1;
        }
    } else if k > 0 {
        let mut shift = k as u32;
        while shift > 0 {
            scale *= 2.0;
            shift -= 1;
        }
    }

    let out = (scale * 1024.0 + 0.5) as i32;
    out.clamp(1, 1023) as u32
}

#[inline]
fn lerp_rgb(a: [u8; 3], b: [u8; 3], w: u16) -> [u8; 3] {
    let w = (w.min(WEIGHT_ONE)) as i32;
    let inv = (WEIGHT_ONE as i32) - w;
    [
        (((a[0] as i32) * inv + (b[0] as i32) * w) >> 12) as u8,
        (((a[1] as i32) * inv + (b[1] as i32) * w) >> 12) as u8,
        (((a[2] as i32) * inv + (b[2] as i32) * w) >> 12) as u8,
    ]
}

/// Exact bitwise integer square root for Q16 squared distances.
#[inline]
fn isqrt_u32(n: u32) -> u32 {
    let mut x = n;
    let mut res = 0u32;
    let mut bit = 1u32 << 30;
    while bit > x {
        bit >>= 2;
    }
    while bit != 0 {
        if x >= res + bit {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    res
}
