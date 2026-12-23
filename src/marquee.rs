//! Right-to-left scrolling LED text marquee ("Lauftafel") for the 4x10 Huntsman alpha block.
//!
//! Renders a compact 4-row bitmap font strictly inside `rows 1..=4`, `cols 2..=11`
//! (`1–Z` through `0–/` on the Huntsman) so every pixel maps to a uniform 1u keycap
//! with no wide modifiers (Tab/Caps/Shift/Spacebar) or arrow/numpad gaps.

use crate::razer_protocol::{MATRIX_COLS, MATRIX_ROWS};

/// Maximum text length in ASCII bytes.
pub const MAX_TEXT_LEN: usize = 64;
/// Glyph height in matrix rows (rendered on rows `1..=4`).
const GLYPH_HEIGHT: usize = 4;
/// First matrix row used for text (`1` = number row `1..=0`).
const TEXT_ROW_OFFSET: usize = 1;
/// First matrix column used for text (`2` = `1`/`Q`/`A`/`Z`).
const TEXT_COL_START: usize = 2;
/// Width of the text window in columns (`2..=11` = `10` columns).
const TEXT_COL_WIDTH: usize = 10;
/// Default scroll interval per column shift in milliseconds.
pub const DEFAULT_STEP_MS: u32 = 160;
/// Gap between consecutive glyphs in columns.
const GLYPH_SPACING: usize = 1;

struct Glyph {
    width: u8,
    /// Four row bitmasks (`bit (width - 1)` is leftmost pixel, `bit 0` is rightmost).
    rows: [u8; GLYPH_HEIGHT],
}

/// 4-row proportional bitmap font for uppercase ASCII, digits, and common punctuation.
fn lookup_glyph(ch: u8) -> Glyph {
    let ch = ch.to_ascii_uppercase();
    match ch {
        b'A' => Glyph {
            width: 3,
            rows: [0b010, 0b101, 0b111, 0b101],
        },
        b'B' => Glyph {
            width: 3,
            rows: [0b110, 0b111, 0b101, 0b110],
        },
        b'C' => Glyph {
            width: 3,
            rows: [0b011, 0b100, 0b100, 0b011],
        },
        b'D' => Glyph {
            width: 3,
            rows: [0b110, 0b101, 0b101, 0b110],
        },
        b'E' => Glyph {
            width: 3,
            rows: [0b111, 0b110, 0b100, 0b111],
        },
        b'F' => Glyph {
            width: 3,
            rows: [0b111, 0b110, 0b100, 0b100],
        },
        b'G' => Glyph {
            width: 3,
            rows: [0b011, 0b100, 0b101, 0b011],
        },
        b'H' => Glyph {
            width: 3,
            rows: [0b101, 0b111, 0b101, 0b101],
        },
        b'I' => Glyph {
            width: 3,
            rows: [0b111, 0b010, 0b010, 0b111],
        },
        b'J' => Glyph {
            width: 3,
            rows: [0b001, 0b001, 0b101, 0b010],
        },
        b'K' => Glyph {
            width: 3,
            rows: [0b101, 0b110, 0b101, 0b101],
        },
        b'L' => Glyph {
            width: 3,
            rows: [0b100, 0b100, 0b100, 0b111],
        },
        b'M' => Glyph {
            width: 5,
            rows: [0b10001, 0b11011, 0b10101, 0b10001],
        },
        b'N' => Glyph {
            width: 4,
            rows: [0b1001, 0b1101, 0b1011, 0b1001],
        },
        b'O' => Glyph {
            width: 3,
            rows: [0b011, 0b101, 0b101, 0b011],
        },
        b'P' => Glyph {
            width: 3,
            rows: [0b110, 0b101, 0b110, 0b100],
        },
        b'Q' => Glyph {
            width: 4,
            rows: [0b0110, 0b1010, 0b1011, 0b0101],
        },
        b'R' => Glyph {
            width: 3,
            rows: [0b110, 0b101, 0b110, 0b101],
        },
        b'S' => Glyph {
            width: 3,
            rows: [0b011, 0b110, 0b001, 0b110],
        },
        b'T' => Glyph {
            width: 3,
            rows: [0b111, 0b010, 0b010, 0b010],
        },
        b'U' => Glyph {
            width: 3,
            rows: [0b101, 0b101, 0b101, 0b111],
        },
        b'V' => Glyph {
            width: 3,
            rows: [0b101, 0b101, 0b101, 0b010],
        },
        b'W' => Glyph {
            width: 5,
            rows: [0b10001, 0b10101, 0b11011, 0b10001],
        },
        b'X' => Glyph {
            width: 3,
            rows: [0b101, 0b010, 0b010, 0b101],
        },
        b'Y' => Glyph {
            width: 3,
            rows: [0b101, 0b101, 0b010, 0b010],
        },
        b'Z' => Glyph {
            width: 3,
            rows: [0b111, 0b001, 0b010, 0b111],
        },
        b'0' => Glyph {
            width: 3,
            rows: [0b111, 0b101, 0b101, 0b111],
        },
        b'1' => Glyph {
            width: 3,
            rows: [0b010, 0b110, 0b010, 0b111],
        },
        b'2' => Glyph {
            width: 3,
            rows: [0b110, 0b001, 0b010, 0b111],
        },
        b'3' => Glyph {
            width: 3,
            rows: [0b110, 0b011, 0b001, 0b110],
        },
        b'4' => Glyph {
            width: 3,
            rows: [0b101, 0b111, 0b001, 0b001],
        },
        b'5' => Glyph {
            width: 3,
            rows: [0b111, 0b110, 0b001, 0b110],
        },
        b'6' => Glyph {
            width: 3,
            rows: [0b011, 0b100, 0b111, 0b111],
        },
        b'7' => Glyph {
            width: 3,
            rows: [0b111, 0b001, 0b010, 0b010],
        },
        b'8' => Glyph {
            width: 3,
            rows: [0b111, 0b111, 0b101, 0b111],
        },
        b'9' => Glyph {
            width: 3,
            rows: [0b111, 0b101, 0b111, 0b001],
        },
        b'!' => Glyph {
            width: 1,
            rows: [0b1, 0b1, 0b0, 0b1],
        },
        b'?' => Glyph {
            width: 3,
            rows: [0b110, 0b001, 0b010, 0b010],
        },
        b'.' => Glyph {
            width: 1,
            rows: [0b0, 0b0, 0b0, 0b1],
        },
        b',' => Glyph {
            width: 2,
            rows: [0b00, 0b00, 0b01, 0b10],
        },
        b':' => Glyph {
            width: 1,
            rows: [0b0, 0b1, 0b0, 0b1],
        },
        b'-' => Glyph {
            width: 3,
            rows: [0b000, 0b111, 0b000, 0b000],
        },
        b'+' => Glyph {
            width: 3,
            rows: [0b010, 0b111, 0b010, 0b000],
        },
        b'=' => Glyph {
            width: 3,
            rows: [0b000, 0b111, 0b000, 0b111],
        },
        b'_' => Glyph {
            width: 3,
            rows: [0b000, 0b000, 0b000, 0b111],
        },
        b'/' => Glyph {
            width: 3,
            rows: [0b001, 0b010, 0b010, 0b100],
        },
        b'(' => Glyph {
            width: 2,
            rows: [0b01, 0b10, 0b10, 0b01],
        },
        b')' => Glyph {
            width: 2,
            rows: [0b10, 0b01, 0b01, 0b10],
        },
        b'\'' => Glyph {
            width: 1,
            rows: [0b1, 0b1, 0b0, 0b0],
        },
        b'#' => Glyph {
            width: 3,
            rows: [0b101, 0b111, 0b111, 0b101],
        },
        b'*' => Glyph {
            width: 3,
            rows: [0b101, 0b010, 0b101, 0b000],
        },
        b' ' => Glyph {
            width: 2,
            rows: [0; GLYPH_HEIGHT],
        },
        _ => Glyph {
            width: 3,
            rows: [0b111, 0b101, 0b101, 0b111],
        },
    }
}

/// Command passed from CDC / `Fn` x4 trigger into `rgb_effect_task`.
#[derive(Clone, Copy)]
pub struct MarqueeRequest {
    pub bytes: [u8; MAX_TEXT_LEN],
    pub len: u8,
    pub fg: [u8; 3],
    pub bg: [u8; 3],
    pub step_ms: u32,
}

impl MarqueeRequest {
    pub fn from_bytes(text: &[u8], fg: [u8; 3], bg: [u8; 3], step_ms: u32) -> Self {
        let len = text.len().min(MAX_TEXT_LEN);
        let mut bytes = [0u8; MAX_TEXT_LEN];
        bytes[..len].copy_from_slice(&text[..len]);
        Self {
            bytes,
            len: len as u8,
            fg,
            bg,
            step_ms: step_ms.max(20),
        }
    }
}

/// Stateful right-to-left text scroller.
pub struct Marquee {
    active: bool,
    bytes: [u8; MAX_TEXT_LEN],
    len: usize,
    total_width: i32,
    /// Offset relative to `TEXT_COL_START` where the first pixel of `bytes[0]` is drawn.
    x_offset: i32,
    fg: [u8; 3],
    bg: [u8; 3],
    step_ms: u32,
    accum_ms: u32,
}

impl Marquee {
    pub const fn new() -> Self {
        Self {
            active: false,
            bytes: [0u8; MAX_TEXT_LEN],
            len: 0,
            total_width: 0,
            x_offset: 0,
            fg: [0, 120, 255],
            bg: [0, 0, 0],
            step_ms: DEFAULT_STEP_MS,
            accum_ms: 0,
        }
    }

    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn stop(&mut self) {
        self.active = false;
        self.accum_ms = 0;
    }

    pub fn start(&mut self, req: MarqueeRequest) {
        let len = (req.len as usize).min(MAX_TEXT_LEN);
        if len == 0 {
            self.stop();
            return;
        }
        self.bytes = req.bytes;
        self.len = len;
        let mut width: i32 = 0;
        for (i, &ch) in self.bytes[..len].iter().enumerate() {
            let g = lookup_glyph(ch);
            width += g.width as i32;
            if i + 1 < len {
                width += GLYPH_SPACING as i32;
            }
        }
        self.total_width = width;
        // Start at rightmost column of the 4x10 alpha window so the first pixel enters immediately.
        self.x_offset = (TEXT_COL_WIDTH as i32) - 1;
        self.fg = req.fg;
        self.bg = req.bg;
        self.step_ms = req.step_ms.max(20);
        self.accum_ms = 0;
        self.active = true;
    }

    /// Advance scroll position by `dt_ms` and render the current frame.
    ///
    /// Returns `Some(frame)` while scrolling, or `None` once finished.
    pub fn step(&mut self, dt_ms: u32) -> Option<[[[u8; 3]; MATRIX_COLS]; MATRIX_ROWS]> {
        if !self.active {
            return None;
        }

        let mut frame = [[self.bg; MATRIX_COLS]; MATRIX_ROWS];
        let mut cursor = self.x_offset;

        for &ch in self.bytes[..self.len].iter() {
            let g = lookup_glyph(ch);
            let gw = g.width as i32;
            if cursor + gw > 0 && cursor < TEXT_COL_WIDTH as i32 {
                for r in 0..GLYPH_HEIGHT {
                    let row_bits = g.rows[r];
                    let matrix_row = TEXT_ROW_OFFSET + r;
                    if matrix_row >= MATRIX_ROWS {
                        continue;
                    }
                    for gx in 0..gw {
                        let win_col = cursor + gx;
                        if win_col >= 0 && win_col < TEXT_COL_WIDTH as i32 {
                            let shift = (gw - 1 - gx) as u8;
                            if (row_bits & (1u8 << shift)) != 0 {
                                frame[matrix_row][TEXT_COL_START + win_col as usize] = self.fg;
                            }
                        }
                    }
                }
            }
            cursor += gw + GLYPH_SPACING as i32;
            if cursor >= TEXT_COL_WIDTH as i32 {
                break;
            }
        }

        self.accum_ms = self.accum_ms.saturating_add(dt_ms);
        while self.accum_ms >= self.step_ms {
            self.accum_ms -= self.step_ms;
            self.x_offset -= 1;
        }

        if self.x_offset + self.total_width <= 0 {
            self.active = false;
        }

        Some(frame)
    }
}
