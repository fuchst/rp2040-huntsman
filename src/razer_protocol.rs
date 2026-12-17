//! Razer Huntsman (RZ03-0252, VID 0x1532, PID 0x0227 / 0x0226) USB HID lighting protocol
//! and 104-key US-ANSI keycode-to-matrix coordinate mapping.

pub const RAZER_VID: u16 = 0x1532;
pub const HUNTSMAN_PID: u16 = 0x0227;
pub const HUNTSMAN_ELITE_PID: u16 = 0x0226;

#[inline]
pub const fn is_huntsman_pid(pid: u16) -> bool {
    pid == HUNTSMAN_PID || pid == HUNTSMAN_ELITE_PID
}

pub const MATRIX_ROWS: usize = 6;
pub const MATRIX_COLS: usize = 22;
pub const RAZER_REPORT_LEN: usize = 90;

/// USB HID Control SET_REPORT parameters for Razer feature reports.
pub const SET_REPORT_BM_REQUEST_TYPE: u8 = 0x21;
pub const SET_REPORT_B_REQUEST: u8 = 0x09;
pub const SET_REPORT_W_VALUE: u16 = 0x0300;
pub const SET_REPORT_W_INDEX: u16 = 0x0003;

/// Razer protocol command constants for the Huntsman extended matrix.
pub const RAZER_TRANSACTION_ID: u8 = 0x1F;
pub const CMD_CLASS_EXTENDED_MATRIX: u8 = 0x0F;
pub const CMD_ID_DEVICE_MODE: u8 = 0x02;
pub const CMD_ID_CUSTOM_FRAME: u8 = 0x03;

pub const DEVICE_MODE_NORMAL: u8 = 0x00;
pub const EFFECT_NONE: u8 = 0x00;
pub const EFFECT_CUSTOM_FRAME: u8 = 0x08;

/// Raw 8-byte USB SETUP packet for a 90-byte Razer HID Feature SET_REPORT using default wIndex.
#[allow(dead_code)]
pub const fn set_report_setup_bytes() -> [u8; 8] {
    set_report_setup_bytes_with_index(SET_REPORT_W_INDEX)
}

/// Raw 8-byte USB SETUP packet for a 90-byte Razer HID Feature SET_REPORT with configurable wIndex.
pub const fn set_report_setup_bytes_with_index(w_index: u16) -> [u8; 8] {
    let w_val = SET_REPORT_W_VALUE.to_le_bytes();
    let w_idx = w_index.to_le_bytes();
    let w_len = (RAZER_REPORT_LEN as u16).to_le_bytes();
    [
        SET_REPORT_BM_REQUEST_TYPE,
        SET_REPORT_B_REQUEST,
        w_val[0],
        w_val[1],
        w_idx[0],
        w_idx[1],
        w_len[0],
        w_len[1],
    ]
}

/// Compute the Razer 90-byte report XOR checksum over bytes `2..=87`.
#[inline]
pub fn compute_checksum(packet: &[u8; RAZER_REPORT_LEN]) -> u8 {
    let mut crc = 0u8;
    let mut i = 2;
    while i < 88 {
        crc ^= packet[i];
        i += 1;
    }
    crc
}

/// Frame a generic 90-byte Razer HID command packet with XOR checksum at byte 88.
pub fn build_razer_packet(
    command_class: u8,
    command_id: u8,
    data_size: u8,
    args: &[u8],
) -> [u8; RAZER_REPORT_LEN] {
    let mut pkt = [0u8; RAZER_REPORT_LEN];
    pkt[0] = 0x00; // Status: request
    pkt[1] = RAZER_TRANSACTION_ID;
    pkt[2] = 0x00; // Remaining packets MSB
    pkt[3] = 0x00; // Remaining packets LSB
    pkt[4] = 0x00; // Protocol type
    pkt[5] = data_size;
    pkt[6] = command_class;
    pkt[7] = command_id;

    let copy_len = args.len().min(80);
    pkt[8..8 + copy_len].copy_from_slice(&args[..copy_len]);
    pkt[88] = compute_checksum(&pkt);
    pkt[89] = 0x00;
    pkt
}

/// Build the initialization packet setting device mode (0x0F, 0x02) to Normal (0x00).
pub fn build_init_normal_mode() -> [u8; RAZER_REPORT_LEN] {
    build_razer_packet(
        CMD_CLASS_EXTENDED_MATRIX,
        CMD_ID_DEVICE_MODE,
        0x02,
        &[DEVICE_MODE_NORMAL, 0x00],
    )
}

/// Build the extended matrix custom-frame effect activation packet (0x0F, 0x02 -> 0x08).
pub fn build_enable_custom_frame() -> [u8; RAZER_REPORT_LEN] {
    build_razer_packet(
        CMD_CLASS_EXTENDED_MATRIX,
        CMD_ID_DEVICE_MODE,
        0x03,
        &[0x00, 0x00, EFFECT_CUSTOM_FRAME],
    )
}

/// Build the extended matrix effect-off packet (0x0F, 0x02 -> 0x00) in volatile storage.
pub fn build_disable_custom_frame() -> [u8; RAZER_REPORT_LEN] {
    build_razer_packet(
        CMD_CLASS_EXTENDED_MATRIX,
        CMD_ID_DEVICE_MODE,
        0x03,
        &[0x00, 0x00, EFFECT_NONE],
    )
}

/// Build a 90-byte Razer extended matrix custom frame packet (0x0F, 0x03) for a single row (0..=5).
///
/// Columns `0..=21` are packed as 22 contiguous `(R, G, B)` triples starting at `packet[13]`.
pub fn build_custom_frame_row(row: u8, cols: &[[u8; 3]; MATRIX_COLS]) -> [u8; RAZER_REPORT_LEN] {
    debug_assert!((row as usize) < MATRIX_ROWS);

    let mut args = [0u8; 5 + MATRIX_COLS * 3];
    args[0] = 0x00; // Variable storage: volatile (no flash wear)
    args[1] = 0x00; // LED ID
    args[2] = row;
    args[3] = 0; // start_col
    args[4] = (MATRIX_COLS - 1) as u8; // stop_col = 21

    let mut offset = 5;
    for rgb in cols.iter() {
        args[offset] = rgb[0];
        args[offset + 1] = rgb[1];
        args[offset + 2] = rgb[2];
        offset += 3;
    }

    build_razer_packet(
        CMD_CLASS_EXTENDED_MATRIX,
        CMD_ID_CUSTOM_FRAME,
        args.len() as u8, // 5 + 66 = 71 (0x47)
        &args,
    )
}

/// Map a USB HID modifier bit index (`0..=7`) to `(row, col)` in the 6x22 Huntsman matrix.
///
/// Bit layout matches USB HID Boot Keyboard report byte 0:
/// - 0: Left Ctrl, 1: Left Shift, 2: Left Alt, 3: Left GUI
/// - 4: Right Ctrl, 5: Right Shift, 6: Right Alt, 7: Right GUI
pub const fn modifier_bit_to_coord(bit: u8) -> Option<(u8, u8)> {
    match bit {
        0 => Some((5, 1)),  // Left Ctrl
        1 => Some((4, 1)),  // Left Shift
        2 => Some((5, 3)),  // Left Alt
        3 => Some((5, 2)),  // Left GUI
        4 => Some((5, 14)), // Right Ctrl
        5 => Some((4, 14)), // Right Shift
        6 => Some((5, 11)), // Right Alt
        7 => Some((5, 12)), // Right GUI
        _ => None,
    }
}

/// Map a standard USB HID Usage ID (Page 0x07) to `(row, col)` in the 104-key US-ANSI Huntsman matrix.
pub const fn hid_keycode_to_coord(keycode: u8) -> Option<(u8, u8)> {
    match keycode {
        // Row 0: Esc, F1-F12, PrintScreen, ScrollLock, Pause
        0x29 => Some((0, 1)),  // Esc
        0x3A => Some((0, 3)),  // F1
        0x3B => Some((0, 4)),  // F2
        0x3C => Some((0, 5)),  // F3
        0x3D => Some((0, 6)),  // F4
        0x3E => Some((0, 7)),  // F5
        0x3F => Some((0, 8)),  // F6
        0x40 => Some((0, 9)),  // F7
        0x41 => Some((0, 10)), // F8
        0x42 => Some((0, 11)), // F9
        0x43 => Some((0, 12)), // F10
        0x44 => Some((0, 13)), // F11
        0x45 => Some((0, 14)), // F12
        0x46 => Some((0, 15)), // PrintScreen
        0x47 => Some((0, 16)), // ScrollLock
        0x48 => Some((0, 17)), // Pause

        // Row 1: `~, 1-0, -, =, Backspace, Insert, Home, PageUp, NumLock, KP /, KP *, KP -
        0x35 => Some((1, 1)),  // Grave / Tilde
        0x1E => Some((1, 2)),  // 1
        0x1F => Some((1, 3)),  // 2
        0x20 => Some((1, 4)),  // 3
        0x21 => Some((1, 5)),  // 4
        0x22 => Some((1, 6)),  // 5
        0x23 => Some((1, 7)),  // 6
        0x24 => Some((1, 8)),  // 7
        0x25 => Some((1, 9)),  // 8
        0x26 => Some((1, 10)), // 9
        0x27 => Some((1, 11)), // 0
        0x2D => Some((1, 12)), // -
        0x2E => Some((1, 13)), // =
        0x2A => Some((1, 14)), // Backspace
        0x49 => Some((1, 15)), // Insert
        0x4A => Some((1, 16)), // Home
        0x4B => Some((1, 17)), // PageUp
        0x53 => Some((1, 18)), // NumLock
        0x54 => Some((1, 19)), // KP /
        0x55 => Some((1, 20)), // KP *
        0x56 => Some((1, 21)), // KP -

        // Row 2: Tab, Q-P, [, ], \, Delete, End, PageDown, KP 7-9, KP +
        0x2B => Some((2, 1)),  // Tab
        0x14 => Some((2, 2)),  // Q
        0x1A => Some((2, 3)),  // W
        0x08 => Some((2, 4)),  // E
        0x15 => Some((2, 5)),  // R
        0x17 => Some((2, 6)),  // T
        0x1C => Some((2, 7)),  // Y
        0x18 => Some((2, 8)),  // U
        0x0C => Some((2, 9)),  // I
        0x12 => Some((2, 10)), // O
        0x13 => Some((2, 11)), // P
        0x2F => Some((2, 12)), // [
        0x30 => Some((2, 13)), // ]
        0x31 => Some((2, 14)), // Backslash
        0x4C => Some((2, 15)), // Delete
        0x4D => Some((2, 16)), // End
        0x4E => Some((2, 17)), // PageDown
        0x5F => Some((2, 18)), // KP 7
        0x60 => Some((2, 19)), // KP 8
        0x61 => Some((2, 20)), // KP 9
        0x57 => Some((2, 21)), // KP +

        // Row 3: CapsLock, A-L, ;, ', Enter, KP 4-6
        0x39 => Some((3, 1)),  // CapsLock
        0x04 => Some((3, 2)),  // A
        0x16 => Some((3, 3)),  // S
        0x07 => Some((3, 4)),  // D
        0x09 => Some((3, 5)),  // F
        0x0A => Some((3, 6)),  // G
        0x0B => Some((3, 7)),  // H
        0x0D => Some((3, 8)),  // J
        0x0E => Some((3, 9)),  // K
        0x0F => Some((3, 10)), // L
        0x33 => Some((3, 11)), // ;
        0x34 => Some((3, 12)), // '
        0x28 => Some((3, 14)), // Enter
        0x5C => Some((3, 18)), // KP 4
        0x5D => Some((3, 19)), // KP 5
        0x5E => Some((3, 20)), // KP 6

        // Row 4: LShift, Z-M, ,, ., /, RShift, Up, KP 1-3, KP Enter
        0xE1 => Some((4, 1)),  // Left Shift
        0x1D => Some((4, 3)),  // Z
        0x1B => Some((4, 4)),  // X
        0x06 => Some((4, 5)),  // C
        0x19 => Some((4, 6)),  // V
        0x05 => Some((4, 7)),  // B
        0x11 => Some((4, 8)),  // N
        0x10 => Some((4, 9)),  // M
        0x36 => Some((4, 10)), // ,
        0x37 => Some((4, 11)), // .
        0x38 => Some((4, 12)), // /
        0xE5 => Some((4, 14)), // Right Shift
        0x52 => Some((4, 16)), // Up Arrow
        0x59 => Some((4, 18)), // KP 1
        0x5A => Some((4, 19)), // KP 2
        0x5B => Some((4, 20)), // KP 3
        0x58 => Some((4, 21)), // KP Enter

        // Row 5: LCtrl, LGUI, LAlt, Space, RAlt, RGUI, Menu, RCtrl, Left, Down, Right, KP 0, KP .
        0xE0 => Some((5, 1)),  // Left Ctrl
        0xE3 => Some((5, 2)),  // Left GUI
        0xE2 => Some((5, 3)),  // Left Alt
        0x2C => Some((5, 7)),  // Space
        0xE6 => Some((5, 11)), // Right Alt
        0xE7 => Some((5, 12)), // Right GUI
        0x65 => Some((5, 13)), // Application / Menu
        0xE4 => Some((5, 14)), // Right Ctrl
        0x50 => Some((5, 15)), // Left Arrow
        0x51 => Some((5, 16)), // Down Arrow
        0x4F => Some((5, 17)), // Right Arrow
        0x62 => Some((5, 19)), // KP 0
        0x63 => Some((5, 20)), // KP .

        _ => None,
    }
}
