//! USB HID Consumer Control (multimedia keys) descriptor and host report parser.

use embassy_usb_driver::{Direction as UsbDirection, EndpointAddress, EndpointInfo, EndpointType};

/// Standard USB HID Consumer Control report descriptor (2-byte LE 16-bit usage code).
///
/// Covers all standard multimedia usages (`0x0000..=0x03FF`), including Volume Up (`0x00E9`),
/// Volume Down (`0x00EA`), Mute (`0x00E2`), Play/Pause (`0x00CD`), Next (`0x00B5`), Prev (`0x00B6`),
/// and Stop (`0x00B7`). `0x0000` indicates all media keys released.
pub const CONSUMER_REPORT_DESC: &[u8] = &[
    0x05, 0x0C, // Usage Page (Consumer)
    0x09, 0x01, // Usage (Consumer Control)
    0xA1, 0x01, // Collection (Application)
    0x15, 0x00, //   Logical Minimum (0)
    0x26, 0xFF, 0x03, // Logical Maximum (0x03FF)
    0x19, 0x00, //   Usage Minimum (0)
    0x2A, 0xFF, 0x03, // Usage Maximum (0x03FF)
    0x75, 0x10, //   Report Size (16)
    0x95, 0x01, //   Report Count (1)
    0x81, 0x00, //   Input (Data, Array, Absolute)
    0xC0, // End Collection
];

/// An extra HID interface (other than the boot keyboard) with an Interrupt IN endpoint.
#[derive(Clone, Copy, Debug)]
pub struct ExtraHidInterface {
    pub iface_num: u8,
    pub ep: EndpointInfo,
}

/// Describes how to extract a 16-bit Consumer Control usage from a host HID report.
#[derive(Clone, Copy, Debug)]
pub struct ConsumerReportSpec {
    pub report_id: Option<u8>,
    /// Bit offset of the consumer field within the report payload (after the Report ID byte, if any).
    pub bit_offset: u16,
    pub report_size: u8,
    pub report_count: u8,
    pub is_variable: bool,
    /// For variable (1-bit-per-key) reports, maps bit index `i` to Consumer usage `usages[i]`.
    pub var_usages: [u16; 16],
}

impl ConsumerReportSpec {
    /// Extract a 2-byte LE Consumer usage `[lo, hi]` from a raw interrupt IN packet, if applicable.
    ///
    /// Returns `None` if the packet belongs to a different Report ID or is too short.
    pub fn extract_usage(&self, pkt: &[u8]) -> Option<[u8; 2]> {
        let payload = if let Some(rid) = self.report_id {
            if pkt.first().copied() != Some(rid) {
                return None;
            }
            &pkt[1..]
        } else {
            pkt
        };

        if !self.is_variable {
            let byte_off = (self.bit_offset / 8) as usize;
            if self.report_size == 16 && self.bit_offset % 8 == 0 && payload.len() >= byte_off + 2 {
                return Some([payload[byte_off], payload[byte_off + 1]]);
            }
            if self.report_size == 8 && self.bit_offset % 8 == 0 && payload.len() >= byte_off + 1 {
                return Some([payload[byte_off], 0]);
            }
            return None;
        }

        // Variable bitmap: find the first set bit and map it to its Consumer usage.
        let count = (self.report_count as usize).min(16);
        for i in 0..count {
            let bit = self.bit_offset as usize + i;
            let byte_idx = bit / 8;
            let bit_idx = bit % 8;
            if let Some(&b) = payload.get(byte_idx) {
                if (b & (1 << bit_idx)) != 0 {
                    let usage = self.var_usages[i];
                    if usage != 0 {
                        return Some(usage.to_le_bytes());
                    }
                }
            }
        }
        Some([0, 0])
    }
}

/// Scan a USB configuration descriptor for all HID interfaces other than `skip_iface`
/// that expose an Interrupt IN endpoint.
pub fn find_extra_hid_interfaces(cfg_desc: &[u8], skip_iface: u8) -> ([Option<ExtraHidInterface>; 4], usize) {
    let mut out = [None; 4];
    let mut count = 0usize;
    let mut current_hid_iface: Option<u8> = None;

    let mut i = 0usize;
    while i + 2 <= cfg_desc.len() {
        let len = cfg_desc[i] as usize;
        if len < 2 || i + len > cfg_desc.len() {
            break;
        }
        let dtype = cfg_desc[i + 1];
        if dtype == 4 && len >= 9 {
            // Interface descriptor
            let iface_num = cfg_desc[i + 2];
            let alt_setting = cfg_desc[i + 3];
            let iface_class = cfg_desc[i + 5];
            if alt_setting == 0 && iface_class == 0x03 && iface_num != skip_iface {
                current_hid_iface = Some(iface_num);
            } else {
                current_hid_iface = None;
            }
        } else if dtype == 5 && len >= 7 {
            // Endpoint descriptor
            if let Some(iface_num) = current_hid_iface {
                let ep_addr = cfg_desc[i + 2];
                let attrs = cfg_desc[i + 3];
                let mps = u16::from_le_bytes([cfg_desc[i + 4], cfg_desc[i + 5]]);
                let interval = cfg_desc[i + 6];
                if (ep_addr & 0x80) != 0 && (attrs & 0x03) == 0x03 && count < out.len() {
                    out[count] = Some(ExtraHidInterface {
                        iface_num,
                        ep: EndpointInfo {
                            addr: EndpointAddress::from_parts((ep_addr & 0x0F) as usize, UsbDirection::In),
                            ep_type: EndpointType::Interrupt,
                            max_packet_size: mps,
                            interval_ms: interval,
                        },
                    });
                    count += 1;
                    // Only take the first Interrupt IN endpoint per interface.
                    current_hid_iface = None;
                }
            }
        }
        i += len;
    }

    (out, count)
}

/// Parse a HID Report Descriptor to locate the first Consumer Control (Usage Page `0x0C`) Input item.
pub fn parse_consumer_report_spec(desc: &[u8]) -> Option<ConsumerReportSpec> {
    let mut usage_page: u32 = 0;
    let mut report_id: Option<u8> = None;
    let mut report_size: u32 = 0;
    let mut report_count: u32 = 0;
    let mut usage_min: u32 = 0;
    let mut usage_max: u32 = 0;
    let mut local_usages = [0u16; 16];
    let mut local_usage_len = 0usize;

    // Track bit offset per Report ID (0 = no Report ID, 1..=255 = Report ID).
    // Only track up to 16 distinct report IDs to keep stack usage tiny.
    let mut rid_keys = [0u8; 16];
    let mut rid_bits = [0u16; 16];
    let mut rid_count = 0usize;

    let mut pos = 0usize;
    while pos < desc.len() {
        let b0 = desc[pos];
        pos += 1;
        if b0 == 0xFE {
            // Long item
            if pos + 2 > desc.len() {
                break;
            }
            let data_len = desc[pos] as usize;
            pos += 2 + data_len;
            continue;
        }

        let size = match b0 & 0x03 {
            0 => 0usize,
            1 => 1usize,
            2 => 2usize,
            _ => 4usize,
        };
        if pos + size > desc.len() {
            break;
        }
        let mut val: u32 = 0;
        for j in 0..size {
            val |= (desc[pos + j] as u32) << (8 * j);
        }
        pos += size;

        let tag_type = b0 & 0xFC;
        match tag_type {
            // Global items
            0x04 => usage_page = val,
            0x74 => report_size = val,
            0x84 => report_id = Some(val as u8),
            0x94 => report_count = val,
            // Local items
            0x08 => {
                if local_usage_len < local_usages.len() {
                    local_usages[local_usage_len] = val as u16;
                    local_usage_len += 1;
                }
            }
            0x18 => usage_min = val,
            0x28 => usage_max = val,
            // Main items
            0x80 => {
                // Input
                let rid_key = report_id.unwrap_or(0);
                let slot = if let Some(idx) = rid_keys[..rid_count].iter().position(|&k| k == rid_key) {
                    idx
                } else if rid_count < rid_keys.len() {
                    let idx = rid_count;
                    rid_keys[idx] = rid_key;
                    rid_bits[idx] = 0;
                    rid_count += 1;
                    idx
                } else {
                    0
                };
                let cur_bit_offset = rid_bits[slot];
                let field_bits = (report_size * report_count) as u16;
                rid_bits[slot] = cur_bit_offset.saturating_add(field_bits);

                let is_const = (val & 0x01) != 0;
                let is_var = (val & 0x02) != 0;
                if usage_page == 0x0C && !is_const && report_size > 0 && report_count > 0 {
                    let mut var_usages = [0u16; 16];
                    if is_var {
                        if local_usage_len > 0 {
                            for (idx, u) in local_usages[..local_usage_len].iter().enumerate() {
                                if idx < 16 {
                                    var_usages[idx] = *u;
                                }
                            }
                        } else if usage_max >= usage_min {
                            for idx in 0..(report_count as usize).min(16) {
                                let u = usage_min + idx as u32;
                                if u <= usage_max {
                                    var_usages[idx] = u as u16;
                                }
                            }
                        }
                    }
                    return Some(ConsumerReportSpec {
                        report_id,
                        bit_offset: cur_bit_offset,
                        report_size: report_size as u8,
                        report_count: report_count as u8,
                        is_variable: is_var,
                        var_usages,
                    });
                }

                // Clear local state after Main item.
                local_usage_len = 0;
                usage_min = 0;
                usage_max = 0;
            }
            0x90 | 0xB0 | 0xA0 | 0xC0 => {
                // Output / Feature / Collection / End Collection: clear local state.
                local_usage_len = 0;
                usage_min = 0;
                usage_max = 0;
            }
            _ => {}
        }
    }

    None
}
