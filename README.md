# Razer Huntsman Inline RP2040 Proxy & Live DFU

Zero-host-software RP2040 inline USB HID proxy, 60 FPS reactive RGB controller, and live A/B DFU updater for the **Razer Huntsman (`1532:0227` / `1532:0226`)**.

## Hardware Wiring

See [docs/schematic.svg](docs/schematic.svg).

- **BOM**: Raspberry Pi Pico (RP2040), USB-A female breakout/socket, 2x `22–33 Ω` resistors, 2x `15 kΩ` resistors.
- **Host PC**: Onboard Micro-USB on the Pico.

```text
Pico Pin 40 (VBUS) ───────────────────────── USB-A Pin 1 (5V / Red)

Pico Pin 20 (GP15) ──[ 22–33 Ω ]──┬───────── USB-A Pin 3 (D+ / Green)
                                  │
                               [ 15 kΩ ]
                                  │
Pico Pin 19 (GP14) ──[ 22–33 Ω ]──┼──┬────── USB-A Pin 2 (D- / White)
                                  │  │
                                  │ [ 15 kΩ ]
                                  │  │
Pico Pin 18 (GND)  ───────────────┴──┴────── USB-A Pin 4 (GND / Black)
```

> If testing without external `15 kΩ` pull-downs, switch `Pulldown::External` to `Pulldown::Internal` in `src/main.rs` (external resistors are recommended for reliable Full-Speed detection).

---

## Flash Partition Map (2 MiB QSPI)

| Region | Address Range | Size | Purpose |
| :--- | :--- | :--- | :--- |
| `BOOTLOADER` | `0x10000000..0x10006000` | 24 KB | `.boot2` + `embassy-boot-rp` |
| `BOOTLOADER_STATE` | `0x10006000..0x10008000` | 8 KB | Swap/revert/boot confirmation metadata |
| `ACTIVE` (`FLASH`) | `0x10008000..0x100F8000` | 960 KB | Running application bank |
| `DFU` | `0x100F8000..0x101E9000` | 964 KB | Staging bank (+4 KB swap sector) |
| `CONFIG` | `0x101E9000..0x101EA000` | 4 KB | Persistent effect settings (kept across A/B updates) |

---

## Prerequisites & Build

Requires `thumbv6m-none-eabi` (or build inside a container with `podman`), `python3` (for UF2/`.bin` packaging), and `dfu-util` (for live updates).

```bash
# 1. Build bootloader and main dual-bank application
(cd bootloader && cargo build --release)
cargo build --release

# 2. Package target/initial.uf2 (BOOTSEL) and target/app.bin (DFU)
python3 scripts/package_fw.py
```

*(If using Podman with `rust:slim` + `thumbv6m-none-eabi`, mount the repo at `/workspace` and run the two `cargo` commands inside the container.)*

---

## Initial Flashing (One-Time UF2 Drag-and-Drop)

Hold **BOOTSEL**, plug the Pico into your PC, and copy `target/initial.uf2` onto the `RPI-RP2` drive. It flashes both the bootloader (`0x10000000`) and initial active bank (`0x10008000`) in one step.

*(Optional SWD alternative: `probe-rs download --chip RP2040` for both ELFs, then `probe-rs reset --chip RP2040`.)*

---

## Live A/B Firmware Updates (`dfu-util`)

Once running, the Pico enumerates as a composite USB device (`2e8a:4226`: Boot HID Keyboard + USB DFU 1.1 + CDC-ACM Serial). You can flash updates to the inactive bank without rebooting to BOOTSEL:

```bash
cargo build --release
python3 scripts/package_fw.py
sudo dfu-util -d 2e8a:4226 -D target/app.bin
```

1. `embassy-usb-dfu` streams 256 B chunks into the inactive `DFU` bank while HID key forwarding continues.
2. Each 4 KB flash sector erase pauses QSPI XIP and Core 1 for ~45 ms, so PIO-USB `1 ms` `SOF` keep-alives stop (> USB 2.0 `3 ms` suspend window) and the keyboard LEDs will briefly flicker during upload.
3. On completion, `embassy-boot` marks `SWAP_MAGIC`, returns `dfuIDLE` cleanly to `dfu-util`, and reboots after `100 ms`.
4. `embassy-boot-rp` swaps `DFU` into `ACTIVE` (~100 ms) and boots under an 8 s hardware watchdog.
5. **Automatic Rollback**: If the new image crashes or hangs before calling `boot_updater.mark_booted()`, the watchdog resets the RP2040 and the bootloader reverts to the previous working bank.

---

## Onboard LED (`GP25`) Status Codes

- **Slow 1 Hz blink**: Pico running, waiting for keyboard attach on `GP15`/`GP14`.
- **Double-flash / sec**: USB attach seen, enumeration or HID interface failed (run `status` over CDC).
- **Fast 5 Hz blink**: Keyboard enumerated and HID polling active.

---

## Live Config & Diagnostics (USB Serial / CDC-ACM)

Connect to `/dev/ttyACM0` (Linux) or `COMx` (Windows) with e.g. `picocom /dev/ttyACM0` or `tio /dev/ttyACM0` to inspect USB host diagnostics or tune colors and wave physics live without reflashing. Invalid values are rejected before applying.

### Effect Settings

| Key | Default | Valid Range | Format / Units | Meaning |
| :--- | :--- | :--- | :--- | :--- |
| `base` | `0,45,0` | `0..=255` × 3 | `R,G,B` or `#RRGGBB` | Idle background color of all keys |
| `flash` | `255,85,0` | `0..=255` × 3 | `R,G,B` or `#RRGGBB` | Immediate color on pressed key |
| `ripple` | `110,35,0` | `0..=255` × 3 | `R,G,B` or `#RRGGBB` | Peak color of the expanding radial wave |
| `flash_decay` | `989` | `500..=1020` | `N / 1024` per frame | Pressed-key brightness multiplier each frame (higher = slower fade) |
| `ripple_decay` | `990` | `500..=1020` | `N / 1024` per frame | Wave intensity multiplier each frame (higher = travels farther) |
| `ripple_speed` | `16` | `16..=1024` | `Q8` keys/frame (`N/256`) | Wave expansion speed (`16` = `0.0625` keys/frame = `3.75` keys/s at `60` FPS ref) |
| `ripple_band` | `480` | `64..=2048` | `Q8` keys (`N/256`) | Wavefront half-width (`480` ≈ `1.88` keys wide on each side) |
| `ripple_falloff` | `smooth` | `smooth`, `linear`, `gamma` | Curve | Wavefront falloff (`smoothstep`, linear triangle, or perceptual gamma) |
| `fps` | `10` | `10..=120` | Hz | Simulation and RGB matrix refresh rate |
| `led` | `status` | `off`, `on`, `status` | Mode | Onboard LED (`GP25`): force off, force on, or status blink |

### Serial CLI Commands

```text
status                        # compact USB host, HID/media/RGB summary
debug                         # full USB pins, endpoints, and wire-level counters
version                       # print firmware version (git describe --always --dirty)
show                          # print all active effect parameters
set <key> <val>               # or <key>=<val>; live-preview immediately (e.g. set ripple_speed 48)
led [<off|on|status>]         # get or set onboard LED mode (also via 'set led <mode>')
rgb [<on|off|toggle>]         # get or set keyboard RGB LEDs (or tap Fn 3x to turn off; next keypress wakes)
led_timer [<0|Ns|Nm|Nh>]      # idle timeout to turn off keyboard LEDs (0 disables; max 24h; resets on input)
text [<msg|stop>]             # scroll text right-to-left on 4x10 alpha block (or tap Fn 4x for WOLOLO)
pins [<dm>,<dp>]              # get or set USB host D-,D+ GPIOs (0..=22, adjacent); saves & reboots immediately
save                          # persist active settings to CONFIG flash (0x101E9000, survives DFU)
reset                         # restore effect defaults in RAM (keeps pins; run 'save' to persist)
test                          # trigger a synthetic ripple from key coordinate (2, 7)
help                          # list commands and valid ranges
```

### Example Tuning Session

```text
set base #002010
set flash 255,100,0
set ripple #6e2300
set ripple_speed 48
set ripple_decay 990
save
```
