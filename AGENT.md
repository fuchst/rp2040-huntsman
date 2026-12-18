# Agent Guide — `rp2040-huntsman`

Rust `#![no_std]` RP2040 firmware acting as a USB HID proxy + reactive RGB matrix controller for a **Razer Huntsman** (`1532:0227`), exposing DFU 1.1 (`2e8a:4226`) and a CDC-ACM serial CLI (`/dev/ttyACM0`).

## Build & Package

Host environments may not have `cortex-m` targets or network access. Build offline inside the local Podman image (`localhost/razer-rp2040-rust:latest`, which does not include `git`) using the cached crate registry at `target/.cargo-registry`:

```bash
FW_VER=$(git describe --tags --always --dirty)
podman run --rm --network=none -e FW_VERSION="$FW_VER" \
  -v "$(pwd)":/workspace \
  -v "$(pwd)"/target/.cargo-registry:/usr/local/cargo/registry \
  -w /workspace localhost/razer-rp2040-rust:latest \
  cargo build --release --offline
python3 scripts/package_fw.py
```

Outputs:
- `target/app.bin` — application image with 16-byte DFU 1.1 suffix (`2e8a:4226`, CRC-32) for `dfu-util`
- `target/initial.uf2` — combined bootloader + app UF2 image for initial flashing

Do not create extra Podman volumes or delete `target/.cargo-registry`. Do not run `dfu-suffix -c` repeatedly after `package_fw.py`.

## Project Layout

- `src/main.rs` — dual-core Embassy executor, USB device (`HID`, `Media`, `CDC`, `DFU`), PIO-USB host loop, `ProxyUsbHandler`, `rgb_effect_task`, `hid_forward_task`, `media_forward_task`, and CDC command parser
- `src/config.rs` — `EffectConfig`, flash persistence (`CONFIG_OFFSET`), validation, and human-friendly unit conversions (`flash_ms`, `ripple_ms`, `speed`, `width`)
- `src/effect.rs` — `ReactiveMatrix` effect engine (60 FPS–normalized timing, `ripple_falloff`, held-key flash, exact bitwise `isqrt_u32`)
- `src/razer_protocol.rs` — Razer `0x0F` extended matrix packets (`DEVICE_MODE_NORMAL`, `EFFECT_CUSTOM_FRAME`, `EFFECT_NONE`)
- `src/hid_consumer.rs` — HID Consumer Control (multimedia key) report descriptor parsing
- `src/ram_flash.rs` — flash helpers
- `bootloader/` — A/B bank DFU bootloader
- `build.rs` — injects `FW_VERSION` into the build (from env `FW_VERSION`)
- `scripts/package_fw.py` — packages `target/initial.uf2` and DFU-suffixed `target/app.bin`

## Hardware & Protocol Invariants

Keep these intact when modifying the firmware:

1. **Stay in `DEVICE_MODE_NORMAL` (`0x00`) with volatile storage (`args[0] = 0x00`)**:
   - Do **not** switch to `DEVICE_MODE_DRIVER` (`0x03`); it latched state on the Huntsman that broke the Enter key until `0x00` was re-sent.
   - Volatile writes avoid flash wear and preserve the keyboard's standalone onboard profile when plugged directly into a PC.
2. **Pause `CUSTOM_FRAME` while `Fn` is held (+ 150 ms cooldown)**:
   - On the Huntsman, `Fn` emits Report ID `0x04` on `ep=0x82` (`media_if=1`), and Consumer Control media keys emit Report ID `0x02` on the same endpoint.
   - Sending `CUSTOM_FRAME` while `Fn` is held collides with `Fn + Brightness Down` and wedges the keyboard's USB stack.
3. **Instant LED blanking vs. `EFFECT_NONE`**:
   - Switching to `EFFECT_NONE` (`0x00`) triggers the Huntsman's onboard ~1 s fade-out (used on PC suspend/disconnect).
   - User blanking (`USER_LEDS_OFF` via `Fn` × 3 within 1.2 s or CDC `rgb off`) writes an all-zero `BLACK_FRAME` via `CUSTOM_FRAME` so LEDs snap off immediately.
   - Only wake blanked LEDs on actual **key-press** reports (`report_buf[0] != 0 || report_buf[2..8].iter().any(|&k| k > 0x03)` or media `usage != [0, 0]` or `Fn` press), never on release reports.
   - `ProxyUsbHandler` clears `USER_LEDS_OFF` on USB suspend, reset, disable, or deconfiguration so LEDs turn back on when the PC wakes/boots.
4. **Idle/changed-row diffing & bus-reset recovery**:
   - Skip redundant frames and unchanged rows to minimize USB control traffic.
   - Auto-reset the PIO-USB host bus if the keyboard stops replying to IN tokens (250+ `norep` with 0 `ack`/`nak`).
5. **RP2040 / `embassy-rp` 0.10.0 quirks**:
   - `Bus::remote_wakeup()` returns `Err(Unsupported)` and `embassy_rp::pac` is private; remote wakeup drives `USBCTRL_REGS.SIE_CTRL.RESUME` (bit 12) directly via the atomic SET alias `0x5011_204C`.
   - `thumbv6m-none-eabi` lacks `AtomicU32::fetch_add`; use `load`/`store`.

## Versioning & Workflow

- **Tagging**: CalVer `YY.MM.MICRO` (e.g. `26.12.1`). `FW_VERSION` in the CDC `version` command comes from `git describe --tags --always --dirty`.
- **Commits**: Do not commit changes until tested on hardware or explicitly requested.
- **Keep `hw/` untracked** unless asked to commit it.
