# Implementation Plan: `uno-lcd-relay` — Pure-Rust ATmega328P UART-to-1602-LCD Firmware

> **Final display decision (implemented):** the horizontal ticker and vertical
> running scroll were both dropped after hardware testing. Messages with more
> than two wrapped lines use a **stepped line reader**: show lines `(n, n+1)`
> for 3 s, then advance one line with overlap, looping. Hard wrap at 16 columns,
> up to 16 lines. See `README.md` for current behavior.

## 1. Executive Summary & System Architecture

This document specifies a standalone bare-metal Rust firmware repository (`uno-lcd-relay`) targeting an **Arduino Uno R3-compatible board (ATmega328P, 16 MHz, 32 KB Flash, 2 KB SRAM, 1 KB EEPROM, 5 V logic)**. The Uno operates strictly as a **display-only receiver**: an ESP8266 (`esp8266-rs`) acts solely as a Wi-Fi-to-UART bridge—accepting text over Wi-Fi via `HTTP POST /relay` (postcard `Envelope` from the TUI or raw text from `curl`) and emitting framed `57600 8N1` payloads (`COBS(payload || CRC16-XMODEM LE) || 0x00`) over UART—which the Uno decodes and renders onto a **16-pin 16×2 HD44780 (1602) character LCD** in **4-bit parallel mode**.

```text
Wi-Fi (TUI postcard / curl raw text)
        │  HTTP POST /relay (≤256 B)
        ▼
┌───────────────────────────────┐  3.3 V UART TX (57600 8N1)   ┌──────────────────────────────────┐
│     ESP8266 (esp8266-rs)      │ ── UART1 GPIO2 (preferred) ─►│   Arduino Uno R3 (ATmega328P)    │
│   Wi-Fi-to-UART Bridge Only   │    (or UART0 GPIO1)          │   Display-Only Receiver          │
│   Own 3.3 V ≥500 mA Supply    │  [Flash-Isolate Jumper +     │   USART0 RX (PD0) + RX ISR       │
│   COBS(payload||CRC16)||0x00  │   Diode / Level Shifter]     │   In-Place COBS/CRC + Postcard   │
└──────────────┬────────────────┘ ──────── Common GND ──────── │   HD44780 4-Bit Parallel Driver  │
               │                                               │   32 B Shadow Buffer (2×16 rows) │
          Common GND                                           └────────────────┬─────────────────┘
                                                                                │ 5 V logic + 5 V rail
                                                                                │ (RS, E, D4–D7; RW=GND)
                                                                                ▼
                                                               ┌──────────────────────────────────┐
                                                               │   16-Pin 1602 HD44780 16×2 LCD   │
                                                               │   10 kΩ VO pot, opt. 220 Ω BL    │
                                                               └──────────────────────────────────┘
```

### Key Architectural Decisions

| Area | Decision | Rationale |
|---|---|---|
| **Language / Toolchain** | Pure Rust (`avr-none`, `-C target-cpu=atmega328p`, pinned nightly + `-Z build-std=core`, `avr-gcc` linker, `ravedude`/`avrdude`) | Official upstream Tier 3 target; no custom `rustc` fork required. |
| **HAL / PAC** | `avr-hal` (`arduino-hal` / `atmega-hal` pinned git rev) + `avr-device` (`0.9.x`) + `embedded-hal` `1.0` | Active ecosystem with `embedded-hal 1.0` support; direct register access for `USART_RX` ISR. |
| **System Roles** | ESP8266 is a Wi-Fi-to-UART bridge only; Uno is a display-only receiver (no return link); Uno flashed over USB via Optiboot | Keeps firmware simple and unidirectional; isolate ESP TX on `PD0` with a jumper/switch during USB flashing. |
| **UART Link** | Hardware **USART0 RX (`PD0`)** at `57600 8N1` (`U2X0=1, UBRR0=34`, `-0.79%` error) + `USART_RX` ISR ring buffer; **no software UART** | Rock-solid 57600 reception even during LCD delays; ESP UART1 TX (`GPIO2`) preferred (UART0 also tolerated). |
| **LCD Interface & Power** | 16-pin 1602 in **4-bit parallel mode only** (`RS`, `E`, `D4–D7`; `RW` tied to `GND`), powered from Uno 5 V rail (~2 mA logic + ~10–20 mA backlight) | No I2C backpack and no 74HC595 needed; fast ~1.6 ms full refresh; 100% host-testable via `LcdBus` trait. |
| **Display Layout & Scroll** | Two independent 16-char DDRAM lines (`0x00–0x0F`, `0x40–0x4F`), 32 B shadow buffer; `\n`-split + 16-col hard-wrap; **vertical running scroll** for >2 lines | Matches true HD44780 row memory; static for ≤2 lines, readable 2-line viewport advancing 1 line every ~1.5 s for longer text. |
| **Command Scope** | Display-only: `Text` & raw payloads rendered (non-printable as hex preview), `Ping` shows ~1 s status/heartbeat, `SetPin`/`SetPwm` not actuated | Eliminates remote GPIO side effects and keeps flash/SRAM footprint lean. |
| **SRAM Optimization** | In-place COBS decode in a single 264-byte frame buffer + zero-copy borrowed `EnvelopeRef<'a>` | Keeps static/main state compact inside the ATmega328P's 2,048 B SRAM. |
| **Repository Layout** | Cargo workspace with host-testable `#![no_std]` `uno-relay-core` crate + `uno-lcd-firmware` AVR binary crate | Runs `cargo test` natively on the host with golden frames from `esp8266-rs/crates/protocol`. |

---

## 2. Rust-on-AVR Toolchain Feasibility & Ecosystem Verification

### 2.1 Target & Compiler Status
- **Target triple:** `avr-none` (Tier 3 built-in target in upstream `rustc`, replacing legacy custom `.json` target specs and `avr-unknown-gnu-atmega328`).
- **CPU selection:** Because `avr-none` is generic across AVR cores, `-C target-cpu=atmega328p` is mandatory in `.cargo/config.toml`.
- **Nightly requirement:** Building `core` for a Tier 3 target requires Cargo's `-Z build-std=core` and the `rust-src` component. Pin a known-good nightly in `rust-toolchain.toml` to prevent upstream LLVM/AVR codegen regressions from breaking builds.
- **16-bit pointer caveat (`usize = u16`):** On AVR, `usize` is 16 bits. All shared protocol fields in `esp8266-rs` use explicit fixed-width types (`u8`, `u16`, `bool`, bounded strings/vecs), and `postcard` encodes sequence lengths as varints, so wire compatibility with the 32-bit ESP8266 and 64-bit host TUI is preserved as long as lengths fit in `u16` (max payload is 256 B).

### 2.2 Linker & Flashing Dependencies (Non-Rust Host Tools)
- **`avr-gcc` + `avr-libc` / `libgcc` (Required):** Upstream LLVM/Rust relies on `avr-gcc` as the linker driver and `libgcc` for AVR compiler intrinsics (such as 32-bit multiply/divide helpers not yet complete in `compiler-builtins`).
- **`avrdude` + `ravedude` (`0.3.x`):** `ravedude` acts as a Cargo runner (`cargo run`) that invokes `avrdude` to flash the Uno's Optiboot bootloader over USB (`115200` baud) and optionally opens a serial monitor.
- **Host setup options:**
  - **Debian/Ubuntu:** `sudo apt install gcc-avr avr-libc avrdude` + `cargo install ravedude`.
  - **Nix (`flake.nix`):** `pkgs.pkgsCross.avr.buildPackages.gcc` + `pkgs.avrdude` + `rust-overlay` (pinned nightly with `rust-src`) for reproducible builds.

### 2.3 Crate Ecosystem & Verification Notes

| Crate | Verified / Expected Version | Role | Verification / Uncertainty Notes |
|---|---|---|---|
| `avr-device` | `0.9.x` (crates.io) | ATmega328P PAC, register definitions, `#[avr_device::interrupt(atmega328p)]`, `interrupt::free` | Must match the exact version re-exported by `avr-hal` to avoid duplicate PAC/vector conflicts. |
| `arduino-hal` / `atmega-hal` | Git (`Rahix/avr-hal`, pinned commit) | Board/MCU HAL implementing `embedded-hal 1.0` | Not published to crates.io; consumed via `git = "https://github.com/Rahix/avr-hal", rev = "..."`. Pin `rev` + matching nightly from `avr-hal`'s CI. |
| `embedded-hal` | `1.0.x` | Standard `OutputPin`, `DelayNs` traits | Supported by current `avr-hal`. |
| `panic-halt` | `1.0.x` | Minimal panic handler (infinite loop) | Zero-bloat default; optional custom LED-blink panic handler (§2.4). |
| `serde` | `1.0.x` (`default-features = false, features = ["derive"]`) | Wire schema deserialization | Optional if falling back to the hand-rolled postcard parser (§5.2). |
| `postcard` | `1.1.x`–`1.2.x` (`default-features = false`) | Postcard decoding | **Verify flash size on `avr-none` in M1.** If `serde`+`postcard` adds >6 KB flash or hits an LLVM AVR bug on `u64` varint shifts, swap in the ~80-line hand-rolled decoder (§5.2). |

> **Items to Verify in Milestone 1:**
> 1. **Nightly + `avr-hal` rev pairing:** Pin both `rust-toolchain.toml` and `avr-hal` `rev` to a pair verified in `Rahix/avr-hal` CI.
> 2. **`avr-hal` `U2X0` baud-rate selection:** Confirm whether `57600.into_baudrate()` configures `U2X0=1, UBRR0=34` (`-0.79%` error) or `U2X0=0, UBRR0=16` (`+2.12%` error). If `avr-hal` uses `U2X0=0`, set `UCSR0A`/`UBRR0` explicitly after peripheral init.
> 3. **Workspace + `avr-none` target isolation:** Keep `target = "avr-none"` in `firmware/uno-lcd-firmware/.cargo/config.toml` (not workspace root) so `cargo test -p uno-relay-core` runs natively on the host.

### 2.4 Panic Handling & Compiler Profiles
- Configure both `[profile.dev]` and `[profile.release]` with `opt-level = "s"`, `lto = true`, `codegen-units = 1`, `panic = "abort"`. (AVR builds frequently fail to link or exceed 32 KB flash at `opt-level = 0`.)
- **Panic handler:** Default to `panic-halt`. Optionally substitute a minimal `#[panic_handler]` that disables interrupts and fast-blinks the onboard LED (`PB5` / `D13`) without pulling in `core::fmt`.

---

## 3. UART Strategy, Electrical Interfacing & Power

### 3.1 Electrical Level Shifting, Power & Flashing Isolation
- **ESP8266 Power Supply (Critical):** Power the ESP8266 from its own **dedicated 3.3 V ≥ 500 mA supply** (USB-to-3.3 V regulator on a DevKit/NodeMCU or external 3.3 V buck/LDO). **Do NOT power the ESP8266 from the Uno's 3.3 V pin** (which is rated for ~50–150 mA and browns out during Wi-Fi TX bursts). Connect **common GND** between the ESP8266 supply and the Uno.
- **ESP8266 TX (3.3 V) → Uno RX (`PD0`, 5 V):**
  - ATmega328P specifies $V_{IH(\min)} = 0.6 \times V_{CC} = 3.0\text{ V}$ at $V_{CC} = 5.0\text{ V}$. A 3.3 V CMOS output exceeds 3.0 V, so **direct bench wiring works**, though noise margin is narrow (~0.2–0.3 V, and smaller if USB $V_{CC}$ is 5.15 V).
  - **Back-powering hazard on Uno R3 `PD0`:** The Uno's USB-serial bridge (ATmega16U2 / CH340) idles `PD0` at 5 V through a 1 kΩ series resistor, which can push ~1.4 mA (or up to ~4.7 mA if the ESP8266 is unpowered) into the ESP8266 TX pin's ESD clamp diode.
  - **Recommended interface:**
    1. **Best:** A unidirectional 3.3 V → 5 V level shifter (`74AHCT125` with $\overline{OE}$ wired to a flash-isolate jumper, or a `BSS138` level-shifter module) for full 5 V noise margin and zero back-powering.
    2. **Minimal bench protection:** A small-signal Schottky diode (e.g., `BAT54` or `1N5819`, cathode to ESP TX, anode to Uno `PD0`) blocks 5 V from back-feeding the ESP while letting ESP LOW pull `PD0` to ~0.3 V (well below $V_{IL(\max)} = 1.5\text{ V}$), using the Uno's 1 kΩ idle-HIGH as pull-up.
  - **No return link:** Leave Uno TX (`PD1`) disconnected from the ESP8266 (5 V would damage the ESP). `PD1` may remain free for optional 57600-baud USB debug output to the host PC.
- **ESP8266 TX Pin:** Connect **ESP8266 UART1 TX (`GPIO2` / D4)** as the primary source—`esp8266-rs` outputs the clean 57600 8N1 relay stream there with zero 74880-baud ROM boot noise. **UART0 TX (`GPIO1`)** also works; the frame decoder tolerates and silently discards boot noise.
- **Flashing Isolation:** Because Uno `PD0` is shared with the onboard USB-serial bridge used by Optiboot (`ravedude`/`avrdude`), place a **2-pin jumper or SPST switch** in series on the ESP TX → Uno `PD0` line (or pull the jumper wire) while flashing the Uno over USB.

### 3.2 Hardware USART0 Configuration (No Software UART)
- **Hardware USART0 RX (`PD0`) only** — no software/bit-banged UART is needed.
- At `16 MHz`, setting **`U2X0 = 1`** and **`UBRR0 = 34`** yields $16{,}000{,}000 / (8 \times (34 + 1)) = 57{,}142.9\text{ bps}$ (**`-0.79%` error**, well within the ±2% UART tolerance).
- Hardware double-buffered shift reception with a `USART_RX` ISR takes ~35 cycles (~2.2 µs) per byte (~1.3% CPU load at peak 57600 burst rate), allowing HD44780 timed delays (50 µs / 2 ms) to run with interrupts enabled and zero dropped bytes.

### 3.3 Interrupt-Driven RX Ring Buffer
- **Byte arrival rate:** At `57600 8N1` (10 bits/byte), 1 byte arrives every **173.6 µs**.
- **Worst-case main-loop stall:** A full 32-character 4-bit parallel LCD update takes **~1.6 ms** (~9–10 incoming bytes).
- **Ring buffer (`RxRing<128>`):** Statically allocated 128-byte power-of-2 SPSC ring buffer (>12× margin over a full LCD redraw):
  - Fields: `buf: [u8; 128]`, `head: u8`, `tail: u8`, `overruns: u16`, `framing_errs: u16`.
  - **`USART_RX` ISR:** Read `UCSR0A` first to capture `FE0`/`DOR0` flags, read `UDR0`, store into `buf[head & 0x7F]` if `(head.wrapping_add(1) & 0x7F) != tail`, otherwise increment `overruns`. Total ISR time: **< 3 µs**.
  - **Main loop:** Drains bytes from `RxRing` into `InPlaceFrameDecoder::feed(byte)`. Single-byte `head`/`tail` reads and writes are naturally atomic on 8-bit AVR (using volatile access + compiler fence), avoiding `cli`/`sei` latency in the hot path.

---

## 4. 1602 HD44780 LCD Interfacing & Pure-Rust Driver

### 4.1 16-Pin 1602 Wiring & Power (4-Bit Parallel Only)
The 1602 LCD is driven directly in **4-bit parallel mode** (`RS`, `E`, `D4–D7`, `RW` tied to `GND`). No I2C backpack and no 74HC595 shift register are used.

- **Power budget:** Powered directly from the **Uno 5 V rail**: HD44780 logic draws **~2 mA** and the LED backlight draws **~10–20 mA** (total ~12–22 mA, well within USB/regulator limits).
- **Contrast:** Wire a **10 kΩ potentiometer** between `5 V` and `GND` with the wiper connected to `VO` (pin 3).
- **Backlight:** Connect `A` (pin 15) to `5 V` through an **optional 220 Ω current-limiting resistor** (omit only if the 1602 PCB already has a populated series resistor on R8/R9, typically 100 Ω) and `K` (pin 16) to `GND`.

| 1602 Pin | Name | Connection | ATmega328P Port | Notes |
|---|---|---|---|---|
| 1 | `VSS` | Uno `GND` | — | Logic ground |
| 2 | `VDD` | Uno `5V` | — | Logic supply (~2 mA) |
| 3 | `VO` | 10 kΩ pot wiper | — | Contrast adjust (pot ends to `5V` and `GND`) |
| 4 | `RS` | Uno `D8` | `PB0` | Register Select (`0` = command, `1` = data) |
| 5 | `RW` | Uno `GND` | — | Write-only mode (timed delays; busy flag not read) |
| 6 | `E` | Uno `D9` | `PB1` | Enable strobe (≥ 1 µs pulse) |
| 7–10 | `D0–D3` | Unconnected | — | Unused in 4-bit mode |
| 11 | `D4` | Uno `D4` | `PD4` | Data nibble bit 0 |
| 12 | `D5` | Uno `D5` | `PD5` | Data nibble bit 1 |
| 13 | `D6` | Uno `D6` | `PD6` | Data nibble bit 2 |
| 14 | `D7` | Uno `D7` | `PD7` | Data nibble bit 3 (`PD4–PD7` contiguous on `PORTD`) |
| 15 | `A` (LED+) | Uno `5V` (via opt. 220 Ω) | — | Backlight anode (~10–20 mA) |
| 16 | `K` (LED−) | Uno `GND` | — | Backlight cathode |

### 4.2 Uno R3 Pin Allocation Summary

| Uno Pin | Port | Function | Notes |
|---|---|---|---|
| `D0` | `PD0` | USART0 RX (from ESP TX) | Via flash-isolation jumper + recommended diode/level shifter |
| `D1` | `PD1` | Optional USART0 TX | Optional 57600 debug output to host USB (never wire to ESP) |
| `D4–D7` | `PD4–PD7` | LCD `D4–D7` | 4-bit data bus |
| `D8` | `PB0` | LCD `RS` | Command/data select |
| `D9` | `PB1` | LCD `E` | Enable strobe |
| `D13` | `PB5` | Onboard Status LED | Boot blink, valid-frame pulse, `Ping` heartbeat, panic blink |

### 4.3 Pure-Rust HD44780 Driver Architecture
A self-contained (~150-line) `#![no_std]` HD44780 driver in `uno-relay-core` avoids `embedded-hal` version churn and is 100% unit-testable on the host through a mock `LcdBus`:

```rust
pub trait LcdBus {
    /// Drive a 4-bit nibble (bits 0..3) with RS level and strobe E (>= 1 µs pulse).
    fn write_nibble(&mut self, rs: bool, nibble: u8);
    fn delay_us(&mut self, us: u16);
    fn delay_ms(&mut self, ms: u16);
}
```

- **Datasheet 4-Bit Initialization Sequence (5 V):**
  1. `delay_ms(50)` (power-on settle, spec ≥ 40 ms after $V_{CC} > 2.7\text{ V}$).
  2. `write_nibble(false, 0x03)` → `delay_ms(5)` (spec ≥ 4.1 ms).
  3. `write_nibble(false, 0x03)` → `delay_us(150)` (spec ≥ 100 µs).
  4. `write_nibble(false, 0x03)` → `delay_us(150)`.
  5. `write_nibble(false, 0x02)` → `delay_us(150)` (enter 4-bit interface).
  6. Full-byte commands (high nibble then low nibble, `delay_us(50)` after each byte):
     - `0x28` — Function Set: 4-bit, 2 lines, 5×8 font.
     - `0x08` — Display Off.
     - `0x01` — Clear Display → **`delay_ms(2)`** (spec ≥ 1.52 ms).
     - `0x06` — Entry Mode Set: increment cursor, no display shift.
     - `0x0C` — Display On, cursor off, blink off.
- **DDRAM Addressing & Flicker-Free Shadow Buffer:**
  - The 1602's two rows are **independent 16-character DDRAM lines**:
    - **Row 0:** DDRAM `0x00..=0x0F` (`SetDdramAddr = 0x80 | col`).
    - **Row 1:** DDRAM `0x40..=0x4F` (`SetDdramAddr = 0xC0 | col`).
  - Maintain a **32-byte shadow buffer (`[[u8; 16]; 2]`)** mirroring current DDRAM contents.
  - On every render, diff the desired 2×16 viewport against the shadow buffer and only send `SetDdramAddr` + changed bytes (tracking cursor position to avoid redundant address commands on consecutive changed cells).
  - **Never issue Clear Display (`0x01`) on routine updates or scroll ticks**—overwriting with `0x20` spaces eliminates flicker and avoids the 2 ms blocking delay.

---

## 5. Protocol & Frame Decoding

### 5.1 Wire Format Compatibility with `esp8266-rs`
Matches `/home/tkoval/git-local/esp8266-rs/crates/protocol`:
- **Framing (`frame.rs`):** `COBS(payload || CRC16-XMODEM(payload) as little-endian u16) || 0x00`
  - `MAX_PAYLOAD = 256`, `CRC_LEN = 2`, `MAX_FRAME = 264` (including `0x00` delimiter).
  - `CRC16-XMODEM`: poly `0x1021`, init `0x0000`, no reflection, no final XOR (check vector: `b"123456789"` → `0x31C3`).
- **Postcard Schema (`message.rs`):**
  ```rust
  pub const PROTOCOL_VERSION: u8 = 1;

  // Wire-identical zero-copy borrowed view:
  pub struct EnvelopeRef<'a> {
      pub version: u8,
      pub seq: u16,
      pub payload: CommandRef<'a>,
  }

  pub enum CommandRef<'a> {
      Ping,                              // discriminant 0
      SetPin { pin: u8, high: bool },    // discriminant 1
      SetPwm { pin: u8, duty: u8 },      // discriminant 2
      Text(&'a str),                     // discriminant 3 (varint len + UTF-8)
      RawBytes(&'a [u8]),                // discriminant 4 (varint len + bytes)
  }
  ```

### 5.2 In-Place COBS Decoding & Postcard vs. Raw Payload Dispatch
1. **In-place COBS decode:** Since COBS decoding strictly satisfies `write <= read` at every index, `InPlaceFrameDecoder` collects non-zero bytes into a single `buf: [u8; 264]`, decodes COBS in-place upon `0x00`, verifies `CRC16-XMODEM`, and returns `&[u8]` referencing `self.buf[..payload_len]`.
   - **Noise & boot resilience:** Empty frames (`len == 0`), overflowed frames (`> 263` non-zero bytes), malformed COBS code bytes, or CRC mismatches discard the frame, increment `crc_errors` / `overflows`, and resynchronize cleanly on the next `0x00`.
2. **Postcard vs. Raw `curl` Detection:**
   - First attempt strict postcard decoding via `postcard::take_from_bytes::<EnvelopeRef<'_>>(payload)` (or the fallback hand-rolled parser), requiring **both `envelope.version == 1` and `rest.is_empty()`**.
     - *(Checking `rest.is_empty()` prevents false-positive partial matches on raw payloads that happen to begin with `0x01`.)*
   - If strict postcard decoding succeeds → `DecodedPayload::Envelope(EnvelopeRef)`.
   - Otherwise → treat the entire CRC-verified payload as `DecodedPayload::RawCurl(&[u8])`.

> **Postcard Fallback Option:** Start with `postcard` (`default-features = false`) + `serde` (`derive`) on `EnvelopeRef<'a>` for guaranteed schema fidelity. If M1 reveals >18 KB flash or an LLVM AVR codegen bug, replace it with a ~80-line `decode_envelope_wire(&[u8]) -> Option<EnvelopeRef<'_>>` verified against golden frames from `esp8266-rs/crates/protocol`.

---

## 6. Display Behavior & 16×2 UX Specification

### 6.1 Screen Layout & Payload Handling (Display-Only)
The 1602 displays two independent 16-character rows (`Row 0: DDRAM 0x00–0x0F`, `Row 1: DDRAM 0x40–0x4F`).

| Event / Payload | Row 0 (16 chars) | Row 1 (16 chars) | Behavior / Side Effects |
|---|---|---|---|
| **Boot / Idle** | `UNO LCD RELAY   ` | `READY 57600 8N1 ` | Brief boot blink on `D13` |
| **`Command::Text("")` or empty raw** | *(Clears to blank or idle banner)* | *(Clears to blank or idle banner)* | Stops any active scroll; LED pulse |
| **`Command::Text(s)`** (≤ 2 lines) | Line 0 (16 chars) | Line 1 (or blank) | Static display; LED pulse |
| **`Command::Text(s)`** (> 2 lines) | Viewport line `top` | Viewport line `top + 1` | Vertical running scroll (§6.2); LED pulse |
| **`Command::Ping`** | `PING #0042      ` | `OK RX:12 ERR:0  ` | Brief **~1 s status/heartbeat** overlay, then restores previous message (or idle); LED pulse |
| **`Command::RawBytes(b)`** | Printable ASCII → wrap as text; else `RAW 12B #0042   ` | Line 1 or hex preview: `DE AD BE EF ..  ` | LED pulse; vertical scroll if printable & > 2 lines |
| **Raw `curl` payload** | Printable ASCII → wrap as text; else `RAW 24B         ` | Line 1 or hex preview: `DE AD BE EF ..  ` | LED pulse; vertical scroll if printable & > 2 lines |
| **`Command::SetPin` / `SetPwm`** | `PIN D13 HI (RO) ` / `PWM D11=128 (RO)` *(or ignored)* | `DISPLAY ONLY    ` *(or unchanged)* | **Not actuated** (display-only policy, §6.3) |
| **Corrupt / Boot noise** | *(Unchanged)* | *(Unchanged)* | Silent drop; increment `crc_errs` / `overflows` |

### 6.2 Line Splitting, Hard-Wrapping & Vertical Running Scroll
- **Character sanitization:** HD44780 ROM (A00) supports printable ASCII `0x20..=0x7E`. Ignore `\r`, treat `\n` as a forced line break, map `\t` to a single space (`0x20`), and replace non-printable/non-ASCII bytes with `?` (or render the payload as a hex preview if non-printable bytes are present in `RawBytes` / raw `curl`).
- **Line layout (two independent 16-char rows):**
  1. Split incoming text on `\n`.
  2. **Hard-wrap** each segment to **16 columns** (wrapping directly at column 16 onto the next logical line, up to 16 lines / 256 characters matching `MAX_PAYLOAD`).
- **Static vs. Vertical Running Scroll:**
  - **≤ 2 lines (≤ 32 chars across up to 2 lines):** Displayed statically on Row 0 and Row 1 (no scrolling).
  - **> 2 lines:** Render through a **2-line vertical viewport** (`lines[top]` on Row 0, `lines[top + 1]` on Row 1):
    - Advance `top` by **1 line every ~1.5 s** (driven by a 1 ms Timer0/Timer1 tick).
    - Hold a **short pause (~1.5 s extra, i.e. ~3.0 s total)** at the first viewport (`top == 0`) and last viewport (`top == line_count - 2`), then loop back to `top = 0`.
    - All viewport transitions update through the 32-byte shadow buffer diff (no Clear Display flicker).
  - **Non-default alternative:** A per-row horizontal marquee ticker (independent horizontal scroll on Row 0 and/or Row 1) may be added later as an optional compile-time or runtime toggle, but vertical running scroll is the default.

### 6.3 Display-Only Policy (`SetPin` / `SetPwm`)
The Uno firmware does **not** actuate GPIO pins or PWM channels on `SetPin` or `SetPwm` frames. By default, receiving `SetPin` or `SetPwm` renders a short non-actuated label (e.g., `PIN D13 HI (RO)` / `DISPLAY ONLY` or `PWM D11=128 (RO)`)—or can be configured to silently ignore them—without touching any pin registers.

---

## 7. Repository & Crate Layout

```text
uno-lcd-relay/
├── Cargo.toml                  # Workspace (default-members = ["crates/uno-relay-core"])
├── rust-toolchain.toml         # Pinned nightly + rust-src
├── flake.nix                   # Optional Nix devShell (avr-gcc, avrdude, ravedude, nightly)
├── justfile                    # Tasks: test-host, build-avr, flash, size
├── crates/
│   └── uno-relay-core/         # #![no_std], platform-independent, host-testable
│       ├── Cargo.toml
│       └── src/
│           ├── lib.rs
│           ├── ring.rs         # Lock-free SPSC u8 ring buffer (RxRing<128>)
│           ├── frame.rs        # CRC16-XMODEM + InPlaceFrameDecoder (264 B)
│           ├── protocol.rs     # EnvelopeRef / CommandRef + strict postcard/raw dispatch
│           ├── hd44780.rs      # LcdBus trait + 4-bit HD44780 init + 2×16 shadow diff
│           └── display.rs      # 16×2 formatter, \n split, 16-col hard-wrap, vertical scroll, ~1 s Ping overlay
└── firmware/
    └── uno-lcd-firmware/       # AVR binary (#![no_std], #![no_main])
        ├── .cargo/
        │   └── config.toml     # target = "avr-none", -C target-cpu=atmega328p, build-std=["core"]
        ├── Ravedude.toml       # board = "uno", open-console = false (or 57600)
        ├── Cargo.toml          # 4-bit parallel LCD only
        └── src/
            ├── main.rs         # Init, 1 ms Timer tick, RX drain & display tick loop
            ├── uart.rs         # Hardware USART0 (U2X0=1, UBRR0=34) + USART_RX ISR
            └── lcd_parallel.rs # LcdBus impl for 4-bit GPIO (D8, D9, D4–D7)
```

---

## 8. Data Structures & Memory Budget (ATmega328P)

### 8.1 SRAM Budget (Total Hardware SRAM: 2,048 Bytes)

| Component | Allocation | Size (Bytes) | Notes |
|---|---|---|---|
| `RX_RING` (`RxRing<128>`) | `static` (`.bss`) | 134 | 128 B ring + `head`, `tail`, `overruns`, `framing_errs` |
| `InPlaceFrameDecoder` | `static` / `main` | 268 | 264 B frame buffer + `len: u16`, `overflow: bool` |
| `Hd44780` shadow buffer | `main` | 34 | 32 B (`[[u8; 16]; 2]`) + cursor tracking |
| `DisplayState` (viewport + vertical scroll + Ping overlay) | `main` | ~320 | 32 B target viewport + 256 B wrapped/sanitized line storage (up to 16×16) + line offsets, scroll timer, and ~1 s Ping overlay timer |
| `Timer` tick + telemetry counters | `static` | 16 | `millis: u32`, `rx_frames: u16`, `crc_errs: u16`, `overflows: u16` |
| Peripheral handles (`arduino-hal`) | `main` | ~16 | Zero-sized GPIO pin types + Timer/USART handles |
| **Subtotal Static + Main State** | | **~788 B** | **38.5% of 2 KB SRAM** |
| Call stack + `USART_RX` ISR frame | Stack | ~350–450 B | Borrowed `EnvelopeRef` (~10 B); no large stack temporaries |
| **Total Estimated Peak SRAM** | | **~1,140–1,240 B** | **~800+ B safety headroom (~40–44% free)** |

*(If even more SRAM headroom is desired, capping stored scroll text at 160 B / 10 lines saves 96 B immediately.)*

### 8.2 Flash Budget (Total Hardware Flash: 32,256 Bytes after 512 B Optiboot)

| Component | Estimated Flash (`opt-level = "s"`, LTO) |
|---|---|
| Vector table + AVR startup + `avr-hal` GPIO/USART0/Timer | ~2.0–2.8 KB |
| `uno-relay-core` (CRC16, in-place COBS, ring, HD44780 4-bit, formatter, vertical scroll) | ~2.5–3.5 KB |
| Postcard + Serde `Deserialize` (or ~0.5 KB hand-rolled decoder) | ~3.0–5.5 KB |
| **Total Estimated Flash** | **~7.5–11.8 KB (23–37% of 32 KB)** |

Verify `.text`/`.data`/`.bss` after every milestone using `avr-size -C --mcu=atmega328p <elf>`.

---

## 9. Testing & Verification Plan

### 9.1 Host-Side Unit & Integration Tests (`cargo test -p uno-relay-core`)
Runs natively on the host with zero AVR hardware required:
1. **Protocol Compatibility Golden Tests (`esp8266-rs/crates/protocol`):**
   - Verify `crc16_xmodem(b"123456789") == 0x31C3`.
   - Embed golden encoded frames generated by `esp8266-rs/crates/protocol` for `Ping`, `SetPin`, `SetPwm`, `Text("HELLO")`, `Text("")`, `RawBytes(&[0, 1, 255])`, and raw `curl` payloads (`"hello"`, empty `""`, 256-byte max payload).
   - Verify in-place COBS decoding matches `esp8266-rs` across all edge cases (all-zero payload, 254/255-byte non-zero runs, trailing `0x00`, missing `0x00`).
2. **Noise & Resynchronization Tests:**
   - Prepend simulated 74880-baud UART0 boot garbage (random bytes including `0x00` and `0xFF`), truncated frames, bit-flips, and >264-byte overflow streams before valid frames; assert zero panics and 100% recovery on the next valid frame.
3. **Postcard vs. Raw `curl` Disambiguation Tests:**
   - Confirm raw text starting with `0x01` followed by trailing bytes falls back to `RawCurl` rather than misparsing as an `Envelope`.
4. **HD44780 Mock Bus & Shadow-Buffer Tests:**
   - Use a `MockLcdBus` recording every nibble, `RS`, and delay; verify the exact 4-bit init sequence (`0x03`, `0x03`, `0x03`, `0x02`, `0x28`, `0x08`, `0x01` + ≥2 ms delay, `0x06`, `0x0C`).
   - Verify row 0 writes target DDRAM `0x00–0x0F` (`0x80 | col`) and row 1 writes target DDRAM `0x40–0x4F` (`0xC0 | col`).
   - Verify shadow-buffer diffing writes only changed cells and never emits `0x01` (Clear Display) on routine updates or scroll steps.
5. **16×2 Layout, Wrapping, Scroll & Command Tests:**
   - `\n` splitting and 16-column hard-wrapping (15/16/17/32/33-char inputs, consecutive `\n`, trailing `\n`).
   - Static display for ≤ 2 lines; vertical running scroll for > 2 lines (2-line viewport advancing 1 line per ~1.5 s, start/end pause, wrap-around to line 0).
   - Empty `Text("")` / empty raw payload clears display / returns to idle status.
   - `Ping` displays status/heartbeat for ~1 s and then restores prior content (or idle).
   - Non-printable `RawBytes` / raw `curl` renders hex preview; `SetPin`/`SetPwm` renders non-actuated label (or is ignored) without error.
6. **Ring Buffer Tests:**
   - Wraparound at 128 bytes, empty/full boundary behavior, overrun counter saturation.

### 9.2 Staged Hardware Verification Checklist (Uno R3 + 1602 + ESP8266)
1. **Stage 1 — Toolchain & Blink:** Flash minimal `avr-none` blink firmware over USB via `ravedude`; verify `avr-size` and 1 Hz `D13` blink rate (confirms 16 MHz clock).
2. **Stage 2 — Standalone 1602 Bring-Up (4-Bit Parallel):**
   - Wire 1602 pins 1–16 per §4.1 (Uno 5 V rail, 10 kΩ contrast pot on `VO`, optional 220 Ω on pin 15/`A`, `RW` to `GND`, `RS`=`D8`, `E`=`D9`, `D4–D7`=`D4–D7`).
   - Verify crisp boot banner (`UNO LCD RELAY` / `READY 57600 8N1`), adjust contrast pot, and confirm flicker-free updates across both independent DDRAM rows.
3. **Stage 3 — PC-to-Uno UART Verification:**
   - Keep ESP disconnected; send golden COBS+CRC16 frames over the Uno's USB-serial port at `57600 8N1` covering `Ping`, short `Text`, multi-line/long `Text` (>32 chars), empty `Text`, `RawBytes` (printable and binary), `SetPin`/`SetPwm`, raw `curl` strings, and intentional garbage.
   - Verify vertical scroll cadence (~1.5 s/line with start/end pause), ~1 s `Ping` heartbeat, and zero dropped frames on rapid 10-frame bursts.
4. **Stage 4 — ESP8266 End-to-End Integration:**
   - Power ESP8266 from its own **3.3 V ≥ 500 mA supply** (not Uno 3.3 V) and tie **common GND**.
   - Wire ESP8266 **UART1 TX (`GPIO2`)** → flash-isolation jumper (+ recommended Schottky diode or `74AHCT125`/`BSS138` level shifter) → Uno `D0` (`PD0`).
   - Test `curl -X POST --data-binary 'Hello Uno!' http://<esp-ip>/relay` → static display.
   - Test `curl -X POST --data-binary '' http://<esp-ip>/relay` → clears to blank / idle.
   - Test `esp8266-rs` TUI (`--ping`, `--text "Line 1\nLine 2"`, long 80-char text, `--set-pin 13 true`) → verify ~1 s Ping status, vertical scroll, and non-actuated `SetPin` handling.
   - Open flash-isolation jumper, re-flash Uno over USB, close jumper; also reboot ESP8266 (and optionally test UART0 `GPIO1`) to confirm boot noise is silently rejected.
5. **Stage 5 — Soak Test:** Send 500 back-to-back `/relay` requests over Wi-Fi; confirm `overruns == 0`, `crc_errs == 0`, and stable LCD rendering with no resets or display corruption.

---

## 10. Implementation Milestones

| Milestone | Scope | Exit Criteria |
|---|---|---|
| **M1: Toolchain & Blink** | Initialize workspace, `rust-toolchain.toml`, `firmware/.cargo/config.toml`, `flake.nix`/`justfile`, pinned `avr-hal`, blink `D13`. | `cargo build --release` builds ELF; `ravedude` flashes Uno; `avr-size` checked; `postcard` on `avr-none` compile-tested. |
| **M2: `uno-relay-core` + Host Tests** | Implement `ring.rs`, in-place `frame.rs`, `protocol.rs`, `hd44780.rs` (4-bit + 2×16 shadow diff), `display.rs` (`\n` split, 16-col hard-wrap, vertical scroll, ~1 s Ping, display-only commands) + host test suite with `esp8266-rs` golden vectors. | `cargo test -p uno-relay-core` passes 100% on host with noise, overflow, wrapping, scroll, and mock-LCD coverage. |
| **M3: 4-Bit Parallel LCD Bring-Up** | Implement `lcd_parallel.rs` (`D8`, `D9`, `D4–D7`); render boot screen and multi-line vertical scroll test pattern on physical 1602. | Crisp, flicker-free 2×16 rendering on Uno R3 powered from Uno 5 V rail. |
| **M4: Hardware USART0 RX + Event Loop** | Implement `uart.rs` (`U2X0=1, UBRR0=34`, `USART_RX` ISR) and wire 1 ms Timer tick + `uno-relay-core` event loop. | Passes Stage 3 (PC-to-Uno `57600 8N1` burst & garbage test) with zero dropped bytes. |
| **M5: ESP8266 End-to-End & Soak Test** | Wire ESP8266 UART1 (`GPIO2`) with dedicated 3.3 V ≥ 500 mA supply, common GND, and flash-isolation jumper; run Stage 4 & Stage 5; document wiring and final Flash/SRAM numbers in `README.md`. | Passes Stage 4 & Stage 5 with `overruns == 0`, `crc_errs == 0`. |

---

## 11. Resolved Decisions & Minor Remaining Choices

### Resolved Decisions
1. **LCD Hardware & Power:** 16-pin 1602 HD44780 in **4-bit parallel mode only** (`RS`, `E`, `D4–D7`; `RW` tied to `GND`). No I2C backpack and no 74HC595. Powered from the Uno 5 V rail (logic ~2 mA + backlight ~10–20 mA, optional 220 Ω resistor on pin 15/`A`, 10 kΩ contrast pot on `VO`).
2. **System Roles & Flashing:** ESP8266 is solely a Wi-Fi-to-UART bridge (`POST /relay` from TUI postcard `Envelope` or `curl` raw text → COBS+CRC16 at `57600 8N1` on UART1 TX `GPIO2`, with UART0 also supported). Uno is a **display-only receiver** (no return link), flashed over USB via its bootloader with a jumper/switch isolating ESP TX from `PD0`. Hardware **USART0 RX (`PD0`)** with `U2X0=1, UBRR0=34` is used; no software UART.
3. **Electrical & Power:** ESP8266 uses its own **3.3 V ≥ 500 mA supply** (not Uno 3.3 V) with common GND. Direct 3.3 V → 5 V bench wiring works ($V_{IH} = 3.0\text{ V}$); a Schottky diode or `74AHCT125`/`BSS138` level shifter is recommended for noise margin and back-powering protection.
4. **Display Layout & Scrolling:** Independent 16-char DDRAM rows (`0x00–0x0F`, `0x40–0x4F`) backed by a 32-byte shadow buffer. Split on `\n`, hard-wrap to 16 columns. Static for ≤ 2 lines; **vertical running scroll** (2-line viewport advancing 1 line every ~1.5 s, looping with a short pause at start/end) for longer text. Optional per-row horizontal marquee ticker noted as a non-default toggle. Empty `Text` clears the screen / returns to idle.
5. **Command Scope & Testing:** Display-only (`Text` and raw payloads shown, non-printable as hex preview; `Ping` shows a brief ~1 s status/heartbeat; `SetPin`/`SetPwm` not actuated). Pure-Rust AVR toolchain (`avr-none`, nightly `build-std`, pinned `avr-hal`/`avr-device`, `avr-gcc`, `ravedude`/`avrdude`) and host-tested `uno-relay-core` with golden frames from `esp8266-rs/crates/protocol`.

### Minor Remaining Choices (Defaults Applied Unless Changed)
- **Empty `Text` behavior:** Default to returning to the idle status banner (`UNO LCD RELAY` / `READY 57600 8N1`), or clear to a blank screen if preferred.
- **`SetPin` / `SetPwm` display:** Default to showing a brief non-actuated label (e.g., `PIN D13 HI (RO)`) vs. silently ignoring those frames.
- **Bench level-shifter part:** Confirm whether a Schottky diode (`BAT54`/`1N5819`), `74AHCT125`, or `BSS138` module is on hand for the ESP TX → Uno `PD0` line, or start with direct bench wiring + flash-isolation jumper.
- **Optional horizontal marquee toggle:** Leave unimplemented in M1–M5 unless explicitly wanted as a compile-time feature flag.
