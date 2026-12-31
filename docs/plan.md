# Implementation Plan: `uno-lcd-relay` — Pure-Rust ATmega328P UART-to-1602-LCD Firmware

## 1. Executive Summary & System Architecture

This document specifies a new, standalone bare-metal Rust firmware repository (`uno-lcd-relay`) targeting an **Arduino Uno R3-compatible board (ATmega328P, 16 MHz, 32 KB Flash, 2 KB SRAM, 1 KB EEPROM, 5 V logic)**. The device receives framed relay payloads over UART from the existing `esp8266-rs` firmware (`57600 8N1`, COBS + CRC-16/XMODEM little-endian + `0x00` delimiter) and renders messages and status onto a **16×2 HD44780-compatible (1602) character LCD**.

```text
┌───────────────────────────┐   3.3 V UART TX (57600 8N1)    ┌───────────────────────────────┐
│   ESP8266 (esp8266-rs)    │ ── UART1 GPIO2 (preferred) ──► │  Arduino Uno R3 (ATmega328P)  │
│  HTTP POST /relay (≤256B) │    or UART0 GPIO1 (boot noise) │  USART0 RX (PD0) + RX ISR     │
│  COBS(payload||CRC16)||00 │ ────────── Common GND ──────── │  In-place COBS/CRC + Postcard │
└───────────────────────────┘                                │  HD44780 16x2 Driver (4-bit   │
                                                             │  GPIO or I2C PCF8574 backend) │
                                                             └──────────────┬────────────────┘
                                                                            │ 5 V logic
                                                                            ▼
                                                             ┌───────────────────────────────┐
                                                             │     1602 HD44780 16x2 LCD     │
                                                             └───────────────────────────────┘
```

### Key Architectural Decisions

| Area | Primary Recommendation | Rationale |
|---|---|---|
| **Language / Toolchain** | Pure Rust (`avr-none`, `-C target-cpu=atmega328p`, nightly + `-Z build-std=core`, `avr-gcc` linker) | Official upstream Tier 3 target; no custom `rustc` fork required. |
| **HAL / PAC** | `avr-hal` (`arduino-hal` / `atmega-hal` pinned git rev) + `avr-device` (`0.9.x`) + `embedded-hal` `1.0` | Active ecosystem with `embedded-hal 1.0` support; direct register access for `USART_RX` ISR. |
| **UART Link** | **Hardware USART0 (`PD0` RX)** with `U2X0=1, UBRR0=34` (`-0.79%` error) + `USART_RX` ISR ring buffer + flash-isolation jumper/switch | Reliable continuous 57600-baud reception; the ESP is only a TX bridge and is isolated while USB-flashing the Uno. |
| **ESP8266 TX Source** | **ESP8266 UART1 TX (`GPIO2`)** (already active in `esp8266-rs`) | Dedicated 57600 relay stream with zero ROM boot noise; decoder still tolerates UART0 boot noise. |
| **LCD Interface** | Pure-Rust HD44780 driver over an internal `LcdBus` trait: **4-bit parallel (6 GPIO)** only | 16-pin 1602 confirmed; no I2C backpack, no 74HC595 needed; 100% host-testable via mock bus. |
| **SRAM Optimization** | **In-place COBS decode** inside a single 264-byte frame buffer + **zero-copy borrowed** `EnvelopeRef<'a>` decoding | Cuts decoding SRAM from ~910 B (naive copy) to ~274 B — critical inside 2,048 B total SRAM. |
| **Repository Layout** | Cargo workspace with a host-testable `#![no_std]` `relay-core` library crate + `uno-firmware` AVR binary crate | Runs `cargo test` natively on `x86_64` host for protocol, wrapping, LCD state machine, and fuzz/noise tests. |

---

## 1.1 Resolved decisions (2026-12-31)

1. **LCD module:** 16-pin HD44780-compatible 1602, driven in **4-bit parallel**
   (RS, E, D4-D7; RW tied to GND). No I2C backpack and **no 74HC595** are
   needed on the Uno R3; the shift-register and I2C bus backends are out of
   scope (kept only as future options).
2. **Roles:** The ESP8266 is only a Wi-Fi-to-UART bridge. Text is sent over
   Wi-Fi to the ESP (`POST /relay` from the TUI or curl), the ESP emits the
   COBS + CRC-16 frame over its UART, and the Uno is a **display-only
   receiver**: it decodes the frame and postcard payload and renders the text
   on the 1602. There is no Uno-to-ESP return path.
3. **Flashing the Uno:** Over USB via the onboard bootloader (ravedude /
   avrdude). Since the ESP's TX shares `PD0` with the Uno USB-serial bridge,
   isolate the ESP TX line with a jumper/switch (or unplug it) while flashing;
   the ESP is not involved in flashing the Uno. Keep hardware USART0 at 57600.
4. **Long text:** Use a **running horizontal scroll (marquee)** for text that
   does not fit the 32-character 2x16 window instead of paging/truncation.
   Proposed default: wrap to a 2-row 32-column window; step one column left
   every ~250 ms with a ~1 s pause at the start and end, looping while the
   message is current. Short text (<= 32 chars) is shown statically.
5. **Command scope:** The Uno is display-only. `Text` (and raw `curl` text)
   are displayed; `Ping` can show a brief status/heartbeat; `SetPin`/`SetPwm`
   are not actuated (rendered as a short label or ignored) unless requested
   later.

## 2. Rust-on-AVR Toolchain Feasibility & Ecosystem Verification

### 2.1 Target & Compiler Status
- **Target triple:** `avr-none` (Tier 3 built-in target in upstream `rustc`, replacing legacy custom `.json` target specs and `avr-unknown-gnu-atmega328`).
- **CPU selection:** Because `avr-none` is generic across AVR cores, `-C target-cpu=atmega328p` is mandatory in `.cargo/config.toml`.
- **Nightly requirement:** Building `core` for a Tier 3 target requires Cargo's `-Z build-std=core` and the `rust-src` component. A **pinned nightly** in `rust-toolchain.toml` is strongly recommended to prevent upstream LLVM/AVR codegen regressions from breaking builds unexpectedly.
- **16-bit pointer caveat (`usize = u16`):** On AVR, `usize` is 16 bits. All shared protocol fields in `esp8266-rs` use explicit fixed-width types (`u8`, `u16`, `bool`, bounded strings/vecs), and `postcard` encodes sequence lengths as varints (mapped through Serde's `u64` model), so wire compatibility with 32-bit ESP8266 and 64-bit host TUI is safe as long as lengths fit in `u16` (max payload is 256 B).

### 2.2 Linker & Flashing Dependencies (Non-Rust Host Tools)
- **`avr-gcc` + `avr-libc` / `libgcc` (Required):** Upstream LLVM/Rust still relies on `avr-gcc` as the linker driver and `libgcc` for certain AVR compiler intrinsics (e.g., 32-bit multiply/divide helpers not yet complete in `compiler-builtins`).
- **`avrdude` + `ravedude` (`0.3.x`):** `ravedude` acts as a Cargo runner (`cargo run`) that invokes `avrdude` to flash the Uno's Optiboot bootloader over USB (`115200` baud) and optionally opens a serial console.
- **Host setup options:**
  - **Debian/Ubuntu:** `sudo apt install gcc-avr avr-libc avrdude` + `cargo install ravedude`.
  - **Nix (`flake.nix`):** `pkgs.pkgsCross.avr.buildPackages.gcc` + `pkgs.avrdude` + `rust-overlay` (nightly with `rust-src`) for fully reproducible builds.

### 2.3 Crate Ecosystem & Uncertainty Flags

| Crate | Verified / Expected Version | Role | Verification / Uncertainty Notes |
|---|---|---|---|
| `avr-device` | `0.9.x` (crates.io) | ATmega328P PAC, register definitions, `#[avr_device::interrupt(atmega328p)]`, `interrupt::free` | Verified `0.9.0` on crates.io; exact version must match what `avr-hal` re-exports to avoid duplicate PAC/vector conflicts. |
| `arduino-hal` / `atmega-hal` | Git (`Rahix/avr-hal`, pinned commit) | Board/MCU HAL implementing `embedded-hal 1.0` | **Not published to crates.io**; consumed via `git = "https://github.com/Rahix/avr-hal", rev = "..."`. Pin `rev` + matching nightly from `avr-hal`'s CI. |
| `embedded-hal` | `1.0.x` | Standard `OutputPin`, `DelayNs`, `I2c` traits | Supported by current `avr-hal`. |
| `panic-halt` | `1.0.x` | Minimal panic handler (infinite loop) | Zero-bloat default; custom panic handler optional (see §2.4). |
| `serde` | `1.0.x` (`default-features = false, features = ["derive"]`) | Wire schema deserialization | Optional if using hand-rolled postcard parser (see §5.2). |
| `postcard` | `1.1.x`–`1.2.x` (`default-features = false`) | Postcard decoding | **Verify flash size on `avr-none` during Milestone 1.** If `serde`+`postcard` adds >6 KB flash or hits an LLVM AVR bug with `u64` varint shifts, fall back to the ~80-line hand-rolled decoder (§5.2). |

> **Flagged Ecosystem Uncertainties to Verify in Milestone 1:**
> 1. **Exact nightly + `avr-hal` rev pairing:** LLVM AVR backend occasionally suffers regressions on bleeding-edge nightlies (e.g., 16-bit/32-bit shift or `udiv` codegen bugs). Always pin both `rust-toolchain.toml` and `avr-hal` `rev` to the exact nightly tested in `Rahix/avr-hal` CI.
> 2. **`avr-hal` `U2X0` baud-rate selection:** Verify in `avr-hal` source whether `57600.into_baudrate()` sets `U2X0=1` (`UBRR0=34`, `-0.79%` error) or `U2X0=0` (`UBRR0=16`, `+2.12%` error). If `avr-hal` selects `U2X0=0`, configure `UCSR0A`/`UBRR0` explicitly after init.
> 3. **Workspace + `avr-none` target isolation:** `.cargo/config.toml` must not break `cargo test` on the host. Keep `target = "avr-none"` inside `firmware/.cargo/config.toml` (or pass `--target avr-none` via a `justfile`/Makefile alias) so root `cargo test -p uno-relay-core` runs cleanly on the host.

### 2.4 Panic Handling & Compiler Profiles
- Use `[profile.dev]` and `[profile.release]` with `opt-level = "s"`, `lto = true`, `codegen-units = 1`, `panic = "abort"`. (AVR builds often fail to link or overflow 32 KB flash at `opt-level = 0`.)
- **Panic handler:** Start with `panic-halt`. Optionally replace with a tiny custom `#[panic_handler]` that disables interrupts and fast-blinks the onboard LED (`PB5` / D13) so panics are visually distinguishable from idle operation without pulling in `core::fmt`.

---

## 3. UART Strategy & Electrical Interfacing on ATmega328P

### 3.1 Electrical Level Shifting & Wiring Hazard Analysis
- **ESP8266 TX (3.3 V) → Uno RX (5 V):** ATmega328P specifies $V_{IH(\min)} = 0.6 \times V_{CC} = 3.0\text{ V}$ at $V_{CC} = 5.0\text{ V}$. A 3.3 V CMOS output exceeds 3.0 V, so direct unidirectional connection usually works, **but** noise margin is small (~0.2–0.3 V, and shrinks if USB $V_{CC} = 5.15\text{ V}$).
- **Hidden Uno R3 Back-Powering Hazard on `PD0`:** On an Arduino Uno R3, the USB-serial bridge (ATmega16U2 or CH340) drives `PD0` through a **1 kΩ series resistor**, idling at **5 V**. Connecting a 3.3 V ESP8266 TX pin directly to `PD0` allows $\sim(5.0 - 3.3 - 0.3)/1\text{ k}\Omega \approx 1.4\text{ mA}$ to flow into the ESP8266's ESD clamp diode (and up to ~4.7 mA if the ESP8266 is unpowered while the Uno is powered).
- **Safe Wiring Recommendations:**
  1. **Best:** Place a unidirectional 3.3 V → 5 V buffer (e.g., `74AHCT125` with $\overline{OE}$ tied to a flash-isolate jumper, or a BSS138 level-shifter module) between ESP8266 TX and Uno `PD0`. This gives full 5 V noise margin *and* eliminates back-powering.
  2. **Minimal bench alternative:** A small-signal Schottky diode (e.g., BAT54 / 1N5819, cathode to ESP TX, anode to Uno `PD0`) blocks 5 V from flowing into the ESP while allowing ESP LOW to pull `PD0` to ~0.3 V (below $V_{IL(\max)} = 1.5\text{ V}$), with Uno's 1 kΩ idle-HIGH acting as the pull-up.
  3. **Never wire Uno TX (`PD1`) → ESP8266 RX directly** (5 V damages ESP8266). The relay protocol is strictly unidirectional, so leave `PD1` unconnected to the ESP.
  4. **ESP8266 source pin:** Connect **ESP8266 UART1 TX (`GPIO2` / D4)** rather than UART0 (`GPIO1`). Per `esp8266-rs`, UART1 carries the exact same 57600 8N1 relay stream from boot with zero 74880-baud ROM noise and stays active even if `/debug/on` is toggled. Connect **common GND**.

### 3.2 Hardware USART0 vs. Software Bit-Banged UART

| Criterion | Hardware USART0 (`PD0` RX) | Software UART on GPIO (e.g., `PD2`/INT0 + Timer2) |
|---|---|---|
| **57600 baud accuracy @ 16 MHz** | `U2X0=1, UBRR0=34` → 57,143 bps (**-0.79% error**, well within ±2% spec) | 1 bit = 17.36 µs = **277.8 cycles**. Half-bit = 138.9 cycles. |
| **Burst reliability (264 B = 45.8 ms)** | **Rock-solid.** Double-buffered hardware shift register + `USART_RX` ISR (~35 cycles/byte = 2.2 µs, ~1.3% CPU load). | **Fragile at 57600.** Rust ISR prologue/epilogue takes ~30–50 cycles; any critical section >4 µs or timer jitter causes framing errors. |
| **LCD delay compatibility** | **Full.** Interrupts stay enabled during HD44780 50 µs / 2 ms delays; RX ISR buffers bytes in background. | **Poor.** Polling bit-bang cannot overlap LCD writes; interrupt bit-bang conflicts with any `interrupt::free` section. |
| **USB flashing conflict** | **Yes:** ESP TX on `PD0` contends with USB-serial bridge during Optiboot flashing. | **None:** `PD0`/`PD1` remain completely free for USB flashing & `ravedude` console. |
| **USB debug output** | **TX-only works** (`PD1` at 57600 baud prints telemetry to host USB while `PD0` receives from ESP). | Full duplex USB debug at any baud. |

**Decision:**
- **Primary:** Use **Hardware USART0 (`PD0`)** with a physical **2-pin jumper / SPST switch** (or `74AHCT125` enable jumper) on the ESP→`PD0` line to disconnect during USB flashing (or flash via the 6-pin ICSP header).
- **Contingency (only if user refuses a flashing jumper):** `esp8266-rs` already supports configurable `uart_baud` (`9600`–`115200`) via `POST /setup`. At **9600 baud** (1,667 cycles/bit) or **19200 baud** (833 cycles/bit), an RX-only `INT0` + `Timer2` software UART on `PD2` becomes practical and leaves `PD0`/`PD1` untouched.

### 3.3 Interrupt-Driven RX Buffer Strategy
- **Hardware rate:** At 57600 8N1 (10 bits/byte), 1 byte arrives every **173.6 µs**.
- **Worst-case main-loop stall:** A full 32-char 4-bit parallel LCD redraw takes ~1.6 ms (~9–10 incoming bytes); an I2C PCF8574 redraw takes ~13 ms (~75 incoming bytes).
- **Ring buffer:** A statically allocated power-of-2 **SPSC ring buffer (`RxRing<128>`)** (128 bytes for parallel LCD; bump to `256` if using I2C LCD):
  - `buf: [u8; 128]`, `head: AtomicU8` (or `u8` inside critical section — note AVR has no hardware CAS, so `u8` loads/stores are single-cycle atomic on 8-bit AVR!), `tail: u8`, `overruns: u16` (incremented on ring-full or hardware `DOR0` / `FE0` flag).
  - **ISR (`USART_RX`):** Read `UCSR0A` (capture `FE0`/`DOR0` error bits *before* reading `UDR0`), read `UDR0`, push into ring if `(head + 1) & 0x7F != tail`, else increment `overruns`. Total ISR time: **< 3 µs**.
  - **Main loop:** Drains bytes from `RxRing` into `FrameDecoder::feed(byte)` with **no interrupts disabled** except a 2-cycle index read (actually single-byte `head`/`tail` reads/writes on 8-bit AVR are inherently atomic with `core::ptr::read_volatile`/`write_volatile` + compiler fence, avoiding even `cli`/`sei`!).

---

## 4. 1602 HD44780 LCD Interfacing & Pure-Rust Driver

### 4.1 Interfacing Comparison

| Option | Uno Pins Used | Extra Hardware | 32-Char Refresh Time | Pros / Cons |
|---|---|---|---|---|
| **A. 4-bit Parallel Direct GPIO (Recommended Default)** | 6 pins (`RS`, `E`, `D4`–`D7`; `RW` tied to GND) | 10 kΩ contrast pot + backlight resistor (if not on PCB) | ~1.6 ms | Works with any bare 1602 LCD; zero I2C address/backpack ambiguity; very fast; leaves 12 GPIOs free. |
| **B. I2C PCF8574 Backpack (Feature-Flagged)** | 2 pins (`A4`/SDA, `A5`/SCL via hardware TWI) | PCF8574/PCF8574A backpack (`0x27` or `0x3F`) | ~13 ms (@ 100 kHz) | Minimal wiring (4 wires total), built-in contrast pot & backlight switch; must handle address/pin-mapping variants. |
| **C. 74HC595 Shift Register** | 3 pins (`MOSI`, `SCK`, `LATCH`) | 74HC595 IC + wiring | ~2 ms | Only useful if pins are scarce and no I2C backpack is available; unnecessary on Uno R3. |

### 4.2 Default Pinout (Arduino Uno R3, 4-bit Parallel Mode)

| Signal | Uno Pin | ATmega328P Port | Notes |
|---|---|---|---|
| UART RX (from ESP) | `D0` | `PD0` | Hardware USART0 RX (via jumper / level shifter) |
| UART TX (debug opt.) | `D1` | `PD1` | Optional 57600 debug TX to USB-serial |
| LCD `RS` | `D8` | `PB0` | Register Select (`0`=cmd, `1`=data) |
| LCD `E` | `D9` | `PB1` | Enable strobe |
| LCD `D4` | `D4` | `PD4` | Upper/lower data nibble bit 0 |
| LCD `D5` | `D5` | `PD5` | Data bit 1 |
| LCD `D6` | `D6` | `PD6` | Data bit 2 |
| LCD `D7` | `D7` | `PD7` | Data bit 3 (note `PD4..PD7` contiguous on `PORTD`!) |
| LCD `RW` | GND | — | Write-only mode (timed delays; never read busy flag) |
| Status / Heartbeat LED | `D13` | `PB5` | Onboard Uno LED (blinks on valid frame / `Ping`) |
| Spare `SetPin` / `SetPwm` | `D3, D5*` → **`D2, D3, D10, D11, D12, A0–A5`** | `PD2, PD3, PB2–PB4, PC0–PC5` | `D3` (OC2B), `D10` (OC1B), `D11` (OC2A) support hardware PWM! |

*(If I2C PCF8574 mode is selected, `A4`/`A5` drive the LCD and `D4–D9` are also freed.)*

### 4.3 Pure-Rust HD44780 Driver Architecture
Writing a small (~150-line) custom `#![no_std]` HD44780 driver avoids `embedded-hal` `0.2` vs `1.0` crate drift and makes display behavior 100% unit-testable on the host:

```rust
pub trait LcdBus {
    /// Drive a 4-bit nibble (bits 0..3) with RS level and strobe E (>= 1 µs pulse).
    fn write_nibble(&mut self, rs: bool, nibble: u8);
    fn delay_us(&mut self, us: u16);
    fn delay_ms(&mut self, ms: u16);
}
```

- **Datasheet Initialization Sequence (4-bit mode, 5 V):**
  1. `delay_ms(50)` (power-on settle, spec ≥ 40 ms after $V_{CC} > 2.7\text{ V}$).
  2. `write_nibble(false, 0x03)` → `delay_ms(5)` (spec ≥ 4.1 ms).
  3. `write_nibble(false, 0x03)` → `delay_us(150)` (spec ≥ 100 µs).
  4. `write_nibble(false, 0x03)` → `delay_us(150)`.
  5. `write_nibble(false, 0x02)` → `delay_us(150)` (switch to 4-bit interface).
  6. Send full bytes (high nibble then low nibble, `delay_us(50)` after each byte):
     - `0x28` — Function Set: 4-bit, 2 lines, 5×8 font.
     - `0x08` — Display Off.
     - `0x01` — Clear Display → **`delay_ms(2)`** (spec ≥ 1.52 ms).
     - `0x06` — Entry Mode Set: increment cursor, no display shift.
     - `0x0C` — Display On, cursor off, blink off.
- **Flicker-Free Updates (Shadow Framebuffer):**
  - Maintain a 32-byte shadow buffer (`[[u8; 16]; 2]`) representing the current DDRAM contents.
  - On screen update, diff the desired 2×16 frame against the shadow buffer and only issue `SetDdramAddr` (`0x80 | col` for row 0, `0xC0 | col` for row 1) + changed bytes.
  - **Never call Clear Display (`0x01`) on routine message updates** — overwriting with spaces eliminates flicker and avoids the 2 ms blocking delay.

---

## 5. Protocol & Frame Decoding

### 5.1 Wire Format Compatibility with `esp8266-rs`
Verified directly against `/home/tkoval/git-local/esp8266-rs/crates/protocol`:
- **Framing (`frame.rs`):** `COBS(payload || CRC16-XMODEM(payload) as little-endian u16) || 0x00`
  - `MAX_PAYLOAD = 256`, `CRC_LEN = 2`, `MAX_FRAME = 264` (including delimiter).
  - `CRC16-XMODEM`: poly `0x1021`, init `0x0000`, no reflection, no final XOR (check vector: `b"123456789"` → `0x31C3`).
- **Postcard Schema (`message.rs`):**
  ```rust
  pub const PROTOCOL_VERSION: u8 = 1;
  // Wire-identical borrowed view (zero heapless::String/Vec copies):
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
1. **In-place COBS decode:** Because COBS decoding strictly satisfies `write <= read` at every byte, `InPlaceFrameDecoder` accumulates non-zero bytes into a single `buf: [u8; 264]`, then decodes COBS in-place on `0x00`, verifies `CRC16-XMODEM`, and returns `&[u8]` pointing directly into `self.buf[..payload_len]`.
   - **Noise/boot resilience:** Empty frames (`len == 0`), overflowed frames (`> 263` non-zero bytes), malformed COBS code bytes, or CRC mismatches discard the frame, increment `crc_errors`/`overflows`, and resynchronize cleanly on the next `0x00`.
2. **Postcard vs. Raw `curl` Detection:**
   - First attempt strict postcard decoding:
     - Using `postcard::take_from_bytes::<EnvelopeRef<'_>>(payload)` (or a ~80-line hand-rolled decoder implementing exact postcard varint/UTF-8 rules), **require BOTH `envelope.version == 1` AND `trailing_bytes.is_empty()`**.
     - *(Important subtlety: `postcard::from_bytes` ignores trailing bytes; using `take_from_bytes` + checking `rest.is_empty()` prevents accidental partial matches on arbitrary raw text starting with `0x01`.)*
   - If strict postcard decoding succeeds → dispatch as `DecodedPayload::Envelope(EnvelopeRef)`.
   - Otherwise → treat the entire CRC-verified payload as `DecodedPayload::RawCurl(&[u8])`.

> **Design Option for Postcard Decoding:** Start with `postcard` (`default-features = false`) + `serde` (`derive`) on `EnvelopeRef<'a>` for guaranteed schema fidelity. If Milestone 1 shows flash size > 18 KB or LLVM AVR issues, swap in a self-contained ~80-line `decode_envelope_wire(&[u8]) -> Option<EnvelopeRef<'_>>` verified against `esp8266-rs/crates/protocol` golden byte vectors in host tests.

---

## 6. Display Behavior & 16×2 UX Specification

### 6.1 Screen Layout & Message Formatting
A 16×2 LCD has **32 visible characters** (`Row 0: 0..16`, `Row 1: 0..16`).

| Event / Payload | Row 0 (16 chars) | Row 1 (16 chars) | Side Effects |
|---|---|---|---|
| **Boot / Idle** | `ESP-UNO RELAY   ` | `READY 57600 8N1 ` | LED brief boot blink |
| **`Command::Text(s)`** (≤ 32 chars) | Word-wrapped / `\n`-split line 1 | Line 2 (or blank if fits on row 0) | LED pulse; if `> 32` chars, see §6.2 |
| **`Command::Ping`** | `PING #0042      ` (or preserve msg & show badge) | `OK  RX:12 ERR:0 ` | LED toggle/pulse |
| **`Command::SetPin { pin, high }`** | `PIN D13 -> HIGH ` (or `PIN D00 DENIED  `) | `SEQ #0042       ` | Drives pin if in safe allowlist (§6.3) |
| **`Command::SetPwm { pin, duty }`** | `PWM D11 -> 128  ` (or `PWM D00 DENIED  `) | `SEQ #0042       ` | Sets hardware PWM if allowed |
| **`Command::RawBytes(b)`** | If printable ASCII: wrap as text; else `RAW 12B #0042   ` | Hex preview: `DE AD BE EF ..  ` | LED pulse |
| **Raw `curl` payload** | Printable ASCII/UTF-8 → wrap as text | Line 2 (or `RAW 24B` + hex if binary) | LED pulse |
| **Corrupt / Boot noise** | *(No change to displayed message)* | *(No change; increment error counter)* | Silent drop |

### 6.2 Wrapping, Sanitization & Long Text (> 32 chars)
- **Character sanitization:** HD44780 ROM (A00) supports standard printable ASCII `0x20..=0x7E`. Map `\r` (ignore), `\n` (advance to row 1), `\t` (single space), and non-ASCII/control bytes to `?` (or `.` in hex view).
- **Line wrapping:** Split on explicit `\n` first; otherwise word-wrap at the last space within columns `0..=16` (falling back to hard wrap at column 16 if a single word exceeds 16 chars).
- **Messages > 32 chars (`Text` up to 64 chars):**
  - **Running horizontal scroll (marquee):** Hold up to 64 chars and scroll a 2-row 32-column window left one column every ~250 ms with a ~1 s pause at the start and end, looping while the message is current. This is driven by the 1 ms Timer0/Timer1 tick and a diffed shadow-buffer redraw (never Clear Display during scrolling).
  - **Explicit clear:** Sending an empty `Text("")` or `curl --data-binary ''` clears the display to blank (or returns to the idle status screen).

### 6.3 Safe `SetPin` / `SetPwm` Allowlist
To prevent remote commands from corrupting UART (`D0`, `D1`) or LCD pins (`D4–D9`), enforce a compile-time pin allowlist:
- **Allowed `SetPin` Arduino pin numbers:** `D2`, `D3`, `D10`, `D11`, `D12`, `D13` (onboard LED), `A0–A5` (`14..=19`).
- **Allowed `SetPwm` Arduino pin numbers:** `D3` (Timer2 OC2B), `D10` (Timer1 OC1B), `D11` (Timer2 OC2A). *(Avoid Timer0 pins `D5`/`D6` if Timer0 is used for `millis()` tick, and `D9` if used for LCD `E`.)*
- Any disallowed pin is rejected safely and shown as `PIN Dxx DENIED` on the LCD.

---

## 7. Repository & Crate Layout

Create a new standalone repository `uno-lcd-relay`:

```text
uno-lcd-relay/
├── Cargo.toml                  # Workspace (default-members = ["crates/uno-relay-core"])
├── rust-toolchain.toml         # Pinned nightly + rust-src
├── flake.nix                   # Optional Nix devShell (avr-gcc, avrdude, ravedude, nightly)
├── justfile                    # Convenience commands: test-host, build-avr, flash, size
├── crates/
│   └── uno-relay-core/         # #![no_std], platform-independent, host-testable
│       ├── Cargo.toml
│       └── src/
│           ├── lib.rs
│           ├── frame.rs        # CRC16-XMODEM + InPlaceFrameDecoder (264 B)
│           ├── protocol.rs     # EnvelopeRef / CommandRef + postcard/raw dispatch
│           ├── hd44780.rs      # LcdBus trait + HD44780 init/cmd + 2x16 shadow diff
│           ├── display.rs      # 16x2 UX formatter, word-wrap, hex preview, pager
│           └── ring.rs         # Lock-free single-producer/single-consumer u8 ring buffer
└── firmware/
    └── uno-lcd-firmware/       # AVR binary (#![no_std], #![no_main])
        ├── .cargo/
        │   └── config.toml     # target = "avr-none", -C target-cpu=atmega328p, build-std=["core"]
        ├── Ravedude.toml       # board = "uno", open-console = false (or 57600)
        ├── Cargo.toml          # features: ["lcd-parallel" (default), "lcd-i2c", "gpio-control"]
        └── src/
            ├── main.rs         # Init, Timer tick, main event loop
            ├── uart.rs         # USART0 config (U2X0=1, UBRR0=34) + USART_RX ISR
            ├── lcd_parallel.rs # LcdBus impl for 4-bit GPIO (D8, D9, D4..D7)
            ├── lcd_i2c.rs      # LcdBus impl for PCF8574 over TWI (feature = "lcd-i2c")
            └── gpio.rs         # Allowlisted SetPin / SetPwm executor
```

---

## 8. Data Structures & Memory Budget (ATmega328P)

### 8.1 SRAM Budget (Total Hardware SRAM: 2,048 Bytes)

| Component | Allocation | Size (Bytes) | Notes |
|---|---|---|---|
| `RX_RING` (`RxRing<128>`) | `static` (`.bss`) | 134 | 128 B data + `head`, `tail`, `overruns`, `framing_errs` |
| `InPlaceFrameDecoder` | `static` / `main` | 268 | 264 B frame buffer + `len: u16`, `overflow: bool` |
| `Hd44780` shadow buffer | `main` | 34 | 32 B (`[[u8; 16]; 2]`) + cursor/state |
| `DisplayState` (next frame + pager) | `main` | 108 | 32 B target buffer + 64 B long-text scroll buffer + counters |
| `Timer` tick + stats | `static` | 16 | `millis: u32`, `rx_frames: u16`, `crc_errs: u16`, etc. |
| Peripheral handles (`arduino-hal`) | `main` | ~24 | Zero-sized pin types + minimal TWI/timer state |
| **Subtotal Static + Main State** | | **~584 B** | **28.5% of 2 KB SRAM** |
| Call stack + `USART_RX` ISR frame | Stack | ~350–500 B | Borrowed `EnvelopeRef` (~10 B), no large stack arrays |
| **Total Estimated Peak SRAM** | | **~950–1,100 B** | **~950+ B safety headroom (~46–54% free)** |

*(Note: If `lcd-i2c` is enabled, increase `RX_RING` to 256 B; total peak SRAM remains ~1,200 B, leaving >800 B headroom.)*

### 8.2 Flash Budget (Total Hardware Flash: 32,256 Bytes after 512 B Optiboot)

| Component | Estimated Flash (opt-level="s", LTO) |
|---|---|
| Vector table + AVR startup + `avr-hal` GPIO/USART/Timer | ~2.0–3.0 KB |
| `uno-relay-core` (CRC16, in-place COBS, ring, HD44780, formatter) | ~2.5–3.5 KB |
| Postcard + Serde `Deserialize` (or ~0.5 KB hand-rolled decoder) | ~3.0–5.5 KB |
| `lcd-i2c` (TWI) + `gpio-control` (optional features) | ~1.0–2.0 KB |
| **Total Estimated Flash** | **~8.5–14.0 KB (26–43% of 32 KB)** |

Verify actual `.text`/`.data`/`.bss` sizes after every milestone with `avr-size -C --mcu=atmega328p <elf>`.

---

## 9. Testing & Verification Plan

### 9.1 Host-Side Unit & Integration Tests (`cargo test -p uno-relay-core`)
Runs natively on the developer machine without AVR hardware:
1. **Protocol Compatibility Golden Tests:**
   - Verify `crc16_xmodem(b"123456789") == 0x31C3`.
   - Embed exact encoded frame bytes generated by `esp8266-rs/crates/protocol` for `Ping`, `SetPin`, `SetPwm`, `Text("HELLO")`, `RawBytes(&[0, 1, 255])`, and raw `curl` strings (`"hello"`, empty `""`, 256-byte max payload).
   - Verify in-place COBS decoding matches `esp8266-rs`'s `decode_frame` across all edge cases (all-zero payload, 254/255-byte non-zero runs, trailing `0x00`, missing `0x00`).
2. **Noise & Resynchronization Tests:**
   - Prepend simulated 74880-baud boot garbage (random bytes including `0x00` and `0xFF`), truncated frames, flipped bits, and >264-byte overflow streams before valid frames; assert zero panics and 100% recovery on the subsequent valid frame.
3. **Postcard vs. Raw `curl` Disambiguation Tests:**
   - Confirm raw ASCII starting with `0x01` + extra bytes falls back to `RawCurl` (not misparsed as a valid `Envelope`).
4. **HD44780 Mock Bus Tests:**
   - Implement a `MockLcdBus` recording every nibble, `RS` state, and delay; verify the exact datasheet 4-bit init sequence (`0x03`, `0x03`, `0x03`, `0x02`, `0x28`, `0x08`, `0x01` + ≥2 ms delay, `0x06`, `0x0C`) and verify shadow-buffer diffing writes only changed cells.
5. **16×2 Formatter Tests:**
   - Word-wrapping boundaries (15/16/17-char words), `\n` handling, non-ASCII sanitization, >32-char paging/truncation, binary hex formatting.
6. **Ring Buffer Tests:**
   - Wraparound, full/empty conditions, overrun counter saturation.

### 9.2 Staged Hardware Verification Plan (Arduino Uno R3 + 1602 + ESP8266)
1. **Stage 1 — Toolchain & Blink:** Flash minimal `avr-none` blink firmware to Uno via `ravedude`; verify `avr-size` output and D13 LED blink rate (confirms 16 MHz fuse/clock assumptions).
2. **Stage 2 — Standalone LCD Bring-Up:** Wire 1602 LCD + 10 kΩ contrast pot; verify boot banner (`ESP-UNO RELAY` / `READY 57600 8N1`), contrast legibility, and zero flicker on 1 Hz counter updates.
3. **Stage 3 — PC-to-Uno UART Verification:** Disconnect ESP; send pre-encoded COBS frames over the Uno's USB-serial port at `57600 8N1` from a small host script (or `esp8266-rs` protocol encoder) covering `Ping`, `Text`, `RawBytes`, `curl`-style raw text, and intentional garbage; verify LCD output and zero dropped frames on rapid 10-frame bursts.
4. **Stage 4 — ESP8266 End-to-End Integration:** Wire ESP8266 **UART1 (`GPIO2`)** → level-shifter/isolation jumper → Uno `D0` (`PD0`) + common GND.
   - Send `curl -X POST --data-binary 'Hello Uno!' http://<esp-ip>/relay` → verify display.
   - Run `esp8266-rs` TUI (`--ping`, `--text "Line 1\nLine 2"`, long 60-char text, `--set-pin 13 true`) → verify display and D13 LED.
   - Reboot ESP8266 while Uno is running (and test on ESP8266 UART0 as well) → verify boot noise is silently rejected and next relay frame displays cleanly.
5. **Stage 5 — Soak Test:** Send 500 back-to-back `/relay` requests over LAN; verify `overruns == 0`, `crc_errs == 0`, and stable LCD rendering with no memory corruption or resets.

---

## 10. Implementation Milestones

| Milestone | Scope | Exit Criteria |
|---|---|---|
| **M1: Toolchain & Blink** | Initialize repo, `rust-toolchain.toml`, `.cargo/config.toml`, `flake.nix`/`justfile`, `avr-hal` pin, blink D13. | `cargo build --release` produces ELF; `ravedude` flashes Uno; `avr-size` verified; `postcard` on `avr-none` compile-tested. |
| **M2: `uno-relay-core` + Host Tests** | Implement `ring.rs`, in-place `frame.rs`, `protocol.rs`, `hd44780.rs`, `display.rs` + full host test suite with `esp8266-rs` golden vectors. | `cargo test -p uno-relay-core` passes 100% on host with noise/overflow/mock-LCD coverage. |
| **M3: LCD Driver on Hardware** | Implement `lcd_parallel.rs` (and `lcd_i2c.rs` if chosen); display boot screen and test pattern on physical 1602. | Crisp, flicker-free 2×16 rendering on Uno R3. |
| **M4: Interrupt-Driven UART + Frame Loop** | Implement `uart.rs` (`U2X0=1, UBRR0=34`, `USART_RX` ISR) and wire main loop to `uno-relay-core`. | Passes Stage 3 (PC-to-Uno burst test at 57600) with zero dropped bytes. |
| **M5: ESP8266 Integration & Polish** | Integrate with `esp8266-rs` UART1, add `SetPin`/`SetPwm` allowlist, long-text paging, and soak test. | Passes Stage 4 & Stage 5; SRAM/Flash budgets documented in `README.md`. |

---

## 11. Decisions and remaining questions

Answered (2026-12-31):

1. **LCD:** 16-pin 1602, 4-bit parallel; no I2C, no 74HC595.
2. **Role:** ESP is only a Wi-Fi-to-UART bridge; the Uno is display-only and is
   flashed over USB with the ESP TX line isolated during flashing.
3. **Long text:** running horizontal scroll (marquee).
4. **Input path:** text is sent over Wi-Fi to the ESP (`POST /relay`, TUI wraps
   postcard `Envelope`; curl can send raw text), then COBS+CRC over UART to the
   Uno.

Remaining small questions (use defaults if no preference):

- **Scroll details:** propose 2-row 32-char window scrolling one column per
  ~250 ms, 1 s pause at start/end, looping; single-line marquee instead?
- **Level shifting:** is a Schottky diode (BAT54/1N5819) or 74AHCT125/BSS138 on
  hand for the ESP TX (3.3 V) -> Uno RX (5 V) line, or document the minimal
  bench wiring?
- **ESP output pin:** confirm ESP8266 UART1 TX (GPIO2) into Uno D0/PD0 (clean,
  no boot noise) rather than UART0 GPIO1.
- **Ping / raw / commands:** defaults are Ping shows a brief status, raw
  payloads show as text (hex preview if non-printable), SetPin/SetPwm are not
  actuated.
