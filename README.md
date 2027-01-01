# uno-lcd-relay

Pure-Rust firmware for an Arduino Uno R3 (ATmega328P) acting as a **display-only
receiver** for the [esp8266-rs](../esp8266-rs) Wi-Fi-to-UART relay bridge. The
Uno listens on hardware USART0 RX (`PD0`, 57600 8N1), decodes COBS + CRC16-XMODEM
frames carrying either a postcard `Envelope` or raw `curl` text, and renders the
result on a 16-pin 16x2 HD44780 (1602) LCD in 4-bit parallel mode.

See [`docs/plan.md`](docs/plan.md) for the full design and resolved decisions.

## Repository layout

```text
.
├── Cargo.toml                  # Workspace containing the host-testable core
├── rust-toolchain.toml         # Pinned nightly + rust-src for AVR builds
├── justfile                    # test-host / build-avr / size / flash
├── crates/uno-relay-core/      # #![no_std], no dependencies, host-testable
│   ├── src/
│   │   ├── ring.rs             # SPSC u8 ring buffer (RxRing<128>)
│   │   ├── frame.rs            # CRC16-XMODEM + in-place COBS frame decoder
│   │   ├── protocol.rs         # Postcard EnvelopeRef decoder + raw fallback
│   │   ├── hd44780.rs          # LcdBus trait, 4-bit init, 2x16 shadow diff
│   │   └── display.rs          # Wrapping, stepped line reader, Ping overlay
│   └── tests/golden_frames.rs  # Golden vectors from esp8266-rs/crates/protocol
└── firmware/uno-lcd-firmware/  # AVR binary crate (excluded from host workspace)
    ├── .cargo/config.toml      # target = avr-none, atmega328p, build-std=core
    ├── Ravedude.toml           # board = "uno", serial console disabled
    └── src/
        ├── main.rs             # Init, event loop, panic handler, D13 LED
        ├── regs.rs             # ATmega328P register addresses / helpers
        ├── uart.rs             # USART0 RX 57600 8N1 + RX ISR ring buffer
        ├── timer.rs            # Timer0 1 ms CTC tick + millis()
        └── lcd_parallel.rs     # 4-bit GPIO LcdBus impl + D13 status LED
```

The firmware crate is intentionally **excluded** from the root Cargo workspace so
`cargo test -p uno-relay-core` runs on the host without the AVR target settings,
nightly compiler, or `avr-gcc`. Build the firmware from
`firmware/uno-lcd-firmware`.

## Wiring

The 1602 LCD is powered from the Uno 5 V rail (logic ~2 mA, backlight ~10–20 mA)
and uses the stock HD44780 4-bit parallel interface. No I2C backpack or shift
register is used.

| 1602 pin | Name | Uno connection | ATmega328P |
|---|---|---|---|
| 1 | VSS | GND | — |
| 2 | VDD | 5V | — |
| 3 | VO | 10 kΩ contrast pot wiper (ends to 5V/GND) | — |
| 4 | RS | D8 | PB0 |
| 5 | RW | GND | — |
| 6 | E | D9 | PB1 |
| 7–10 | D0–D3 | unconnected | — |
| 11 | D4 | D4 | PD4 |
| 12 | D5 | D5 | PD5 |
| 13 | D6 | D6 | PD6 |
| 14 | D7 | D7 | PD7 |
| 15 | A (LED+) | 5V via optional 220 Ω | — |
| 16 | K (LED−) | GND | — |

ESP8266 bridge connections:

| Signal | Connection |
|---|---|
| ESP8266 UART1 TX (`GPIO2` / D4) | Preferred source → flash-isolation jumper → Uno `D0` (`PD0`); optionally via BAT54/1N5819 diode, 74AHCT125, or BSS138 level shifter |
| ESP8266 UART0 TX (`GPIO1`) | Alternate source (boot noise is rejected by the frame decoder) |
| ESP8266 power | Dedicated 3.3 V ≥ 500 mA supply (not Uno 3.3 V) |
| Ground | Common GND between ESP8266 supply and Uno |
| Uno TX (`PD1`) | **Leave disconnected from the ESP8266** (5 V would damage it) |
| Uno D13 LED | Onboard status LED: boot blink, valid-frame pulse, Ping heartbeat, panic blink |

Open the flash-isolation jumper while flashing the Uno over USB so the onboard
USB-serial bridge does not back-power the ESP8266 TX pin.

## Protocol

UART: hardware **USART0 RX on `PD0`, 57600 8N1**, `U2X0 = 1`, `UBRR0 = 34`
(16 MHz / (8 × 35) = 57142.9 baud, −0.79% error), 128-byte RX interrupt ring
buffer. The Uno never transmits.

Frame wire format (matches `esp8266-rs/crates/protocol`):

```text
COBS(payload || crc16_xmodem(payload) as little-endian u16) || 0x00
```

- CRC16-XMODEM: polynomial `0x1021`, init `0x0000`, no reflection, no final XOR
  (`crc16_xmodem(b"123456789") == 0x31C3`).
- `MAX_PAYLOAD = 256`, `MAX_FRAME = 264`. The decoder collects non-zero bytes,
  COBS-decodes in place on `0x00`, verifies the CRC, and resynchronizes on the
  next delimiter after overflow, malformed COBS, or CRC errors.
- Postcard `Envelope` schema:

  ```rust
  struct Envelope { version: u8, seq: u16, payload: Command }
  enum Command {
      Ping,                           // variant 0
      SetPin { pin: u8, high: bool }, // variant 1
      SetPwm { pin: u8, duty: u8 },   // variant 2
      Text(String),                   // variant 3 (varint length + UTF-8)
      RawBytes(Vec<u8>),              // variant 4 (varint length + bytes)
  }
  ```

  `uno-relay-core` implements a hand-rolled postcard decoder (unsigned LEB128
  varints, strict bool `0`/`1`, strict UTF-8) rather than pulling in
  `serde`/`postcard`, keeping flash small and wire compatibility verified by
  golden frames from the ESP crate.
- Payload dispatch: a payload is an `Envelope` only if it decodes completely
  with `version == 1` **and has no trailing bytes**. Otherwise the entire
  CRC-verified payload is treated as raw `curl` data. This prevents raw payloads
  that happen to start with `0x01` from being misparsed when extra bytes follow.

## Display behavior

- **Idle / boot banner:** `UNO LCD RELAY` / `READY 57600 8N1`.
- **`Text` / printable raw payload:** split on `\n`, hard-wrap at 16 columns,
  up to 16 lines; `\r` ignored, `\t` mapped to space, non-ASCII/non-printable
  characters rendered as `?`.
- **`Slides` command (postcard variant 5):** the sender supplies 1–6 frames,
  each with `top`/`bottom` text (≤16 bytes) and `hold_ms` (0 defaults to
  3 s), plus a `repeat` flag. Both lines are centered on the 16-column
  display. Each frame shows for its hold time, then advances; with `repeat`
  the sequence loops, otherwise the last frame stays. Example:
  `*Happy New Year*` / `2027` for 3 s, then `Elina` / `2027` forever. The text
  is carried in the postcard payload, so new greetings need no reflash.
- **Static display** for 1–2 lines. **Stepped line reader** for >2 lines:
  the two-line viewport shows lines `n` and `n+1` for 3 s, then advances one
  line (`(1,2) -> (2,3) -> ...`), overlapping the previous bottom line, and
  wraps back to `(1,2)` after the last window.
- **Empty `Text("")`, empty raw payload, empty `RawBytes`:** clears to the idle
  banner and stops any active stepping.
- **`Ping`:** ~1 s heartbeat overlay `PING #0042` / `OK RX:12 ERR:0`, then
  restores the previous content (or idle). Step timing is paused during the
  overlay.
- **Binary `RawBytes` / non-printable raw `curl`:** static header + hex preview,
  e.g. `RAW 12B #0042` / `DE AD BE EF ..`, or `RAW 24B` / `DE AD BE EF ..`.
- **`SetPin` / `SetPwm`:** display-only; shown as `PIN D13 HI (RO)` /
  `PWM D11=128 (RO)` with `DISPLAY ONLY` on row 2. No GPIO/PWM registers are
  touched.
- **Corrupt frames / boot noise:** silently dropped (counters increment); the
  current display is left unchanged.
- LCD updates use a 32-byte shadow buffer and write only changed cells. Clear
  Display (`0x01`) is issued only during initialization, never on routine
  updates or step changes.

## Host tests

```sh
cargo test -p uno-relay-core
```

The suite covers:

- CRC16 known vector and COBS in-place edge cases, including all-zero,
  254/255/256-byte non-zero runs, empty payloads, trailing/missing delimiters.
- Noise/resynchronization: simulated boot garbage, truncated frames, malformed
  COBS, CRC bit-flips, >263-byte overflow, and recovery on the next valid frame.
- Postcard decoding and strict trailing-byte/version fallback to raw, plus UTF-8
  validation and varint boundaries.
- Golden frames generated by `esp8266-rs/crates/protocol` for `Ping`, `SetPin`,
  `SetPwm`, `Text` (including empty and multi-line), `RawBytes`, raw `curl`
  payloads, and the 256-byte maximum payload.
- `DisplayState`: line splitting, 15/16/17/32/33-column wrapping, consecutive
  and trailing newlines, 3.0 s step cadence and loop, Ping overlay
  restore, sanitization, empty-payload idle reset, raw hex previews, and
  display-only command labels.
- `Hd44780` with a mock `LcdBus`: exact 4-bit init sequence and delays, DDRAM
  row addressing (`0x80|col`, `0xC0|col`), high-nibble-first writes, sparse and
  contiguous change diffing, and no Clear Display on updates or step changes.
- `RxRing`: full/empty boundaries, 128-byte wraparound, overrun counter
  saturation.

## Building and flashing the AVR firmware

Prerequisites:

- The pinned nightly toolchain in `rust-toolchain.toml` with the `rust-src`
  component (`rustup` uses it automatically when `cargo` runs from this repo).
- `avr-gcc` + `avr-libc`/`libgcc` (used as linker and for AVR intrinsics).
- `avrdude` (and optionally `ravedude`).

Debian/Ubuntu:

```sh
sudo apt install gcc-avr avr-libc avrdude
cargo install ravedude        # optional, for `cargo run`
rustup toolchain install nightly-2026-12-31 --component rust-src --profile minimal
```

Nix (verified in this repo; `pkgsCross.avr.libc` requires allowing unsupported
systems):

```sh
export NIXPKGS_ALLOW_UNSUPPORTED_SYSTEM=1
nix shell --impure \
  nixpkgs#rustup \
  nixpkgs#pkgsCross.avr.buildPackages.gcc \
  nixpkgs#pkgsCross.avr.buildPackages.binutils \
  nixpkgs#pkgsCross.avr.libc \
  nixpkgs#avrdude \
  nixpkgs#ravedude
rustup toolchain install nightly-2026-12-31 --component rust-src --profile minimal
```

Build (from the firmware directory so `.cargo/config.toml` selects `avr-none`,
`-C target-cpu=atmega328p`, and `-Z build-std=core`):

```sh
cd firmware/uno-lcd-firmware
cargo build --release
```

Output: `target/avr-none/release/uno-lcd-firmware.elf`.

Reported sizes with `avr-size -C --mcu=atmega328p`:

```text
Program:   12136 bytes (37.0% Full)
Data:        244 bytes (11.9% Full)   # .data 106 + .bss 138
```

Flash:

```sh
# With ravedude (uses Ravedude.toml: board = "uno", console disabled):
cd firmware/uno-lcd-firmware
cargo run --release

# Or directly with avrdude over USB (Optiboot bootloader, 115200 baud):
avrdude -c arduino -p m328p -P /dev/ttyACM0 -b 115200 \
  -U flash:w:target/avr-none/release/uno-lcd-firmware.elf:e
```

Open the ESP TX → Uno `D0` isolation jumper before flashing, then close it for
operation.

Useful tasks are also available via `just` (`just test-host`, `just build-avr`,
`just size`, `just flash`).

## Implementation notes and deviations

- **Direct PAC register access instead of `avr-hal`/`avr-device`:** The firmware
  uses raw ATmega328P register addresses in `regs.rs` and
  `#[export_name = "__vector_14"]` / `"__vector_18"` functions with Rust's
  `extern "avr-interrupt"` ABI (verified to emit `reti` and save registers).
  This keeps the firmware dependency-free beyond `uno-relay-core` and avoids
  git-rev/pac version pairing issues; only `avr-gcc`/`libgcc`/`avr-libc` link
  support is required.
- **Hand-rolled postcard decoder instead of `postcard` + `serde`:** Saves flash
  and avoids AVR varint codegen risk; wire compatibility is locked down by the
  golden frames in `tests/golden_frames.rs`.
- **Table-free UTF-8 validator:** `core::str::from_utf8` pulled a 256-byte lookup
  table into `.data` (SRAM on AVR); `protocol.rs` uses a compact validator
  instead and only calls `from_utf8_unchecked` after validation.
- **Firmware excluded from root workspace:** Host tests stay target-independent;
  the firmware crate has its own `Cargo.lock` and `.cargo/config.toml`.
- **Error counters:** `InPlaceFrameDecoder` tracks `crc_errors`, `corrupt_errors`
  (malformed COBS/truncated/oversized decoded payload), and `overflows`; the
  Ping `ERR:` value also includes `RxRing` overruns and UART framing errors.
  Empty delimiter-only frames are ignored silently rather than counted as errors.
- **LCD timing:** `delay_us`/`delay_ms` are calibrated busy-wait loops for 16 MHz
  (slightly longer than 1 µs per unit, giving margin over HD44780 minimums).
  Interrupts stay enabled during LCD writes, and the 128-byte RX ring buffers
  bytes received during a full-screen update.
- **Hardware verification status:** Host tests and the AVR ELF build are
  verified. Flashing and on-hardware behavior (real 1602 contrast/timing, ESP8266
  link, soak test) have not been run here because no board is attached.
