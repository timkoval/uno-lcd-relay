//! 16x2 display state machine: layout, hard wrapping, horizontal symbol-shift
//! ticker, and the brief Ping heartbeat overlay.

use crate::protocol::{CommandRef, EnvelopeRef};

pub const COLS: usize = 16;
pub const ROWS: usize = 2;
pub const MAX_LINES: usize = 16;

pub type Line = [u8; COLS];
pub type Viewport = [Line; ROWS];

/// Idle banner shown at boot and after an empty text/raw payload.
pub const IDLE_TOP: Line = *b"UNO LCD RELAY   ";
pub const IDLE_BOTTOM: Line = *b"READY 57600 8N1 ";

/// Horizontal ticker: time each one-column symbol shift stays on screen.
pub const TICKER_STEP_MS: u16 = 150;
/// Extra dwell at offset 0 before each ticker pass restarts.
pub const TICKER_START_PAUSE_MS: u16 = 600;
/// Blank columns scrolled past the end of the text before looping.
pub const TICKER_GAP: usize = 4;
/// Ping status overlay duration.
pub const PING_OVERLAY_MS: u16 = 1000;

const BLANK_LINE: Line = [b' '; COLS];

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PingStats {
    pub rx_frames: u16,
    pub errors: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PingOverlay {
    seq: u16,
    rx_frames: u16,
    errors: u16,
    remaining_ms: u16,
}

/// Two-line viewport state with horizontal ticker timing driven by [`tick`].
///
/// [`tick`]: DisplayState::tick
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DisplayState {
    lines: [Line; MAX_LINES],
    line_count: u8,
    idle: bool,
    ticker_offset: u16,
    ticker_ms: u16,
    ping: Option<PingOverlay>,
}

impl DisplayState {
    pub const fn new() -> Self {
        Self {
            lines: [[b' '; COLS]; MAX_LINES],
            line_count: 0,
            idle: true,
            ticker_offset: 0,
            ticker_ms: 0,
            ping: None,
        }
    }

    /// Clear any message/overlay and show the idle banner.
    pub fn show_idle(&mut self) {
        self.idle = true;
        self.line_count = 0;
        self.ticker_offset = 0;
        self.ticker_ms = 0;
        self.ping = None;
    }

    /// Render a UTF-8 text message. Empty text returns to the idle banner.
    pub fn show_text(&mut self, text: &str) {
        if text.is_empty() {
            self.show_idle();
            return;
        }
        let mut writer = LineWriter::new();
        for ch in text.chars() {
            match ch {
                '\r' => {}
                '\n' => writer.newline(),
                '\t' => writer.push(b' '),
                c if (' '..='~').contains(&c) => writer.push(c as u8),
                _ => writer.push(b'?'),
            }
        }
        let (lines, count) = writer.finish();
        self.set_layout(lines, count);
    }

    /// Handle a raw `curl` payload from the ESP8266 relay endpoint.
    pub fn show_raw_curl(&mut self, bytes: &[u8]) {
        self.ping = None;
        if bytes.is_empty() {
            self.show_idle();
            return;
        }
        if is_text_like(bytes) {
            self.set_text_bytes(bytes);
        } else {
            self.set_raw_preview(bytes, None);
        }
    }

    /// Handle a postcard `Command::RawBytes` payload.
    pub fn show_raw_envelope(&mut self, seq: u16, bytes: &[u8]) {
        self.ping = None;
        if bytes.is_empty() {
            self.show_idle();
            return;
        }
        if is_text_like(bytes) {
            self.set_text_bytes(bytes);
        } else {
            self.set_raw_preview(bytes, Some(seq));
        }
    }

    /// Display a non-actuated `SetPin` notice (display-only firmware).
    pub fn show_set_pin(&mut self, pin: u8, high: bool) {
        let mut top = LineFmt::new();
        top.push(b"PIN D");
        top.push_u16(pin as u16);
        top.push(b" ");
        top.push(if high { b"HI" } else { b"LO" });
        top.push(b" (RO)");
        let mut bottom = LineFmt::new();
        bottom.push(b"DISPLAY ONLY");
        self.set_two_lines(top.finish(), bottom.finish());
    }

    /// Display a non-actuated `SetPwm` notice (display-only firmware).
    pub fn show_set_pwm(&mut self, pin: u8, duty: u8) {
        let mut top = LineFmt::new();
        top.push(b"PWM D");
        top.push_u16(pin as u16);
        top.push(b"=");
        top.push_u16(duty as u16);
        top.push(b" (RO)");
        let mut bottom = LineFmt::new();
        bottom.push(b"DISPLAY ONLY");
        self.set_two_lines(top.finish(), bottom.finish());
    }

    /// Show the Ping heartbeat overlay for ~1 s, preserving the underlying
    /// message (or idle banner) to restore when the overlay expires.
    pub fn show_ping(&mut self, seq: u16, stats: PingStats) {
        self.ping = Some(PingOverlay {
            seq,
            rx_frames: stats.rx_frames,
            errors: stats.errors,
            remaining_ms: PING_OVERLAY_MS,
        });
    }

    /// Dispatch a decoded envelope to the display state machine.
    pub fn apply_envelope(&mut self, envelope: &EnvelopeRef<'_>, stats: PingStats) {
        match envelope.payload {
            CommandRef::Ping => self.show_ping(envelope.seq, stats),
            CommandRef::SetPin { pin, high } => self.show_set_pin(pin, high),
            CommandRef::SetPwm { pin, duty } => self.show_set_pwm(pin, duty),
            CommandRef::Text(text) => self.show_text(text),
            CommandRef::RawBytes(bytes) => self.show_raw_envelope(envelope.seq, bytes),
        }
    }

    /// Advance timers by `elapsed_ms`. The firmware calls this with the delta
    /// from its 1 ms timer tick.
    pub fn tick(&mut self, elapsed_ms: u16) {
        if elapsed_ms == 0 {
            return;
        }

        if let Some(mut ping) = self.ping {
            if elapsed_ms >= ping.remaining_ms {
                self.ping = None;
            } else {
                ping.remaining_ms -= elapsed_ms;
                self.ping = Some(ping);
            }
            return;
        }

        if self.idle || self.line_count <= 2 || self.ticker_len() <= 2 * COLS {
            self.ticker_offset = 0;
            self.ticker_ms = 0;
            return;
        }
        let max_offset = (self.ticker_len() + TICKER_GAP) as u16;
        self.ticker_ms = self.ticker_ms.saturating_add(elapsed_ms);
        loop {
            let dwell = if self.ticker_offset == 0 {
                TICKER_STEP_MS + TICKER_START_PAUSE_MS
            } else {
                TICKER_STEP_MS
            };
            if self.ticker_ms < dwell {
                break;
            }
            self.ticker_ms -= dwell;
            if self.ticker_offset < max_offset {
                self.ticker_offset += 1;
            } else {
                self.ticker_offset = 0;
            }
        }
    }

    /// Current 2x16 character viewport to send to the LCD driver.
    pub fn viewport(&self) -> Viewport {
        if let Some(ping) = self.ping {
            return ping_viewport(ping);
        }
        if self.idle || self.line_count == 0 {
            return [IDLE_TOP, IDLE_BOTTOM];
        }
        if self.line_count <= 2 {
            let top = self.lines[0];
            let bottom = if self.line_count >= 2 {
                self.lines[1]
            } else {
                BLANK_LINE
            };
            return [top, bottom];
        }
        let total = self.ticker_len();
        if total <= 2 * COLS {
            return self.static_flatten_viewport(total);
        }
        let offset = (self.ticker_offset as usize).min(total + TICKER_GAP);
        let mut top = BLANK_LINE;
        let mut bottom = BLANK_LINE;
        for col in 0..COLS {
            top[col] = self.ticker_byte(offset + col, total);
            bottom[col] = self.ticker_byte(offset + COLS + col, total);
        }
        [top, bottom]
    }

    fn line_trim_len(line: &Line) -> usize {
        line.iter()
            .rposition(|&byte| byte != b' ')
            .map(|index| index + 1)
            .unwrap_or(0)
    }

    /// Flattened hard-wrapped lines joined with single spaces, skipping
    /// per-line padding.
    fn ticker_len(&self) -> usize {
        let count = self.line_count as usize;
        let mut total = 0usize;
        for index in 0..count {
            total += Self::line_trim_len(&self.lines[index]);
            if index + 1 < count {
                total += 1;
            }
        }
        total
    }

    fn ticker_byte(&self, index: usize, total: usize) -> u8 {
        if index >= total {
            return b' ';
        }
        let count = self.line_count as usize;
        let mut remaining = index;
        for line_index in 0..count {
            let len = Self::line_trim_len(&self.lines[line_index]);
            if remaining < len {
                return self.lines[line_index][remaining];
            }
            remaining -= len;
            if line_index + 1 < count {
                if remaining == 0 {
                    return b' ';
                }
                remaining -= 1;
            }
        }
        b' '
    }

    fn static_flatten_viewport(&self, total: usize) -> Viewport {
        let (row0_end, row1_start) = if total <= COLS {
            (total, total)
        } else {
            let mut split = (COLS, COLS);
            for pos in (1..COLS).rev() {
                if self.ticker_byte(pos, total) == b' ' && total - (pos + 1) <= COLS {
                    split = (pos, pos + 1);
                    break;
                }
            }
            split
        };
        let mut top = BLANK_LINE;
        let mut bottom = BLANK_LINE;
        for col in 0..COLS {
            if col < row0_end {
                top[col] = self.ticker_byte(col, total);
            }
            if row1_start + col < total {
                bottom[col] = self.ticker_byte(row1_start + col, total);
            }
        }
        [top, bottom]
    }

    pub fn is_idle(&self) -> bool {
        self.idle
    }

    pub fn line_count(&self) -> u8 {
        self.line_count
    }

    pub fn ticker_offset(&self) -> u16 {
        self.ticker_offset
    }

    pub fn ping_active(&self) -> bool {
        self.ping.is_some()
    }

    fn set_layout(&mut self, lines: [Line; MAX_LINES], count: u8) {
        self.lines = lines;
        self.line_count = count;
        self.idle = false;
        self.ticker_offset = 0;
        self.ticker_ms = 0;
        self.ping = None;
    }

    fn set_two_lines(&mut self, top: Line, bottom: Line) {
        let mut lines = [[b' '; COLS]; MAX_LINES];
        lines[0] = top;
        lines[1] = bottom;
        self.set_layout(lines, 2);
    }

    fn set_text_bytes(&mut self, bytes: &[u8]) {
        let mut writer = LineWriter::new();
        for &byte in bytes {
            match byte {
                b'\r' => {}
                b'\n' => writer.newline(),
                b'\t' => writer.push(b' '),
                0x20..=0x7E => writer.push(byte),
                _ => writer.push(b'?'),
            }
        }
        let (lines, count) = writer.finish();
        self.set_layout(lines, count);
    }

    fn set_raw_preview(&mut self, bytes: &[u8], seq: Option<u16>) {
        let len = bytes.len();
        let mut top = LineFmt::new();
        top.push(b"RAW ");
        top.push_u16(len as u16);
        top.push(b"B");
        if let Some(seq) = seq {
            top.push(b" #");
            top.push_u16_padded(seq, 4);
        }

        let mut bottom = LineFmt::new();
        let shown = len.min(4);
        for (index, &byte) in bytes[..shown].iter().enumerate() {
            if index > 0 {
                bottom.push(b" ");
            }
            bottom.push_hex_byte(byte);
        }
        if len > 4 {
            bottom.push(b" ..");
        }

        self.set_two_lines(top.finish(), bottom.finish());
    }
}

impl Default for DisplayState {
    fn default() -> Self {
        Self::new()
    }
}

fn is_text_like(bytes: &[u8]) -> bool {
    bytes
        .iter()
        .all(|&b| matches!(b, b'\n' | b'\r' | b'\t' | 0x20..=0x7E))
}

fn ping_viewport(ping: PingOverlay) -> Viewport {
    let mut top = LineFmt::new();
    top.push(b"PING #");
    top.push_u16_padded(ping.seq, 4);

    let mut bottom = LineFmt::new();
    bottom.push(b"OK RX:");
    bottom.push_u16(ping.rx_frames);
    bottom.push(b" ERR:");
    bottom.push_u16(ping.errors);

    [top.finish(), bottom.finish()]
}

/// Accumulates sanitized characters into up to 16 hard-wrapped 16-byte lines.
struct LineWriter {
    lines: [Line; MAX_LINES],
    count: u8,
    current: Line,
    col: usize,
}

impl LineWriter {
    const fn new() -> Self {
        Self {
            lines: [[b' '; COLS]; MAX_LINES],
            count: 0,
            current: [b' '; COLS],
            col: 0,
        }
    }

    fn commit(&mut self) {
        if (self.count as usize) < MAX_LINES {
            self.lines[self.count as usize] = self.current;
            self.count += 1;
        }
        self.current = [b' '; COLS];
        self.col = 0;
    }

    fn push(&mut self, byte: u8) {
        if self.col == COLS {
            self.commit();
        }
        if (self.count as usize) < MAX_LINES {
            self.current[self.col] = byte;
            self.col += 1;
        }
    }

    fn newline(&mut self) {
        self.commit();
    }

    fn finish(mut self) -> ([Line; MAX_LINES], u8) {
        self.commit();
        (self.lines, self.count)
    }
}

/// Fixed-size line formatter; extra bytes beyond 16 columns are ignored.
struct LineFmt {
    buf: Line,
    len: usize,
}

impl LineFmt {
    const fn new() -> Self {
        Self {
            buf: [b' '; COLS],
            len: 0,
        }
    }

    fn push(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            if self.len < COLS {
                self.buf[self.len] = byte;
                self.len += 1;
            }
        }
    }

    fn push_u16(&mut self, value: u16) {
        let mut digits = [0u8; 5];
        let count = format_u16(value, &mut digits);
        self.push(&digits[..count]);
    }

    fn push_u16_padded(&mut self, value: u16, min_width: usize) {
        let mut digits = [0u8; 5];
        let count = format_u16(value, &mut digits);
        for _ in count..min_width {
            self.push(&[b'0']);
        }
        self.push(&digits[..count]);
    }

    fn push_hex_byte(&mut self, byte: u8) {
        const HEX: &[u8; 16] = b"0123456789ABCDEF";
        let hi = HEX[(byte >> 4) as usize];
        let lo = HEX[(byte & 0x0F) as usize];
        self.push(&[hi, lo]);
    }

    fn finish(self) -> Line {
        self.buf
    }
}

fn format_u16(mut value: u16, out: &mut [u8; 5]) -> usize {
    if value == 0 {
        out[0] = b'0';
        return 1;
    }
    let mut count = 0usize;
    while value > 0 {
        out[count] = b'0' + (value % 10) as u8;
        value /= 10;
        count += 1;
    }
    out[..count].reverse();
    count
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{parse_payload, DecodedPayload};

    fn row_string(viewport: &Viewport, row: usize) -> String {
        String::from_utf8(viewport[row].to_vec()).unwrap()
    }

    fn assert_rows(display: &DisplayState, top: &str, bottom: &str) {
        let viewport = display.viewport();
        assert_eq!(row_string(&viewport, 0), top);
        assert_eq!(row_string(&viewport, 1), bottom);
    }

    fn apply_frame_payload(display: &mut DisplayState, payload: &[u8], stats: PingStats) {
        match parse_payload(payload) {
            DecodedPayload::Envelope(envelope) => display.apply_envelope(&envelope, stats),
            DecodedPayload::RawCurl(bytes) => display.show_raw_curl(bytes),
        }
    }

    #[test]
    fn boots_to_idle_banner() {
        let display = DisplayState::new();
        assert!(display.is_idle());
        assert_eq!(display.line_count(), 0);
        assert_eq!(display.ticker_offset(), 0);
        assert!(!display.ping_active());
        assert_rows(&display, "UNO LCD RELAY   ", "READY 57600 8N1 ");
    }

    #[test]
    fn short_and_two_line_text_are_static() {
        let mut display = DisplayState::new();
        display.show_text("HELLO");
        assert!(!display.is_idle());
        assert_eq!(display.line_count(), 1);
        assert_rows(&display, "HELLO           ", "                ");
        display.tick(10_000);
        assert_eq!(display.ticker_offset(), 0);

        display.show_text("Line 1\nLine 2");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "Line 1          ", "Line 2          ");
        display.tick(10_000);
        assert_eq!(display.ticker_offset(), 0);
    }

    #[test]
    fn hard_wrap_boundaries_15_16_17_32_33() {
        let mut display = DisplayState::new();

        display.show_text("123456789012345");
        assert_eq!(display.line_count(), 1);
        assert_rows(&display, "123456789012345 ", "                ");

        display.show_text("1234567890123456");
        assert_eq!(display.line_count(), 1);
        assert_rows(&display, "1234567890123456", "                ");

        display.show_text("12345678901234567");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "1234567890123456", "7               ");
        display.tick(10_000);
        assert_eq!(display.ticker_offset(), 0);

        display.show_text("12345678901234567890123456789012");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "1234567890123456", "7890123456789012");
        display.tick(10_000);
        assert_eq!(display.ticker_offset(), 0);

        // 33 chars: horizontal ticker over the flattened lines.
        display.show_text("123456789012345678901234567890123");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "1234567890123456", " 789012345678901");
        display.tick(TICKER_STEP_MS + TICKER_START_PAUSE_MS - 1);
        assert_eq!(display.ticker_offset(), 0);
        display.tick(1);
        assert_eq!(display.ticker_offset(), 1);
        assert_rows(&display, "234567890123456 ", "7890123456789012");
        display.tick(TICKER_STEP_MS);
        assert_eq!(display.ticker_offset(), 2);
        assert_rows(&display, "34567890123456 7", "890123456789012 ");
    }

    #[test]
    fn newline_splitting_consecutive_and_trailing() {
        let mut display = DisplayState::new();

        display.show_text("a\nb");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "a               ", "b               ");

        display.show_text("a\n\nb");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "a  b            ", "                ");
        display.tick(10_000);
        assert_eq!(display.ticker_offset(), 0);

        display.show_text("abc\n");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "abc             ", "                ");

        display.show_text("abc\n\n");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "abc             ", "                ");
        assert_eq!(display.ticker_offset(), 0);

        display.show_text("\n\n");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "                ", "                ");
    }

    #[test]
    fn horizontal_ticker_shifts_symbols_left_to_right_through_text() {
        let mut display = DisplayState::new();
        display.show_text("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789ABCD");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "ABCDEFGHIJKLMNOP", " QRSTUVWXYZ01234");

        // Offset 0 dwells extra long before the first symbol shift.
        display.tick(TICKER_STEP_MS + TICKER_START_PAUSE_MS - 1);
        assert_eq!(display.ticker_offset(), 0);
        display.tick(1);
        assert_eq!(display.ticker_offset(), 1);
        assert_rows(&display, "BCDEFGHIJKLMNOP ", "QRSTUVWXYZ012345");
        display.tick(TICKER_STEP_MS - 1);
        assert_eq!(display.ticker_offset(), 1);
        display.tick(1);
        assert_eq!(display.ticker_offset(), 2);
        assert_rows(&display, "CDEFGHIJKLMNOP Q", "RSTUVWXYZ012345 ");
        display.tick(TICKER_STEP_MS);
        assert_eq!(display.ticker_offset(), 3);
        assert_rows(&display, "DEFGHIJKLMNOP QR", "STUVWXYZ012345 6");
    }

    #[test]
    fn ticker_loops_after_gap_and_handles_large_ticks() {
        let mut display = DisplayState::new();
        display.show_text("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789ABCD");
        // total = 16 + 1 + 16 + 1 + 8 = 42; max_offset = 42 + gap(4) = 46
        // offset 0 dwell 750, then 46 offsets at 150 ms; wrap at 7650 ms.
        display.tick(TICKER_STEP_MS + TICKER_START_PAUSE_MS);
        assert_eq!(display.ticker_offset(), 1);
        display.tick(150 * 44);
        assert_eq!(display.ticker_offset(), 45);
        display.tick(150);
        assert_eq!(display.ticker_offset(), 46);
        assert_rows(&display, "                ", "                ");
        display.tick(150);
        assert_eq!(display.ticker_offset(), 0);
        assert_rows(&display, "ABCDEFGHIJKLMNOP", " QRSTUVWXYZ01234");

        display.tick(u16::MAX);
        assert!(display.ticker_offset() <= 46);
        display.tick(0);
    }

    #[test]
    fn ping_overlay_shows_for_one_second_and_restores_previous_content() {
        let mut display = DisplayState::new();
        display.show_text("HELLO");
        display.show_ping(
            42,
            PingStats {
                rx_frames: 12,
                errors: 0,
            },
        );
        assert!(display.ping_active());
        assert_rows(&display, "PING #0042      ", "OK RX:12 ERR:0  ");
        display.tick(PING_OVERLAY_MS - 1);
        assert!(display.ping_active());
        assert_rows(&display, "PING #0042      ", "OK RX:12 ERR:0  ");
        display.tick(1);
        assert!(!display.ping_active());
        assert_rows(&display, "HELLO           ", "                ");
        assert_eq!(display.line_count(), 1);
    }

    #[test]
    fn ping_from_idle_restores_idle_panel() {
        let mut display = DisplayState::new();
        display.show_ping(
            7,
            PingStats {
                rx_frames: 1,
                errors: 0,
            },
        );
        assert_rows(&display, "PING #0007      ", "OK RX:1 ERR:0   ");
        display.tick(PING_OVERLAY_MS);
        assert!(!display.ping_active());
        assert!(display.is_idle());
        assert_rows(&display, "UNO LCD RELAY   ", "READY 57600 8N1 ");
    }

    #[test]
    fn ping_pauses_ticker_and_new_message_cancels_ping() {
        let mut display = DisplayState::new();
        display.show_text("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789ABCD");
        display.tick(TICKER_STEP_MS + TICKER_START_PAUSE_MS);
        assert_eq!(display.ticker_offset(), 1);
        display.show_ping(1, PingStats::default());
        display.tick(PING_OVERLAY_MS);
        assert!(!display.ping_active());
        assert_eq!(display.ticker_offset(), 1);
        display.tick(TICKER_STEP_MS - 1);
        assert_eq!(display.ticker_offset(), 1);
        display.tick(1);
        assert_eq!(display.ticker_offset(), 2);

        display.show_ping(2, PingStats::default());
        assert!(display.ping_active());
        display.show_text("NEW");
        assert!(!display.ping_active());
        assert_rows(&display, "NEW             ", "                ");
        assert_eq!(display.ticker_offset(), 0);
    }

    #[test]
    fn ping_large_numbers_are_truncated_to_columns() {
        let mut display = DisplayState::new();
        display.show_ping(
            u16::MAX,
            PingStats {
                rx_frames: u16::MAX,
                errors: u16::MAX,
            },
        );
        assert_rows(&display, "PING #65535     ", "OK RX:65535 ERR:");
    }

    #[test]
    fn empty_text_and_raw_payloads_return_to_idle() {
        let mut display = DisplayState::new();
        display.show_text("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789ABCD");
        display.tick(TICKER_STEP_MS + TICKER_START_PAUSE_MS);
        assert_eq!(display.ticker_offset(), 1);
        display.show_text("");
        assert!(display.is_idle());
        assert_eq!(display.line_count(), 0);
        assert_eq!(display.ticker_offset(), 0);
        assert_rows(&display, "UNO LCD RELAY   ", "READY 57600 8N1 ");

        display.show_text("hello");
        display.show_raw_curl(b"");
        assert!(display.is_idle());
        assert_rows(&display, "UNO LCD RELAY   ", "READY 57600 8N1 ");

        display.show_text("hello");
        display.show_raw_envelope(9, b"");
        assert!(display.is_idle());
        assert_rows(&display, "UNO LCD RELAY   ", "READY 57600 8N1 ");

        display.show_text("hello");
        // Envelope with Text("") through the wire-level dispatch path.
        apply_frame_payload(
            &mut display,
            &[0x01, 0x06, 0x03, 0x00],
            PingStats::default(),
        );
        assert!(display.is_idle());
        assert_rows(&display, "UNO LCD RELAY   ", "READY 57600 8N1 ");
    }

    #[test]
    fn printable_raw_payloads_render_as_text() {
        let mut display = DisplayState::new();
        display.show_raw_curl(b"Hello Uno!");
        assert_eq!(display.line_count(), 1);
        assert_rows(&display, "Hello Uno!      ", "                ");

        display.show_raw_curl(b"hello\nworld");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "hello           ", "world           ");

        display.show_raw_envelope(9, b"printable");
        assert_eq!(display.line_count(), 1);
        assert_rows(&display, "printable       ", "                ");
    }

    #[test]
    fn non_printable_raw_payloads_show_hex_preview() {
        let mut display = DisplayState::new();
        let binary12 = [0xDEu8, 0xAD, 0xBE, 0xEF, 0, 1, 2, 3, 4, 5, 6, 7];
        display.show_raw_envelope(42, &binary12);
        assert_rows(&display, "RAW 12B #0042   ", "DE AD BE EF ..  ");
        assert_eq!(display.line_count(), 2);
        assert!(!display.is_idle());

        display.show_raw_envelope(9, &[0, 1, 255]);
        assert_rows(&display, "RAW 3B #0009    ", "00 01 FF        ");

        let binary24 = [
            0xDEu8, 0xAD, 0xBE, 0xEF, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17,
            18, 19,
        ];
        display.show_raw_curl(&binary24);
        assert_rows(&display, "RAW 24B         ", "DE AD BE EF ..  ");

        // RawBytes envelope from the wire-level parser (seq 5, [0,1,2,0xFF]).
        apply_frame_payload(
            &mut display,
            &[0x01, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0xFF],
            PingStats::default(),
        );
        assert_rows(&display, "RAW 4B #0005    ", "00 01 02 FF     ");
    }

    #[test]
    fn display_only_setpin_and_setpwm_labels() {
        let mut display = DisplayState::new();
        display.show_set_pin(5, true);
        assert_rows(&display, "PIN D5 HI (RO)  ", "DISPLAY ONLY    ");

        display.show_set_pin(13, true);
        assert_rows(&display, "PIN D13 HI (RO) ", "DISPLAY ONLY    ");

        display.show_set_pin(13, false);
        assert_rows(&display, "PIN D13 LO (RO) ", "DISPLAY ONLY    ");

        display.show_set_pwm(11, 128);
        assert_rows(&display, "PWM D11=128 (RO)", "DISPLAY ONLY    ");

        display.show_set_pwm(4, 0);
        assert_rows(&display, "PWM D4=0 (RO)   ", "DISPLAY ONLY    ");

        // Through the wire-level dispatch.
        apply_frame_payload(
            &mut display,
            &[0x01, 0x02, 0x01, 0x05, 0x01],
            PingStats::default(),
        );
        assert_rows(&display, "PIN D5 HI (RO)  ", "DISPLAY ONLY    ");

        apply_frame_payload(
            &mut display,
            &[0x01, 0x03, 0x02, 0x04, 0x80],
            PingStats::default(),
        );
        assert_rows(&display, "PWM D4=128 (RO) ", "DISPLAY ONLY    ");
    }

    #[test]
    fn sanitizes_control_and_non_ascii_characters() {
        let mut display = DisplayState::new();
        display.show_text("a\tb\r\ncafé");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "a b             ", "caf?            ");

        display.show_text("A\x01B");
        assert_rows(&display, "A?B             ", "                ");

        display.show_text("é");
        assert_rows(&display, "?               ", "                ");
    }

    #[test]
    fn caps_at_sixteen_lines_and_tickers_long_stream() {
        let mut display = DisplayState::new();
        let text = "A".repeat(256);
        display.show_text(&text);
        assert_eq!(display.line_count(), 16);
        assert_rows(&display, "AAAAAAAAAAAAAAAA", " AAAAAAAAAAAAAAA");

        // 16 lines of 16 A's joined by 15 spaces => total 271, max offset 275.
        // offset 0 dwells 750 ms; then one column per 150 ms; full cycle 42_000 ms.
        display.tick(TICKER_STEP_MS + TICKER_START_PAUSE_MS - 1);
        assert_eq!(display.ticker_offset(), 0);
        display.tick(1);
        assert_eq!(display.ticker_offset(), 1);
        display.tick(150 * 10);
        assert_eq!(display.ticker_offset(), 11);
        display.tick(42_000);
        assert_eq!(display.ticker_offset(), 11);

        display.show_text(&text);
        display.tick(41_999);
        assert_eq!(display.ticker_offset(), 275);
        assert_rows(&display, "                ", "                ");
        display.tick(1);
        assert_eq!(display.ticker_offset(), 0);
        assert_rows(&display, "AAAAAAAAAAAAAAAA", " AAAAAAAAAAAAAAA");

        // More than 16 logical lines are capped at 16.
        display.show_text(&"a\n".repeat(20));
        assert_eq!(display.line_count(), 16);
        assert!(!display.is_idle());
        assert_eq!(display.ticker_offset(), 0);
    }

    #[test]
    fn raw_curl_256_bytes_printable_wraps_to_16_lines() {
        let mut display = DisplayState::new();
        let payload = vec![b'A'; 256];
        display.show_raw_curl(&payload);
        assert_eq!(display.line_count(), 16);
        assert_rows(&display, "AAAAAAAAAAAAAAAA", " AAAAAAAAAAAAAAA");
    }

    #[test]
    fn envelope_ping_frame_dispatches_overlay_with_stats() {
        let mut display = DisplayState::new();
        display.show_text("under");
        let stats = PingStats {
            rx_frames: 12,
            errors: 3,
        };
        apply_frame_payload(&mut display, &[0x01, 0x2A, 0x00], stats);
        assert!(display.ping_active());
        assert_rows(&display, "PING #0042      ", "OK RX:12 ERR:3  ");
        display.tick(PING_OVERLAY_MS);
        assert_rows(&display, "under           ", "                ");
    }
}
