//! 16x2 display state machine: layout, hard wrapping, stepped line reader,
//! and the brief Ping heartbeat overlay.

use crate::protocol::{CommandRef, EnvelopeRef, SlidesRef, MAX_SLIDES};

pub const COLS: usize = 16;
pub const ROWS: usize = 2;
pub const MAX_LINES: usize = 16;

pub type Line = [u8; COLS];
pub type Viewport = [Line; ROWS];

/// Idle banner shown at boot and after an empty text/raw payload.
pub const IDLE_TOP: Line = *b"UNO LCD RELAY   ";
pub const IDLE_BOTTOM: Line = *b"READY 57600 8N1 ";

/// Time each two-line window stays on screen before advancing one line.
pub const STEP_DWELL_MS: u16 = 3000;
/// Ping status overlay duration.
pub const PING_OVERLAY_MS: u16 = 1000;
/// Default hold time for a slide whose `hold_ms` is zero.
pub const DEFAULT_SLIDE_MS: u16 = 3000;

const BLANK_LINE: Line = [b' '; COLS];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Slide {
    top: Line,
    bottom: Line,
    hold_ms: u16,
}

const BLANK_SLIDE: Slide = Slide {
    top: BLANK_LINE,
    bottom: BLANK_LINE,
    hold_ms: DEFAULT_SLIDE_MS,
};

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

/// Two-line viewport state with stepped reader timing driven by [`tick`].
///
/// [`tick`]: DisplayState::tick
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DisplayState {
    lines: [Line; MAX_LINES],
    line_count: u8,
    idle: bool,
    view_start: u8,
    step_ms: u16,
    slides: [Slide; MAX_SLIDES],
    slide_count: u8,
    slide_index: u8,
    slide_repeat: bool,
    slides_active: bool,
    slide_ms: u16,
    ping: Option<PingOverlay>,
}

impl DisplayState {
    pub const fn new() -> Self {
        Self {
            lines: [[b' '; COLS]; MAX_LINES],
            line_count: 0,
            idle: true,
            view_start: 0,
            step_ms: 0,
            slides: [BLANK_SLIDE; MAX_SLIDES],
            slide_count: 0,
            slide_index: 0,
            slide_repeat: false,
            slides_active: false,
            slide_ms: 0,
            ping: None,
        }
    }

    /// Clear any message/overlay and show the idle banner.
    pub fn show_idle(&mut self) {
        self.idle = true;
        self.line_count = 0;
        self.view_start = 0;
        self.step_ms = 0;
        self.slides_active = false;
        self.slide_count = 0;
        self.slide_index = 0;
        self.slide_ms = 0;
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

    /// Display a scripted sequence of centered two-line slides.
    ///
    /// Each slide stays for its `hold_ms` (zero selects [`DEFAULT_SLIDE_MS`]).
    /// With `repeat` the sequence loops; otherwise it stops on the last slide.
    pub fn show_slides(&mut self, list: &SlidesRef<'_>) {
        let count = list.len().min(MAX_SLIDES);
        if count == 0 {
            self.show_idle();
            return;
        }
        self.idle = false;
        self.line_count = 0;
        self.view_start = 0;
        self.step_ms = 0;
        self.ping = None;
        self.slide_count = count as u8;
        self.slide_index = 0;
        self.slide_repeat = list.repeat;
        self.slides_active = true;
        self.slide_ms = 0;
        for (slot, slide) in self.slides.iter_mut().zip(list.as_slice().iter()) {
            let hold = if slide.hold_ms == 0 {
                DEFAULT_SLIDE_MS
            } else {
                slide.hold_ms
            };
            *slot = Slide {
                top: center_text(slide.top),
                bottom: center_text(slide.bottom),
                hold_ms: hold,
            };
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
            CommandRef::Slides(slides) => self.show_slides(&slides),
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

        if self.slides_active {
            self.tick_slides(elapsed_ms);
            return;
        }
        if self.idle || self.line_count <= 2 {
            self.view_start = 0;
            self.step_ms = 0;
            return;
        }
        let max_start = self.line_count - 2;
        self.step_ms = self.step_ms.saturating_add(elapsed_ms);
        while self.step_ms >= STEP_DWELL_MS {
            self.step_ms -= STEP_DWELL_MS;
            if self.view_start < max_start {
                self.view_start += 1;
            } else {
                self.view_start = 0;
            }
        }
    }

    fn tick_slides(&mut self, elapsed_ms: u16) {
        if self.slide_count <= 1 {
            self.slide_ms = 0;
            return;
        }
        self.slide_ms = self.slide_ms.saturating_add(elapsed_ms);
        loop {
            let index = (self.slide_index as usize).min(self.slide_count as usize - 1);
            let hold = self.slides[index].hold_ms;
            let hold = if hold == 0 { DEFAULT_SLIDE_MS } else { hold };
            if self.slide_ms < hold {
                break;
            }
            let can_advance = self.slide_repeat || (self.slide_index + 1) < self.slide_count;
            if !can_advance {
                // Last slide without repeat stays on screen indefinitely.
                self.slide_ms = 0;
                break;
            }
            self.slide_ms -= hold;
            if (self.slide_index + 1) < self.slide_count {
                self.slide_index += 1;
            } else {
                self.slide_index = 0;
            }
        }
    }

    /// Current 2x16 character viewport to send to the LCD driver.
    pub fn viewport(&self) -> Viewport {
        if let Some(ping) = self.ping {
            return ping_viewport(ping);
        }
        if self.idle {
            return [IDLE_TOP, IDLE_BOTTOM];
        }
        if self.slides_active {
            let index = (self.slide_index as usize).min(self.slide_count as usize - 1);
            let slide = &self.slides[index];
            return [slide.top, slide.bottom];
        }
        if self.line_count == 0 {
            return [IDLE_TOP, IDLE_BOTTOM];
        }
        let top_index = (self.view_start as usize).min(self.line_count.saturating_sub(2) as usize);
        let top = self.lines[top_index];
        let bottom = if self.line_count >= 2 {
            self.lines[top_index + 1]
        } else {
            BLANK_LINE
        };
        [top, bottom]
    }

    pub fn is_idle(&self) -> bool {
        self.idle
    }

    pub fn line_count(&self) -> u8 {
        self.line_count
    }

    /// Index of the first displayed line in the stepped reader.
    pub fn view_start(&self) -> u8 {
        self.view_start
    }

    pub fn ping_active(&self) -> bool {
        self.ping.is_some()
    }

    pub fn slides_active(&self) -> bool {
        self.slides_active
    }

    pub fn slide_index(&self) -> u8 {
        self.slide_index
    }

    fn set_layout(&mut self, lines: [Line; MAX_LINES], count: u8) {
        self.lines = lines;
        self.line_count = count;
        self.idle = false;
        self.view_start = 0;
        self.step_ms = 0;
        self.slides_active = false;
        self.slide_count = 0;
        self.slide_index = 0;
        self.slide_ms = 0;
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

fn center_text(text: &str) -> Line {
    let mut content = [b' '; COLS];
    let mut len = 0usize;
    for ch in text.chars() {
        if len == COLS {
            break;
        }
        content[len] = match ch {
            '\t' | '\n' | '\r' => b' ',
            c if (' '..='~').contains(&c) => c as u8,
            _ => b'?',
        };
        len += 1;
    }
    let mut line = BLANK_LINE;
    let pad = (COLS - len) / 2;
    line[pad..pad + len].copy_from_slice(&content[..len]);
    line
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
        assert_eq!(display.view_start(), 0);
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
        assert_eq!(display.view_start(), 0);

        display.show_text("Line 1\nLine 2");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "Line 1          ", "Line 2          ");
        display.tick(10_000);
        assert_eq!(display.view_start(), 0);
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
        assert_eq!(display.view_start(), 0);

        display.show_text("12345678901234567890123456789012");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "1234567890123456", "7890123456789012");
        display.tick(10_000);
        assert_eq!(display.view_start(), 0);

        // 33 chars: three wrapped lines; the reader steps to the second window.
        display.show_text("123456789012345678901234567890123");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "1234567890123456", "7890123456789012");
        display.tick(STEP_DWELL_MS - 1);
        assert_eq!(display.view_start(), 0);
        display.tick(1);
        assert_eq!(display.view_start(), 1);
        assert_rows(&display, "7890123456789012", "3               ");
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 0);
        assert_rows(&display, "1234567890123456", "7890123456789012");
    }

    #[test]
    fn newline_splitting_consecutive_and_trailing() {
        let mut display = DisplayState::new();

        display.show_text("a\nb");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "a               ", "b               ");

        display.show_text("a\n\nb");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "a               ", "                ");
        display.tick(STEP_DWELL_MS - 1);
        assert_eq!(display.view_start(), 0);
        display.tick(1);
        assert_eq!(display.view_start(), 1);
        assert_rows(&display, "                ", "b               ");
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 0);

        display.show_text("abc\n");
        assert_eq!(display.line_count(), 2);
        assert_rows(&display, "abc             ", "                ");

        display.show_text("abc\n\n");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "abc             ", "                ");
        assert_eq!(display.view_start(), 0);
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 1);
        assert_rows(&display, "                ", "                ");

        display.show_text("\n\n");
        assert_eq!(display.line_count(), 3);
        assert_rows(&display, "                ", "                ");
    }

    #[test]
    fn stepped_reader_advances_one_line_at_a_time_and_loops() {
        let mut display = DisplayState::new();
        display.show_text("Line 1\nLine 2\nLine 3\nLine 4");
        assert_eq!(display.line_count(), 4);
        assert_rows(&display, "Line 1          ", "Line 2          ");
        display.tick(STEP_DWELL_MS - 1);
        assert_eq!(display.view_start(), 0);
        assert_rows(&display, "Line 1          ", "Line 2          ");
        display.tick(1);
        assert_eq!(display.view_start(), 1);
        assert_rows(&display, "Line 2          ", "Line 3          ");
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 2);
        assert_rows(&display, "Line 3          ", "Line 4          ");
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 0);
        assert_rows(&display, "Line 1          ", "Line 2          ");
    }

    #[test]
    fn stepped_reader_handles_large_ticks_and_short_messages_reset_it() {
        let mut display = DisplayState::new();
        display.show_text("Line 1\nLine 2\nLine 3\nLine 4");
        // Windows start at 0, 1, 2 then wrap: five dwells land on window 2.
        display.tick(STEP_DWELL_MS * 3);
        display.tick(STEP_DWELL_MS * 2 + 17);
        assert_eq!(display.view_start(), 2);
        display.tick(STEP_DWELL_MS - 17 - 1);
        assert_eq!(display.view_start(), 2);
        display.tick(1);
        assert_eq!(display.view_start(), 0);

        display.tick(u16::MAX);
        assert!(display.view_start() <= 2);
        display.tick(0);

        display.show_text("Short\nmessage");
        assert_eq!(display.view_start(), 0);
        display.tick(10_000);
        assert_eq!(display.view_start(), 0);
        assert_rows(&display, "Short           ", "message         ");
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
    fn ping_pauses_stepped_reader_and_new_message_cancels_ping() {
        let mut display = DisplayState::new();
        display.show_text("Line 1\nLine 2\nLine 3\nLine 4");
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 1);
        display.show_ping(1, PingStats::default());
        display.tick(PING_OVERLAY_MS);
        assert!(!display.ping_active());
        assert_eq!(display.view_start(), 1);
        display.tick(STEP_DWELL_MS - 1);
        assert_eq!(display.view_start(), 1);
        display.tick(1);
        assert_eq!(display.view_start(), 2);

        display.show_ping(2, PingStats::default());
        assert!(display.ping_active());
        display.show_text("NEW");
        assert!(!display.ping_active());
        assert_rows(&display, "NEW             ", "                ");
        assert_eq!(display.view_start(), 0);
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
        display.show_text("Line 1\nLine 2\nLine 3\nLine 4");
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 1);
        display.show_text("");
        assert!(display.is_idle());
        assert_eq!(display.line_count(), 0);
        assert_eq!(display.view_start(), 0);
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
    fn caps_at_sixteen_lines_and_steps_through_all_windows() {
        let mut display = DisplayState::new();
        let text = "A".repeat(256);
        display.show_text(&text);
        assert_eq!(display.line_count(), 16);
        assert_rows(&display, "AAAAAAAAAAAAAAAA", "AAAAAAAAAAAAAAAA");
        assert_eq!(display.view_start(), 0);

        // Windows start at lines 0..=14; 15 dwells from start wrap back to line 0.
        display.tick(STEP_DWELL_MS - 1);
        assert_eq!(display.view_start(), 0);
        display.tick(1);
        assert_eq!(display.view_start(), 1);
        display.tick(STEP_DWELL_MS * 13);
        assert_eq!(display.view_start(), 14);
        display.tick(STEP_DWELL_MS);
        assert_eq!(display.view_start(), 0);

        display.tick(u16::MAX);
        assert!(display.view_start() <= 14);

        // More than 16 logical lines are capped at 16.
        display.show_text(&"a\n".repeat(20));
        assert_eq!(display.line_count(), 16);
        assert!(!display.is_idle());
        assert_eq!(display.view_start(), 0);
    }

    #[test]
    fn raw_curl_256_bytes_printable_wraps_to_16_lines() {
        let mut display = DisplayState::new();
        let payload = vec![b'A'; 256];
        display.show_raw_curl(&payload);
        assert_eq!(display.line_count(), 16);
        assert_rows(&display, "AAAAAAAAAAAAAAAA", "AAAAAAAAAAAAAAAA");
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
    fn encode_varint(mut value: u32, out: &mut Vec<u8>) {
        loop {
            let mut byte = (value & 0x7F) as u8;
            value >>= 7;
            if value != 0 {
                byte |= 0x80;
            }
            out.push(byte);
            if value == 0 {
                break;
            }
        }
    }

    fn slides_payload(seq: u16, slides: &[(&str, &str, u16)], repeat: bool) -> Vec<u8> {
        let mut out = vec![0x01];
        encode_varint(seq as u32, &mut out);
        out.push(0x05);
        encode_varint(slides.len() as u32, &mut out);
        for &(top, bottom, hold_ms) in slides {
            encode_varint(top.len() as u32, &mut out);
            out.extend_from_slice(top.as_bytes());
            encode_varint(bottom.len() as u32, &mut out);
            out.extend_from_slice(bottom.as_bytes());
            encode_varint(hold_ms as u32, &mut out);
        }
        out.push(u8::from(repeat));
        out
    }

    #[test]
    fn slides_center_both_lines_and_advance_then_stay_on_last() {
        let mut display = DisplayState::new();
        let payload = slides_payload(
            42,
            &[("*Happy New Year*", "2027", 3000), ("Elina", "2027", 3000)],
            false,
        );
        apply_frame_payload(&mut display, &payload, PingStats::default());
        assert!(display.slides_active());
        assert!(!display.is_idle());
        assert_eq!(display.slide_index(), 0);
        assert_rows(&display, "*Happy New Year*", "      2027      ");

        display.tick(2999);
        assert_eq!(display.slide_index(), 0);
        assert_rows(&display, "*Happy New Year*", "      2027      ");
        display.tick(1);
        assert_eq!(display.slide_index(), 1);
        assert_rows(&display, "     Elina      ", "      2027      ");

        // Without repeat the last slide stays forever.
        display.tick(60_000);
        assert_eq!(display.slide_index(), 1);
        assert_rows(&display, "     Elina      ", "      2027      ");

        // New text cancels the slide sequence.
        display.show_text("NEW");
        assert!(!display.slides_active());
        assert_rows(&display, "NEW             ", "                ");
    }

    #[test]
    fn slides_repeat_and_ping_pauses_the_sequence() {
        let mut display = DisplayState::new();
        let payload = slides_payload(
            7,
            &[("TOP A", "BOTTOM A", 1000), ("TOP B", "BOTTOM B", 1500)],
            true,
        );
        apply_frame_payload(&mut display, &payload, PingStats::default());
        assert_rows(&display, "     TOP A      ", "    BOTTOM A    ");

        display.tick(999);
        assert_eq!(display.slide_index(), 0);
        display.tick(1);
        assert_eq!(display.slide_index(), 1);
        assert_rows(&display, "     TOP B      ", "    BOTTOM B    ");

        display.tick(900);
        display.show_ping(3, PingStats::default());
        display.tick(PING_OVERLAY_MS);
        assert!(!display.ping_active());
        assert_eq!(display.slide_index(), 1);

        display.tick(599);
        assert_eq!(display.slide_index(), 1);
        display.tick(1);
        assert_eq!(display.slide_index(), 0);
        assert_rows(&display, "     TOP A      ", "    BOTTOM A    ");
    }

    #[test]
    fn slides_default_hold_truncation_sanitization_and_single_slide() {
        let mut display = DisplayState::new();
        let payload = slides_payload(1, &[("0123456789ABCDEFGH", "a\tb\u{e9}", 0)], true);
        apply_frame_payload(&mut display, &payload, PingStats::default());
        assert_eq!(display.slide_index(), 0);
        assert_rows(&display, "0123456789ABCDEF", "      a b?      ");
        // A zero hold uses DEFAULT_SLIDE_MS; a single slide never changes.
        display.tick(u16::MAX);
        assert_eq!(display.slide_index(), 0);
        assert_rows(&display, "0123456789ABCDEF", "      a b?      ");

        let payload = slides_payload(2, &[("ONE", "", 0), ("TWO", "", 0)], false);
        apply_frame_payload(&mut display, &payload, PingStats::default());
        display.tick(DEFAULT_SLIDE_MS - 1);
        assert_eq!(display.slide_index(), 0);
        display.tick(1);
        assert_eq!(display.slide_index(), 1);
        assert_rows(&display, "      TWO       ", "                ");
    }
}
