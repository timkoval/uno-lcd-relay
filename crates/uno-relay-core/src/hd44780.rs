//! Minimal 4-bit HD44780 (1602, 16x2) driver with a 32-byte shadow buffer.

pub const ROWS: usize = 2;
pub const COLS: usize = 16;
pub type Rows = [[u8; COLS]; ROWS];

/// Low-level 4-bit parallel bus abstraction.
///
/// `write_nibble` drives RS, places bits 0..3 on D4..D7, and strobes E with a
/// pulse of at least 1 us. `RW` is tied to GND on the 1602 module.
pub trait LcdBus {
    fn write_nibble(&mut self, rs: bool, nibble: u8);
    fn delay_us(&mut self, us: u16);
    fn delay_ms(&mut self, ms: u16);
}

/// HD44780 controller state: shadow copy of both 16-character DDRAM rows.
pub struct Hd44780 {
    shadow: Rows,
    /// Cursor location after the previous write, used to elide redundant
    /// Set DDRAM Address commands for consecutive cells.
    cursor: Option<(u8, u8)>,
}

impl Hd44780 {
    /// Run the datasheet 4-bit initialization sequence and return a driver
    /// whose shadow buffer matches the cleared, blank display.
    pub fn init<B: LcdBus>(bus: &mut B) -> Self {
        bus.delay_ms(50);
        bus.write_nibble(false, 0x03);
        bus.delay_ms(5);
        bus.write_nibble(false, 0x03);
        bus.delay_us(150);
        bus.write_nibble(false, 0x03);
        bus.delay_us(150);
        bus.write_nibble(false, 0x02);
        bus.delay_us(150);

        write_byte(bus, false, 0x28); // 4-bit, 2 lines, 5x8 font
        write_byte(bus, false, 0x08); // display off
        write_byte(bus, false, 0x01); // clear display
        bus.delay_ms(2);
        write_byte(bus, false, 0x06); // entry mode: increment, no shift
        write_byte(bus, false, 0x0C); // display on, cursor off, blink off

        Self {
            shadow: [[b' '; COLS]; ROWS],
            cursor: None,
        }
    }

    pub fn shadow(&self) -> &Rows {
        &self.shadow
    }

    pub fn cursor(&self) -> Option<(u8, u8)> {
        self.cursor
    }

    /// Diff `viewport` against the shadow buffer and write only changed cells.
    ///
    /// Routine updates and scroll steps never issue Clear Display (`0x01`);
    /// cells are overwritten in place, using the shadow buffer so unchanged
    /// positions are skipped and consecutive changed cells share one address
    /// command.
    pub fn render<B: LcdBus>(&mut self, bus: &mut B, viewport: &Rows) {
        for row in 0..ROWS {
            for col in 0..COLS {
                let byte = viewport[row][col];
                if self.shadow[row][col] == byte {
                    continue;
                }
                if self.cursor != Some((row as u8, col as u8)) {
                    let base = if row == 0 { 0x00 } else { 0x40 };
                    write_byte(bus, false, 0x80 | (base + col as u8));
                    self.cursor = Some((row as u8, col as u8));
                }
                write_byte(bus, true, byte);
                self.shadow[row][col] = byte;
                // DDRAM auto-increments after a data write. At the end of a
                // 16-column row on a 1602 the address moves into unused DDRAM
                // (`0x10`/`0x50`), so invalidate cursor tracking.
                self.cursor = if col + 1 < COLS {
                    Some((row as u8, (col + 1) as u8))
                } else {
                    None
                };
            }
        }
    }
}

fn write_byte<B: LcdBus>(bus: &mut B, rs: bool, value: u8) {
    bus.write_nibble(rs, value >> 4);
    bus.write_nibble(rs, value & 0x0F);
    bus.delay_us(50);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, PartialEq, Eq)]
    enum Event {
        Nibble { rs: bool, nibble: u8 },
        DelayUs(u16),
        DelayMs(u16),
    }

    #[derive(Default)]
    struct MockLcdBus {
        events: Vec<Event>,
    }

    impl LcdBus for MockLcdBus {
        fn write_nibble(&mut self, rs: bool, nibble: u8) {
            assert!(nibble <= 0x0F, "nibble out of range: {nibble:#x}");
            self.events.push(Event::Nibble { rs, nibble });
        }

        fn delay_us(&mut self, us: u16) {
            self.events.push(Event::DelayUs(us));
        }

        fn delay_ms(&mut self, ms: u16) {
            self.events.push(Event::DelayMs(ms));
        }
    }

    fn decoded_writes(events: &[Event]) -> Vec<(bool, u8)> {
        let nibbles: Vec<(bool, u8)> = events
            .iter()
            .filter_map(|event| match *event {
                Event::Nibble { rs, nibble } => Some((rs, nibble)),
                _ => None,
            })
            .collect();
        assert_eq!(nibbles.len() % 2, 0, "odd number of nibble writes");
        nibbles
            .chunks_exact(2)
            .map(|pair| {
                assert_eq!(pair[0].0, pair[1].0, "RS changed between nibbles");
                (pair[0].0, (pair[0].1 << 4) | pair[1].1)
            })
            .collect()
    }

    fn assert_no_clear(writes: &[(bool, u8)]) {
        assert!(
            !writes.iter().any(|&(rs, value)| !rs && value == 0x01),
            "routine update emitted Clear Display: {writes:?}"
        );
    }

    fn render_into(lcd: &mut Hd44780, bus: &mut MockLcdBus, viewport: &Rows) {
        bus.events.clear();
        lcd.render(bus, viewport);
    }

    #[test]
    fn init_sequence_matches_datasheet_4bit_flow() {
        use Event::{DelayMs, DelayUs, Nibble};
        let mut bus = MockLcdBus::default();
        let lcd = Hd44780::init(&mut bus);
        let expected = vec![
            DelayMs(50),
            Nibble {
                rs: false,
                nibble: 0x03,
            },
            DelayMs(5),
            Nibble {
                rs: false,
                nibble: 0x03,
            },
            DelayUs(150),
            Nibble {
                rs: false,
                nibble: 0x03,
            },
            DelayUs(150),
            Nibble {
                rs: false,
                nibble: 0x02,
            },
            DelayUs(150),
            // 0x28: function set, 4-bit, 2 lines, 5x8
            Nibble {
                rs: false,
                nibble: 0x02,
            },
            Nibble {
                rs: false,
                nibble: 0x08,
            },
            DelayUs(50),
            // 0x08: display off
            Nibble {
                rs: false,
                nibble: 0x00,
            },
            Nibble {
                rs: false,
                nibble: 0x08,
            },
            DelayUs(50),
            // 0x01: clear display, then >= 2 ms
            Nibble {
                rs: false,
                nibble: 0x00,
            },
            Nibble {
                rs: false,
                nibble: 0x01,
            },
            DelayUs(50),
            DelayMs(2),
            // 0x06: entry mode
            Nibble {
                rs: false,
                nibble: 0x00,
            },
            Nibble {
                rs: false,
                nibble: 0x06,
            },
            DelayUs(50),
            // 0x0C: display on, cursor off, blink off
            Nibble {
                rs: false,
                nibble: 0x00,
            },
            Nibble {
                rs: false,
                nibble: 0x0C,
            },
            DelayUs(50),
        ];
        assert_eq!(bus.events, expected);
        assert_eq!(lcd.shadow(), &[[b' '; 16]; 2]);
        assert_eq!(lcd.cursor(), None);
    }

    #[test]
    fn full_row_uses_one_address_then_consecutive_data_writes() {
        let mut bus = MockLcdBus::default();
        let mut lcd = Hd44780::init(&mut bus);
        let mut viewport = [[b' '; 16]; 2];
        viewport[0] = *b"ABCDEFGHIJKLMNOP";
        render_into(&mut lcd, &mut bus, &viewport);

        let writes = decoded_writes(&bus.events);
        assert_eq!(writes[0], (false, 0x80));
        assert_eq!(writes.len(), 17, "one address + 16 data bytes");
        for (col, &(rs, value)) in writes[1..].iter().enumerate() {
            assert!(rs);
            assert_eq!(value, b'A' + col as u8);
        }
        assert_no_clear(&writes);
        assert_eq!(lcd.shadow(), &viewport);

        // Same viewport again: no bus activity at all.
        render_into(&mut lcd, &mut bus, &viewport);
        assert!(bus.events.is_empty());
    }

    #[test]
    fn row1_targets_ddram_0x40_and_sparse_cells_get_explicit_addresses() {
        let mut bus = MockLcdBus::default();
        let mut lcd = Hd44780::init(&mut bus);
        let mut viewport = [[b' '; 16]; 2];
        viewport[0][3] = b'X';
        viewport[1][5] = b'Y';
        render_into(&mut lcd, &mut bus, &viewport);

        let writes = decoded_writes(&bus.events);
        assert_eq!(
            writes,
            vec![
                (false, 0x80 | 3),
                (true, b'X'),
                (false, 0xC0 | 5),
                (true, b'Y')
            ]
        );
        assert_no_clear(&writes);
        assert_eq!(lcd.shadow(), &viewport);
    }

    #[test]
    fn diff_only_writes_changed_cells_and_runs() {
        let mut bus = MockLcdBus::default();
        let mut lcd = Hd44780::init(&mut bus);
        let mut viewport = [[b' '; 16]; 2];
        viewport[0] = *b"ABCDEFGHIJKLMNOP";
        render_into(&mut lcd, &mut bus, &viewport);

        // Contiguous change in columns 2..=4 shares one address command.
        viewport[0][2] = b'x';
        viewport[0][3] = b'y';
        viewport[0][4] = b'z';
        render_into(&mut lcd, &mut bus, &viewport);
        let writes = decoded_writes(&bus.events);
        assert_eq!(
            writes,
            vec![(false, 0x82), (true, b'x'), (true, b'y'), (true, b'z')]
        );
        assert_no_clear(&writes);

        // Non-contiguous changes each need an address command.
        viewport[0][0] = b'1';
        viewport[0][7] = b'7';
        render_into(&mut lcd, &mut bus, &viewport);
        let writes = decoded_writes(&bus.events);
        assert_eq!(
            writes,
            vec![(false, 0x80), (true, b'1'), (false, 0x87), (true, b'7')]
        );
        assert_no_clear(&writes);

        // Last column of row 0 followed by first column of row 1 must not rely
        // on DDRAM auto-increment across the row boundary.
        viewport[0][15] = b'Q';
        viewport[1][0] = b'!';
        render_into(&mut lcd, &mut bus, &viewport);
        let writes = decoded_writes(&bus.events);
        assert_eq!(
            writes,
            vec![(false, 0x8F), (true, b'Q'), (false, 0xC0), (true, b'!')]
        );
        assert_no_clear(&writes);
    }

    #[test]
    fn vertical_scroll_viewport_steps_never_clear_display() {
        let mut bus = MockLcdBus::default();
        let mut lcd = Hd44780::init(&mut bus);
        let mut line_a = [b' '; 16];
        let mut line_b = [b' '; 16];
        let mut line_c = [b' '; 16];
        line_a[..6].copy_from_slice(b"LINE A");
        line_b[..6].copy_from_slice(b"LINE B");
        line_c[..6].copy_from_slice(b"LINE C");

        render_into(&mut lcd, &mut bus, &[line_a, line_b]);
        let writes = decoded_writes(&bus.events);
        assert_no_clear(&writes);

        // Advance viewport one line: row0 becomes LINE B, row1 becomes LINE C.
        render_into(&mut lcd, &mut bus, &[line_b, line_c]);
        let writes = decoded_writes(&bus.events);
        assert_no_clear(&writes);
        // Both rows change in place; the first differing cell is row 0 column 5
        // ("LINE A" -> "LINE B").
        assert_eq!(writes[0], (false, 0x85));
        assert!(writes[1..].iter().any(|&(rs, _)| rs));
        assert_eq!(lcd.shadow()[0], line_b);
        assert_eq!(lcd.shadow()[1], line_c);

        // No spurious writes when the new viewport is already on screen.
        render_into(&mut lcd, &mut bus, &[line_b, line_c]);
        assert!(bus.events.is_empty());
    }

    #[test]
    fn high_nibble_is_sent_before_low_nibble() {
        let mut bus = MockLcdBus::default();
        let mut lcd = Hd44780::init(&mut bus);
        let mut viewport = [[b' '; 16]; 2];
        viewport[0][0] = b'A'; // 0x41 -> high 0x4, low 0x1
        render_into(&mut lcd, &mut bus, &viewport);
        let nibbles: Vec<Event> = bus
            .events
            .iter()
            .filter(|event| matches!(event, Event::Nibble { .. }))
            .cloned()
            .collect();
        assert_eq!(
            nibbles,
            vec![
                Event::Nibble {
                    rs: false,
                    nibble: 0x08
                },
                Event::Nibble {
                    rs: false,
                    nibble: 0x00
                },
                Event::Nibble {
                    rs: true,
                    nibble: 0x04
                },
                Event::Nibble {
                    rs: true,
                    nibble: 0x01
                },
            ]
        );
    }
}
