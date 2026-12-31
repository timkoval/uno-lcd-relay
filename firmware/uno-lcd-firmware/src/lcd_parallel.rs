//! 4-bit parallel HD44780 bus for the Arduino Uno pinout:
//! RS = D8 (PB0), E = D9 (PB1), D4-D7 = D4-D7 (PD4-PD7), RW = GND.
//! The onboard LED on D13 (PB5) is also driven from this module.

use uno_relay_core::hd44780::LcdBus;

use crate::regs::*;

const RS_BIT: u8 = 1 << 0; // PB0, Arduino D8
const E_BIT: u8 = 1 << 1; // PB1, Arduino D9
const LED_BIT: u8 = 1 << 5; // PB5, Arduino D13
const DATA_MASK: u8 = 0xF0; // PD4..PD7, Arduino D4..D7

pub struct ParallelLcdBus;

impl ParallelLcdBus {
    pub fn new() -> Self {
        unsafe {
            // PB0/PB1/LED outputs, initially low (RS=0, E=0, LED off).
            set_bits(DDRB, RS_BIT | E_BIT | LED_BIT);
            clear_bits(PORTB, RS_BIT | E_BIT | LED_BIT);
            // D4-D7 outputs, initially low. PD0 (USART0 RX) stays an input.
            set_bits(DDRD, DATA_MASK);
            clear_bits(PORTD, DATA_MASK);
        }
        Self
    }

    #[inline]
    fn drive_data(&mut self, nibble: u8) {
        unsafe {
            let portd = read(PORTD);
            write(PORTD, (portd & !DATA_MASK) | ((nibble & 0x0F) << 4));
        }
    }
}

impl LcdBus for ParallelLcdBus {
    fn write_nibble(&mut self, rs: bool, nibble: u8) {
        unsafe {
            clear_bits(PORTB, E_BIT);
            if rs {
                set_bits(PORTB, RS_BIT);
            } else {
                clear_bits(PORTB, RS_BIT);
            }
        }
        self.drive_data(nibble);
        delay_us(1);
        unsafe {
            set_bits(PORTB, E_BIT);
        }
        delay_us(1);
        unsafe {
            clear_bits(PORTB, E_BIT);
        }
        delay_us(1);
    }

    fn delay_us(&mut self, us: u16) {
        delay_us(us);
    }

    fn delay_ms(&mut self, ms: u16) {
        for _ in 0..ms {
            delay_us(1000);
        }
    }
}

/// Set the onboard D13 LED (active high).
pub fn status_led(on: bool) {
    unsafe {
        if on {
            set_bits(PORTB, LED_BIT);
        } else {
            clear_bits(PORTB, LED_BIT);
        }
    }
}

/// Busy-wait delay calibrated for 16 MHz: 14 NOPs plus loop overhead is slightly
/// longer than 1 us, giving safe margin for HD44780 minimum delays.
#[inline(never)]
pub fn delay_us(us: u16) {
    for _ in 0..us {
        unsafe {
            core::arch::asm!(
                "nop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop",
                options(nomem, nostack)
            );
        }
    }
}
