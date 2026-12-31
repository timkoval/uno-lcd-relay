//! ATmega328P register addresses and bit masks used by the firmware.
//!
//! Register addresses are data-space addresses (I/O address + 0x20), matching
//! `avr/io.h` / `iom328p.h`.

use core::ptr::{read_volatile, write_volatile};

// Port B / Port D (Arduino D8/D9/D13 and D4-D7/LED).
pub const DDRB: *mut u8 = 0x24 as *mut u8;
pub const PORTB: *mut u8 = 0x25 as *mut u8;
pub const DDRD: *mut u8 = 0x2A as *mut u8;
pub const PORTD: *mut u8 = 0x2B as *mut u8;

// Power reduction register.
pub const PRR: *mut u8 = 0x64 as *mut u8;
pub const PRUSART0: u8 = 1 << 1;
pub const PRTIM0: u8 = 1 << 5;

// Timer/Counter0 (1 ms CTC tick).
pub const TIFR0: *mut u8 = 0x35 as *mut u8;
pub const TCCR0A: *mut u8 = 0x44 as *mut u8;
pub const TCCR0B: *mut u8 = 0x45 as *mut u8;
pub const TCNT0: *mut u8 = 0x46 as *mut u8;
pub const OCR0A: *mut u8 = 0x47 as *mut u8;
pub const TIMSK0: *mut u8 = 0x6E as *mut u8;

pub const OCIE0A: u8 = 1 << 1;
pub const OCF0A: u8 = 1 << 1;
pub const WGM01: u8 = 1 << 1;
pub const CS01: u8 = 1 << 1;
pub const CS00: u8 = 1 << 0;

// USART0.
pub const UCSR0A: *mut u8 = 0xC0 as *mut u8;
pub const UCSR0B: *mut u8 = 0xC1 as *mut u8;
pub const UCSR0C: *mut u8 = 0xC2 as *mut u8;
pub const UBRR0L: *mut u8 = 0xC4 as *mut u8;
pub const UBRR0H: *mut u8 = 0xC5 as *mut u8;
pub const UDR0: *mut u8 = 0xC6 as *mut u8;

pub const FE0: u8 = 1 << 4;
pub const DOR0: u8 = 1 << 3;
pub const U2X0: u8 = 1 << 1;

pub const RXCIE0: u8 = 1 << 7;
pub const RXEN0: u8 = 1 << 4;
pub const UCSZ01: u8 = 1 << 2;
pub const UCSZ00: u8 = 1 << 1;

#[inline(always)]
pub unsafe fn read(reg: *mut u8) -> u8 {
    read_volatile(reg)
}

#[inline(always)]
pub unsafe fn write(reg: *mut u8, value: u8) {
    write_volatile(reg, value);
}

#[inline(always)]
pub unsafe fn set_bits(reg: *mut u8, mask: u8) {
    write_volatile(reg, read_volatile(reg) | mask);
}

#[inline(always)]
pub unsafe fn clear_bits(reg: *mut u8, mask: u8) {
    write_volatile(reg, read_volatile(reg) & !mask);
}
