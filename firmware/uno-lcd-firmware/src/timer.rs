//! 1 ms Timer0 compare-match tick on the 16 MHz ATmega328P.

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};

use crate::regs::*;

/// 16 MHz / 64 prescale / 250 counts = 1000 Hz.
pub const OCR0A_VALUE: u8 = 249;

struct SharedMillis(UnsafeCell<u32>);
unsafe impl Sync for SharedMillis {}
static MILLIS: SharedMillis = SharedMillis(UnsafeCell::new(0));

/// Configure Timer0 in CTC mode with a 1 ms compare-match interrupt.
pub fn init() {
    unsafe {
        clear_bits(PRR, PRTIM0);
        write(TCCR0A, WGM01); // CTC on OCR0A
        write(TCCR0B, CS01 | CS00); // clk / 64
        write(TCNT0, 0);
        write(OCR0A, OCR0A_VALUE);
        write(TIFR0, OCF0A); // clear pending compare flag (write 1 to clear)
        write(TIMSK0, OCIE0A);
    }
}

/// `TIMER0_COMPA_vect` (vector 14).
#[export_name = "__vector_14"]
pub unsafe extern "avr-interrupt" fn timer0_compa_isr() {
    let ptr = MILLIS.0.get();
    let value = read_volatile(ptr);
    write_volatile(ptr, value.wrapping_add(1));
}

/// Snapshot the 32-bit millisecond counter atomically with respect to the ISR.
pub fn millis() -> u32 {
    unsafe {
        let sreg = read_sreg();
        core::arch::asm!("cli");
        let value = read_volatile(MILLIS.0.get());
        write_sreg(sreg);
        value
    }
}

/// Enable global interrupts (`sei`).
pub fn enable_interrupts() {
    unsafe {
        core::arch::asm!("sei");
    }
}

#[inline(always)]
unsafe fn read_sreg() -> u8 {
    let sreg: u8;
    core::arch::asm!("in {0}, 0x3f", out(reg) sreg, options(nomem, nostack));
    sreg
}

#[inline(always)]
unsafe fn write_sreg(sreg: u8) {
    // Restores the previous I bit, so this acts as conditional `sei`.
    core::arch::asm!("out 0x3f, {0}", in(reg) sreg, options(nomem, nostack));
}
