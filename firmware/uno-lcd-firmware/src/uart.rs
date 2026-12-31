//! Hardware USART0 RX at 57600 8N1 on PD0 with an interrupt-driven ring buffer.

use core::ptr::read_volatile;
use uno_relay_core::ring::RxRing;

use crate::regs::*;

/// 16 MHz / (8 * (34 + 1)) = 57142.9 baud (-0.79% error) with U2X0 = 1.
pub const UBRR0_VALUE: u16 = 34;

/// 128-byte SPSC ring buffer filled by the USART_RX ISR and drained in main.
pub static RX_RING: RxRing<128> = RxRing::new();

/// Configure USART0 for 57600 8N1 RX only (PD0, no TX to avoid back-powering
/// the ESP8266) and enable the RX-complete interrupt.
pub fn init() {
    unsafe {
        clear_bits(PRR, PRUSART0);
        // U2X0 = 1; asynchronous 8N1 (UCSZ01:00 = 11, UMSEL/UPM/USBS = 0).
        write(UCSR0A, U2X0);
        write(UBRR0H, (UBRR0_VALUE >> 8) as u8);
        write(UBRR0L, UBRR0_VALUE as u8);
        write(UCSR0C, UCSZ01 | UCSZ00);
        write(UCSR0B, RXCIE0 | RXEN0);
    }
}

/// `USART_RX_vect` (vector 18).
///
/// Capture status flags before reading UDR0 (which clears RXC0 and the error
/// flags), count framing/data-overrun errors, and push the byte into the ring.
#[export_name = "__vector_18"]
pub unsafe extern "avr-interrupt" fn usart_rx_isr() {
    let status = read_volatile(UCSR0A);
    let byte = read_volatile(UDR0);
    if status & (FE0 | DOR0) != 0 {
        RX_RING.note_framing_error();
    }
    RX_RING.push(byte);
}
