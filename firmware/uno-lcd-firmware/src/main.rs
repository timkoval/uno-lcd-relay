#![no_std]
#![no_main]
#![feature(abi_avr_interrupt)]
#![feature(asm_experimental_arch)]

mod lcd_parallel;
mod regs;
mod timer;
mod uart;

use core::panic::PanicInfo;

use lcd_parallel::ParallelLcdBus;
use regs::*;
use uno_relay_core::display::{DisplayState, PingStats};
use uno_relay_core::frame::{FeedResult, InPlaceFrameDecoder};
use uno_relay_core::hd44780::{Hd44780, LcdBus};
use uno_relay_core::protocol::{parse_payload, CommandRef, DecodedPayload};
use uno_relay_core::ring::RxRing;

const LED_PULSE_MS: u32 = 30;
const PING_LED_MS: u32 = 500;

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    unsafe {
        core::arch::asm!("cli");
        set_bits(DDRB, 1 << 5);
        loop {
            set_bits(PORTB, 1 << 5);
            for _ in 0..20_000 {
                core::arch::asm!("nop", options(nomem, nostack));
            }
            clear_bits(PORTB, 1 << 5);
            for _ in 0..20_000 {
                core::arch::asm!("nop", options(nomem, nostack));
            }
        }
    }
}

fn total_errors(decoder: &InPlaceFrameDecoder, ring: &RxRing<128>) -> u16 {
    decoder
        .crc_errors()
        .saturating_add(decoder.corrupt_errors())
        .saturating_add(decoder.overflows())
        .saturating_add(ring.overruns())
        .saturating_add(ring.framing_errs())
}

#[no_mangle]
pub extern "C" fn main() -> ! {
    // Bring up the LCD and show the boot banner before enabling interrupts.
    let mut bus = ParallelLcdBus::new();
    for _ in 0..3 {
        lcd_parallel::status_led(true);
        bus.delay_ms(100);
        lcd_parallel::status_led(false);
        bus.delay_ms(100);
    }

    let mut lcd = Hd44780::init(&mut bus);
    let mut display = DisplayState::new();
    let mut decoder = InPlaceFrameDecoder::new();
    let initial_viewport = display.viewport();
    lcd.render(&mut bus, &initial_viewport);

    timer::init();
    uart::init();
    timer::enable_interrupts();
    let mut last_ms = timer::millis();
    let mut rx_frames: u16 = 0;

    let mut led_active = false;
    let mut led_start: u32 = 0;
    let mut led_duration: u32 = 0;

    loop {
        // Drain all received bytes first so the ring never backs up during
        // LCD writes (which run with interrupts enabled).
        while let Some(byte) = uart::RX_RING.pop() {
            // Snapshot counters before feeding: a successful frame does not
            // change error counters, and the payload borrow keeps `decoder`
            // exclusively borrowed until it has been dispatched.
            let errors = total_errors(&decoder, &uart::RX_RING);
            match decoder.feed(byte) {
                FeedResult::Pending | FeedResult::Dropped(_) => {}
                FeedResult::Payload(payload) => {
                    rx_frames = rx_frames.saturating_add(1);
                    let stats = PingStats { rx_frames, errors };
                    let mut is_ping = false;
                    match parse_payload(payload) {
                        DecodedPayload::Envelope(envelope) => {
                            is_ping = matches!(envelope.payload, CommandRef::Ping);
                            display.apply_envelope(&envelope, stats);
                        }
                        DecodedPayload::RawCurl(raw) => display.show_raw_curl(raw),
                    }

                    // Valid-frame / Ping heartbeat pulse on D13.
                    let now = timer::millis();
                    lcd_parallel::status_led(true);
                    led_active = true;
                    led_start = now;
                    led_duration = if is_ping { PING_LED_MS } else { LED_PULSE_MS };

                    let viewport = display.viewport();
                    lcd.render(&mut bus, &viewport);
                }
            }
        }

        let now = timer::millis();
        let elapsed = now.wrapping_sub(last_ms);
        last_ms = now;
        if elapsed != 0 {
            let tick_ms = elapsed.min(u16::MAX as u32) as u16;
            display.tick(tick_ms);
            let viewport = display.viewport();
            lcd.render(&mut bus, &viewport);
        }

        if led_active && now.wrapping_sub(led_start) >= led_duration {
            lcd_parallel::status_led(false);
            led_active = false;
        }
    }
}
