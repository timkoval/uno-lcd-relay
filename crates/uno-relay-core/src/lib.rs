#![cfg_attr(not(test), no_std)]
//! Platform-independent core for the `uno-lcd-relay` display-only receiver.
//!
//! The modules cover the complete host-testable pipeline used by the AVR
//! firmware:
//!
//! - [`ring`]: single-producer/single-consumer UART byte ring buffer.
//! - [`frame`]: COBS decoding, CRC16-XMODEM verification, and resynchronization.
//! - [`protocol`]: strict postcard `Envelope` decoding with raw `curl` fallback.
//! - [`hd44780`]: 4-bit HD44780 driver with a 2x16 shadow buffer and diffing.
//! - [`display`]: 16x2 layout, hard wrapping, stepped line reader, and Ping overlay.

pub mod display;
pub mod frame;
pub mod hd44780;
pub mod protocol;
pub mod ring;

pub use display::{DisplayState, PingStats, Viewport, STEP_DWELL_MS};
pub use frame::{DropReason, FeedResult, FrameError, InPlaceFrameDecoder, MAX_FRAME, MAX_PAYLOAD};
pub use hd44780::{Hd44780, LcdBus};
pub use protocol::{
    decode_envelope_wire, parse_payload, CommandRef, DecodedPayload, EnvelopeRef, SlideRef,
    SlidesRef, WireError, MAX_SLIDES, MAX_SLIDE_LINE, PROTOCOL_VERSION,
};
pub use ring::RxRing;
