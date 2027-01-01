//! Postcard wire-compatible decoding of the `esp8266-rs` relay `Envelope`.
//!
//! The schema is:
//!
//! ```text
//! struct Envelope { version: u8, seq: u16, payload: Command }
//! enum Command {
//!     Ping,                              // variant 0
//!     SetPin { pin: u8, high: bool },    // variant 1
//!     SetPwm { pin: u8, duty: u8 },      // variant 2
//!     Text(String),                      // variant 3 (varint len + UTF-8)
//!     RawBytes(Vec<u8>),                 // variant 4 (varint len + bytes)
//!     Slides {                           // variant 5
//!         slides: Vec<Slide>,            // varint len (1..=6) + slides
//!         repeat: bool,
//!     },
//! }
//! struct Slide { top: String, bottom: String, hold_ms: u16 }
//! ```
//!
//! Integers in postcard are unsigned LEB128 varints. A payload is treated as
//! an `Envelope` only when it decodes completely with `version == 1` and **no
//! trailing bytes**; otherwise the whole CRC-verified payload is surfaced as
//! [`DecodedPayload::RawCurl`].

pub const PROTOCOL_VERSION: u8 = 1;
pub const MAX_SLIDES: usize = 6;
pub const MAX_SLIDE_LINE: usize = 16;

/// One slide of the `Command::Slides` variant (centered two-line frame).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlideRef<'a> {
    pub top: &'a str,
    pub bottom: &'a str,
    pub hold_ms: u16,
}

/// Fixed-capacity view over the decoded `slides` vec.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlidesRef<'a> {
    items: [SlideRef<'a>; MAX_SLIDES],
    len: u8,
    pub repeat: bool,
}

impl<'a> SlidesRef<'a> {
    pub fn len(&self) -> usize {
        self.len as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn as_slice(&self) -> &[SlideRef<'a>] {
        &self.items[..self.len as usize]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnvelopeRef<'a> {
    pub version: u8,
    pub seq: u16,
    pub payload: CommandRef<'a>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandRef<'a> {
    Ping,
    SetPin { pin: u8, high: bool },
    SetPwm { pin: u8, duty: u8 },
    Text(&'a str),
    RawBytes(&'a [u8]),
    Slides(SlidesRef<'a>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodedPayload<'a> {
    Envelope(EnvelopeRef<'a>),
    RawCurl(&'a [u8]),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireError {
    UnexpectedEnd,
    VarintOverflow,
    InvalidBool,
    InvalidUtf8,
    UnknownVariant(u32),
    InvalidSlides,
    TrailingBytes,
}

struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    fn is_empty(&self) -> bool {
        self.pos == self.data.len()
    }

    fn read_u8(&mut self) -> Result<u8, WireError> {
        let byte = *self.data.get(self.pos).ok_or(WireError::UnexpectedEnd)?;
        self.pos += 1;
        Ok(byte)
    }

    fn read_bool(&mut self) -> Result<bool, WireError> {
        match self.read_u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(WireError::InvalidBool),
        }
    }

    /// Unsigned LEB128 varint with a byte-count limit and value bound.
    fn read_varint(&mut self, max_bytes: u8, max_value: u32) -> Result<u32, WireError> {
        let mut value: u64 = 0;
        let mut shift = 0u32;
        for index in 0..max_bytes {
            let byte = self.read_u8()?;
            value |= ((byte & 0x7F) as u64) << shift;
            if byte & 0x80 == 0 {
                if value > max_value as u64 {
                    return Err(WireError::VarintOverflow);
                }
                return Ok(value as u32);
            }
            if index + 1 == max_bytes {
                return Err(WireError::VarintOverflow);
            }
            shift += 7;
        }
        Err(WireError::VarintOverflow)
    }

    fn read_seq(&mut self) -> Result<u16, WireError> {
        Ok(self.read_varint(3, u16::MAX as u32)? as u16)
    }

    fn read_variant(&mut self) -> Result<u32, WireError> {
        self.read_varint(5, u32::MAX)
    }

    fn read_bytes(&mut self, len: u32) -> Result<&'a [u8], WireError> {
        if len > self.remaining() as u32 {
            return Err(WireError::UnexpectedEnd);
        }
        let len = len as usize;
        let start = self.pos;
        self.pos += len;
        Ok(&self.data[start..self.pos])
    }

    fn read_length_prefixed_bytes(&mut self) -> Result<&'a [u8], WireError> {
        let len = self.read_varint(5, u32::MAX)?;
        self.read_bytes(len)
    }

    fn read_str(&mut self) -> Result<&'a str, WireError> {
        let bytes = self.read_length_prefixed_bytes()?;
        if is_valid_utf8(bytes) {
            // SAFETY: validated by is_valid_utf8 above.
            Ok(unsafe { core::str::from_utf8_unchecked(bytes) })
        } else {
            Err(WireError::InvalidUtf8)
        }
    }
}

#[inline]
fn is_cont(byte: u8) -> bool {
    byte & 0xC0 == 0x80
}

/// Compact UTF-8 validator that avoids core's 256-byte lookup table, which
/// would otherwise be copied into SRAM on AVR.
fn is_valid_utf8(bytes: &[u8]) -> bool {
    let len = bytes.len();
    let mut i = 0usize;
    while i < len {
        let b0 = bytes[i];
        if b0 < 0x80 {
            i += 1;
        } else if (0xC2..=0xDF).contains(&b0) {
            if i + 1 >= len || !is_cont(bytes[i + 1]) {
                return false;
            }
            i += 2;
        } else if b0 == 0xE0 {
            if i + 2 >= len || !(0xA0..=0xBF).contains(&bytes[i + 1]) || !is_cont(bytes[i + 2]) {
                return false;
            }
            i += 3;
        } else if (0xE1..=0xEC).contains(&b0) || (0xEE..=0xEF).contains(&b0) {
            if i + 2 >= len || !is_cont(bytes[i + 1]) || !is_cont(bytes[i + 2]) {
                return false;
            }
            i += 3;
        } else if b0 == 0xED {
            // Reject UTF-16 surrogate halves (second byte 0x80..=0x9F).
            if i + 2 >= len || !(0x80..=0x9F).contains(&bytes[i + 1]) || !is_cont(bytes[i + 2]) {
                return false;
            }
            i += 3;
        } else if b0 == 0xF0 {
            if i + 3 >= len
                || !(0x90..=0xBF).contains(&bytes[i + 1])
                || !is_cont(bytes[i + 2])
                || !is_cont(bytes[i + 3])
            {
                return false;
            }
            i += 4;
        } else if (0xF1..=0xF3).contains(&b0) {
            if i + 3 >= len
                || !is_cont(bytes[i + 1])
                || !is_cont(bytes[i + 2])
                || !is_cont(bytes[i + 3])
            {
                return false;
            }
            i += 4;
        } else if b0 == 0xF4 {
            if i + 3 >= len
                || !(0x80..=0x8F).contains(&bytes[i + 1])
                || !is_cont(bytes[i + 2])
                || !is_cont(bytes[i + 3])
            {
                return false;
            }
            i += 4;
        } else {
            return false;
        }
    }
    true
}

/// Strictly decode an `Envelope` from postcard bytes.
///
/// Structural errors, an unknown command variant, invalid UTF-8, or trailing
/// bytes after the envelope are reported as errors. The version field is
/// returned but not validated here; [`parse_payload`] enforces version 1.
pub fn decode_envelope_wire(bytes: &[u8]) -> Result<EnvelopeRef<'_>, WireError> {
    let mut reader = Reader::new(bytes);
    let version = reader.read_u8()?;
    let seq = reader.read_seq()?;
    let variant = reader.read_variant()?;
    let payload = match variant {
        0 => CommandRef::Ping,
        1 => CommandRef::SetPin {
            pin: reader.read_u8()?,
            high: reader.read_bool()?,
        },
        2 => CommandRef::SetPwm {
            pin: reader.read_u8()?,
            duty: reader.read_u8()?,
        },
        3 => CommandRef::Text(reader.read_str()?),
        4 => CommandRef::RawBytes(reader.read_length_prefixed_bytes()?),
        5 => {
            let count = reader.read_varint(2, MAX_SLIDES as u32)?;
            if count == 0 {
                return Err(WireError::InvalidSlides);
            }
            let empty = SlideRef {
                top: "",
                bottom: "",
                hold_ms: 0,
            };
            let mut items = [empty; MAX_SLIDES];
            for slot in items.iter_mut().take(count as usize) {
                let top = reader.read_str()?;
                let bottom = reader.read_str()?;
                let hold_ms = reader.read_varint(2, u16::MAX as u32)? as u16;
                *slot = SlideRef {
                    top,
                    bottom,
                    hold_ms,
                };
            }
            let repeat = reader.read_bool()?;
            CommandRef::Slides(SlidesRef {
                items,
                len: count as u8,
                repeat,
            })
        }
        other => return Err(WireError::UnknownVariant(other)),
    };
    if !reader.is_empty() {
        return Err(WireError::TrailingBytes);
    }
    Ok(EnvelopeRef {
        version,
        seq,
        payload,
    })
}

/// Decide whether a CRC-verified payload is a postcard envelope or raw data.
///
/// Envelope detection is strict: the entire payload must decode as an
/// `Envelope` and its version must equal [`PROTOCOL_VERSION`]. Everything
/// else, including empty payloads and payloads with trailing bytes after a
/// plausible envelope prefix, is returned as [`DecodedPayload::RawCurl`].
pub fn parse_payload(payload: &[u8]) -> DecodedPayload<'_> {
    match decode_envelope_wire(payload) {
        Ok(envelope) if envelope.version == PROTOCOL_VERSION => DecodedPayload::Envelope(envelope),
        _ => DecodedPayload::RawCurl(payload),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Payload bytes from `esp8266-rs/crates/protocol` (postcard 1.1.3).
    const PING_SEQ42_MSG: &[u8] = &[0x01, 0x2A, 0x00];
    const SETPIN_SEQ2_MSG: &[u8] = &[0x01, 0x02, 0x01, 0x05, 0x01];
    const SETPWM_SEQ3_MSG: &[u8] = &[0x01, 0x03, 0x02, 0x04, 0x80];
    const TEXT_HELLO_RELAY_SEQ4_MSG: &[u8] = &[
        0x01, 0x04, 0x03, 0x0B, 0x68, 0x65, 0x6C, 0x6C, 0x6F, 0x20, 0x72, 0x65, 0x6C, 0x61, 0x79,
    ];
    const TEXT_HELLO_SEQ7_MSG: &[u8] = &[0x01, 0x07, 0x03, 0x05, 0x48, 0x45, 0x4C, 0x4C, 0x4F];
    const TEXT_HELLO_AGAIN_SEQ10_MSG: &[u8] = &[
        0x01, 0x0A, 0x03, 0x0B, 0x48, 0x45, 0x4C, 0x4C, 0x4F, 0x2D, 0x41, 0x47, 0x41, 0x49, 0x4E,
    ];
    const TEXT_EMPTY_SEQ6_MSG: &[u8] = &[0x01, 0x06, 0x03, 0x00];
    const TEXT_MULTILINE_SEQ8_MSG: &[u8] = &[
        0x01, 0x08, 0x03, 0x14, 0x4C, 0x69, 0x6E, 0x65, 0x20, 0x31, 0x0A, 0x4C, 0x69, 0x6E, 0x65,
        0x20, 0x32, 0x0A, 0x4C, 0x69, 0x6E, 0x65, 0x20, 0x33,
    ];
    const RAWBYTES_SEQ5_MSG: &[u8] = &[0x01, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0xFF];
    const RAWBYTES_SEQ9_MSG: &[u8] = &[0x01, 0x09, 0x04, 0x03, 0x00, 0x01, 0xFF];
    const SETPIN_SEQ65535_LOW_MSG: &[u8] = &[0x01, 0xFF, 0xFF, 0x03, 0x01, 0x0D, 0x00];

    #[test]
    fn decodes_golden_ping() {
        assert_eq!(
            decode_envelope_wire(PING_SEQ42_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 42,
                payload: CommandRef::Ping,
            })
        );
    }

    #[test]
    fn decodes_golden_setpin_and_setpwm() {
        assert_eq!(
            decode_envelope_wire(SETPIN_SEQ2_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 2,
                payload: CommandRef::SetPin { pin: 5, high: true },
            })
        );
        assert_eq!(
            decode_envelope_wire(SETPWM_SEQ3_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 3,
                payload: CommandRef::SetPwm { pin: 4, duty: 128 },
            })
        );
        assert_eq!(
            decode_envelope_wire(SETPIN_SEQ65535_LOW_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: u16::MAX,
                payload: CommandRef::SetPin {
                    pin: 13,
                    high: false
                },
            })
        );
    }

    #[test]
    fn decodes_golden_text_variants() {
        assert_eq!(
            decode_envelope_wire(TEXT_HELLO_RELAY_SEQ4_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 4,
                payload: CommandRef::Text("hello relay"),
            })
        );
        assert_eq!(
            decode_envelope_wire(TEXT_HELLO_SEQ7_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 7,
                payload: CommandRef::Text("HELLO"),
            })
        );
        assert_eq!(
            decode_envelope_wire(TEXT_EMPTY_SEQ6_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 6,
                payload: CommandRef::Text(""),
            })
        );
        assert_eq!(
            decode_envelope_wire(TEXT_HELLO_AGAIN_SEQ10_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 10,
                payload: CommandRef::Text("HELLO-AGAIN"),
            })
        );
        assert_eq!(
            decode_envelope_wire(TEXT_MULTILINE_SEQ8_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 8,
                payload: CommandRef::Text("Line 1\nLine 2\nLine 3"),
            })
        );
    }

    #[test]
    fn decodes_golden_rawbytes() {
        assert_eq!(
            decode_envelope_wire(RAWBYTES_SEQ5_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 5,
                payload: CommandRef::RawBytes(&[0, 1, 2, 0xFF]),
            })
        );
        assert_eq!(
            decode_envelope_wire(RAWBYTES_SEQ9_MSG),
            Ok(EnvelopeRef {
                version: 1,
                seq: 9,
                payload: CommandRef::RawBytes(&[0, 1, 255]),
            })
        );
    }

    #[test]
    fn decodes_multi_byte_seq_and_length_varints() {
        // seq=300 encoded as 0xAC 0x02; 64-byte text length 0x40.
        let mut text64 = [0u8; 69];
        text64[..5].copy_from_slice(&[0x01, 0xAC, 0x02, 0x03, 0x40]);
        text64[5..].fill(b'x');
        let env = decode_envelope_wire(&text64).unwrap();
        assert_eq!(env.version, 1);
        assert_eq!(env.seq, 300);
        match env.payload {
            CommandRef::Text(s) => {
                assert_eq!(s.len(), 64);
                assert!(s.bytes().all(|b| b == b'x'));
            }
            other => panic!("unexpected payload: {other:?}"),
        }

        // seq=65535 (0xFF 0xFF 0x03) and 128-byte RawBytes length (0x80 0x01).
        let mut raw128 = [0u8; 135];
        raw128[..7].copy_from_slice(&[0x01, 0xFF, 0xFF, 0x03, 0x04, 0x80, 0x01]);
        raw128[7..].fill(0x5A);
        let env = decode_envelope_wire(&raw128).unwrap();
        assert_eq!(env.seq, u16::MAX);
        match env.payload {
            CommandRef::RawBytes(bytes) => {
                assert_eq!(bytes.len(), 128);
                assert!(bytes.iter().all(|&b| b == 0x5A));
            }
            other => panic!("unexpected payload: {other:?}"),
        }

        // 128-byte text length using a two-byte varint.
        let mut text128 = [0u8; 133];
        text128[..5].copy_from_slice(&[0x01, 0x01, 0x03, 0x80, 0x01]);
        text128[5..].fill(b'a');
        let env = decode_envelope_wire(&text128).unwrap();
        assert_eq!(env.seq, 1);
        match env.payload {
            CommandRef::Text(s) => assert_eq!(s.len(), 128),
            other => panic!("unexpected payload: {other:?}"),
        }
    }

    #[test]
    fn strict_trailing_bytes_fall_back_to_raw() {
        // Looks like version 1, seq 0, Ping (variant 0), followed by 'S'.
        let payload = [0x01, 0x00, 0x00, 0x53];
        assert_eq!(
            decode_envelope_wire(&payload),
            Err(WireError::TrailingBytes)
        );
        assert_eq!(parse_payload(&payload), DecodedPayload::RawCurl(&payload));
    }

    #[test]
    fn version_mismatch_and_invalid_envelopes_fall_back_to_raw() {
        let wrong_version = [0x00, 0x01, 0x00];
        assert_eq!(
            decode_envelope_wire(&wrong_version),
            Ok(EnvelopeRef {
                version: 0,
                seq: 1,
                payload: CommandRef::Ping,
            })
        );
        assert_eq!(
            parse_payload(&wrong_version),
            DecodedPayload::RawCurl(&wrong_version)
        );

        let cases: [&[u8]; 7] = [
            &[],
            &[0x01],
            &[0x01, 0x01, 0x06],             // unknown command variant 6
            &[0x01, 0x01, 0x01, 0x05, 0x02], // bool must be 0 or 1
            &[0x01, 0x01, 0x03, 0x01, 0xFF], // invalid UTF-8 text
            &[0x01, 0x01, 0x03, 0x80, 0x02], // length 256 with no data
            &[0x01, 0x80, 0x80, 0x80, 0x00], // seq varint too long
        ];
        for payload in cases {
            assert_eq!(
                parse_payload(payload),
                DecodedPayload::RawCurl(payload),
                "payload {payload:?}"
            );
        }
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x01, 0x06]),
            Err(WireError::UnknownVariant(6))
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x01, 0x05]),
            Err(WireError::UnexpectedEnd)
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x01, 0x01, 0x05, 0x02]),
            Err(WireError::InvalidBool)
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x01, 0x03, 0x01, 0xFF]),
            Err(WireError::InvalidUtf8)
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x01, 0x03, 0x80, 0x02]),
            Err(WireError::UnexpectedEnd)
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x80, 0x80, 0x80, 0x00]),
            Err(WireError::VarintOverflow)
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0xFF, 0xFF, 0x7F]),
            Err(WireError::VarintOverflow)
        );
        assert_eq!(
            decode_envelope_wire(&[0x01, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F]),
            Err(WireError::VarintOverflow)
        );
    }

    #[test]
    fn utf8_validation_matches_expected_rules() {
        let valid: [&[u8]; 6] = [
            b"",
            b"hello",
            "caf\u{e9}".as_bytes(),
            "\u{20AC}".as_bytes(),
            "\u{1F600}".as_bytes(),
            &[0x7F],
        ];
        for bytes in valid {
            let mut payload = vec![0x01, 0x07, 0x03, bytes.len() as u8];
            payload.extend_from_slice(bytes);
            let env = decode_envelope_wire(&payload).unwrap();
            match env.payload {
                CommandRef::Text(_) => {}
                other => panic!("unexpected: {other:?}"),
            }
        }

        let invalid: [&[u8]; 10] = [
            &[0x80],                   // stray continuation
            &[0xC0, 0x80],             // overlong NUL
            &[0xC1, 0xBF],             // overlong
            &[0xC2],                   // truncated 2-byte
            &[0xE0, 0x80, 0x80],       // overlong 3-byte
            &[0xE0, 0xA0],             // truncated 3-byte
            &[0xED, 0xA0, 0x80],       // surrogate U+D800
            &[0xF0, 0x80, 0x80, 0x80], // overlong 4-byte
            &[0xF4, 0x90, 0x80, 0x80], // > U+10FFFF
            &[0xFF],                   // invalid lead byte
        ];
        for bytes in invalid {
            let mut payload = vec![0x01, 0x07, 0x03, bytes.len() as u8];
            payload.extend_from_slice(bytes);
            assert_eq!(
                decode_envelope_wire(&payload),
                Err(WireError::InvalidUtf8),
                "bytes {bytes:?}"
            );
        }
    }

    #[test]
    fn parse_payload_accepts_valid_envelope_and_raw_text() {
        assert_eq!(
            parse_payload(TEXT_HELLO_SEQ7_MSG),
            DecodedPayload::Envelope(EnvelopeRef {
                version: 1,
                seq: 7,
                payload: CommandRef::Text("HELLO"),
            })
        );
        assert_eq!(parse_payload(b"hello"), DecodedPayload::RawCurl(b"hello"));
        assert_eq!(parse_payload(b""), DecodedPayload::RawCurl(b""));
    }
    #[test]
    fn decodes_slides_from_esp_golden_vector() {
        // postcard bytes from esp8266-rs for:
        // seq=42, Slides(repeat=false, [
        //   {"*Happy New Year*", "2027", 3000},
        //   {"Elina", "2027", 3000},
        // ]).
        let msg = [
            0x01, 0x2A, 0x05, 0x02, 0x10, 0x2A, 0x48, 0x61, 0x70, 0x70, 0x79, 0x20, 0x4E, 0x65,
            0x77, 0x20, 0x59, 0x65, 0x61, 0x72, 0x2A, 0x04, 0x32, 0x30, 0x32, 0x37, 0xB8, 0x17,
            0x05, 0x45, 0x6C, 0x69, 0x6E, 0x61, 0x04, 0x32, 0x30, 0x32, 0x37, 0xB8, 0x17, 0x00,
        ];
        let env = decode_envelope_wire(&msg).unwrap();
        assert_eq!(env.version, 1);
        assert_eq!(env.seq, 42);
        let CommandRef::Slides(slides) = env.payload else {
            panic!("expected slides, got {:?}", env.payload);
        };
        assert!(!slides.repeat);
        assert_eq!(slides.len(), 2);
        let items = slides.as_slice();
        assert_eq!(items[0].top, "*Happy New Year*");
        assert_eq!(items[0].bottom, "2027");
        assert_eq!(items[0].hold_ms, 3000);
        assert_eq!(items[1].top, "Elina");
        assert_eq!(items[1].bottom, "2027");
        assert_eq!(items[1].hold_ms, 3000);
        assert!(matches!(parse_payload(&msg), DecodedPayload::Envelope(_)));

        // Zero slides and more than MAX_SLIDES are rejected.
        let zero = [0x01, 0x01, 0x05, 0x00, 0x00];
        assert_eq!(decode_envelope_wire(&zero), Err(WireError::InvalidSlides));
        let seven = [
            0x01, 0x01, 0x05, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];
        assert_eq!(decode_envelope_wire(&seven), Err(WireError::VarintOverflow));
    }
}
