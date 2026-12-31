//! COBS framing, CRC16-XMODEM verification, and in-place frame decoding.
//!
//! Wire format (matches `esp8266-rs/crates/protocol`):
//! `COBS(payload || crc16_xmodem(payload).to_le_bytes()) || 0x00`.

/// Maximum payload carried inside a frame.
pub const MAX_PAYLOAD: usize = 256;
/// CRC width in bytes.
pub const CRC_LEN: usize = 2;
/// Frame buffer size, including the optional `0x00` delimiter.
pub const MAX_FRAME: usize = 264;
/// Maximum number of non-delimiter bytes collected for one frame.
const MAX_COLLECTED: usize = MAX_FRAME - 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    CrcMismatch,
    CorruptCobs,
    PayloadTooLarge,
    BufferTooSmall,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DropReason {
    Crc,
    CorruptCobs,
    Overflow,
}

/// Result of feeding one UART byte to [`InPlaceFrameDecoder`].
#[derive(Debug, PartialEq, Eq)]
pub enum FeedResult<'a> {
    /// No complete frame yet (or an empty frame delimiter was ignored).
    Pending,
    /// A CRC-verified payload is available, borrowed from the decoder buffer.
    Payload(&'a [u8]),
    /// A complete frame was discarded; the decoder is ready for the next frame.
    Dropped(DropReason),
}

/// CRC16-XMODEM: polynomial 0x1021, initial value 0x0000, no reflection, no
/// final XOR.
pub fn crc16_xmodem(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if crc & 0x8000 != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Decode COBS in place. Because COBS decoding always writes at or before the
/// current read index, the input can be overwritten with the decoded output.
///
/// Returns the number of decoded bytes, or `CorruptCobs` for malformed frames.
pub fn decode_cobs_in_place(buf: &mut [u8]) -> Result<usize, FrameError> {
    let len = buf.len();
    let mut read = 0usize;
    let mut write = 0usize;

    while read < len {
        let code = buf[read];
        if code == 0 {
            return Err(FrameError::CorruptCobs);
        }
        read += 1;
        let count = code as usize - 1;
        if read + count > len {
            return Err(FrameError::CorruptCobs);
        }
        // `write <= read - 1` holds here, so this overlaps safely toward the front.
        buf.copy_within(read..read + count, write);
        write += count;
        read += count;
        if code != 0xFF && read < len {
            // write < len because read < len and write <= read.
            buf[write] = 0;
            write += 1;
        }
    }

    Ok(write)
}

/// Streaming in-place COBS + CRC16 frame decoder.
///
/// Non-zero bytes are collected into a fixed 264-byte buffer. On the `0x00`
/// delimiter the frame is COBS-decoded in place, its CRC is verified, and a
/// borrow of the payload is returned. Overflow, malformed COBS, and CRC
/// mismatches drop the current frame and resynchronize on the next delimiter.
pub struct InPlaceFrameDecoder {
    buf: [u8; MAX_FRAME],
    len: u16,
    overflow: bool,
    crc_errors: u16,
    corrupt_errors: u16,
    overflows: u16,
    frames_ok: u16,
    frames_dropped: u16,
}

impl InPlaceFrameDecoder {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_FRAME],
            len: 0,
            overflow: false,
            crc_errors: 0,
            corrupt_errors: 0,
            overflows: 0,
            frames_ok: 0,
            frames_dropped: 0,
        }
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.overflow = false;
    }

    /// Feed one UART byte. The returned payload, if any, borrows the internal
    /// frame buffer and is invalidated by the next call to `feed`.
    pub fn feed(&mut self, byte: u8) -> FeedResult<'_> {
        if byte != 0 {
            let len = self.len as usize;
            if len < MAX_COLLECTED {
                self.buf[len] = byte;
                self.len += 1;
            } else if !self.overflow {
                self.overflow = true;
                self.overflows = self.overflows.saturating_add(1);
            }
            return FeedResult::Pending;
        }

        // Delimiter: always resets frame state before returning.
        if self.overflow {
            self.len = 0;
            self.overflow = false;
            self.frames_dropped = self.frames_dropped.saturating_add(1);
            return FeedResult::Dropped(DropReason::Overflow);
        }

        let encoded_len = self.len as usize;
        self.len = 0;
        if encoded_len == 0 {
            // Empty frame (e.g. consecutive delimiters or idle boot noise).
            return FeedResult::Pending;
        }

        let decoded_len = match decode_cobs_in_place(&mut self.buf[..encoded_len]) {
            Ok(n) => n,
            Err(_) => {
                self.corrupt_errors = self.corrupt_errors.saturating_add(1);
                self.frames_dropped = self.frames_dropped.saturating_add(1);
                return FeedResult::Dropped(DropReason::CorruptCobs);
            }
        };

        if decoded_len < CRC_LEN {
            self.corrupt_errors = self.corrupt_errors.saturating_add(1);
            self.frames_dropped = self.frames_dropped.saturating_add(1);
            return FeedResult::Dropped(DropReason::CorruptCobs);
        }

        let payload_len = decoded_len - CRC_LEN;
        if payload_len > MAX_PAYLOAD {
            self.corrupt_errors = self.corrupt_errors.saturating_add(1);
            self.frames_dropped = self.frames_dropped.saturating_add(1);
            return FeedResult::Dropped(DropReason::CorruptCobs);
        }

        let expected = u16::from_le_bytes([self.buf[payload_len], self.buf[payload_len + 1]]);
        if crc16_xmodem(&self.buf[..payload_len]) != expected {
            self.crc_errors = self.crc_errors.saturating_add(1);
            self.frames_dropped = self.frames_dropped.saturating_add(1);
            return FeedResult::Dropped(DropReason::Crc);
        }

        self.frames_ok = self.frames_ok.saturating_add(1);
        FeedResult::Payload(&self.buf[..payload_len])
    }

    pub fn crc_errors(&self) -> u16 {
        self.crc_errors
    }

    /// Malformed COBS, truncated frames, or decoded payloads over 256 bytes.
    pub fn corrupt_errors(&self) -> u16 {
        self.corrupt_errors
    }

    pub fn overflows(&self) -> u16 {
        self.overflows
    }

    pub fn frames_ok(&self) -> u16 {
        self.frames_ok
    }

    pub fn frames_dropped(&self) -> u16 {
        self.frames_dropped
    }

    /// Total frame-level errors, saturating at `u16::MAX`.
    pub fn total_errors(&self) -> u16 {
        self.crc_errors
            .saturating_add(self.corrupt_errors)
            .saturating_add(self.overflows)
    }
}

impl Default for InPlaceFrameDecoder {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PING_SEQ42_FRAME: &[u8] = &[0x03, 0x01, 0x2A, 0x03, 0x1D, 0xDE, 0x00];

    fn cobs_encode_vec(input: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; input.len() + input.len() / 254 + 2];
        let mut write = 1usize;
        let mut code_pos = 0usize;
        let mut code = 1u8;
        for &byte in input {
            if byte == 0 {
                out[code_pos] = code;
                code_pos = write;
                write += 1;
                code = 1;
            } else {
                out[write] = byte;
                write += 1;
                code = code.wrapping_add(1);
                if code == 0xFF {
                    out[code_pos] = code;
                    code_pos = write;
                    write += 1;
                    code = 1;
                }
            }
        }
        out[code_pos] = code;
        out.truncate(write);
        out
    }

    fn encode_body(body: &[u8]) -> Vec<u8> {
        let mut frame = cobs_encode_vec(body);
        frame.push(0x00);
        frame
    }

    fn encode_frame_local(payload: &[u8]) -> Vec<u8> {
        assert!(payload.len() <= MAX_PAYLOAD);
        let mut body = Vec::with_capacity(payload.len() + CRC_LEN);
        body.extend_from_slice(payload);
        body.extend_from_slice(&crc16_xmodem(payload).to_le_bytes());
        encode_body(&body)
    }

    fn feed_all(decoder: &mut InPlaceFrameDecoder, bytes: &[u8]) -> Vec<(bool, Vec<u8>)> {
        let mut events = Vec::new();
        for &byte in bytes {
            match decoder.feed(byte) {
                FeedResult::Pending => {}
                FeedResult::Payload(payload) => events.push((true, payload.to_vec())),
                FeedResult::Dropped(reason) => events.push((false, vec![reason as u8])),
            }
        }
        events
    }

    #[test]
    fn crc16_known_vector() {
        assert_eq!(crc16_xmodem(b"123456789"), 0x31C3);
        assert_eq!(crc16_xmodem(b""), 0x0000);
    }

    #[test]
    fn cobs_decode_in_place_edge_cases() {
        let mut buf = [];
        assert_eq!(decode_cobs_in_place(&mut buf), Ok(0));

        let mut buf = [0x01];
        assert_eq!(decode_cobs_in_place(&mut buf), Ok(0));

        let mut buf = [0x03, 0x01, 0x02, 0x01];
        assert_eq!(decode_cobs_in_place(&mut buf), Ok(3));
        assert_eq!(&buf[..3], &[0x01, 0x02, 0x00]);

        // Code byte claims more bytes than remain.
        let mut buf = [0x05, 0x01, 0x02];
        assert_eq!(decode_cobs_in_place(&mut buf), Err(FrameError::CorruptCobs));

        // Round-trip through the reference encoder for zero/non-zero mixes.
        for input in [
            &[0u8][..],
            &[1][..],
            &[0, 0, 0][..],
            &[1, 2, 3, 4][..],
            &[0, 1, 0, 2, 0, 0, 3][..],
            &[0xFF; 254][..],
            &[0xAA, 0, 0xBB][..],
        ] {
            let encoded = cobs_encode_vec(input);
            assert!(encoded.iter().all(|&b| b != 0));
            let mut buf = [0u8; 300];
            buf[..encoded.len()].copy_from_slice(&encoded);
            let decoded_len = decode_cobs_in_place(&mut buf[..encoded.len()]).unwrap();
            assert_eq!(&buf[..decoded_len], input);
        }
    }

    #[test]
    fn decodes_golden_frame_byte_by_byte() {
        let mut decoder = InPlaceFrameDecoder::new();
        for &byte in &PING_SEQ42_FRAME[..PING_SEQ42_FRAME.len() - 1] {
            assert_eq!(decoder.feed(byte), FeedResult::Pending);
        }
        match decoder.feed(0x00) {
            FeedResult::Payload(payload) => assert_eq!(payload, &[0x01, 0x2A, 0x00]),
            other => panic!("unexpected result: {other:?}"),
        }
        assert_eq!(decoder.frames_ok(), 1);
        assert_eq!(decoder.total_errors(), 0);
        // A following empty delimiter is ignored, not counted as an error.
        assert_eq!(decoder.feed(0x00), FeedResult::Pending);
        assert_eq!(decoder.total_errors(), 0);
    }

    #[test]
    fn delimiter_is_required_to_emit_and_trailing_delimiter_is_optional_on_wire() {
        let mut frame = encode_frame_local(b"hello");
        let mut decoder = InPlaceFrameDecoder::new();
        for &byte in &frame[..frame.len() - 1] {
            assert_eq!(decoder.feed(byte), FeedResult::Pending);
        }
        assert!(matches!(decoder.feed(0x00), FeedResult::Payload(b"hello")));
        // Decoder also accepts a frame passed directly without the final 0x00
        // only once the next delimiter arrives; a second delimiter resets.
        assert_eq!(decoder.feed(0x00), FeedResult::Pending);
        frame.pop();
        let mut events = feed_all(&mut decoder, &frame);
        events.extend(feed_all(&mut decoder, &[0x00]));
        assert_eq!(events.len(), 1);
        assert_eq!(events[0], (true, b"hello".to_vec()));
    }

    #[test]
    fn roundtrips_empty_and_extreme_length_payloads() {
        let zero_256 = [0u8; MAX_PAYLOAD];
        let aa_254 = [0xAAu8; 254];
        let aa_255 = [0xAAu8; 255];
        let aa_256 = [0xAAu8; 256];
        let alt: Vec<u8> = (0..MAX_PAYLOAD)
            .map(|i| {
                if i % 3 == 0 {
                    0
                } else {
                    (i as u8).wrapping_mul(7) | 1
                }
            })
            .collect();
        let cases: Vec<&[u8]> = vec![
            b"",
            b"a",
            b"\0",
            b"hello\0world",
            &[0u8; 16],
            &zero_256,
            &aa_254,
            &aa_255,
            &aa_256,
            &alt,
        ];
        for payload in cases {
            let frame = encode_frame_local(payload);
            let mut decoder = InPlaceFrameDecoder::new();
            let mut last = None;
            for &byte in &frame {
                if let FeedResult::Payload(part) = decoder.feed(byte) {
                    last = Some(part.to_vec());
                }
            }
            assert_eq!(
                last.as_deref(),
                Some(payload),
                "payload len {}",
                payload.len()
            );
            assert_eq!(decoder.frames_ok(), 1);
            assert_eq!(decoder.total_errors(), 0);
        }
    }

    #[test]
    fn rejects_bad_crc_and_recovers() {
        let mut bad = encode_frame_local(b"hello");
        bad[2] ^= 0x01;
        let good = encode_frame_local(b"after");
        let mut stream = bad;
        stream.extend_from_slice(&good);

        let mut decoder = InPlaceFrameDecoder::new();
        let events = feed_all(&mut decoder, &stream);
        assert_eq!(events.len(), 2);
        assert_eq!(events[0], (false, vec![DropReason::Crc as u8]));
        assert_eq!(events[1], (true, b"after".to_vec()));
        assert_eq!(decoder.crc_errors(), 1);
        assert_eq!(decoder.corrupt_errors(), 0);
        assert_eq!(decoder.overflows(), 0);
        assert_eq!(decoder.frames_ok(), 1);
        assert_eq!(decoder.frames_dropped(), 1);
    }

    #[test]
    fn rejects_malformed_cobs_and_oversized_payloads_then_recovers() {
        let mut decoder = InPlaceFrameDecoder::new();
        // Code byte 5 expects 4 data bytes but only 2 are present.
        let events = feed_all(&mut decoder, &[0x05, 0x01, 0x02, 0x00]);
        assert_eq!(events, vec![(false, vec![DropReason::CorruptCobs as u8])]);
        assert_eq!(decoder.corrupt_errors(), 1);

        // Decoded length < 2 (missing CRC).
        assert_eq!(decoder.feed(0x01), FeedResult::Pending);
        assert_eq!(
            decoder.feed(0x00),
            FeedResult::Dropped(DropReason::CorruptCobs)
        );
        assert_eq!(decoder.corrupt_errors(), 2);

        // Decoded payload of 257 bytes exceeds MAX_PAYLOAD.
        let mut body = vec![0u8; 257];
        body.extend_from_slice(&crc16_xmodem(&[0u8; 257]).to_le_bytes());
        let oversized = encode_body(&body);
        let events = feed_all(&mut decoder, &oversized);
        assert_eq!(events, vec![(false, vec![DropReason::CorruptCobs as u8])]);
        assert_eq!(decoder.corrupt_errors(), 3);

        // Recovery on the next valid frame.
        let good = encode_frame_local(b"recovered");
        let events = feed_all(&mut decoder, &good);
        assert_eq!(events, vec![(true, b"recovered".to_vec())]);
        assert_eq!(decoder.frames_ok(), 1);
    }

    #[test]
    fn overflow_drops_until_delimiter_and_recovers() {
        let mut decoder = InPlaceFrameDecoder::new();
        // 263 non-zero bytes fit in the collection buffer (though they are not
        // a valid frame); the 264th triggers overflow exactly once.
        for _ in 0..264 {
            assert_eq!(decoder.feed(0xAA), FeedResult::Pending);
        }
        for _ in 0..10 {
            assert_eq!(decoder.feed(0x55), FeedResult::Pending);
        }
        assert_eq!(decoder.overflows(), 1);
        assert_eq!(
            decoder.feed(0x00),
            FeedResult::Dropped(DropReason::Overflow)
        );
        assert_eq!(decoder.overflows(), 1);

        let good = encode_frame_local(b"ok");
        let events = feed_all(&mut decoder, &good);
        assert_eq!(events, vec![(true, b"ok".to_vec())]);
        assert_eq!(decoder.frames_ok(), 1);
    }

    #[test]
    fn noise_boot_garbage_and_truncated_frames_resynchronize() {
        let frame1 = encode_frame_local(b"first");
        let frame2 = encode_frame_local(b"second");
        let mut stream = Vec::new();

        // Simulated 74880-baud UART0 boot garbage including NULs and 0xFF.
        stream.extend_from_slice(&[0x00, 0xFF, 0xAA, 0x01, 0x00, 0x55, 0xFF, 0x00, 0x00]);
        // A truncated frame followed by a delimiter.
        stream.extend_from_slice(&frame1[..frame1.len() / 2]);
        stream.push(0x00);
        // Random garbage frame.
        stream.extend_from_slice(b"\x04\x05garbage\x00");
        // Complete valid frame, then a byte-flipped frame, then another valid one.
        stream.extend_from_slice(&frame1);
        let mut flipped = frame2.clone();
        let flip_index = flipped.len() / 2;
        flipped[flip_index] ^= 0x80;
        stream.extend_from_slice(&flipped);
        stream.extend_from_slice(&frame2);
        // Unterminated trailing garbage must just remain pending.
        stream.extend_from_slice(&[0x01, 0x02, 0x03]);

        let mut decoder = InPlaceFrameDecoder::new();
        let events = feed_all(&mut decoder, &stream);
        let payloads: Vec<Vec<u8>> = events
            .iter()
            .filter(|(ok, _)| *ok)
            .map(|(_, data)| data.clone())
            .collect();
        assert_eq!(payloads, vec![b"first".to_vec(), b"second".to_vec()]);
        assert_eq!(decoder.frames_ok(), 2);
        let dropped = events.iter().filter(|(ok, _)| !*ok).count();
        assert!(dropped >= 2, "noise and flipped frames must be dropped");
        assert!(decoder.crc_errors() >= 1, "flipped data byte must fail CRC");
    }

    #[test]
    fn empty_delimiters_are_ignored_silently() {
        let mut decoder = InPlaceFrameDecoder::new();
        for _ in 0..100 {
            assert_eq!(decoder.feed(0x00), FeedResult::Pending);
        }
        assert_eq!(decoder.frames_ok(), 0);
        assert_eq!(decoder.total_errors(), 0);
        assert_eq!(decoder.frames_dropped(), 0);
    }
}
