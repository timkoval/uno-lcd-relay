use core::cell::UnsafeCell;
use core::sync::atomic::{compiler_fence, Ordering};

/// Lock-free SPSC byte ring buffer sized to a power of two.
///
/// One slot is kept empty to distinguish full from empty, so an `RxRing<N>`
/// stores at most `N - 1` bytes. The ISR calls [`RxRing::push`] and the main
/// loop calls [`RxRing::pop`]; head and tail are single-byte volatile accesses
/// with compiler fences, which is sufficient on 8-bit AVR.
pub struct RxRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: UnsafeCell<u8>,
    tail: UnsafeCell<u8>,
    overruns: UnsafeCell<u16>,
    framing_errs: UnsafeCell<u16>,
}

// Access is strictly SPSC: `head` is written only by the producer, `tail` only
// by the consumer, and the data slot is published with a release fence before
// the head update and observed with an acquire fence after reading head.
unsafe impl<const N: usize> Sync for RxRing<N> {}

impl<const N: usize> RxRing<N> {
    pub const fn new() -> Self {
        assert!(N >= 2, "ring size must be at least 2");
        assert!(N.is_power_of_two(), "ring size must be a power of two");
        assert!(N <= 256, "ring size must fit in a u8 index");
        Self {
            buf: UnsafeCell::new([0u8; N]),
            head: UnsafeCell::new(0),
            tail: UnsafeCell::new(0),
            overruns: UnsafeCell::new(0),
            framing_errs: UnsafeCell::new(0),
        }
    }

    #[inline]
    fn mask() -> usize {
        N - 1
    }

    /// Push one byte from the producer (ISR) side. Returns `false` on overrun.
    #[inline]
    pub fn push(&self, byte: u8) -> bool {
        let mask = Self::mask();
        let head = unsafe { core::ptr::read_volatile(self.head.get()) } as usize;
        let tail = unsafe { core::ptr::read_volatile(self.tail.get()) } as usize;
        let next = (head + 1) & mask;
        if next == tail {
            unsafe {
                let over = core::ptr::read_volatile(self.overruns.get());
                core::ptr::write_volatile(self.overruns.get(), over.saturating_add(1));
            }
            return false;
        }
        unsafe {
            let buf = self.buf.get() as *mut u8;
            core::ptr::write_volatile(buf.add(head), byte);
        }
        compiler_fence(Ordering::Release);
        unsafe {
            core::ptr::write_volatile(self.head.get(), next as u8);
        }
        true
    }

    /// Pop one byte from the consumer (main loop) side.
    #[inline]
    pub fn pop(&self) -> Option<u8> {
        let mask = Self::mask();
        let tail = unsafe { core::ptr::read_volatile(self.tail.get()) } as usize;
        compiler_fence(Ordering::Acquire);
        let head = unsafe { core::ptr::read_volatile(self.head.get()) } as usize;
        if tail == head {
            return None;
        }
        let byte = unsafe {
            let buf = self.buf.get() as *const u8;
            core::ptr::read_volatile(buf.add(tail))
        };
        unsafe {
            core::ptr::write_volatile(self.tail.get(), ((tail + 1) & mask) as u8);
        }
        compiler_fence(Ordering::Release);
        Some(byte)
    }

    /// Usable capacity (one slot is reserved to detect a full ring).
    pub const fn capacity(&self) -> usize {
        N - 1
    }

    pub fn len(&self) -> usize {
        let head = unsafe { core::ptr::read_volatile(self.head.get()) } as usize;
        let tail = unsafe { core::ptr::read_volatile(self.tail.get()) } as usize;
        head.wrapping_sub(tail) & Self::mask()
    }

    pub fn is_empty(&self) -> bool {
        let head = unsafe { core::ptr::read_volatile(self.head.get()) };
        let tail = unsafe { core::ptr::read_volatile(self.tail.get()) };
        head == tail
    }

    pub fn is_full(&self) -> bool {
        let head = unsafe { core::ptr::read_volatile(self.head.get()) } as usize;
        let tail = unsafe { core::ptr::read_volatile(self.tail.get()) } as usize;
        ((head + 1) & Self::mask()) == tail
    }

    pub fn overruns(&self) -> u16 {
        unsafe { core::ptr::read_volatile(self.overruns.get()) }
    }

    pub fn framing_errs(&self) -> u16 {
        unsafe { core::ptr::read_volatile(self.framing_errs.get()) }
    }

    /// Record a UART framing or data-overrun error from the RX ISR.
    #[inline]
    pub fn note_framing_error(&self) {
        unsafe {
            let errs = core::ptr::read_volatile(self.framing_errs.get());
            core::ptr::write_volatile(self.framing_errs.get(), errs.saturating_add(1));
        }
    }
}

impl<const N: usize> Default for RxRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_single_byte() {
        let ring: RxRing<8> = RxRing::new();
        assert!(ring.is_empty());
        assert_eq!(ring.len(), 0);
        assert_eq!(ring.pop(), None);
        assert!(ring.push(0xA5));
        assert!(!ring.is_empty());
        assert_eq!(ring.len(), 1);
        assert_eq!(ring.pop(), Some(0xA5));
        assert_eq!(ring.pop(), None);
        assert_eq!(ring.overruns(), 0);
        assert_eq!(ring.framing_errs(), 0);
    }

    #[test]
    fn full_boundary_and_overrun_counter() {
        let ring: RxRing<8> = RxRing::new();
        assert_eq!(ring.capacity(), 7);
        for i in 0..7u8 {
            assert!(ring.push(i), "push {i}");
        }
        assert!(ring.is_full());
        assert_eq!(ring.len(), 7);
        assert!(!ring.push(0xEE));
        assert!(!ring.push(0xEF));
        assert_eq!(ring.overruns(), 2);
        // Popping one slot makes room again.
        assert_eq!(ring.pop(), Some(0));
        assert!(!ring.is_full());
        assert!(ring.push(0x99));
        let mut got = [0u8; 7];
        for b in &mut got {
            *b = ring.pop().unwrap();
        }
        assert_eq!(got, [1, 2, 3, 4, 5, 6, 0x99]);
        assert_eq!(ring.pop(), None);
    }

    #[test]
    fn wraparound_across_index_128() {
        let ring: RxRing<128> = RxRing::new();
        assert_eq!(ring.capacity(), 127);
        let mut next = 0u8;
        // Advance the indices well past 128 wraps.
        for _ in 0..5 {
            let start = next;
            for _ in 0..127 {
                assert!(ring.push(next));
                next = next.wrapping_add(1);
            }
            assert!(ring.is_full());
            for i in 0..127u8 {
                assert_eq!(ring.pop(), Some(start.wrapping_add(i)));
            }
            assert!(ring.is_empty());
        }
        assert_eq!(ring.overruns(), 0);
    }

    #[test]
    fn counters_saturate() {
        let ring: RxRing<4> = RxRing::new();
        for _ in 0..70_000 {
            ring.note_framing_error();
        }
        assert_eq!(ring.framing_errs(), u16::MAX);
        // Fill, then force overruns until saturation.
        for i in 0..3u8 {
            assert!(ring.push(i));
        }
        for _ in 0..70_000 {
            assert!(!ring.push(0));
        }
        assert_eq!(ring.overruns(), u16::MAX);
    }
}
