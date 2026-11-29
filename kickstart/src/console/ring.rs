//! The console, kept in RAM as well as sent to its sink.
//!
//! A board normally runs with nothing on its UART, so without this the
//! only record of why something failed at boot is a serial cable nobody
//! has attached. [`Tee`](crate::console::ring::Tee) wraps the console's sink and copies every byte
//! into a ring of the last [`CAPACITY`](crate::console::ring::CAPACITY) bytes; [`contents`](crate::console::ring::contents) reads it back,
//! for a web route (`web::console_log`, with the `web` feature) or
//! anything else that can carry text off the board.
//!
//! ```ignore
//! static CONSOLE: StaticCell<ring::Tee<Uart>> = StaticCell::new();
//!
//! console::init(
//!     CONSOLE.init(ring::Tee::new(Uart::init(&peripherals.GPIO, peripherals.UART0))),
//!     || embassy_time::Instant::now().as_micros(),
//! );
//! ```
//!
//! # One ring for the image
//!
//! The ring is a single `static`, not a field of [`Tee`](crate::console::ring::Tee), so it can be
//! read from anywhere without being handed a reference to the console —
//! which [`console::init`](crate::console::init) has taken for good. There
//! is one console per image, so there is one ring.
//!
//! Its size is fixed rather than the board's to choose: a board-sized ring
//! would have to be declared by the board and threaded through to both
//! [`Tee`](crate::console::ring::Tee) and [`contents`](crate::console::ring::contents), for a number no board has yet wanted to
//! change. 16 KiB holds a full boot and a good while after it.

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;
use core::fmt;

use critical_section::Mutex;

/// How much of the console is kept, in bytes. The oldest lines fall off
/// the front.
pub const CAPACITY: usize = 16 * 1024;

/// The last [`CAPACITY`] bytes written, as a circular buffer.
struct Ring {
    buf: [u8; CAPACITY],
    /// Where the next byte goes.
    head: usize,
    /// Whether `head` has wrapped at least once, so the bytes from `head`
    /// to the end are older text rather than zeroes.
    full: bool,
}

impl Ring {
    const fn new() -> Self {
        Ring {
            buf: [0; CAPACITY],
            head: 0,
            full: false,
        }
    }

    fn push(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.buf[self.head] = b;
            self.head = (self.head + 1) % CAPACITY;
            if self.head == 0 {
                self.full = true;
            }
        }
    }

    /// The kept bytes, oldest first. After a wrap the oldest line has
    /// usually lost its start — possibly mid-character — so everything up
    /// to the first newline is dropped and the text starts on a line.
    fn contents(&self) -> String {
        let mut bytes = Vec::with_capacity(CAPACITY);
        if self.full {
            let older = &self.buf[self.head..];
            if let Some(newline) = older.iter().position(|&b| b == b'\n') {
                bytes.extend_from_slice(&older[newline + 1..]);
            }
        }
        bytes.extend_from_slice(&self.buf[..self.head]);
        String::from_utf8_lossy(&bytes).into_owned()
    }
}

static RING: Mutex<RefCell<Ring>> = Mutex::new(RefCell::new(Ring::new()));

/// A console sink that also keeps what it writes in the ring.
///
/// Wraps any [`fmt::Write`] — a `Uart`, a `MiniUart` — and passes every
/// write through to it after copying it into the ring. A board with no
/// serial console at all can wrap a writer that discards.
#[derive(Debug)]
pub struct Tee<W> {
    inner: W,
}

impl<W: fmt::Write> Tee<W> {
    /// Wraps `inner`.
    pub const fn new(inner: W) -> Self {
        Tee { inner }
    }
}

impl<W: fmt::Write> fmt::Write for Tee<W> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        // `logln!` already holds a critical section; they nest.
        critical_section::with(|cs| RING.borrow_ref_mut(cs).push(s.as_bytes()));
        self.inner.write_str(s)
    }
}

/// The kept console, oldest first.
///
/// Once the ring has wrapped, the partial line at its start is dropped, so
/// the text always begins on a line boundary.
///
/// Copies the ring under a critical section — up to [`CAPACITY`] bytes,
/// with interrupts held off for that long — and allocates for it.
pub fn contents() -> String {
    critical_section::with(|cs| RING.borrow_ref(cs).contents())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty() {
        assert_eq!(Ring::new().contents(), "");
    }

    #[test]
    fn before_wrap_keeps_everything() {
        let mut ring = Ring::new();
        ring.push(b"one\r\ntwo\r\n");
        assert_eq!(ring.contents(), "one\r\ntwo\r\n");
    }

    #[test]
    fn after_wrap_starts_on_a_line() {
        let mut ring = alloc::boxed::Box::new(Ring::new());
        let line = b"0123456789abcde\n"; // 16 bytes; CAPACITY is a multiple.
        for _ in 0..CAPACITY / line.len() {
            ring.push(line);
        }
        ring.push(b"xyz\n");
        // The oldest line lost its first four bytes and is dropped whole.
        let text = ring.contents();
        assert!(text.starts_with("0123456789abcde\n"));
        assert!(text.ends_with("0123456789abcde\nxyz\n"));
        assert_eq!(text.len(), CAPACITY - line.len() + 4);
    }

    #[test]
    fn exact_wrap_keeps_the_whole_buffer() {
        let mut ring = alloc::boxed::Box::new(Ring::new());
        let line = b"0123456789abcde\n";
        for _ in 0..CAPACITY / line.len() {
            ring.push(line);
        }
        // head is back at 0 and the oldest byte begins a line, but there is
        // no way to tell that from the ring, so the first line is dropped.
        assert_eq!(ring.contents().len(), CAPACITY - line.len());
    }
}
