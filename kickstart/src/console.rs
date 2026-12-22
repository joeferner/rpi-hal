//! The console every module logs to.
//!
//! One sink for the whole image, installed once during bring-up and
//! reached from anywhere by [`logln!`](crate::logln) — so a driver five
//! modules down can report a retry without being handed a UART it has no
//! other use for.
//!
//! ```ignore
//! static UART: StaticCell<Uart> = StaticCell::new();
//!
//! console::init(
//!     UART.init(Uart::init(&peripherals.GPIO, peripherals.UART0)),
//!     || embassy_time::Instant::now().as_micros(),
//! );
//! logln!("board: starting");
//! ```
//!
//! # Deliberately blocking
//!
//! [`logln!`](crate::logln) busies until the last byte has left the FIFO.
//! At 115200 baud a full line costs a few milliseconds, which is not free
//! once there are tasks with deadlines: a line logged from a task holds up
//! every other task on that executor for as long as it takes to shift out.
//!
//! It is accepted because the alternative — an interrupt-driven transmit
//! ring — is several times the code for a benefit that only matters once
//! logging is chatty in steady state. Bring-up logging happens before the
//! executor starts and costs nothing at all. What follows from it is a
//! rule about *where* to log rather than a reason not to: log decoded
//! events, never individual edges, because a line in the wrong place can
//! span a symbol period.
//!
//! # Why the sink is a trait object
//!
//! [`init`](crate::console::init) takes a `&'static mut (dyn Write +
//! Send)` rather than a
//! `rpi_hal::uart::Uart`, which costs the application a `StaticCell` and
//! buys two things.
//!
//! The first is that this module needs nothing from `rpi-hal` — and so
//! nothing from a chip PAC. `Uart::init` takes PAC singletons, so naming
//! that type here would mean this crate selecting a chip, with all of
//! `rpi-hal`'s precedence order (`bcm2711` > `bcm2837` > `bcm2835`) to
//! forward, for a module whose whole job is to call `write_str`.
//!
//! The second is that the console is genuinely not always UART0. A board
//! that has given the PL011 to a Bluetooth controller logs to
//! `rpi_hal::mini_uart::MiniUart` instead, and both implement
//! [`core::fmt::Write`]; so does a RAM ring buffer read back after a
//! fault, which is the arrangement a board with no serial cable attached
//! wants.
//!
//! # Why the clock is passed in
//!
//! Every line is stamped with the uptime, and
//! [`init`](crate::console::init) takes the function
//! that reads it rather than choosing one. A free-running microsecond
//! counter is available three different ways here — `embassy-time`'s
//! `Instant`, `rpi-hal`'s `Timer`, the ARM generic timer — and picking one
//! would make the most basic module in this crate impose the heaviest
//! dependency in it. A board on Embassy passes
//! `|| Instant::now().as_micros()`; one without passes a `fn` that reads
//! `rpi_hal::timer::Timer`.
//!
//! The stamp is the uptime and not the wall clock deliberately. A board
//! spends its first seconds establishing a date it does not yet have, so
//! the interval that most needs measuring is the interval during which a
//! wall clock would print nothing useful. What the stamp is for is reading
//! a boot log after the fact and seeing where the time went — which step
//! blocked, for how long, and whether a retry waited out a timeout or
//! failed immediately.
//!
//! # One line, formatted once
//!
//! Each line's message is formatted once, into a fixed
//! [`LINE_CAPACITY`](crate::console::LINE_CAPACITY)-byte buffer, and only then written to the sink — the
//! stamp, the severity prefix, the message and the CRLF. What reaches the
//! sink is byte-for-byte what it was when the message was formatted
//! straight into it, so a `ring::Tee` and anything reading the UART see
//! no difference.
//!
//! What the buffer buys is a whole line in hand, without the stamp or the
//! prefix, after formatting has finished. That is the shape a destination
//! that sends one line per message (one syslog datagram per line) needs,
//! and it could not be had while the message went out piece by piece.
//!
//! The buffer is a field of the installed console, so it lives in the
//! console's `static` and is used only inside the critical section
//! [`write_line`](crate::console::write_line) already holds: no allocation, and no kilobyte-sized
//! stack frame in every task that logs. A message longer than the buffer
//! is cut at a UTF-8 character boundary and ends in `…`.
//!
//! # Severity
//!
//! [`logln!`](crate::logln) is [`Level::Info`](crate::console::Level::Info);
//! [`debugln!`](crate::debugln), [`warnln!`](crate::warnln),
//! [`errln!`](crate::errln) and [`critln!`](crate::critln) are the other
//! four. On the console the severity is a prefix on the message
//! (`debug: `, `warn: `, `error: `, `crit: `); an `info` line has none, so
//! it prints exactly as it always has. A destination with a field of its
//! own for severity (syslog's `PRI`) puts it there instead of the prefix.
//!
//! The console prints every level. Syslog is the destination that filters,
//! and by default it leaves [`Level::Debug`](crate::console::Level::Debug)
//! out.

use core::cell::RefCell;
use core::fmt::{self, Arguments, Write};

/// Keeping the console in RAM, to read it back over the network — see the
/// module's own documentation.
#[cfg(feature = "console-ring")]
pub mod ring;

use critical_section::Mutex;

/// The longest message a line can carry, in bytes, not counting the stamp
/// or the severity prefix. A longer one is cut short and ends in `…`.
///
/// 1 KiB because that is what one syslog datagram carries, and a console
/// line longer than that is a line nobody reads on a serial terminal
/// either.
pub const LINE_CAPACITY: usize = 1024;

/// What a cut-short message ends in.
const ELLIPSIS: &str = "…";

/// How serious a line is.
///
/// The five syslog severities a board has a use for, ordered as syslog
/// numbers them: more serious compares less, so `level <= Level::Warning`
/// reads as "warning or worse".
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Level {
    /// Something has failed and the board cannot carry on as it should: a
    /// fault report from the last run, say. What an alert is raised on.
    Crit,
    /// An operation failed.
    Error,
    /// Something is wrong but the board is coping.
    Warning,
    /// Everything else. [`logln!`](crate::logln)'s level.
    Info,
    /// Detail only worth reading when looking for a problem: a running
    /// count, say. Syslog does not send it unless asked to.
    Debug,
}

impl Level {
    /// The RFC 5424 severity number: 2, 3, 4, 6 or 7.
    pub const fn severity(self) -> u8 {
        match self {
            Level::Crit => 2,
            Level::Error => 3,
            Level::Warning => 4,
            Level::Info => 6,
            Level::Debug => 7,
        }
    }

    /// What the console prints before the message: empty for
    /// [`Level::Info`], so plain lines read as they always have.
    pub const fn prefix(self) -> &'static str {
        match self {
            Level::Crit => "crit: ",
            Level::Error => "error: ",
            Level::Warning => "warn: ",
            Level::Info => "",
            Level::Debug => "debug: ",
        }
    }
}

/// One line's message, formatted.
///
/// Only ever holds whole UTF-8 characters: [`write_str`](Write::write_str)
/// copies the longest prefix of each piece that fits *and* ends on a
/// character boundary, and [`finish`](LineBuf::finish) backs off to one
/// before adding the ellipsis.
struct LineBuf {
    bytes: [u8; LINE_CAPACITY],
    len: usize,
    /// Set once a piece did not fit. Everything after it is discarded,
    /// and [`finish`](LineBuf::finish) adds the ellipsis.
    truncated: bool,
}

impl LineBuf {
    const fn new() -> Self {
        LineBuf {
            bytes: [0; LINE_CAPACITY],
            len: 0,
            truncated: false,
        }
    }

    fn clear(&mut self) {
        self.len = 0;
        self.truncated = false;
    }

    /// Ends a cut-short message with the ellipsis, making room for it.
    fn finish(&mut self) {
        if !self.truncated {
            return;
        }
        let mut end = self.len.min(LINE_CAPACITY - ELLIPSIS.len());
        while !self.as_str().is_char_boundary(end) {
            end -= 1;
        }
        self.bytes[end..end + ELLIPSIS.len()].copy_from_slice(ELLIPSIS.as_bytes());
        self.len = end + ELLIPSIS.len();
    }

    fn as_str(&self) -> &str {
        // Never fails: see the type's documentation. Checked rather than
        // assumed, since a kilobyte of validation is nothing next to the
        // UART time the same line costs.
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or_default()
    }
}

impl Write for LineBuf {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        if self.truncated {
            return Err(fmt::Error);
        }
        let room = LINE_CAPACITY - self.len;
        let mut end = s.len().min(room);
        while !s.is_char_boundary(end) {
            end -= 1;
        }
        self.bytes[self.len..self.len + end].copy_from_slice(&s.as_bytes()[..end]);
        self.len += end;
        if end < s.len() {
            // An error stops `write_fmt` from formatting the rest of a
            // message that would only be thrown away.
            self.truncated = true;
            return Err(fmt::Error);
        }
        Ok(())
    }
}

/// The installed console: where lines go, how to read the clock, and what
/// to measure it from.
///
/// One struct in one slot rather than a static apiece, so there is no
/// state for [`init`] to leave half-written — a sink installed with the
/// previous clock's origin would stamp every line with an uptime measured
/// from the wrong zero.
struct Console {
    /// Where the bytes go.
    sink: &'static mut (dyn Write + Send),
    /// Reads a free-running microsecond counter. Never called before
    /// [`init`] has one.
    uptime: fn() -> u64,
    /// What `uptime` read when [`init`] ran — the zero every stamp is
    /// measured from.
    ///
    /// Recorded rather than assumed to be zero, because none of the
    /// counters a board might pass start there: they are free-running
    /// from power-on, so without this the stamp would read as time since
    /// the last reset of a peripheral nobody reset.
    origin: u64,
    /// Where each message is formatted before it goes anywhere — see
    /// "One line, formatted once" in the module's documentation.
    line: LineBuf,
}

impl Console {
    /// Formats one message and writes the stamped line to the sink.
    /// Returns the line's uptime stamp, in microseconds.
    fn emit(&mut self, level: Level, args: Arguments) -> u64 {
        let elapsed = (self.uptime)().saturating_sub(self.origin);
        let seconds = elapsed / 1_000_000;
        let milliseconds = elapsed % 1_000_000 / 1_000;

        self.line.clear();
        let _ = self.line.write_fmt(args);
        self.line.finish();

        // Padded to a fixed width so the messages line up in a column
        // and a long gap between two lines is visible as a step in the
        // stamp rather than something to be read digit by digit. Five
        // places holds a little over a day before the column widens.
        let _ = self
            .sink
            .write_fmt(format_args!("[{seconds:>5}.{milliseconds:03}] "));
        let _ = self.sink.write_str(level.prefix());
        let _ = self.sink.write_str(self.line.as_str());
        // CRLF rather than LF because the far end is usually a terminal
        // emulator on a serial port, which does not translate the line
        // ending for us.
        let _ = self.sink.write_str("\r\n");
        elapsed
    }
}

/// The console, once [`init`] has installed it.
///
/// `None` before then: [`write_line`] silently discards anything logged
/// that early rather than panicking, since a panic there would have
/// nowhere to report itself.
///
/// Behind a `critical-section` mutex rather than in a `static mut`, so a
/// log from an interrupt handler cannot interleave with one from a task
/// and produce shredded output. The implementation of that critical
/// section is the application's to supply — `rpi-hal`'s `rt` feature has
/// one.
static CONSOLE: Mutex<RefCell<Option<Console>>> = Mutex::new(RefCell::new(None));

/// Installs `sink` as the console, stamping each line with `uptime`.
///
/// `uptime` returns microseconds from any fixed origin; only differences
/// are used, so it need not start at zero. It is read once here to fix
/// that origin and then once per line.
///
/// Call this before anything logs. Anything logged earlier is discarded —
/// see [`write_line`] — and a second call replaces the console, which
/// restarts the stamp from the new origin.
pub fn init(sink: &'static mut (dyn Write + Send), uptime: fn() -> u64) {
    let origin = uptime();
    critical_section::with(|cs| {
        *CONSOLE.borrow_ref_mut(cs) = Some(Console {
            sink,
            uptime,
            origin,
            line: LineBuf::new(),
        });
    });
}

/// Writes one stamped line at `level`, or discards it if [`init`] has not
/// run yet.
///
/// The backing function for [`logln!`](crate::logln) and its siblings;
/// there is no reason to call it directly.
///
/// The clock read, the formatting and the write all happen inside a
/// single `critical_section::with`. Reading the clock outside it would
/// leave a window in which an interrupt-time log lands between a
/// timestamp and the text it belongs to — the interleaving the mutex is
/// here to prevent, and worse than no stamp at all, since the resulting
/// line attributes one module's message to another module's clock
/// reading. The line buffer is shared for the same reason, and is safe to
/// share only because of it.
///
/// With `syslog`, the finished line is also handed to the syslog queue,
/// still inside that critical section.
pub fn write_line(level: Level, args: Arguments) {
    write(level, args, true);
}

/// [`write_line`], but never into the syslog queue: for what `syslog`
/// logs about its own trouble.
#[cfg(feature = "syslog")]
pub(crate) fn write_line_unsent(level: Level, args: Arguments) {
    write(level, args, false);
}

fn write(level: Level, args: Arguments, send: bool) {
    critical_section::with(|cs| {
        if let Some(console) = CONSOLE.borrow_ref_mut(cs).as_mut() {
            let up_us = console.emit(level, args);
            #[cfg(feature = "syslog")]
            if send {
                crate::syslog::record(cs, up_us, level, console.line.as_str());
            }
            #[cfg(not(feature = "syslog"))]
            let _ = (up_us, send);
        }
    });
}

/// The console's uptime now, in microseconds, on the same clock its
/// stamps use. `None` before [`init`].
#[cfg(all(feature = "syslog", feature = "clock"))]
pub(crate) fn uptime_micros() -> Option<u64> {
    critical_section::with(|cs| {
        CONSOLE
            .borrow_ref(cs)
            .as_ref()
            .map(|c| (c.uptime)().saturating_sub(c.origin))
    })
}

/// Logs a line to the console at [`Level::Info`], stamped with the uptime
/// and with a trailing CRLF.
///
/// Takes the same arguments as [`format_args!`]. Discards the line if
/// [`console::init`](crate::console::init) has not run yet, so it is safe
/// to call from anywhere, including before the console exists.
///
/// ```ignore
/// logln!("dhcp: bound {ip} in {ms}ms");
/// ```
#[macro_export]
macro_rules! logln {
    ($($arg:tt)*) => {
        $crate::console::write_line($crate::console::Level::Info, format_args!($($arg)*))
    };
}

/// [`logln!`] at [`Level::Debug`]: printed with a `debug: ` prefix.
///
/// Syslog leaves these lines out unless its level is set to `debug`. The
/// console still prints them, at the same cost as any other line.
///
/// ```ignore
/// debugln!("capture: {ignored} fragments below the noise floor");
/// ```
///
/// [`Level::Debug`]: crate::console::Level::Debug
#[macro_export]
macro_rules! debugln {
    ($($arg:tt)*) => {
        $crate::console::write_line($crate::console::Level::Debug, format_args!($($arg)*))
    };
}

/// [`logln!`] at [`Level::Warning`]: printed with a `warn: ` prefix.
///
/// ```ignore
/// warnln!("mqtt: broker refused the session; retrying in {secs} s");
/// ```
///
/// [`Level::Warning`]: crate::console::Level::Warning
#[macro_export]
macro_rules! warnln {
    ($($arg:tt)*) => {
        $crate::console::write_line($crate::console::Level::Warning, format_args!($($arg)*))
    };
}

/// [`logln!`] at [`Level::Error`]: printed with an `error: ` prefix.
///
/// ```ignore
/// errln!("storage: write failed: {e:?}");
/// ```
///
/// [`Level::Error`]: crate::console::Level::Error
#[macro_export]
macro_rules! errln {
    ($($arg:tt)*) => {
        $crate::console::write_line($crate::console::Level::Error, format_args!($($arg)*))
    };
}

/// [`logln!`] at [`Level::Crit`]: printed with a `crit: ` prefix.
///
/// For the lines an alert should be raised on, such as a fault report
/// from the last run.
///
/// ```ignore
/// critln!("fault: {line}");
/// ```
///
/// [`Level::Crit`]: crate::console::Level::Crit
#[macro_export]
macro_rules! critln {
    ($($arg:tt)*) => {
        $crate::console::write_line($crate::console::Level::Crit, format_args!($($arg)*))
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::boxed::Box;
    use alloc::string::String;

    /// A sink the test can still read after handing it to a console.
    struct Capture(&'static Mutex<RefCell<String>>);

    impl Write for Capture {
        fn write_str(&mut self, s: &str) -> fmt::Result {
            critical_section::with(|cs| self.0.borrow_ref_mut(cs).push_str(s));
            Ok(())
        }
    }

    /// 12.345678 s after an origin of 0.
    fn uptime() -> u64 {
        12_345_678
    }

    /// A console of its own, not the global one, so tests can run in
    /// parallel; and what it has written so far.
    fn console() -> (Console, impl Fn() -> String) {
        let text: &'static Mutex<RefCell<String>> =
            Box::leak(Box::new(Mutex::new(RefCell::new(String::new()))));
        let console = Console {
            sink: Box::leak(Box::new(Capture(text))),
            uptime,
            origin: 0,
            line: LineBuf::new(),
        };
        let read = move || critical_section::with(|cs| text.borrow_ref(cs).clone());
        (console, read)
    }

    #[test]
    fn info_prints_as_before() {
        let (mut console, text) = console();
        console.emit(
            Level::Info,
            format_args!("dhcp: bound {} in {}ms", "10.0.0.2", 42),
        );
        assert_eq!(text(), "[   12.345] dhcp: bound 10.0.0.2 in 42ms\r\n");
    }

    #[test]
    fn levels_are_prefixed() {
        let (mut console, text) = console();
        console.emit(Level::Warning, format_args!("a"));
        console.emit(Level::Error, format_args!("b"));
        console.emit(Level::Crit, format_args!("c"));
        console.emit(Level::Debug, format_args!("d"));
        assert_eq!(
            text(),
            "[   12.345] warn: a\r\n[   12.345] error: b\r\n[   12.345] crit: c\r\n\
             [   12.345] debug: d\r\n"
        );
    }

    #[test]
    fn severity_numbers() {
        assert_eq!(Level::Crit.severity(), 2);
        assert_eq!(Level::Error.severity(), 3);
        assert_eq!(Level::Warning.severity(), 4);
        assert_eq!(Level::Info.severity(), 6);
        assert_eq!(Level::Debug.severity(), 7);
        assert!(Level::Crit < Level::Warning && Level::Warning < Level::Info);
        assert!(Level::Info < Level::Debug);
    }

    #[test]
    fn empty_message() {
        let (mut console, text) = console();
        console.emit(Level::Info, format_args!(""));
        assert_eq!(text(), "[   12.345] \r\n");
    }

    #[test]
    fn stamp_is_measured_from_the_origin() {
        let (mut console, text) = console();
        console.origin = 2_000_000;
        console.emit(Level::Info, format_args!("x"));
        assert_eq!(text(), "[   10.345] x\r\n");
    }

    /// The message part of the one line `text` holds.
    fn message(text: &str) -> &str {
        text.strip_prefix("[   12.345] ")
            .and_then(|rest| rest.strip_suffix("\r\n"))
            .expect("one stamped line")
    }

    #[test]
    fn exactly_full_is_not_cut() {
        let (mut console, text) = console();
        let full = "a".repeat(LINE_CAPACITY);
        console.emit(Level::Info, format_args!("{full}"));
        assert_eq!(message(&text()), full);
    }

    #[test]
    fn long_message_is_cut_with_an_ellipsis() {
        let (mut console, text) = console();
        let long = "a".repeat(2 * LINE_CAPACITY);
        console.emit(Level::Info, format_args!("{long}"));
        let text = text();
        let message = message(&text);
        assert_eq!(message.len(), LINE_CAPACITY);
        assert!(message.ends_with(ELLIPSIS));
        assert!(
            message[..LINE_CAPACITY - ELLIPSIS.len()]
                .bytes()
                .all(|b| b == b'a')
        );
    }

    #[test]
    fn cut_lands_on_a_character_boundary() {
        // 'é' is two bytes, so a cut at LINE_CAPACITY - 3 would split one.
        let (mut console, text) = console();
        let long = "é".repeat(LINE_CAPACITY);
        console.emit(Level::Info, format_args!("{long}"));
        let text = text();
        let message = message(&text);
        assert!(message.len() <= LINE_CAPACITY);
        let body = message.strip_suffix(ELLIPSIS).expect("ends in an ellipsis");
        assert!(body.chars().all(|c| c == 'é'));
        assert_eq!(body.len(), LINE_CAPACITY - 4);
    }

    #[test]
    fn cut_across_pieces() {
        // The overflow comes in a later argument, not the first.
        let (mut console, text) = console();
        let head = "a".repeat(LINE_CAPACITY - 1);
        console.emit(Level::Info, format_args!("{head}{}", "bcd"));
        let text = text();
        let message = message(&text);
        assert_eq!(message.len(), LINE_CAPACITY);
        assert!(message.ends_with(ELLIPSIS));
    }

    #[test]
    fn buffer_is_reused_cleanly() {
        let (mut console, text) = console();
        let long = "a".repeat(2 * LINE_CAPACITY);
        console.emit(Level::Info, format_args!("{long}"));
        console.emit(Level::Info, format_args!("short"));
        assert!(text().ends_with("\r\n[   12.345] short\r\n"));
    }
}
