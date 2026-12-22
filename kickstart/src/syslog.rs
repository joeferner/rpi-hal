//! The console, sent over UDP syslog as well: RFC 5424, one line per
//! datagram, to a collector such as Grafana Alloy in front of Loki.
//!
//! ```ignore
//! // At boot, once the settings are read:
//! match settings.syslog {
//!     Some(config) => spawner.spawn(syslog_task(stack, config, hostname).unwrap()),
//!     None => syslog::disable(),
//! }
//!
//! #[embassy_executor::task]
//! async fn syslog_task(stack: Stack<'static>, config: SyslogConfig<'static>, hostname: &'static str) -> ! {
//!     syslog::run(stack, &config, hostname, env!("CARGO_PKG_NAME")).await
//! }
//! ```
//!
//! # Never waits on the network
//!
//! The console hands every line it prints to `record`, inside the
//! critical section it already holds, and `record` copies it into a fixed
//! [`QUEUE_CAPACITY`](crate::syslog::QUEUE_CAPACITY) ring of records. That is all [`logln!`](crate::logln)
//! does for syslog: no allocation, nothing that waits, so it is as safe
//! from an interrupt handler as the console itself. [`run`](crate::syslog::run) empties the
//! queue into a UDP socket.
//!
//! When the queue is full the *new* line is dropped and counted. A board
//! stuck logging in a loop is held to 50 lines a second, in bursts of up
//! to 200, and the lines over that are counted too. Once there is room
//! again, a `syslog: dropped N line(s)` line at `warning` goes into the
//! queue ahead of the next one, so the gap shows up where it happened.
//!
//! # From boot
//!
//! The queue records lines from the moment the console exists, before
//! the settings are read and long before there is a network, and [`run`](crate::syslog::run)
//! sends them once it has an address — each with the uptime and sequence
//! number it was logged with. A board whose settings have no `[syslog]`
//! table calls [`disable`](crate::syslog::disable), which empties the queue and stops it
//! recording.
//!
//! 64 KiB holds a whole bring-up many times over, and a pulled cable for
//! a good while; a Pi has the RAM. It is fixed, as `console::ring`'s size
//! is, for a number no board has yet wanted to change.
//!
//! # What goes on the wire
//!
//! ```text
//! <134>1 2026-11-29T18:04:05.123Z epson epson-rs232-projector-network-bridge 9f3a01c2 - [boot@32473 up="12.345678" seq="42"] mqtt: connected
//! ```
//!
//! - `PRI` is facility `local0` and the line's [`Level`](crate::console::Level).
//! - The timestamp is the wall-clock time the line was logged, with the
//!   `clock` feature and once the clock is set; `-` otherwise. A collector
//!   that stamps lines on arrival needs neither.
//! - The hostname and app name are the board's, passed to [`run`](crate::syslog::run).
//! - `PROCID` is a boot ID, eight hex digits drawn from `entropy` when
//!   [`run`](crate::syslog::run) starts (`-` without the feature), so one boot's lines can be
//!   picked out of the rest.
//! - `up` is the console's uptime stamp, to the microsecond, and `seq`
//!   counts every line the console has handed over since boot, from 0. A
//!   line dropped for whatever reason still used up its number, so a gap
//!   in `seq` is a lost line — or one under the configured `level`.
//! - The message is the console's, without the uptime stamp or the
//!   `warn:`-style prefix, which `PRI` carries instead.
//!
//! # Its own trouble stays local
//!
//! What this module logs about itself — a failed lookup, a send error —
//! goes to the console's sink and ring only, never into the queue: a
//! broken network would otherwise fill the queue with complaints about
//! the network.

use core::cell::RefCell;
use core::fmt::{self, Write};
use core::net::Ipv4Addr;

use critical_section::{CriticalSection, Mutex};
use embassy_net::dns::DnsQueryType;
use embassy_net::udp::{PacketMetadata, SendError, UdpSocket};
use embassy_net::{IpAddress, Stack};
use embassy_time::{Duration, Instant, Timer, with_timeout};

use crate::console::{LINE_CAPACITY, Level};

/// How much the queue holds, in bytes: each line's text and 15 bytes
/// besides.
pub const QUEUE_CAPACITY: usize = 64 * 1024;

/// Lines a second the queue takes, on average.
const RATE: u64 = 50;
/// Lines it takes in one burst before [`RATE`] applies.
const BURST: u64 = 200;

/// `local0`.
const FACILITY: u8 = 16;
/// RFC 5612's example enterprise number, the documented placeholder for a
/// private SD-ID.
const SD_ID: &str = "boot@32473";
/// The longest hostname sent. A DNS label's limit, which is what boards
/// use for a hostname anyway.
const HOSTNAME_MAX: usize = 63;
/// RFC 5424's limit on APP-NAME.
const APP_NAME_MAX: usize = 48;
/// The header is under 220 bytes with the limits above, so a full line
/// still fits, and the whole datagram stays inside one Ethernet frame.
const DATAGRAM_MAX: usize = LINE_CAPACITY + 256;

const DNS_TIMEOUT: Duration = Duration::from_secs(10);
/// How often a host given by name is looked up again, so a changed
/// address is picked up without a reboot.
const RESOLVE_EVERY: Duration = Duration::from_secs(600);
const FIRST_RETRY: Duration = Duration::from_secs(2);
const MAX_RETRY: Duration = Duration::from_secs(60);
/// How long the task sleeps when the queue is empty.
const IDLE: Duration = Duration::from_millis(50);

/// Where to send, and what.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SyslogConfig<'a> {
    /// The collector: an IPv4 address written out, or a name DNS serves.
    pub host: &'a str,
    /// Its UDP port. Default [`DEFAULT_PORT`](Self::DEFAULT_PORT).
    pub port: u16,
    /// Lines less serious than this are not sent. Default
    /// [`Level::Info`], which is everything but [`Level::Debug`].
    pub level: Level,
}

impl<'a> SyslogConfig<'a> {
    /// Syslog's well-known port.
    pub const DEFAULT_PORT: u16 = 514;

    /// `host` on the default port, sending everything but
    /// [`Level::Debug`].
    pub const fn new(host: &'a str) -> Self {
        SyslogConfig {
            host,
            port: Self::DEFAULT_PORT,
            level: Level::Info,
        }
    }
}

/// Counts since boot, for a status page or metrics.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Stats {
    /// Lines sent.
    pub sent: u64,
    /// Lines dropped because the queue was full.
    pub dropped_queue: u64,
    /// Lines dropped by the rate limit.
    pub dropped_rate: u64,
    /// Sends that failed.
    pub send_errors: u64,
}

/// The counts so far.
pub fn stats() -> Stats {
    critical_section::with(|cs| QUEUE.borrow_ref(cs).stats)
}

/// Turns syslog off for this boot: empties the queue and stops it
/// recording. For a board whose settings have no `[syslog]` table.
pub fn disable() {
    critical_section::with(|cs| QUEUE.borrow_ref_mut(cs).disable());
}

/// Hands one console line to the queue. The console calls this; there is
/// no reason to call it directly.
pub(crate) fn record(cs: CriticalSection<'_>, up_us: u64, level: Level, text: &str) {
    QUEUE.borrow_ref_mut(cs).record(up_us, level, text);
}

static QUEUE: Mutex<RefCell<Queue<QUEUE_CAPACITY>>> = Mutex::new(RefCell::new(Queue::new()));

/// Bytes ahead of each record's text: uptime (8), seq (4), severity (1),
/// length (2).
const HEADER: usize = 15;

/// A record as it came out of the queue; its text is in the caller's
/// buffer.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Meta {
    up_us: u64,
    seq: u32,
    level: Level,
    len: usize,
}

/// A ring of records, oldest first. Interrupt handlers and tasks append
/// through [`record`](Queue::record); only [`run`] takes from the front,
/// so what it peeked is still what it pops.
struct Queue<const N: usize> {
    buf: [u8; N],
    /// Where the oldest record starts.
    tail: usize,
    /// Bytes in use.
    used: usize,
    /// The number the next line gets.
    seq: u32,
    off: bool,
    bucket: Bucket,
    /// Drops not yet reported in a `dropped N line(s)` line.
    unreported: u32,
    stats: Stats,
}

impl<const N: usize> Queue<N> {
    const fn new() -> Self {
        Queue {
            buf: [0; N],
            tail: 0,
            used: 0,
            seq: 0,
            off: false,
            bucket: Bucket::new(),
            unreported: 0,
            stats: Stats {
                sent: 0,
                dropped_queue: 0,
                dropped_rate: 0,
                send_errors: 0,
            },
        }
    }

    fn disable(&mut self) {
        self.off = true;
        self.tail = 0;
        self.used = 0;
    }

    fn next_seq(&mut self) -> u32 {
        let seq = self.seq;
        self.seq = seq.wrapping_add(1);
        seq
    }

    fn record(&mut self, up_us: u64, level: Level, text: &str) {
        if self.off {
            return;
        }
        if !self.bucket.take(up_us) {
            self.next_seq();
            self.unreported += 1;
            self.stats.dropped_rate += 1;
            return;
        }
        let mut notice = Notice::new();
        if self.unreported > 0 {
            let _ = write!(notice, "syslog: dropped {} line(s)", self.unreported);
        }
        let text = &text.as_bytes()[..text.len().min(LINE_CAPACITY)];
        let need = HEADER
            + text.len()
            + if notice.len > 0 {
                HEADER + notice.len
            } else {
                0
            };
        if N - self.used < need {
            self.next_seq();
            self.unreported += 1;
            self.stats.dropped_queue += 1;
            return;
        }
        if notice.len > 0 {
            let seq = self.next_seq();
            self.push(up_us, seq, Level::Warning, &notice.bytes[..notice.len]);
            self.unreported = 0;
        }
        let seq = self.next_seq();
        self.push(up_us, seq, level, text);
    }

    /// Appends one record. The caller has checked there is room.
    fn push(&mut self, up_us: u64, seq: u32, level: Level, text: &[u8]) {
        let mut header = [0u8; HEADER];
        header[..8].copy_from_slice(&up_us.to_le_bytes());
        header[8..12].copy_from_slice(&seq.to_le_bytes());
        header[12] = level.severity();
        header[13..].copy_from_slice(&(text.len() as u16).to_le_bytes());
        let head = (self.tail + self.used) % N;
        self.write_at(head, &header);
        self.write_at((head + HEADER) % N, text);
        self.used += HEADER + text.len();
    }

    fn write_at(&mut self, at: usize, bytes: &[u8]) {
        let first = bytes.len().min(N - at);
        self.buf[at..at + first].copy_from_slice(&bytes[..first]);
        self.buf[..bytes.len() - first].copy_from_slice(&bytes[first..]);
    }

    fn read_at(&self, at: usize, out: &mut [u8]) {
        let first = out.len().min(N - at);
        out[..first].copy_from_slice(&self.buf[at..at + first]);
        let rest = out.len() - first;
        out[first..].copy_from_slice(&self.buf[..rest]);
    }

    /// The oldest record, its text copied into `text`, without removing
    /// it.
    fn peek(&self, text: &mut [u8; LINE_CAPACITY]) -> Option<Meta> {
        if self.used == 0 {
            return None;
        }
        let mut header = [0u8; HEADER];
        self.read_at(self.tail, &mut header);
        let len = usize::from(u16::from_le_bytes([header[13], header[14]]));
        self.read_at((self.tail + HEADER) % N, &mut text[..len]);
        Some(Meta {
            up_us: u64::from_le_bytes(header[..8].try_into().unwrap_or_default()),
            seq: u32::from_le_bytes(header[8..12].try_into().unwrap_or_default()),
            level: level_from_severity(header[12]),
            len,
        })
    }

    /// Removes the oldest record, which [`peek`](Queue::peek) returned as
    /// `meta`.
    fn pop(&mut self, meta: &Meta) {
        let size = HEADER + meta.len;
        self.tail = (self.tail + size) % N;
        self.used -= size;
    }
}

fn level_from_severity(severity: u8) -> Level {
    match severity {
        2 => Level::Crit,
        3 => Level::Error,
        4 => Level::Warning,
        7 => Level::Debug,
        _ => Level::Info,
    }
}

/// A token bucket in token-microseconds: [`RATE`] units come in per
/// microsecond, and a line costs a million. Integers throughout, and
/// exact, so a tight loop is not let through by rounding.
struct Bucket {
    units: u64,
    last_up: u64,
}

impl Bucket {
    const UNITS_PER_LINE: u64 = 1_000_000;

    const fn new() -> Self {
        Bucket {
            units: BURST * Self::UNITS_PER_LINE,
            last_up: 0,
        }
    }

    fn take(&mut self, up_us: u64) -> bool {
        let elapsed = up_us.saturating_sub(self.last_up);
        self.last_up = self.last_up.max(up_us);
        self.units = self
            .units
            .saturating_add(elapsed.saturating_mul(RATE))
            .min(BURST * Self::UNITS_PER_LINE);
        if self.units >= Self::UNITS_PER_LINE {
            self.units -= Self::UNITS_PER_LINE;
            true
        } else {
            false
        }
    }
}

/// The `dropped N line(s)` text, formatted without the heap.
struct Notice {
    bytes: [u8; 48],
    len: usize,
}

impl Notice {
    const fn new() -> Self {
        Notice {
            bytes: [0; 48],
            len: 0,
        }
    }
}

impl Write for Notice {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        if end > self.bytes.len() {
            return Err(fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

/// Logs to the console's sink and ring, but not back into the queue.
macro_rules! local {
    ($level:expr, $($arg:tt)*) => {
        $crate::console::write_line_unsent($level, format_args!($($arg)*))
    };
}

/// Sends the queue to `config`'s collector for as long as the program
/// runs. `hostname` and `app_name` go in every line's header; see the
/// module's documentation for the rest.
pub async fn run(stack: Stack<'_>, config: &SyslogConfig<'_>, hostname: &str, app_name: &str) -> ! {
    let procid = boot_id();
    let mut rx_meta = [PacketMetadata::EMPTY; 1];
    let mut rx_buffer = [0u8; 16];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buffer = [0u8; 4 * DATAGRAM_MAX];
    let mut socket = UdpSocket::new(
        stack,
        &mut rx_meta,
        &mut rx_buffer,
        &mut tx_meta,
        &mut tx_buffer,
    );
    if let Err(e) = socket.bind(0) {
        local!(
            Level::Error,
            "syslog: could not bind a socket ({e:?}); not sending"
        );
        loop {
            Timer::after(Duration::from_secs(3600)).await;
        }
    }

    let mut text = [0u8; LINE_CAPACITY];
    let mut datagram = Datagram::new();
    let mut retry = FIRST_RETRY;
    let by_name = config.host.parse::<Ipv4Addr>().is_err();
    loop {
        stack.wait_config_up().await;
        let address = match resolve(stack, config.host).await {
            Ok(address) => address,
            Err(why) => {
                local!(
                    Level::Warning,
                    "syslog: could not look up {} ({why}); trying again in {} s",
                    config.host,
                    retry.as_secs()
                );
                Timer::after(retry).await;
                retry = (retry * 2).min(MAX_RETRY);
                continue;
            }
        };
        retry = FIRST_RETRY;
        let resolved = Instant::now();
        let mut complained = false;

        while stack.is_config_up() && !(by_name && resolved.elapsed() >= RESOLVE_EVERY) {
            let Some(meta) = critical_section::with(|cs| QUEUE.borrow_ref(cs).peek(&mut text))
            else {
                Timer::after(IDLE).await;
                continue;
            };
            if meta.level > config.level {
                critical_section::with(|cs| QUEUE.borrow_ref_mut(cs).pop(&meta));
                continue;
            }
            let message = core::str::from_utf8(&text[..meta.len]).unwrap_or_default();
            datagram.len = 0;
            let _ = format(
                &mut datagram,
                &Fields {
                    severity: meta.level.severity(),
                    timestamp_ms: logged_at(meta.up_us),
                    hostname,
                    app_name,
                    procid,
                    up_us: meta.up_us,
                    seq: meta.seq,
                    message,
                },
            );
            match socket
                .send_to(&datagram.bytes[..datagram.len], (address, config.port))
                .await
            {
                Ok(()) => {
                    complained = false;
                    critical_section::with(|cs| {
                        let mut queue = QUEUE.borrow_ref_mut(cs);
                        queue.pop(&meta);
                        queue.stats.sent += 1;
                    });
                }
                Err(SendError::NoRoute) => {
                    // The line stays queued for the next try.
                    critical_section::with(|cs| QUEUE.borrow_ref_mut(cs).stats.send_errors += 1);
                    if !complained {
                        local!(
                            Level::Warning,
                            "syslog: no route to {address}; holding lines"
                        );
                        complained = true;
                    }
                    Timer::after(FIRST_RETRY).await;
                }
                Err(e) => {
                    critical_section::with(|cs| {
                        let mut queue = QUEUE.borrow_ref_mut(cs);
                        queue.pop(&meta);
                        queue.stats.send_errors += 1;
                    });
                    local!(Level::Warning, "syslog: line {} not sent ({e:?})", meta.seq);
                }
            }
        }
    }
}

/// The collector's address: `host` as written if it is one, otherwise
/// looked up over DNS.
async fn resolve(stack: Stack<'_>, host: &str) -> Result<Ipv4Addr, &'static str> {
    if let Ok(address) = host.parse::<Ipv4Addr>() {
        return Ok(address);
    }
    let addresses = with_timeout(DNS_TIMEOUT, stack.dns_query(host, DnsQueryType::A))
        .await
        .map_err(|_| "DNS timed out")?
        .map_err(|_| "DNS failed")?;
    match addresses.first() {
        Some(IpAddress::Ipv4(address)) => Ok(*address),
        None => Err("no address"),
    }
}

/// Eight random hex digits' worth, or none without `entropy`.
fn boot_id() -> Option<u32> {
    #[cfg(feature = "entropy")]
    {
        let mut bytes = [0u8; 4];
        crate::entropy::fill(&mut bytes);
        Some(u32::from_le_bytes(bytes))
    }
    #[cfg(not(feature = "entropy"))]
    None
}

/// The wall-clock time, in Unix milliseconds, of a line logged at
/// `up_us`: now, less how long ago that was. `None` without `clock`, or
/// before it is set.
fn logged_at(up_us: u64) -> Option<u64> {
    #[cfg(feature = "clock")]
    {
        let now_ms = crate::clock::now_unix_millis()?;
        let ago_ms = crate::console::uptime_micros()?.saturating_sub(up_us) / 1000;
        Some(now_ms.saturating_sub(ago_ms))
    }
    #[cfg(not(feature = "clock"))]
    {
        let _ = up_us;
        None
    }
}

/// One datagram, built without the heap.
struct Datagram {
    bytes: [u8; DATAGRAM_MAX],
    len: usize,
}

impl Datagram {
    const fn new() -> Self {
        Datagram {
            bytes: [0; DATAGRAM_MAX],
            len: 0,
        }
    }
}

impl Write for Datagram {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        if end > DATAGRAM_MAX {
            return Err(fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

/// Everything one line's datagram is made from.
struct Fields<'a> {
    severity: u8,
    timestamp_ms: Option<u64>,
    hostname: &'a str,
    app_name: &'a str,
    procid: Option<u32>,
    up_us: u64,
    seq: u32,
    message: &'a str,
}

/// Writes one RFC 5424 message.
fn format(out: &mut impl Write, f: &Fields<'_>) -> fmt::Result {
    write!(out, "<{}>1 ", FACILITY * 8 + f.severity)?;
    timestamp(out, f.timestamp_ms)?;
    out.write_char(' ')?;
    header_field(out, f.hostname, HOSTNAME_MAX)?;
    out.write_char(' ')?;
    header_field(out, f.app_name, APP_NAME_MAX)?;
    match f.procid {
        Some(id) => write!(out, " {id:08x}")?,
        None => out.write_str(" -")?,
    }
    write!(
        out,
        " - [{SD_ID} up=\"{}.{:06}\" seq=\"{}\"]",
        f.up_us / 1_000_000,
        f.up_us % 1_000_000,
        f.seq
    )?;
    if !f.message.is_empty() {
        out.write_char(' ')?;
        out.write_str(f.message)?;
    }
    Ok(())
}

/// RFC 3339 UTC to the millisecond, or `-`.
fn timestamp(out: &mut impl Write, unix_ms: Option<u64>) -> fmt::Result {
    #[cfg(feature = "clock")]
    if let Some(ms) = unix_ms {
        let t = crate::clock::DateTime::from_unix(ms / 1000);
        return write!(
            out,
            "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{:03}Z",
            t.year,
            t.month,
            t.day,
            t.hour,
            t.minute,
            t.second,
            ms % 1000
        );
    }
    #[cfg(not(feature = "clock"))]
    let _ = unix_ms;
    out.write_char('-')
}

/// A header field as RFC 5424 allows it: printable ASCII with no spaces,
/// at most `max` characters, and `-` if empty. Anything else becomes `_`.
fn header_field(out: &mut impl Write, value: &str, max: usize) -> fmt::Result {
    if value.is_empty() {
        return out.write_char('-');
    }
    for c in value.chars().take(max) {
        out.write_char(if c.is_ascii_graphic() { c } else { '_' })?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::boxed::Box;
    use alloc::string::String;

    fn fields(message: &str) -> Fields<'_> {
        Fields {
            severity: Level::Info.severity(),
            timestamp_ms: None,
            hostname: "epson",
            app_name: "epson-bridge",
            procid: Some(0x9f3a01c2),
            up_us: 12_345_678,
            seq: 42,
            message,
        }
    }

    fn render(f: &Fields<'_>) -> String {
        let mut s = String::new();
        format(&mut s, f).unwrap();
        s
    }

    #[test]
    fn the_example_line() {
        assert_eq!(
            render(&fields("mqtt: connected")),
            "<134>1 - epson epson-bridge 9f3a01c2 - [boot@32473 up=\"12.345678\" seq=\"42\"] mqtt: connected"
        );
    }

    #[test]
    fn pri_per_severity() {
        for (level, pri) in [
            (Level::Crit, "<130>"),
            (Level::Error, "<131>"),
            (Level::Warning, "<132>"),
            (Level::Info, "<134>"),
            (Level::Debug, "<135>"),
        ] {
            assert_eq!(level_from_severity(level.severity()), level);
            let f = Fields {
                severity: level.severity(),
                ..fields("x")
            };
            assert!(render(&f).starts_with(pri), "{level:?}");
        }
    }

    #[test]
    fn real_timestamp() {
        let f = Fields {
            timestamp_ms: Some(1_795_975_445_123), // 2026-11-29T18:04:05.123Z
            ..fields("x")
        };
        assert!(render(&f).starts_with("<134>1 2026-11-29T18:04:05.123Z epson "));
    }

    #[test]
    fn nil_procid_and_empty_message() {
        let f = Fields {
            procid: None,
            ..fields("")
        };
        assert_eq!(
            render(&f),
            "<134>1 - epson epson-bridge - - [boot@32473 up=\"12.345678\" seq=\"42\"]"
        );
    }

    #[test]
    fn header_fields_are_cleaned() {
        let f = Fields {
            hostname: "",
            app_name: "my app\u{e9}",
            ..fields("x")
        };
        assert!(render(&f).starts_with("<134>1 - - my_app_ 9f3a01c2 "));
        let long = "a".repeat(100);
        let f = Fields {
            app_name: &long,
            ..fields("x")
        };
        assert!(render(&f).contains(&alloc::format!(" {} ", "a".repeat(APP_NAME_MAX))));
    }

    #[test]
    fn longest_line_fits_a_datagram() {
        let hostname = "h".repeat(200);
        let app_name = "a".repeat(200);
        let message = "m".repeat(LINE_CAPACITY);
        let mut d = Datagram::new();
        let f = Fields {
            hostname: &hostname,
            app_name: &app_name,
            timestamp_ms: Some(u64::MAX / 1_000_000),
            up_us: u64::MAX,
            seq: u32::MAX,
            severity: 2,
            message: &message,
            procid: Some(u32::MAX),
        };
        format(&mut d, &f).unwrap();
        assert!(d.len <= DATAGRAM_MAX);
    }

    fn queue<const N: usize>() -> Box<Queue<N>> {
        Box::new(Queue::new())
    }

    /// Everything in the queue, oldest first, emptying it.
    fn drain<const N: usize>(q: &mut Queue<N>) -> alloc::vec::Vec<(u32, Level, String)> {
        let mut text = [0u8; LINE_CAPACITY];
        let mut out = alloc::vec::Vec::new();
        while let Some(meta) = q.peek(&mut text) {
            out.push((
                meta.seq,
                meta.level,
                String::from(core::str::from_utf8(&text[..meta.len]).unwrap()),
            ));
            q.pop(&meta);
        }
        out
    }

    #[test]
    fn records_come_back_in_order() {
        let mut q = queue::<4096>();
        q.record(1, Level::Info, "one");
        q.record(2, Level::Crit, "two");
        let mut text = [0u8; LINE_CAPACITY];
        let meta = q.peek(&mut text).unwrap();
        assert_eq!(
            meta,
            Meta {
                up_us: 1,
                seq: 0,
                level: Level::Info,
                len: 3
            }
        );
        assert_eq!(
            drain(&mut q),
            [
                (0, Level::Info, String::from("one")),
                (1, Level::Crit, String::from("two"))
            ]
        );
    }

    #[test]
    fn wraps_around_the_end() {
        // 15 + 20 bytes a record; 100 bytes holds two, and the third wraps.
        let mut q = queue::<100>();
        let line = "0123456789abcdefghij";
        for round in 0..10u32 {
            q.record(u64::from(round) * 1_000_000, Level::Info, line);
            q.record(u64::from(round) * 1_000_000 + 1, Level::Info, line);
            let got = drain(&mut q);
            assert_eq!(got.len(), 2);
            assert!(got.iter().all(|(_, _, t)| t == line));
            assert_eq!(got[0].0, round * 2);
        }
    }

    #[test]
    fn full_queue_drops_new_lines_then_reports_them() {
        let mut q = queue::<100>();
        let line = "0123456789abcdefghij"; // 35 bytes a record
        q.record(0, Level::Info, line); // seq 0
        q.record(1, Level::Info, line); // seq 1
        q.record(2, Level::Info, line); // seq 2: no room, dropped
        assert_eq!(q.stats.dropped_queue, 1);
        assert_eq!(drain(&mut q).len(), 2);
        q.record(3, Level::Info, "after"); // notice (seq 3) then the line (seq 4)
        assert_eq!(
            drain(&mut q),
            [
                (3, Level::Warning, String::from("syslog: dropped 1 line(s)")),
                (4, Level::Info, String::from("after"))
            ]
        );
    }

    #[test]
    fn rate_limit_holds_a_tight_loop() {
        let mut q = queue::<QUEUE_CAPACITY>();
        // 1000 lines in one microsecond: the burst gets through.
        for _ in 0..1000 {
            q.record(0, Level::Info, "spin");
        }
        assert_eq!(q.stats.dropped_rate, 1000 - BURST);
        assert_eq!(drain(&mut q).len(), BURST as usize);
        // A second later, RATE more are allowed, and the first carries the
        // notice.
        for _ in 0..1000 {
            q.record(1_000_000, Level::Info, "spin");
        }
        let got = drain(&mut q);
        assert_eq!(got.len(), RATE as usize + 1);
        assert_eq!(
            got[0].2,
            alloc::format!("syslog: dropped {} line(s)", 1000 - BURST)
        );
        // Every line used up a number, sent or not.
        assert_eq!(q.seq, 2001);
    }

    #[test]
    fn disabled_records_nothing() {
        let mut q = queue::<4096>();
        q.record(0, Level::Info, "before");
        q.disable();
        q.record(1, Level::Info, "after");
        assert!(drain(&mut q).is_empty());
    }

    #[test]
    fn long_text_is_capped() {
        let mut q = queue::<4096>();
        q.record(0, Level::Info, &"x".repeat(LINE_CAPACITY + 10));
        assert_eq!(drain(&mut q)[0].2.len(), LINE_CAPACITY);
    }
}
