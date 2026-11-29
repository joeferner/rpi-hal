//! Prolific PL2303 USB-to-serial adapter, as a USB host class driver over
//! `rpi-hal`'s DWC2 host.
//!
//! The PL2303 (`067b:2303`) is the chip in most cheap DB9 USB-serial cables.
//! It is not a CDC-ACM device: it
//! borrows CDC's line-coding requests but needs a vendor-specific init
//! sequence first, and it moves data over one bulk endpoint each way. The
//! protocol here is the one Linux's `drivers/usb/serial/pl2303.c` speaks,
//! cut down to what a plain link with no flow control needs.
//!
//! # Variants
//!
//! The `067b:2303` ID covers several generations:
//!
//! | Variant | How it is told apart | Here |
//! |---|---|---|
//! | H ("legacy") | `bDeviceClass` 0x02, or EP0 max packet ≠ 64 | supported |
//! | HX / HXD / TA / TB | everything else that answers the HX status read | supported |
//! | HXN (G-series) | STALLs the HX status read | refused |
//!
//! Linux tells HX from HXD/TA/TB by `bcdDevice`/`bcdUSB` too, but the
//! differences only matter for non-standard baud rates and break signalling,
//! neither of which this driver offers. The HXN is a different register map
//! altogether and is refused with a log line rather than half-driven; it
//! normally carries its own product IDs (`23a3` and up), but Linux has seen
//! it under `2303` too, which is why the probe exists.
//!
//! # Bring-up is blocking, I/O is async
//!
//! [`Pl2303::from_device`] runs during the USB walk, before interrupts are
//! on, using the walk's own channel and the blocking control transfers.
//! Reads and writes afterwards use a channel of the adapter's own and the
//! interrupt-driven bulk transfers, so the executor keeps running while the
//! bus waits. They need the `async` feature, and the DWC2 interrupt wiring
//! [`crate::usb::dwc2::asynch`] documents.
//!
//! # Split transactions
//!
//! The PL2303 is a full-speed device behind the LAN9514's high-speed hub, so
//! every transfer to it goes through the hub's transaction translator as a
//! split transaction. That is invisible here: the [`ControlEndpoint`] the
//! walk hands over carries the split target, and the DWC2 driver does the
//! rest.

use crate::timer::Timer;
use crate::usb::control::{
    class_out, get_configuration_descriptor, set_configuration, vendor_in, vendor_out,
};
use crate::usb::descriptor::{ConfigurationDescriptor, Descriptors, EndpointDescriptor};
use crate::usb::dwc2::{Channel, ControlEndpoint, TransferError};
use crate::usb::Device;

/// The `async` serial I/O, [`Pl2303::write`] and [`Pl2303::read`].
#[cfg(feature = "async")]
mod asynch;

/// Prolific's vendor ID.
pub const VENDOR_ID: u16 = 0x067b;
/// The PL2303's product ID (H, HX, HXD, TA, TB, and occasionally HXN).
pub const PRODUCT_ID: u16 = 0x2303;

/// `bRequest` for both vendor register reads and writes (Linux's
/// `VENDOR_READ_REQUEST` / `VENDOR_WRITE_REQUEST`; they are the same code
/// and differ only in direction).
const VENDOR_REQUEST: u8 = 0x01;

/// CDC `SET_LINE_CODING`.
const SET_LINE_CODING: u8 = 0x20;
/// CDC `SET_CONTROL_LINE_STATE`.
const SET_CONTROL_LINE_STATE: u8 = 0x22;
/// `SET_CONTROL_LINE_STATE` bits.
const CONTROL_DTR: u16 = 0x01;
const CONTROL_RTS: u16 = 0x02;

/// The register the HX status read probes (Linux's
/// `PL2303_READ_TYPE_HX_STATUS`): answered by every variant but the HXN.
const HX_STATUS: u16 = 0x8080;

/// The interface every PL2303 exposes its endpoints on.
const INTERFACE: u16 = 0;

/// Size of the one bulk-IN buffer: one full-speed max packet. Cache-line
/// aligned and whole cache lines, which the DWC2's bulk IN requires.
pub const RX_BUFFER: usize = 64;

/// A receive buffer the DWC2 can DMA into. See [`RX_BUFFER`].
#[repr(C, align(64))]
pub struct RxBuffer(pub [u8; RX_BUFFER]);

impl RxBuffer {
    /// An empty buffer.
    pub const fn new() -> Self {
        RxBuffer([0; RX_BUFFER])
    }
}

impl Default for RxBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// A transmit buffer the DWC2 can DMA from. The DWC2's DMA address must be
/// word aligned; a misaligned one is not rejected, it silently sends the
/// wrong bytes. So `Pl2303::write` copies through this rather than
/// handing the caller's slice to the hardware.
#[cfg(feature = "async")]
#[repr(C, align(64))]
struct TxBuffer([u8; RX_BUFFER]);

/// Serial framing, sent to the chip as a CDC `SET_LINE_CODING`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LineCoding {
    /// Bits per second.
    pub baud: u32,
    /// Data bits: 5, 6, 7 or 8.
    pub data_bits: u8,
    /// Parity.
    pub parity: Parity,
    /// Two stop bits rather than one.
    pub two_stop_bits: bool,
}

impl LineCoding {
    /// `baud` with 8 data bits, no parity and one stop bit, the framing
    /// most RS-232 devices use.
    pub const fn eight_n_one(baud: u32) -> LineCoding {
        LineCoding {
            baud,
            data_bits: 8,
            parity: Parity::None,
            two_stop_bits: false,
        }
    }

    /// The seven-byte CDC line-coding structure: `dwDTERate` (LE),
    /// `bCharFormat`, `bParityType`, `bDataBits`.
    fn to_bytes(self) -> [u8; 7] {
        let rate = self.baud.to_le_bytes();
        [
            rate[0],
            rate[1],
            rate[2],
            rate[3],
            if self.two_stop_bits { 2 } else { 0 },
            self.parity as u8,
            self.data_bits,
        ]
    }
}

/// CDC parity codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Parity {
    /// No parity bit.
    None = 0,
    /// Odd parity.
    Odd = 1,
    /// Even parity.
    Even = 2,
}

/// Which generation of the chip this is; see the module docs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// The original PL2303 (H).
    Legacy,
    /// HX and its successors that share its register map.
    Hx,
}

/// Why a PL2303 could not be brought up. Read through `Debug` in log lines.
#[derive(Clone, Copy, Debug)]
pub enum Error {
    /// A control transfer failed.
    Transfer(TransferError),
    /// The configuration descriptor has no bulk IN/OUT pair.
    NoEndpoints,
    /// An HXN, which uses a different register map.
    Hxn,
}

impl From<TransferError> for Error {
    fn from(e: TransferError) -> Self {
        Error::Transfer(e)
    }
}

/// One bulk endpoint and its data toggle. Only the `async` I/O reads it;
/// without that feature bring-up still finds both, so a device without a
/// bulk pair is refused either way.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(not(feature = "async"), allow(dead_code))]
struct Bulk {
    number: u8,
    max_packet_size: u16,
    toggle: bool,
}

/// A configured PL2303, ready for `write` and `read` (with the `async`
/// feature).
pub struct Pl2303 {
    endpoint: ControlEndpoint,
    variant: Variant,
    #[cfg_attr(not(feature = "async"), allow(dead_code))]
    bulk_in: Bulk,
    #[cfg_attr(not(feature = "async"), allow(dead_code))]
    bulk_out: Bulk,
    #[cfg(feature = "async")]
    tx: TxBuffer,
}

impl Pl2303 {
    /// Takes `device` if it is a PL2303, configures it and sets its line
    /// coding. `Ok(None)` for any other device.
    ///
    /// Blocking, on the USB walk's `channel`: this is meant to be called
    /// during enumeration (for example from `rpi_kickstart`'s
    /// `net::Hardware::other_usb`), before interrupts are on.
    pub fn from_device(
        channel: &mut Channel,
        timer: &Timer,
        device: Device,
        coding: LineCoding,
    ) -> Result<Option<Pl2303>, Error> {
        if device.descriptor.vendor_id != VENDOR_ID || device.descriptor.product_id != PRODUCT_ID {
            return Ok(None);
        }
        let endpoint = device.endpoint;

        let mut config = [0u8; 64];
        let len = get_configuration_descriptor(channel, timer, endpoint, 0, &mut config)?;
        let config = &config[..len];
        let value = ConfigurationDescriptor::parse(config)
            .map(|c| c.value())
            .ok_or(Error::NoEndpoints)?;
        let (bulk_in, bulk_out) = find_bulk_endpoints(config).ok_or(Error::NoEndpoints)?;
        set_configuration(channel, timer, endpoint, value)?;

        let variant =
            if device.descriptor.device_class == 0x02 || device.descriptor.max_packet_size0 != 64 {
                Variant::Legacy
            } else {
                Variant::Hx
            };

        let port = Pl2303 {
            endpoint,
            variant,
            bulk_in,
            bulk_out,
            #[cfg(feature = "async")]
            tx: TxBuffer([0; RX_BUFFER]),
        };

        if variant == Variant::Hx && !port.answers_hx_status(channel, timer)? {
            return Err(Error::Hxn);
        }
        port.vendor_init(channel, timer)?;
        port.reset_pipes(channel, timer)?;
        port.set_line_coding(channel, timer, coding)?;
        Ok(Some(port))
    }

    /// Which generation of the chip this is.
    pub fn variant(&self) -> Variant {
        self.variant
    }

    /// The device's USB address, for log lines.
    pub fn address(&self) -> u8 {
        self.endpoint.address
    }

    /// Whether the chip answers the HX status read; the HXN STALLs it.
    fn answers_hx_status(&self, channel: &mut Channel, timer: &Timer) -> Result<bool, Error> {
        let mut buf = [0u8; 1];
        match vendor_in(
            channel,
            timer,
            self.endpoint,
            VENDOR_REQUEST,
            HX_STATUS,
            0,
            &mut buf,
        ) {
            Ok(_) => Ok(true),
            Err(TransferError::Stall) => Ok(false),
            Err(e) => Err(e.into()),
        }
    }

    /// The vendor "magic" Linux's `pl2303_startup` sends. Undocumented by
    /// Prolific; the reads are part of the sequence and their values are
    /// discarded, exactly as Linux does.
    fn vendor_init(&self, channel: &mut Channel, timer: &Timer) -> Result<(), Error> {
        self.vendor_read(channel, timer, 0x8484)?;
        self.vendor_write(channel, timer, 0x0404, 0)?;
        self.vendor_read(channel, timer, 0x8484)?;
        self.vendor_read(channel, timer, 0x8383)?;
        self.vendor_read(channel, timer, 0x8484)?;
        self.vendor_write(channel, timer, 0x0404, 1)?;
        self.vendor_read(channel, timer, 0x8484)?;
        self.vendor_read(channel, timer, 0x8383)?;
        self.vendor_write(channel, timer, 0, 1)?;
        self.vendor_write(channel, timer, 1, 0)?;
        let register_2 = match self.variant {
            Variant::Legacy => 0x24,
            Variant::Hx => 0x44,
        };
        self.vendor_write(channel, timer, 2, register_2)?;
        Ok(())
    }

    /// Clears the chip's upstream data pipes, as Linux's `pl2303_open`
    /// does for every variant but the legacy one (which Linux instead
    /// clears with endpoint halts; its pipes are fresh after
    /// `SET_CONFIGURATION` anyway).
    fn reset_pipes(&self, channel: &mut Channel, timer: &Timer) -> Result<(), Error> {
        if self.variant == Variant::Hx {
            self.vendor_write(channel, timer, 8, 0)?;
            self.vendor_write(channel, timer, 9, 0)?;
        }
        Ok(())
    }

    /// Sets baud, framing and parity, turns hardware flow control off, and
    /// raises DTR and RTS.
    ///
    /// DTR/RTS are raised because some RS-232 devices will not talk to a
    /// host that has not asserted them; devices that ignore them lose
    /// nothing.
    pub fn set_line_coding(
        &self,
        channel: &mut Channel,
        timer: &Timer,
        coding: LineCoding,
    ) -> Result<(), Error> {
        class_out(
            channel,
            timer,
            self.endpoint,
            SET_LINE_CODING,
            0,
            INTERFACE,
            &coding.to_bytes(),
        )?;
        // Register 0 = 0: no RTS/CTS flow control.
        self.vendor_write(channel, timer, 0, 0)?;
        class_out(
            channel,
            timer,
            self.endpoint,
            SET_CONTROL_LINE_STATE,
            CONTROL_DTR | CONTROL_RTS,
            INTERFACE,
            &[],
        )?;
        Ok(())
    }

    fn vendor_read(&self, channel: &mut Channel, timer: &Timer, value: u16) -> Result<u8, Error> {
        let mut buf = [0u8; 1];
        vendor_in(
            channel,
            timer,
            self.endpoint,
            VENDOR_REQUEST,
            value,
            0,
            &mut buf,
        )?;
        Ok(buf[0])
    }

    fn vendor_write(
        &self,
        channel: &mut Channel,
        timer: &Timer,
        value: u16,
        index: u16,
    ) -> Result<(), Error> {
        vendor_out(
            channel,
            timer,
            self.endpoint,
            VENDOR_REQUEST,
            value,
            index,
            &[],
        )?;
        Ok(())
    }
}

/// The first bulk IN and bulk OUT endpoints in a configuration descriptor.
///
/// The PL2303 also has an interrupt IN endpoint carrying modem-line status;
/// nothing here needs it.
fn find_bulk_endpoints(config: &[u8]) -> Option<(Bulk, Bulk)> {
    let mut bulk_in = None;
    let mut bulk_out = None;
    for descriptor in Descriptors::new(config) {
        let Some(endpoint) = EndpointDescriptor::parse(descriptor) else {
            continue;
        };
        if !endpoint.is_bulk() {
            continue;
        }
        let bulk = Bulk {
            number: endpoint.number(),
            max_packet_size: endpoint.max_packet_size(),
            toggle: false,
        };
        if endpoint.is_in() {
            bulk_in.get_or_insert(bulk);
        } else {
            bulk_out.get_or_insert(bulk);
        }
    }
    Some((bulk_in?, bulk_out?))
}
