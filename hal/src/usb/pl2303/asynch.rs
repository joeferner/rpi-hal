//! The PL2303's serial I/O over the DWC2's interrupt-driven bulk
//! transfers. Bring-up ([`Pl2303::from_device`]) has no twin here: it runs
//! once, during the USB walk, where the blocking path is the right shape.

use embedded_hal_async::delay::DelayNs;

use super::{Pl2303, RxBuffer, RX_BUFFER};
use crate::timer::Timer;
use crate::usb::dwc2::{Channel, ControlEndpoint, TransferError};

impl Pl2303 {
    /// Sends `data` out of the serial port.
    ///
    /// Waits only for the USB transfer, not for the UART: the chip buffers,
    /// so this returns while the last bytes are still on the wire.
    ///
    /// When the chip NAKs a packet because its transmit buffer is full,
    /// this waits a millisecond on `delay` and sends it again.
    pub async fn write(
        &mut self,
        channel: &mut Channel<'_>,
        timer: &Timer,
        delay: &mut impl DelayNs,
        data: &[u8],
    ) -> Result<(), TransferError> {
        let endpoint = ControlEndpoint {
            max_packet_size: self.bulk_out.max_packet_size,
            ..self.endpoint
        };
        for chunk in data.chunks(RX_BUFFER) {
            self.tx.0[..chunk.len()].copy_from_slice(chunk);
            let mut sent = 0;
            while sent < chunk.len() {
                match channel
                    .bulk_out_async(
                        endpoint,
                        self.bulk_out.number,
                        &mut self.bulk_out.toggle,
                        &self.tx.0[sent..chunk.len()],
                        timer,
                    )
                    .await
                {
                    Ok(n) => sent += n,
                    // The chip refused the packet (its transmit buffer is
                    // full); nothing was taken, so send it again.
                    Err(TransferError::Nak) => delay.delay_ms(1).await,
                    Err(e) => return Err(e),
                }
            }
        }
        Ok(())
    }

    /// Whatever the chip has received since the last read, up to one
    /// packet. `Ok(0)` when it has nothing (the device NAKed), which is
    /// the common case: poll again later.
    pub async fn read(
        &mut self,
        channel: &mut Channel<'_>,
        timer: &Timer,
        buf: &mut RxBuffer,
    ) -> Result<usize, TransferError> {
        let endpoint = ControlEndpoint {
            max_packet_size: self.bulk_in.max_packet_size,
            ..self.endpoint
        };
        match channel
            .bulk_in_async(
                endpoint,
                self.bulk_in.number,
                &mut self.bulk_in.toggle,
                &mut buf.0,
                timer,
            )
            .await
        {
            Ok(n) => Ok(n),
            Err(TransferError::Nak) => Ok(0),
            Err(e) => Err(e),
        }
    }
}
