#![cfg_attr(not(test), no_std)]
#![feature(int_roundings)]
use aht25_msg::{check_crc, Aht2xCommand, Measurement, Status, I2C_ADDRESS, MEASURE_TIME_MS};
use core::fmt::{Debug, Display};
use core::marker::PhantomData;
#[cfg(feature = "crc")]
use crc::{Crc, CRC_8_NRSC_5};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::{AddressMode, I2c};

pub struct Aht2X<A, T> {
    _marker: PhantomData<(A, T)>,
}

impl<A, T: I2c<A>> Aht2X<A, T>
where
    A: From<u8> + AddressMode,
{
    async fn write_cmd(&mut self, interface: &mut T, cmd: Aht2xCommand) -> Result<(), T::Error> {
        let mut payload = [0u8; 12];
        let len = cmd.write(&mut payload);
        let payload = &payload[..len];
        #[cfg(feature = "defmt")]
        defmt::debug!("cmd: {:?} {:?}", cmd, bytes);
        let res = interface.write(I2C_ADDRESS.into(), &payload).await;
        res
    }

    async fn read(&mut self, interface: &mut T, bytes: &mut [u8]) -> Result<(), T::Error> {
        let res = interface.read(I2C_ADDRESS.into(), bytes).await;
        #[cfg(feature = "defmt")]
        defmt::debug!("read {:?}", bytes);
        res
    }

    pub async fn setup<'a>(interface: &mut T, delay: &mut impl DelayNs) -> Result<Self, T::Error> {
        let mut me = Self {
            _marker: Default::default(),
        };
        delay.delay_ms(100).await;
        me.write_cmd(interface, Aht2xCommand::Reset).await?;
        delay.delay_ms(100).await;
        me.write_cmd(interface, Aht2xCommand::Init([0b10101100, 0x00]))
            .await?;
        while me.status(interface).await?.is_busy() {
            delay.delay_ms(100).await;
        }
        let status = me.status(interface).await?;
        #[cfg(feature = "defmt")]
        defmt::debug!("setup status: {:?}", status);
        if !status.contains(Status::CALIBRATED) {
            #[cfg(feature = "defmt")]
            defmt::warn!("calibration failed!");
        }
        Ok(me)
    }

    pub async fn status<'a>(&mut self, interface: &mut T) -> Result<Status, T::Error> {
        self.write(interface, Aht2xCommand::Status, &[]).await?;
        let mut status = Status(0);
        self.read(interface, core::slice::from_mut(&mut status.0))
            .await?;
        #[cfg(feature = "defmt")]
        defmt::trace!("{}", status);
        Ok(status)
    }
    pub async fn measure<'a>(
        &mut self,
        interface: &mut T,
        delay: &mut impl DelayNs,
    ) -> Result<Measurement, T::Error> {
        delay.delay_ms(100).await;
        let mut resp = [0u8; if cfg!(feature = "crc") { 7 } else { 6 }];
        self.write(interface, Aht2xCommand::Measure, &[0x33, 0x00])
            .await?;
        loop {
            delay.delay_ms(MEASURE_TIME_MS).await;
            self.read(interface, &mut resp).await?;
            let (state, measurement) = resp.split_at(1);
            let full_resp = &resp[..];
            let resp = full_resp;
            let state = Status(state[0]);
            #[cfg(feature = "defmt")]
            defmt::trace!("{}", state);
            if state.is_busy() {
                continue;
            }
            let measurement = if cfg!(feature = "crc") {
                if let Ok(data) = check_crc(measurement) {
                    data
                } else {
                    #[cfg(feature = "defmt")]
                    defmt::warn!("invalid crc");
                    continue;
                }
            } else {
                measurement
            };
            let measure = Measurement(measurement.try_into().unwrap());
            break Ok(measure);
        }
    }
}

#[cfg(feature = "crc")]
#[cfg(test)]
mod tests {
    use super::*;

    const RESPONSE_DATA: [u8; 5] = [111, 65, 133, 170, 130];

    #[test]
    fn status() {
        assert!(Status(159).is_busy())
    }

    #[test]
    fn measurement_split() {
        let measure = Measurement(RESPONSE_DATA);
        let (temp, hum) = measure.split();
        assert_eq!(hum.relative(), (21, 7));
        assert_eq!(temp.celsius(), (20, 825));
    }
}
