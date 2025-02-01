use std::{future::Future, time::Duration};

use embedded_hal_aht2x::{Aht2X, I2C_ADDRESS};
use embedded_hal_async::{
    delay::DelayNs,
    i2c::{I2c, Operation},
};
use linux_embedded_hal::{
    i2cdev::{self, core::I2CDevice, linux::LinuxI2CDevice},
    I2cdev,
};

#[tokio::test]
async fn read() {
    let mut dev = I2cdev::new("/dev/i2c-0").unwrap();
    dev.set_slave_address(I2C_ADDRESS as _).unwrap();
    struct TokioDelay;
    impl DelayNs for TokioDelay {
        fn delay_ns(&mut self, ns: u32) -> impl Future<Output = ()> {
            tokio::time::sleep(Duration::from_nanos(ns as _))
        }
    }
    struct ActuallyBlocking(I2cdev);
    impl I2c<u16> for ActuallyBlocking {
        async fn transaction(
            &mut self,
            address: u16,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            for op in operations {}
        }
    }
    let sensor = Aht2X::setup(&mut dev, &mut TokioDelay).await.unwrap();
}
