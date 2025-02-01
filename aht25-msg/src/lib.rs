#![cfg_attr(not(test), no_std)]

use core::fmt::Display;

use bitflags::bitflags;
use crc::{CRC_8_NRSC_5, Crc};

pub const I2C_ADDRESS: u8 = 0x38;

pub const I2C_TRIGGER_MEASURE: u8 = 0xAC;

pub const MEASURE_TIME_MS: u32 = 80;

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Measurement(pub [u8; 5]);

impl Measurement {
    pub fn split(self) -> (TemperatureData, HumidityData) {
        let mut padded = [0u8; 8];
        padded[3..].copy_from_slice(&self.0); // 5 bytes into the low 5 bytes
        let bits = u64::from_be_bytes(padded); // b0 is now the most significant byte

        let raw_temp = bits & (!(u64::MAX << 20));
        let raw_hum = bits >> 20;
        (TemperatureData(raw_temp as _), HumidityData(raw_hum as _))
    }
}

impl Display for Measurement {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let (t, h) = self.split();
        write!(f, "t={t}, rh={h}")
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Measurement {
    fn format(&self, fmt: defmt::Formatter) {
        let (t, h) = self.split();
        defmt::write!(fmt, "t={}, rh={}", t, h)
    }
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct HumidityData(u32);

impl HumidityData {
    /// Raw percentage from 0..1 scaled by 1000
    pub fn relative_mille(&self) -> u32 {
        ((self.0 as u64 * 1000) / (1 << 20)) as _
    }

    pub fn relative(&self) -> f32 {
        self.relative_mille() as f32 / 10.0
    }
}

impl Display for HumidityData {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{}%", ScaledNumber::<10>(self.relative_mille() as _))
    }
}
#[cfg(feature = "defmt")]
impl defmt::Format for HumidityData {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "{}%", ScaledNumber::<10>(self.relative_mille() as _))
    }
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct TemperatureData(u32);
impl TemperatureData {
    pub fn from_bytes(bytes: [u8; 3]) -> Self {
        // | half byte x2  | x1 | x0 |
        let mut me = Self(0);
        me.0 = (bytes[0] & 0b00001111u8) as u32;
        me.0 <<= 8;
        me.0 |= bytes[1] as u32;
        me.0 <<= 8;
        me.0 |= bytes[2] as u32;
        me
    }
    pub fn milli_celsius(&self) -> i32 {
        ((self.0 as i64 * 200 * 1000) / ((1u64 << 20) as i64) - 50 * 1000) as _
    }
    pub fn celsius(&self) -> f32 {
        self.milli_celsius() as f32 / 1000.0
    }
}

impl Display for TemperatureData {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{}°C", ScaledNumber::<1000>(self.milli_celsius() as _))
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for TemperatureData {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "{}°C", ScaledNumber::<1000>(self.milli_celsius() as _))
    }
}

const fn bit(idx: usize) -> u8 {
    1u8 << idx
}

bitflags! {
    #[derive(Copy, Clone, Eq, PartialEq)]
    pub struct Status: u8 {
       const BUSY = bit(7);
       const MODE_1 = bit(6);
       const MODE_2 = bit(5);
       const CALIBRATED = bit(3);
       const CALIBRATION_ON = bit(4);
    }
}

impl Status {
    fn mode(self) -> u8 {
        (self & (Self::MODE_1 | Self::MODE_2)).bits() >> 5
    }
    pub fn is_normal(&self) -> bool {
        self.mode() == 0b00
    }
    pub fn is_cycle(&self) -> bool {
        self.mode() == 0b01
    }
    pub fn is_cmd(&self) -> bool {
        self.contains(Self::MODE_1)
    }
}

macro_rules! dbg_flags {
    ($name:ident, $($flags:ident),+) => {
        impl core::fmt::Debug for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                let mut bits = *self;
                let mut s = f.debug_struct(stringify!($name));
                $(
                    {
                    let flag = $name::$flags;
                    s.field(stringify!($flags), &(bits.contains(flag) as u8));
                    bits&=!flag;}
                    )+
                    if !bits.is_empty() {
                    s.field("unknown", &bits.bits());
                    }
                    Ok(())
            }
        }
#[cfg(feature = "defmt")]
impl defmt::Format for $name {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "{} ", stringify!($name));
        $(defmt::write!(fmt, "{}: {},", stringify!($flags),  self.contains(Self::$flags) as u8);)+
    }
}
    };
}

dbg_flags!(Status, BUSY, MODE_1, MODE_2, CALIBRATED, CALIBRATION_ON);

#[derive(Debug, Copy, Clone)]
#[repr(u8)]
pub enum Aht2xCommand {
    Init([u8; 2]),
    Status,
    Measure([u8; 2]),
    Reset,
}

impl Aht2xCommand {
    pub fn code(self) -> u8 {
        match self {
            Self::Init(_cal) => 0xBE,
            Self::Status => 0x71,
            Self::Measure(_args) => 0xAC,
            Self::Reset => 0xBA,
        }
    }
    pub fn write(self, dst: &mut [u8]) -> usize {
        dst[0] = self.code();
        match self {
            Self::Init(args) | Self::Measure(args) => {
                dst[1..][..args.len()].copy_from_slice(&args);
                1 + args.len()
            }
            _ => 1,
        }
    }
}

/// Checks `data`s integrity by comparing it's CRC with the last byte
/// Returns: `data` slice without CRC byte or the expected CRC byte on mismatch
pub fn check_crc<'a>(data: &'a [u8]) -> Result<&'a [u8], u8> {
    let Some((payload, &[tag])) = data.split_at_checked(data.len() - 1) else {
        return Err(0);
    };
    let crc = Crc::<u8>::new(&CRC_8_NRSC_5);
    let mut digest = crc.digest_with_initial(0xFF);
    digest.update(payload);
    let expected = digest.finalize();
    if expected != tag {
        return Err(expected);
    }
    Ok(payload)
}

struct ScaledNumber<const SCALE: u32>(pub i64);

impl<const SCALE: u32> Display for ScaledNumber<SCALE> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let ma = self.0 / (SCALE as i64);
        let mi = self.0 % (SCALE as i64);
        let digits = SCALE.ilog10() as usize;
        write!(f, "{ma}.{:0digits$}", mi, digits = digits)
    }
}

#[cfg(feature = "defmt")]
impl<const SCALE: u32> defmt::Format for ScaledNumber<SCALE> {
    fn format(&self, f: defmt::Formatter) {
        let abs = self.0.unsigned_abs();
        let ma = abs / (SCALE as u64);
        let mi = abs % (SCALE as u64);
        let digits = SCALE.ilog10();
        let sign = if self.0 < 0 { "-" } else { "" };

        defmt::write!(f, "{=str}{=u64}.", sign, ma);

        // number of decimal digits in `mi` (0 counts as 1 digit)
        let used = if mi == 0 { 1 } else { mi.ilog10() + 1 };
        for _ in 0..digits.saturating_sub(used) {
            defmt::write!(f, "0");
        }
        defmt::write!(f, "{=u64}", mi);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn crc() {
        let mut msg = [0x1c, 0x86, 0xb2, 0x15, 0x8a, 0xbd, 0x28];
    }

    #[test]
    fn measurement_resp() {
        let msg = [0x1c, 0x84, 0x24, 0xa5, 0x9c, 0xe2, 0x13];
        let measurement = check_crc(&msg).unwrap();
        let (_state, measurement) = measurement.split_at(1);
        let measurement = Measurement(measurement.try_into().unwrap());
        let (t, h) = measurement.split();
        // assert_eq!(t.milli_celsius(), 20160);
        // assert_eq!(t.celsius(), 20.160);
        // assert_eq!(h.relative_mille(), 258);
        // assert_eq!(h.relative(), 25.8);
        assert_eq!(format!("{measurement}"), "t=20.160°C, rh=25.8%".to_string());
    }
}
