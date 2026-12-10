mod tables;

pub use tables::{BARO, GNSS, IMU1, IMU2, MAG};

pub static SENSORS: [&Sensor; 5] = [&IMU1, &IMU2, &BARO, &MAG, &GNSS];

pub const MARV_DEVICE_IMU1: u8 = 1;
pub const MARV_DEVICE_IMU2: u8 = 2;
pub const MARV_DEVICE_BARO: u8 = 3;
pub const MARV_DEVICE_MAG: u8 = 4;
pub const MARV_DEVICE_GNSS: u8 = 5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value {
    I32(i32),
    F32 { value_meas: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Plain,
    Model,
    Bound,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis {
    pub name: &'static str,
    pub unit: &'static str,
    pub unit2: Option<&'static str>,
    pub x0_meas: f32,
    pub x100_meas: f32,
    pub kind: Kind,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Preset {
    pub id: i32,
    pub name: &'static str,
    pub summary: &'static str,
    pub values: &'static [Value],
    pub physical_meas: &'static [f32],
    pub physical2_meas: &'static [Option<f32>],
    pub scores: &'static [u8],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sensor {
    pub device: u8,
    pub fields: &'static [&'static str],
    pub default_id: i32,
    pub axes: &'static [Axis],
    pub presets: &'static [Preset],
}

pub fn preset(sensor: &Sensor, id: i32) -> Option<&Preset> {
    sensor.presets.iter().find(|p| p.id == id)
}
