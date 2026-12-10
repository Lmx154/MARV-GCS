pub const MESSAGE_ID: u32 = 42_421;
pub const CRC_EXTRA: u8 = 231;

const IMU1: u8 = 1;
const IMU2: u8 = 2;
const BARO: u8 = 3;
const MAG: u8 = 4;
const GNSS: u8 = 5;
const BATT: u8 = 6;
const RC: u8 = 7;
const SD: u8 = 9;
const ESC: u8 = 12;
const STATE_OK: u8 = 2;
const ERROR_NONE: u8 = 0;

pub const DEVICES: [(u8, u32); 9] = [
    (IMU1, 1000),
    (IMU2, 640),
    (BARO, 50),
    (MAG, 100),
    (GNSS, 10),
    (BATT, 10),
    (RC, 100),
    (SD, 1),
    (ESC, 1000),
];

pub fn payload(device: u8, samples_per_second: u32, now_ms: u64) -> [u8; 30] {
    let samples = now_ms * u64::from(samples_per_second) / 1000;
    let age_ms = 500 / samples_per_second;
    let mut out = [0u8; 30];
    out[0..4].copy_from_slice(&(now_ms as u32).to_le_bytes());
    out[4..8].copy_from_slice(&(samples as u32).to_le_bytes());
    out[16..18].copy_from_slice(&(age_ms as u16).to_le_bytes());
    out[26] = device;
    out[27] = STATE_OK;
    out[28] = ERROR_NONE;
    out
}

pub fn payloads(now_ms: u64) -> Vec<[u8; 30]> {
    DEVICES
        .iter()
        .map(|&(device, rate)| payload(device, rate, now_ms))
        .collect()
}
