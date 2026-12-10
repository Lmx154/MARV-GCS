use gcs_sim::{SimConfig, SimVehicle};

const ID: u32 = 42_421;
const CRC_EXTRA: u8 = 231;

struct Frame {
    id: u32,
    sequence: u8,
    payload: Vec<u8>,
    trimmed: usize,
    crc_ok: bool,
}

fn frames(bytes: &[u8]) -> Vec<Frame> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < bytes.len() {
        assert_eq!(bytes[at], 0xFD, "frame start at {at}");
        let len = usize::from(bytes[at + 1]);
        let end = at + 10 + len;
        let id = u32::from_le_bytes([bytes[at + 7], bytes[at + 8], bytes[at + 9], 0]);
        let extra = if id == ID { CRC_EXTRA } else { 0 };
        let crc = u16::from_le_bytes([bytes[end], bytes[end + 1]]);
        let mut payload = bytes[at + 10..end].to_vec();
        let trimmed = payload.len();
        if id == ID {
            payload.resize(30, 0);
        }
        out.push(Frame {
            id,
            sequence: bytes[at + 4],
            payload,
            trimmed,
            crc_ok: id != ID || mavlink::calculate_crc(&bytes[at + 1..end], extra) == crc,
        });
        at = end + 2;
    }
    out
}

fn u32_at(f: &Frame, offset: usize) -> u32 {
    u32::from_le_bytes(f.payload[offset..offset + 4].try_into().unwrap())
}

fn run(config: SimConfig, seconds: u64) -> Vec<Frame> {
    let mut vehicle = SimVehicle::new(config);
    let mut bytes = Vec::new();
    for t in (0..=seconds * 1000).step_by(10) {
        bytes.extend(vehicle.step(t, &[]));
    }
    frames(&bytes)
}

#[test]
fn the_default_configuration_sends_no_device_status() {
    assert!(
        run(SimConfig::default(), 3)
            .iter()
            .all(|frame| frame.id != ID)
    );
}

#[test]
fn nine_devices_once_a_second_with_advancing_counters() {
    let frames = run(SimConfig::default().with_device_status(1.0), 3);
    let rows: Vec<_> = frames.iter().filter(|f| f.id == ID).collect();
    assert_eq!(rows.len(), 36);
    assert!(rows.iter().all(|f| f.crc_ok));
    let device = |f: &Frame| f.payload[26];
    assert_eq!(
        rows[..9].iter().map(|f| device(f)).collect::<Vec<_>>(),
        [1, 2, 3, 4, 5, 6, 7, 9, 12]
    );
    for f in &rows {
        assert_eq!(f.payload[27], 2, "state OK");
        assert_eq!(f.payload[28], 0, "no error");
        assert_eq!(f.payload[29], 0, "no flags");
        assert!(f.trimmed <= 30);
    }
    for (device_id, rate) in [(1u8, 1000u32), (2, 640), (3, 50), (7, 100)] {
        let own: Vec<_> = rows.iter().filter(|f| device(f) == device_id).collect();
        assert_eq!(own.len(), 4);
        for pair in own.windows(2) {
            assert_eq!(u32_at(pair[1], 0) - u32_at(pair[0], 0), 1000);
            assert_eq!(
                u32_at(pair[1], 4) - u32_at(pair[0], 4),
                rate,
                "device {device_id}"
            );
        }
    }
    let sequences: Vec<u8> = frames.iter().map(|f| f.sequence).collect();
    assert!(sequences.windows(2).all(|w| w[1] == w[0].wrapping_add(1)));
}

#[test]
fn a_silent_vehicle_sends_no_device_status() {
    let mut vehicle = SimVehicle::new(SimConfig::default().with_device_status(1.0));
    vehicle.set_silent(true);
    let mut bytes = Vec::new();
    for t in (0..=2000).step_by(10) {
        bytes.extend(vehicle.step(t, &[]));
    }
    assert!(bytes.is_empty());
}

const ESC_STATUS: u32 = 291;
const ESC_INFO: u32 = 290;

fn payload_of(frame: &Frame) -> &[u8] {
    &frame.payload
}

#[test]
fn the_default_streams_carry_esc_status_at_10_hz_and_esc_info_at_1_hz() {
    let frames = run(SimConfig::default(), 3);
    let status: Vec<_> = frames.iter().filter(|f| f.id == ESC_STATUS).collect();
    let info: Vec<_> = frames.iter().filter(|f| f.id == ESC_INFO).collect();
    assert_eq!(status.len(), 31);
    assert_eq!(info.len(), 4);
    let last = payload_of(info[3]);
    assert_eq!(last.len(), 8 + 16 + 2 + 8 + 8 + 4);
    assert_eq!(
        u64::from_le_bytes(last[0..8].try_into().unwrap()),
        3_000_000
    );
    let counter = u16::from_le_bytes(last[24..26].try_into().unwrap());
    assert_eq!(counter, 3000);
    let errors: Vec<u32> = (0..4)
        .map(|i| u32::from_le_bytes(last[8 + 4 * i..12 + 4 * i].try_into().unwrap()))
        .collect();
    assert_eq!(
        errors,
        [3, 30, 0, 6],
        "about 1 % on motor 2, the others near 0"
    );
    assert_eq!(
        &last[42..46],
        &[0, 4, 5, 0b1111],
        "index, count, DShot, all online"
    );
    let status = payload_of(status[30]);
    for i in 0..4 {
        let rpm = i32::from_le_bytes(status[8 + 4 * i..12 + 4 * i].try_into().unwrap());
        assert_eq!(rpm, 0, "motor {i}: stopped by default");
        let volts = f32::from_le_bytes(status[24 + 4 * i..28 + 4 * i].try_into().unwrap());
        assert!((15.0..=16.0).contains(&volts), "motor {i}: {volts}");
        let amps = f32::from_le_bytes(status[40 + 4 * i..44 + 4 * i].try_into().unwrap());
        assert!(amps.is_nan());
    }
}
