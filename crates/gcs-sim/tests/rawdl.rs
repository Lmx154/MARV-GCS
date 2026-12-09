//! The simulated vehicle's fast log download (the firmware's raw download mode), in virtual time.

use gcs_sim::{SimConfig, SimVehicle, log_bytes};
use mavlink::dialects::common::{COMMAND_LONG_DATA, MavCmd, MavMessage, MavResult};
use mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkReader};

fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 == 1 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn request(op: u8, id: u16, offset: u32, length: u32) -> Vec<u8> {
    let mut r = b"MRVQ".to_vec();
    r.push(op);
    r.extend_from_slice(&id.to_le_bytes());
    r.extend_from_slice(&offset.to_le_bytes());
    r.extend_from_slice(&length.to_le_bytes());
    let crc = crc32(&r);
    r.extend_from_slice(&crc.to_le_bytes());
    r
}

fn enter(param1: f32) -> Vec<u8> {
    let mut raw = MAVLinkV2MessageRaw::new();
    raw.serialize_message(
        MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        },
        &MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_USER_2,
            param1,
            target_system: 1,
            target_component: 1,
            ..COMMAND_LONG_DATA::default()
        }),
    );
    raw.raw_bytes().to_vec()
}

fn decode(bytes: &[u8]) -> Vec<MavMessage> {
    let mut reader = MavlinkReader::new(bytes);
    let mut out = Vec::new();
    while let Ok((_, message)) = reader.read_any_message::<MavMessage>() {
        out.push(message);
    }
    out
}

/// (op, status, id, offset, payload) of each reply, checking magic and CRC.
fn replies(mut bytes: &[u8]) -> Vec<(u8, u8, u16, u32, Vec<u8>)> {
    let mut out = Vec::new();
    while !bytes.is_empty() {
        assert_eq!(&bytes[..4], b"MRVR", "only replies on a raw link");
        let le32 = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
        let len = le32(12) as usize;
        assert_eq!(le32(16 + len), crc32(&bytes[..16 + len]));
        out.push((
            bytes[4],
            bytes[5],
            u16::from_le_bytes([bytes[6], bytes[7]]),
            le32(8),
            bytes[16..16 + len].to_vec(),
        ));
        bytes = &bytes[20 + len..];
    }
    out
}

fn ack_result(bytes: &[u8]) -> Option<MavResult> {
    decode(bytes).into_iter().find_map(|m| match m {
        MavMessage::COMMAND_ACK(a) if a.command == MavCmd::MAV_CMD_USER_2 => Some(a.result),
        _ => None,
    })
}

#[test]
fn accepted_then_only_replies_a_read_past_the_end_marks_eof_and_exit_returns_to_mavlink() {
    let mut v = SimVehicle::new(SimConfig::default().with_device_status(50.0));
    let _ = v.step(0, &[]);
    let out = v.step(10, &enter(1.0));
    assert_eq!(ack_result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
    assert_eq!(decode(&out).len(), 1, "nothing after the ACK");
    assert!(v.raw_active());
    // Log 2 is 12 345 bytes: a READ for 20 000 is the whole log in 7680-byte replies, then EOF at 12 345.
    let mut raw = v.step(20, &request(2, 2, 0, 20_000));
    for t in 21..40 {
        raw.extend(v.step(t, &[]));
    }
    let got = replies(&raw);
    let data: Vec<u8> = got.iter().flat_map(|r| r.4.clone()).collect();
    assert_eq!(data, log_bytes(2, 12_345));
    assert_eq!(
        got.iter().map(|r| (r.3, r.4.len())).collect::<Vec<_>>(),
        vec![(0, 7680), (7680, 4665), (12_345, 0)]
    );
    // LIST, a missing log, a bad CRC.
    let mut bad = request(2, 5, 0, 10);
    bad[18] ^= 1;
    let mut input = request(1, 0, 0, 0);
    input.extend(request(2, 4, 0, 10));
    input.extend(bad);
    let got = replies(&v.step(50, &input));
    assert_eq!(got[0].0, 1);
    assert_eq!(got[0].4.len(), 5 * 6);
    assert_eq!(
        (got[1].0, got[1].1),
        (2, 1),
        "bad CRC answered at once, op echoed"
    );
    assert_eq!((got[2].0, got[2].1, got[2].2), (2, 3, 4), "no such log");
    let got = replies(&v.step(60, &request(3, 0, 0, 0)));
    assert_eq!(got, vec![(3, 0, 0, 0, Vec::new())]);
    assert!(!v.raw_active());
    let mut back = Vec::new();
    for t in 61..1200 {
        back.extend(v.step(t, &[]));
    }
    assert!(
        decode(&back)
            .iter()
            .any(|m| matches!(m, MavMessage::HEARTBEAT(_)))
    );
    assert_eq!(v.raw_stats(), (1, 0));
}

#[test]
fn refusals_follow_the_firmware_and_five_quiet_seconds_leave() {
    let mut v = SimVehicle::new(SimConfig::default());
    assert_eq!(
        ack_result(&v.step(0, &enter(0.0))),
        Some(MavResult::MAV_RESULT_DENIED)
    );
    v.set_armed(true);
    assert_eq!(
        ack_result(&v.step(10, &enter(1.0))),
        Some(MavResult::MAV_RESULT_DENIED)
    );
    v.set_armed(false);
    let mut empty = SimVehicle::new(SimConfig {
        logs: Vec::new(),
        ..SimConfig::default()
    });
    assert_eq!(
        ack_result(&empty.step(0, &enter(1.0))),
        Some(MavResult::MAV_RESULT_TEMPORARILY_REJECTED)
    );
    let mut off = SimVehicle::new(SimConfig {
        raw_download: false,
        ..SimConfig::default()
    });
    assert_eq!(
        ack_result(&off.step(0, &enter(1.0))),
        Some(MavResult::MAV_RESULT_UNSUPPORTED)
    );
    assert_eq!(
        ack_result(&v.step(20, &enter(1.0))),
        Some(MavResult::MAV_RESULT_ACCEPTED)
    );
    let _ = v.step(4_000, b"stray");
    assert!(v.raw_active());
    let _ = v.step(5_020, &[]);
    assert!(!v.raw_active(), "idle for 5 s");
    // The last three stray bytes were held as a possible start of a request.
    assert_eq!(v.raw_stats(), (1, 2));
}
