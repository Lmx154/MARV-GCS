use super::*;
use crate::Deframer;
use crate::Encoder;
use crate::dialect::COMMAND_ACK_DATA;

/// A reply as the vehicle frames it.
fn reply(op: u8, status: u8, id: u16, offset: u32, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&REPLY_MAGIC);
    out.push(op);
    out.push(status);
    out.extend_from_slice(&id.to_le_bytes());
    out.extend_from_slice(&offset.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
    let crc = crc32(&out);
    out.extend_from_slice(&crc.to_le_bytes());
    out
}

fn replies(bytes: &[u8]) -> Vec<Event> {
    let mut d = ReplyDeframer::new();
    let mut out = Vec::new();
    d.push(bytes, &mut out);
    out
}

#[test]
fn the_crc_is_zlibs_crc32() {
    // zlib.crc32(b"123456789") and zlib.crc32(b"") in Python.
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    assert_eq!(crc32(b""), 0);
}

#[test]
fn a_request_is_19_little_endian_bytes_with_its_crc() {
    let r = request(OP_READ, 0x0102, 0x0304_0506, 0x0708_090A);
    assert_eq!(&r[..4], b"MRVQ");
    assert_eq!(r[4], 2);
    assert_eq!(&r[5..7], &[0x02, 0x01]);
    assert_eq!(&r[7..11], &[0x06, 0x05, 0x04, 0x03]);
    assert_eq!(&r[11..15], &[0x0A, 0x09, 0x08, 0x07]);
    assert_eq!(r[15..].to_vec(), crc32(&r[..15]).to_le_bytes().to_vec());
    // The firmware's own test vector shape: EXIT has every field zero.
    let exit = request(OP_EXIT, 0, 0, 0);
    assert_eq!(&exit[4..15], &[3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn a_reply_is_found_after_noise_and_across_pieces() {
    let mut stream = b"\xFD\x09MAVLINK tail MRV".to_vec();
    let first = reply(OP_READ, 0, 7, 0, b"hello");
    let second = reply(OP_READ, 0, 7, 5, b"world!");
    stream.extend_from_slice(&first);
    stream.extend_from_slice(b"xx");
    stream.extend_from_slice(&second);
    for split in [1, 3, 7, 16, 17, 25] {
        let mut d = ReplyDeframer::new();
        let mut out = Vec::new();
        for piece in stream.chunks(split) {
            d.push(piece, &mut out);
        }
        assert_eq!(
            out,
            vec![
                Event::Reply(Reply {
                    op: OP_READ,
                    status: 0,
                    id: 7,
                    offset: 0,
                    payload: b"hello".to_vec()
                }),
                Event::Reply(Reply {
                    op: OP_READ,
                    status: 0,
                    id: 7,
                    offset: 5,
                    payload: b"world!".to_vec()
                }),
            ],
            "pieces of {split}"
        );
        assert_eq!(
            d.skipped,
            (stream.len() - first.len() - second.len()) as u64
        );
    }
}

#[test]
fn a_corrupt_reply_is_reported_and_the_next_one_still_found() {
    let mut bad = reply(OP_READ, 0, 1, 512, b"abcdef");
    bad[18] ^= 0x40;
    let good = reply(OP_EXIT, 0, 0, 0, b"");
    let mut stream = bad.clone();
    stream.extend_from_slice(&good);
    let out = replies(&stream);
    assert_eq!(
        out[0],
        Event::Corrupt {
            op: OP_READ,
            offset: 512
        }
    );
    assert_eq!(
        out[1..],
        [Event::Reply(Reply {
            op: OP_EXIT,
            status: 0,
            id: 0,
            offset: 0,
            payload: Vec::new()
        })]
    );
}

#[test]
fn a_false_magic_with_an_absurd_length_is_skipped() {
    let mut stream = b"MRVR\x02\x00\x01\x00\x00\x00\x00\x00\xFF\xFF\xFF\x7F".to_vec();
    stream.extend_from_slice(&reply(OP_LIST, 0, 0, 0, &[]));
    let out = replies(&stream);
    assert_eq!(out.len(), 1);
    assert!(matches!(&out[0], Event::Reply(r) if r.op == OP_LIST));
}

#[test]
fn a_list_payload_is_id_and_size_pairs() {
    let mut payload = Vec::new();
    for (id, size) in [(2u16, 12_345u32), (11, 450)] {
        payload.extend_from_slice(&id.to_le_bytes());
        payload.extend_from_slice(&size.to_le_bytes());
    }
    assert_eq!(parse_list(&payload), vec![(2, 12_345), (11, 450)]);
}

#[test]
fn the_reader_keeps_its_pipeline_full_and_delivers_in_order() {
    let mut r = Reader::with(4, 2_500, 1_000, 2);
    let asked = r.requests();
    assert_eq!(asked.len(), 2);
    assert_eq!(asked[0], request(OP_READ, 4, 0, 1_000));
    assert_eq!(asked[1], request(OP_READ, 4, 1_000, 1_000));
    assert!(r.requests().is_empty(), "two are outstanding");
    let data = |offset: u32, len: usize| Reply {
        op: OP_READ,
        status: 0,
        id: 4,
        offset,
        payload: vec![0xAB; len],
    };
    assert_eq!(r.accept(&data(0, 600)), Ok(Accepted::Data(600)));
    assert!(
        r.requests().is_empty(),
        "the first request is not served yet"
    );
    assert_eq!(r.accept(&data(600, 400)), Ok(Accepted::Data(400)));
    // The last piece is the rest of the log.
    assert_eq!(r.requests(), vec![request(OP_READ, 4, 2_000, 500)]);
    assert_eq!(r.accept(&data(1_000, 1_000)), Ok(Accepted::Data(1_000)));
    assert_eq!(r.accept(&data(2_000, 500)), Ok(Accepted::Data(500)));
    assert!(r.complete());
    assert_eq!(r.done(), 2_500);
    assert!(r.requests().is_empty());
    // An end marker after the last byte is not an error.
    assert_eq!(r.accept(&data(2_500, 0)), Ok(Accepted::Ignored));
}

#[test]
fn the_reader_refuses_lost_data_an_early_end_and_a_refusal() {
    let reply = |status: u8, offset: u32, len: usize| Reply {
        op: OP_READ,
        status,
        id: 1,
        offset,
        payload: vec![1; len],
    };
    let mut r = Reader::new(1, 10_000);
    let _ = r.requests();
    assert_eq!(
        r.accept(&reply(0, 512, 100)),
        Err(ReadError::OutOfOrder {
            expected: 0,
            got: 512
        })
    );
    let mut r = Reader::new(1, 10_000);
    assert_eq!(r.accept(&reply(0, 0, 100)), Ok(Accepted::Data(100)));
    assert_eq!(
        r.accept(&reply(0, 100, 0)),
        Err(ReadError::Ended { at: 100 })
    );
    for (status, text) in [
        (3, "no such log"),
        (4, "SD I/O error"),
        (5, "busy"),
        (1, "bad CRC"),
        (2, "bad request"),
        (9, "status 9"),
    ] {
        let mut r = Reader::new(1, 10_000);
        let e = r.accept(&reply(status, 0, 0)).unwrap_err();
        assert_eq!(
            e.to_string(),
            format!("the vehicle answered \"{text}\" at byte 0")
        );
    }
    // Another log's or another op's reply is not this read's.
    let mut r = Reader::new(1, 10_000);
    let mut other = reply(0, 0, 10);
    other.id = 2;
    assert_eq!(r.accept(&other), Ok(Accepted::Ignored));
    other.id = 1;
    other.op = OP_EXIT;
    assert_eq!(r.accept(&other), Ok(Accepted::Ignored));
    assert_eq!(r.done(), 0);
}

#[test]
fn a_reply_longer_than_the_listed_size_is_cut_at_the_size() {
    let mut r = Reader::new(1, 50);
    let reply = Reply {
        op: OP_READ,
        status: 0,
        id: 1,
        offset: 0,
        payload: vec![0; 80],
    };
    assert_eq!(r.accept(&reply), Ok(Accepted::Data(50)));
    assert!(r.complete());
}

#[test]
fn only_the_accepted_answer_to_the_enter_command_makes_the_link_raw() {
    let ack = |command: MavCmd, result: MavResult| {
        let mut encoder = Encoder::new(1, 1);
        let raw = encoder.encode(&Message::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            ..COMMAND_ACK_DATA::default()
        }));
        let mut frames = Vec::new();
        Deframer::new().push(&raw, &mut frames);
        frames.remove(0)
    };
    let accepted = ack(ENTER_COMMAND, MavResult::MAV_RESULT_ACCEPTED);
    assert!(enters_raw(&accepted));
    assert_eq!(
        enter_answer(&accepted),
        Some(MavResult::MAV_RESULT_ACCEPTED)
    );
    let denied = ack(ENTER_COMMAND, MavResult::MAV_RESULT_DENIED);
    assert!(!enters_raw(&denied));
    assert_eq!(enter_answer(&denied), Some(MavResult::MAV_RESULT_DENIED));
    let other = ack(MavCmd::MAV_CMD_USER_1, MavResult::MAV_RESULT_ACCEPTED);
    assert!(!enters_raw(&other));
    assert_eq!(enter_answer(&other), None);
    let Message::COMMAND_LONG(long) = enter_command((1, 1)) else {
        panic!("not a COMMAND_LONG")
    };
    assert_eq!(
        (
            long.command as u32,
            long.param1,
            long.target_system,
            long.target_component
        ),
        (31_011, 1.0, 1, 1)
    );
}
