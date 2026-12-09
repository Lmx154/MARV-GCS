//! The vehicle's fast log download on its USB link (the firmware's raw download mode), written from the
//! firmware's protocol and not from the ground station's code.
//!
//! COMMAND_LONG 31011 (MAV_CMD_USER_2) with param1 = 1: ACCEPTED, then the link is raw. Requests
//! (19 B, little-endian): `MRVQ`, op (1 LIST, 2 READ, 3 EXIT), log id u16, offset u32, length u32, CRC-32 of
//! the 15 bytes before. Replies: `MRVR`, op, status, log id u16, offset u32, length u32, payload, CRC-32 of
//! header and payload. 8 requests queue; READ replies are at most 7680 bytes; a READ past the end gets a
//! last reply of length 0 at offset = size. EXIT is answered at once; 5 s with no request and no reply
//! also leaves.

use std::collections::VecDeque;

use crate::logs::{SimLog, log_bytes_range};

pub(crate) const COMMAND: u16 = 31011;
const REQUEST_LEN: usize = 19;
const QUEUE: usize = 8;
const PAYLOAD_MAX: u32 = 7680;
const IDLE_MS: u64 = 5000;
/// Replies sent per step (a step is 5 ms in real time: about 6 MB/s).
const REPLIES_PER_STEP: usize = 4;

const OP_LIST: u8 = 1;
const OP_READ: u8 = 2;
const OP_EXIT: u8 = 3;
const STATUS_OK: u8 = 0;
const STATUS_BAD_CRC: u8 = 1;
const STATUS_BAD_REQUEST: u8 = 2;
const STATUS_NO_LOG: u8 = 3;
const STATUS_BUSY: u8 = 5;

/// zlib's CRC-32, bit by bit.
fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn reply(op: u8, status: u8, id: u16, offset: u32, payload: &[u8], out: &mut Vec<u8>) {
    let start = out.len();
    out.extend_from_slice(b"MRVR");
    out.push(op);
    out.push(status);
    out.extend_from_slice(&id.to_le_bytes());
    out.extend_from_slice(&offset.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
    let crc = crc32(&out[start..]);
    out.extend_from_slice(&crc.to_le_bytes());
}

#[derive(Clone, Copy)]
struct Request {
    op: u8,
    id: u16,
    offset: u32,
    length: u32,
}

/// The READ being served: replies from `next` to `end`, then the end marker when `eof`.
struct Serving {
    id: u16,
    next: u32,
    end: u32,
    size: u32,
    eof: bool,
}

/// The vehicle while its link is raw.
pub(crate) struct RawMode {
    pub rx: Vec<u8>,
    queue: VecDeque<Request>,
    serving: Option<Serving>,
    /// Time of the last request received or reply sent.
    active_ms: u64,
    /// Bytes received that were not part of a request (MAVLink a station should not send now).
    pub noise: u64,
}

/// What a step of the raw link did.
pub(crate) enum Outcome {
    /// Still raw.
    Raw,
    /// Back on MAVLink (EXIT or idle).
    Left,
}

impl RawMode {
    pub fn new(now_ms: u64) -> Self {
        Self {
            rx: Vec::new(),
            queue: VecDeque::new(),
            serving: None,
            active_ms: now_ms,
            noise: 0,
        }
    }

    pub fn step(
        &mut self,
        now_ms: u64,
        received: &[u8],
        logs: &[SimLog],
        out: &mut Vec<u8>,
    ) -> Outcome {
        self.rx.extend_from_slice(received);
        let mut pos = 0;
        loop {
            let rest = &self.rx[pos..];
            let Some(at) = rest.windows(4).position(|w| w == b"MRVQ") else {
                let keep = rest.len().min(3);
                self.noise += (rest.len() - keep) as u64;
                pos = self.rx.len() - keep;
                break;
            };
            self.noise += at as u64;
            pos += at;
            if self.rx.len() - pos < REQUEST_LEN {
                break;
            }
            let frame = &self.rx[pos..pos + REQUEST_LEN];
            pos += REQUEST_LEN;
            self.active_ms = now_ms;
            let le32 = |at: usize| {
                u32::from_le_bytes([frame[at], frame[at + 1], frame[at + 2], frame[at + 3]])
            };
            let request = Request {
                op: frame[4],
                id: u16::from_le_bytes([frame[5], frame[6]]),
                offset: le32(7),
                length: le32(11),
            };
            let refuse = |status: u8, out: &mut Vec<u8>| {
                reply(request.op, status, request.id, request.offset, &[], out);
            };
            if crc32(&frame[..15]) != le32(15) {
                refuse(STATUS_BAD_CRC, out);
                continue;
            }
            match request.op {
                OP_EXIT => {
                    reply(OP_EXIT, STATUS_OK, 0, 0, &[], out);
                    return Outcome::Left;
                }
                OP_LIST => {
                    let mut sorted = logs.to_vec();
                    sorted.sort_by_key(|l| l.number);
                    let mut payload = Vec::new();
                    for log in sorted {
                        payload.extend_from_slice(&log.number.to_le_bytes());
                        payload.extend_from_slice(&log.size.to_le_bytes());
                    }
                    reply(OP_LIST, STATUS_OK, 0, 0, &payload, out);
                }
                OP_READ if request.length == 0 => refuse(STATUS_BAD_REQUEST, out),
                OP_READ if self.queue.len() >= QUEUE => refuse(STATUS_BUSY, out),
                OP_READ => self.queue.push_back(request),
                _ => refuse(STATUS_BAD_REQUEST, out),
            }
        }
        self.rx.drain(..pos);
        self.serve(now_ms, logs, out);
        if now_ms.saturating_sub(self.active_ms) >= IDLE_MS {
            return Outcome::Left;
        }
        Outcome::Raw
    }

    fn serve(&mut self, now_ms: u64, logs: &[SimLog], out: &mut Vec<u8>) {
        for _ in 0..REPLIES_PER_STEP {
            if self.serving.is_none() {
                let Some(request) = self.queue.pop_front() else {
                    return;
                };
                self.active_ms = now_ms;
                let Some(log) = logs.iter().find(|l| l.number == request.id) else {
                    reply(OP_READ, STATUS_NO_LOG, request.id, request.offset, &[], out);
                    continue;
                };
                let asked_end = u64::from(request.offset) + u64::from(request.length);
                self.serving = Some(Serving {
                    id: request.id,
                    next: request.offset.min(log.size),
                    end: asked_end.min(u64::from(log.size)) as u32,
                    size: log.size,
                    eof: asked_end > u64::from(log.size),
                });
            }
            let Some(s) = self.serving.as_mut() else {
                return;
            };
            self.active_ms = now_ms;
            if s.next < s.end {
                let n = (s.end - s.next).min(PAYLOAD_MAX);
                let payload = log_bytes_range(s.id, s.size, s.next, n);
                reply(OP_READ, STATUS_OK, s.id, s.next, &payload, out);
                s.next += n;
            } else {
                if s.eof {
                    reply(OP_READ, STATUS_OK, s.id, s.size, &[], out);
                }
                self.serving = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_crc_is_zlibs() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }
}
