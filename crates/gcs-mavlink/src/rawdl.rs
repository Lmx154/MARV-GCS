//! The vehicle's fast log download on its USB link (the firmware's raw download mode). Sans-IO: request
//! framing, CRC-32, the reply deframer with magic resynchronisation, and the pipelined reader.
//!
//! Enter: COMMAND_LONG `MAV_CMD_USER_2` with param1 = 1. After its ACCEPTED COMMAND_ACK the vehicle sends no
//! more MAVLink on that link: the bytes are raw until the EXIT reply. Little-endian; the CRC is zlib's CRC-32.
//! - request (19 B): `MRVQ`, op u8, log id u16, offset u32, length u32, CRC of the 15 bytes before it;
//! - reply: `MRVR`, op u8, status u8, log id u16, offset u32, payload length u32, payload, CRC of header and
//!   payload.
//!
//! READ replies cover `[offset, min(offset + length, size))` in order; a READ that passes the end of the log
//! ends with a reply of length 0 at offset = size. The vehicle queues 8 requests and serves one more.

use std::collections::VecDeque;
use std::fmt;

use crate::dialect::{COMMAND_LONG_DATA, MavCmd, MavResult};
use crate::{Body, Frame, Message};

/// The command that enters the mode (param1 = 1).
pub const ENTER_COMMAND: MavCmd = MavCmd::MAV_CMD_USER_2;
pub const REQUEST_MAGIC: [u8; 4] = *b"MRVQ";
pub const REPLY_MAGIC: [u8; 4] = *b"MRVR";
pub const REQUEST_LEN: usize = 19;
pub const HEADER_LEN: usize = 16;
pub const CRC_LEN: usize = 4;
pub const OP_LIST: u8 = 1;
pub const OP_READ: u8 = 2;
pub const OP_EXIT: u8 = 3;
/// A reply header that announces more than this is a false start, not a reply.
pub const MAX_PAYLOAD: usize = 65_536;
/// The bytes one READ asks for.
pub const PIECE: u32 = 1 << 20;
/// READ requests outstanding at once (the vehicle queues 8).
pub const IN_FLIGHT: usize = 3;

/// Who reads the link's bytes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Lane {
    /// MAVLink only.
    #[default]
    Mavlink,
    /// The enter command is out: MAVLink is read and every byte is also handed over raw. The vehicle's
    /// ACCEPTED answer switches the lane to `Raw` at that frame.
    Entering,
    /// Raw only: nothing is deframed as MAVLink and no MAVLink is written.
    Raw,
}

/// A reply's status byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    Ok,
    BadCrc,
    BadRequest,
    NoLog,
    Io,
    Busy,
    Other(u8),
}

impl Status {
    pub fn from_byte(byte: u8) -> Self {
        match byte {
            0 => Status::Ok,
            1 => Status::BadCrc,
            2 => Status::BadRequest,
            3 => Status::NoLog,
            4 => Status::Io,
            5 => Status::Busy,
            other => Status::Other(other),
        }
    }
}

impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Status::Ok => f.write_str("OK"),
            Status::BadCrc => f.write_str("bad CRC"),
            Status::BadRequest => f.write_str("bad request"),
            Status::NoLog => f.write_str("no such log"),
            Status::Io => f.write_str("SD I/O error"),
            Status::Busy => f.write_str("busy"),
            Status::Other(byte) => write!(f, "status {byte}"),
        }
    }
}

const fn crc_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

const CRC_TABLE: [u32; 256] = crc_table();

/// CRC-32 (IEEE, zlib's `crc32`).
pub fn crc32(data: &[u8]) -> u32 {
    !data.iter().fold(!0u32, |c, &b| {
        CRC_TABLE[((c ^ u32::from(b)) & 0xFF) as usize] ^ (c >> 8)
    })
}

fn le32(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

/// One request, CRC included.
pub fn request(op: u8, id: u16, offset: u32, length: u32) -> [u8; REQUEST_LEN] {
    let mut frame = [0u8; REQUEST_LEN];
    frame[..4].copy_from_slice(&REQUEST_MAGIC);
    frame[4] = op;
    frame[5..7].copy_from_slice(&id.to_le_bytes());
    frame[7..11].copy_from_slice(&offset.to_le_bytes());
    frame[11..15].copy_from_slice(&length.to_le_bytes());
    let crc = crc32(&frame[..15]);
    frame[15..].copy_from_slice(&crc.to_le_bytes());
    frame
}

/// The COMMAND_LONG that asks `target` to enter the mode.
pub fn enter_command(target: (u8, u8)) -> Message {
    Message::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: 1.0,
        param2: 0.0,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
        command: ENTER_COMMAND,
        target_system: target.0,
        target_component: target.1,
        confirmation: 0,
    })
}

/// The result of a COMMAND_ACK for the enter command; `None` for any other frame.
pub fn enter_answer(frame: &Frame) -> Option<MavResult> {
    match &frame.body {
        Body::Known(Message::COMMAND_ACK(ack)) if ack.command == ENTER_COMMAND => Some(ack.result),
        _ => None,
    }
}

/// The vehicle's answer that makes the link raw after its frame.
pub fn enters_raw(frame: &Frame) -> bool {
    enter_answer(frame) == Some(MavResult::MAV_RESULT_ACCEPTED)
}

/// One reply as received.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reply {
    pub op: u8,
    pub status: u8,
    pub id: u16,
    pub offset: u32,
    pub payload: Vec<u8>,
}

/// What the deframer found.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    Reply(Reply),
    /// A reply header whose CRC did not match: as read, `op` and `offset` may be wrong too.
    Corrupt {
        op: u8,
        offset: u32,
    },
}

/// Finds replies in a byte stream: bytes before the magic are skipped, a reply whose CRC fails costs one
/// byte and the search goes on after its magic.
#[derive(Debug, Default)]
pub struct ReplyDeframer {
    buf: Vec<u8>,
    /// Bytes that were not part of a reply.
    pub skipped: u64,
}

impl ReplyDeframer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<Event>) {
        self.buf.extend_from_slice(bytes);
        let mut pos = 0;
        loop {
            let rest = &self.buf[pos..];
            let Some(at) = rest.windows(4).position(|w| w == REPLY_MAGIC) else {
                // A magic may begin in the last three bytes.
                let keep = rest.len().min(REPLY_MAGIC.len() - 1);
                self.skipped += (rest.len() - keep) as u64;
                pos = self.buf.len() - keep;
                break;
            };
            self.skipped += at as u64;
            pos += at;
            let rest = &self.buf[pos..];
            if rest.len() < HEADER_LEN {
                break;
            }
            let length = le32(rest, 12) as usize;
            if length > MAX_PAYLOAD {
                self.skipped += 1;
                pos += 1;
                continue;
            }
            let total = HEADER_LEN + length + CRC_LEN;
            if rest.len() < total {
                break;
            }
            let end = HEADER_LEN + length;
            if crc32(&rest[..end]) != le32(rest, end) {
                out.push(Event::Corrupt {
                    op: rest[4],
                    offset: le32(rest, 8),
                });
                self.skipped += 1;
                pos += 1;
                continue;
            }
            out.push(Event::Reply(Reply {
                op: rest[4],
                status: rest[5],
                id: u16::from_le_bytes([rest[6], rest[7]]),
                offset: le32(rest, 8),
                payload: rest[HEADER_LEN..end].to_vec(),
            }));
            pos += total;
        }
        self.buf.drain(..pos);
    }
}

/// The `(id, size)` pairs of a LIST reply's payload.
pub fn parse_list(payload: &[u8]) -> Vec<(u16, u32)> {
    let (entries, _) = payload.as_chunks::<6>();
    entries
        .iter()
        .map(|e| (u16::from_le_bytes([e[0], e[1]]), le32(e, 2)))
        .collect()
}

/// Why a fast read failed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReadError {
    /// The vehicle refused a request or could not read the card.
    Status { status: Status, offset: u32 },
    /// A reply that is not the next byte: data was lost.
    OutOfOrder { expected: u32, got: u32 },
    /// The vehicle's end of the log came before the size the listing gave.
    Ended { at: u32 },
    /// A reply failed its CRC check.
    Corrupt { offset: u32 },
    /// Nothing arrived for too long.
    Stalled { offset: u32 },
}

impl fmt::Display for ReadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ReadError::Status { status, offset } => {
                write!(f, "the vehicle answered \"{status}\" at byte {offset}")
            }
            ReadError::OutOfOrder { expected, got } => write!(
                f,
                "a reply for byte {got} arrived while byte {expected} was due (data lost)"
            ),
            ReadError::Ended { at } => {
                write!(f, "the log ended at byte {at}, before the listed size")
            }
            ReadError::Corrupt { offset } => {
                write!(f, "a reply failed its CRC check near byte {offset}")
            }
            ReadError::Stalled { offset } => {
                write!(f, "no data from the vehicle at byte {offset}")
            }
        }
    }
}

/// What one reply meant to the reader.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Accepted {
    /// The first `n` payload bytes are the next bytes of the log.
    Data(usize),
    /// Not for this read (another op or log), or the end marker after the last byte.
    Ignored,
}

/// Reads one log of `size` bytes with up to [`IN_FLIGHT`] READ requests of [`PIECE`] bytes outstanding.
#[derive(Debug)]
pub struct Reader {
    id: u16,
    size: u32,
    /// Every byte below this has been asked for.
    asked: u32,
    /// Every byte below this has arrived, in order.
    done: u32,
    /// The ends of the outstanding requests, oldest first.
    outstanding: VecDeque<u32>,
    piece: u32,
    depth: usize,
}

impl Reader {
    pub fn new(id: u16, size: u32) -> Self {
        Self::with(id, size, PIECE, IN_FLIGHT)
    }

    /// With another request size and depth (tests).
    pub fn with(id: u16, size: u32, piece: u32, depth: usize) -> Self {
        Self {
            id,
            size,
            asked: 0,
            done: 0,
            outstanding: VecDeque::new(),
            piece: piece.max(1),
            depth: depth.max(1),
        }
    }

    pub fn done(&self) -> u32 {
        self.done
    }

    pub fn complete(&self) -> bool {
        self.done >= self.size
    }

    /// The requests to send now to keep the pipeline full.
    pub fn requests(&mut self) -> Vec<[u8; REQUEST_LEN]> {
        let mut out = Vec::new();
        while self.outstanding.len() < self.depth && self.asked < self.size {
            let length = self.piece.min(self.size - self.asked);
            out.push(request(OP_READ, self.id, self.asked, length));
            self.asked += length;
            self.outstanding.push_back(self.asked);
        }
        out
    }

    pub fn accept(&mut self, reply: &Reply) -> Result<Accepted, ReadError> {
        if reply.op != OP_READ || reply.id != self.id {
            return Ok(Accepted::Ignored);
        }
        let status = Status::from_byte(reply.status);
        if status != Status::Ok {
            return Err(ReadError::Status {
                status,
                offset: reply.offset,
            });
        }
        if reply.payload.is_empty() {
            return if self.complete() {
                Ok(Accepted::Ignored)
            } else {
                Err(ReadError::Ended { at: reply.offset })
            };
        }
        if reply.offset != self.done {
            return Err(ReadError::OutOfOrder {
                expected: self.done,
                got: reply.offset,
            });
        }
        let n = reply.payload.len().min((self.size - self.done) as usize);
        self.done += n as u32;
        while self
            .outstanding
            .front()
            .is_some_and(|&end| end <= self.done)
        {
            self.outstanding.pop_front();
        }
        Ok(Accepted::Data(n))
    }
}

#[cfg(test)]
#[path = "rawdl_tests.rs"]
mod tests;
