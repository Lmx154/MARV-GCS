use std::collections::VecDeque;

pub(crate) const SLOT_FRAMES: usize = 4;
pub(crate) const SLOT_MS: u64 = 5;
pub(crate) const HEARTBEAT_LOST_MS: u64 = 3000;
pub(crate) const FRAME_BYTES: u32 = 90;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimLog {
    pub number: u16,
    pub size: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogDataDrop {
    pub ofs: u32,
    pub times: u32,
}

pub fn default_logs() -> Vec<SimLog> {
    [(2, 12_345), (3, 0), (5, 9_000), (8, 60_001), (11, 450)]
        .into_iter()
        .map(|(number, size)| SimLog { number, size })
        .collect()
}

fn log_byte(number: u16, ofs: u32) -> u8 {
    (ofs.wrapping_mul(131) ^ (ofs >> 8) ^ (u32::from(number) * 17)) as u8
}

pub fn log_bytes(number: u16, size: u32) -> Vec<u8> {
    log_bytes_range(number, size, 0, size)
}

pub(crate) fn log_bytes_range(number: u16, size: u32, ofs: u32, count: u32) -> Vec<u8> {
    (ofs..ofs.saturating_add(count).min(size))
        .map(|i| log_byte(number, i))
        .collect()
}

pub(crate) struct Transfer {
    pub number: u16,
    pub next: u32,
    pub end: u32,
    pub started_ms: u64,
}

pub(crate) enum Queued {
    Entry {
        id: u16,
        num_logs: u16,
        last_log_num: u16,
        size: u32,
    },
    EndMarker {
        id: u16,
        ofs: u32,
    },
}

#[derive(Default)]
pub(crate) struct Outbox {
    pub queue: VecDeque<Queued>,
    pub transfer: Option<Transfer>,
    pub due_ms: u64,
    pub drops: Vec<LogDataDrop>,
}

impl Outbox {
    pub fn drops_frame(&mut self, ofs: u32) -> bool {
        match self.drops.iter_mut().find(|d| d.ofs == ofs && d.times > 0) {
            Some(drop) => {
                drop.times -= 1;
                true
            }
            None => false,
        }
    }
}
