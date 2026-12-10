use std::collections::BTreeMap;
use std::fmt;
use std::io::Write;
use std::time::Duration;

use super::{Ctx, Service};
use crate::dialect::{
    LOG_DATA_DATA, LOG_ENTRY_DATA, LOG_REQUEST_DATA_DATA, LOG_REQUEST_END_DATA,
    LOG_REQUEST_LIST_DATA, MavResult,
};
use crate::rawdl::{self, Accepted, Event, Lane, ReadError, Reader, ReplyDeframer};
use crate::{Body, Command, Frame, LinkStatus, Message};

pub const FRAME_BYTES: u32 = 90;
pub const WINDOW_FRAMES: u32 = 512;
pub const WINDOW_BYTES: u32 = WINDOW_FRAMES * FRAME_BYTES;
pub const RETRY_AFTER: Duration = Duration::from_secs(1);
pub const RETRIES: u8 = 5;
pub const LIST_QUIET: Duration = Duration::from_secs(1);
pub const LIST_ASKS: u8 = 4;
const ALL_LOGS: u16 = 0xFFFF;
pub const ENTER_WAIT: Duration = Duration::from_millis(1500);
pub const FAST_STALL: Duration = Duration::from_secs(3);
pub const EXIT_WAIT: Duration = Duration::from_secs(3);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogInfo {
    pub number: u16,
    pub size: u32,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LogList {
    pub logs: Vec<LogInfo>,
    pub last_log_num: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ListError {
    NoVehicle,
    NoAnswer,
    Incomplete { received: usize, expected: usize },
}

impl fmt::Display for ListError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ListError::NoVehicle => f.write_str("the vehicle is not connected"),
            ListError::NoAnswer => f.write_str("the vehicle did not answer the request"),
            ListError::Incomplete { received, expected } => {
                write!(f, "only {received} of {expected} log entries arrived")
            }
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum ListStatus {
    #[default]
    Idle,
    Listing {
        received: usize,
        expected: Option<usize>,
    },
    Done(LogList),
    Failed(ListError),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DownloadError {
    NoVehicle,
    Stalled { offset: u32 },
    LinkLost { offset: u32 },
    Sink(String),
    Fast(ReadError),
}

impl fmt::Display for DownloadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DownloadError::NoVehicle => f.write_str("the vehicle is not connected"),
            DownloadError::Stalled { offset } => write!(
                f,
                "no data from the vehicle at byte {offset} after {RETRIES} new requests"
            ),
            DownloadError::LinkLost { offset } => {
                write!(f, "link lost at byte {offset}")
            }
            DownloadError::Sink(why) => write!(f, "cannot write the log: {why}"),
            DownloadError::Fast(why) => write!(f, "fast download failed: {why}"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DownloadStatus {
    Running,
    Done,
    Failed(DownloadError),
    Cancelled,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DownloadState {
    pub number: u16,
    pub size: u32,
    pub done: u32,
    pub status: DownloadStatus,
    pub requests: u32,
    pub started: Duration,
    pub ended: Option<Duration>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum DownloadMode {
    #[default]
    Mavlink,
    Entering,
    Fast,
}

impl DownloadMode {
    pub fn name(self) -> &'static str {
        match self {
            DownloadMode::Mavlink => "MAVLink",
            DownloadMode::Entering => "fast USB (asking the vehicle)",
            DownloadMode::Fast => "fast USB",
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LogsState {
    pub list: ListStatus,
    pub download: Option<DownloadState>,
    pub refused: u32,
    pub lists: u32,
    pub downloads: u32,
    pub mode: DownloadMode,
    pub fallback: Option<String>,
}

struct ListTrack {
    target: (u8, u8),
    entries: BTreeMap<u16, u32>,
    expected: Option<usize>,
    last_log_num: u16,
    asks: u8,
    since: Duration,
}

struct Transfer {
    target: (u8, u8),
    number: u16,
    size: u32,
    next: u32,
    window_end: u32,
    pending: BTreeMap<u32, Vec<u8>>,
    writer: Box<dyn Write + Send>,
    since: Duration,
    retries: u8,
}

enum Phase {
    Entering,
    Reading(Reader),
    Leaving(DownloadStatus),
}

struct Fast {
    target: (u8, u8),
    number: u16,
    size: u32,
    phase: Phase,
    writer: Option<Box<dyn Write + Send>>,
    deframer: ReplyDeframer,
    since: Duration,
    extended: bool,
}

#[derive(Default)]
pub struct Logs {
    list: Option<ListTrack>,
    transfer: Option<Transfer>,
    fast: Option<Fast>,
    lane: Lane,
    raw_out: Vec<u8>,
}

impl Logs {
    pub fn new() -> Self {
        Self::default()
    }

    fn target(cx: &Ctx) -> Option<(u8, u8)> {
        let vehicle = cx.state.link.vehicle.as_ref()?;
        (cx.state.link.status == LinkStatus::Connected)
            .then_some((vehicle.system_id, vehicle.component_id))
    }

    fn ask_list(target: (u8, u8), cx: &mut Ctx) {
        cx.out
            .push(Message::LOG_REQUEST_LIST(LOG_REQUEST_LIST_DATA {
                start: 0,
                end: ALL_LOGS,
                target_system: target.0,
                target_component: target.1,
            }));
    }

    fn busy(&self) -> bool {
        self.list.is_some() || self.transfer.is_some() || self.fast.is_some()
    }

    fn start_list(&mut self, cx: &mut Ctx) {
        if self.busy() {
            cx.state.logs.refused += 1;
            cx.changed = true;
            return;
        }
        cx.changed = true;
        cx.state.logs.lists += 1;
        let Some(target) = Self::target(cx) else {
            cx.state.logs.list = ListStatus::Failed(ListError::NoVehicle);
            return;
        };
        Self::ask_list(target, cx);
        cx.state.logs.list = ListStatus::Listing {
            received: 0,
            expected: None,
        };
        self.list = Some(ListTrack {
            target,
            entries: BTreeMap::new(),
            expected: None,
            last_log_num: 0,
            asks: 1,
            since: cx.now,
        });
    }

    fn on_entry(&mut self, entry: &LOG_ENTRY_DATA, cx: &mut Ctx) {
        let Some(track) = self.list.as_mut() else {
            return;
        };
        if entry.id == 0 && entry.num_logs == 0 {
            let last_log_num = entry.last_log_num;
            self.finish_list(
                Ok(LogList {
                    logs: Vec::new(),
                    last_log_num,
                }),
                cx,
            );
            return;
        }
        let expected = usize::from(entry.num_logs);
        if track.entries.insert(entry.id, entry.size).is_none() {
            track.since = cx.now;
        }
        track.expected = Some(expected);
        track.last_log_num = entry.last_log_num;
        let received = track.entries.len();
        if received >= expected {
            let list = LogList {
                logs: track
                    .entries
                    .iter()
                    .map(|(&number, &size)| LogInfo { number, size })
                    .collect(),
                last_log_num: track.last_log_num,
            };
            self.finish_list(Ok(list), cx);
        } else {
            cx.state.logs.list = ListStatus::Listing {
                received,
                expected: Some(expected),
            };
            cx.changed = true;
        }
    }

    fn finish_list(&mut self, result: Result<LogList, ListError>, cx: &mut Ctx) {
        self.list = None;
        cx.state.logs.list = match result {
            Ok(list) => ListStatus::Done(list),
            Err(error) => ListStatus::Failed(error),
        };
        cx.changed = true;
    }

    fn tick_list(&mut self, cx: &mut Ctx) {
        let Some(track) = self.list.as_mut() else {
            return;
        };
        if cx.now.saturating_sub(track.since) < LIST_QUIET {
            return;
        }
        if track.asks < LIST_ASKS {
            Self::ask_list(track.target, cx);
            track.asks += 1;
            track.since = cx.now;
            return;
        }
        let error = match track.expected {
            None => ListError::NoAnswer,
            Some(expected) => ListError::Incomplete {
                received: track.entries.len(),
                expected,
            },
        };
        self.finish_list(Err(error), cx);
    }

    fn start_download(
        &mut self,
        number: u16,
        size: u32,
        writer: Option<Box<dyn Write + Send>>,
        fast: bool,
        cx: &mut Ctx,
    ) {
        if self.busy() {
            cx.state.logs.refused += 1;
            cx.changed = true;
            return;
        }
        let mut state = DownloadState {
            number,
            size,
            done: 0,
            status: DownloadStatus::Running,
            requests: 0,
            started: cx.now,
            ended: None,
        };
        cx.changed = true;
        cx.state.logs.downloads += 1;
        cx.state.logs.mode = DownloadMode::Mavlink;
        cx.state.logs.fallback = None;
        let target = Self::target(cx);
        let failure = match (&target, &writer) {
            (None, _) => Some(DownloadError::NoVehicle),
            (_, None) => Some(DownloadError::Sink(
                "the writer was taken before".to_string(),
            )),
            _ => None,
        };
        if let Some(error) = failure {
            state.status = DownloadStatus::Failed(error);
            state.ended = Some(cx.now);
            cx.state.logs.download = Some(state);
            return;
        }
        let (Some(target), Some(writer)) = (target, writer) else {
            return;
        };
        cx.state.logs.download = Some(state);
        if fast && size > 0 {
            cx.state.logs.mode = DownloadMode::Entering;
            cx.out.push(rawdl::enter_command(target));
            self.lane = Lane::Entering;
            self.fast = Some(Fast {
                target,
                number,
                size,
                phase: Phase::Entering,
                writer: Some(writer),
                deframer: ReplyDeframer::new(),
                since: cx.now,
                extended: false,
            });
            return;
        }
        self.begin_mavlink(target, number, size, writer, cx);
    }

    fn begin_mavlink(
        &mut self,
        target: (u8, u8),
        number: u16,
        size: u32,
        writer: Box<dyn Write + Send>,
        cx: &mut Ctx,
    ) {
        let transfer = Transfer {
            target,
            number,
            size,
            next: 0,
            window_end: 0,
            pending: BTreeMap::new(),
            writer,
            since: cx.now,
            retries: 0,
        };
        if size == 0 {
            self.transfer = Some(transfer);
            self.complete(cx);
            return;
        }
        self.transfer = Some(transfer);
        self.request(cx);
    }

    fn request(&mut self, cx: &mut Ctx) {
        let Some(transfer) = self.transfer.as_mut() else {
            return;
        };
        transfer.window_end = transfer
            .size
            .min(transfer.next.saturating_add(WINDOW_BYTES));
        transfer.since = cx.now;
        cx.out
            .push(Message::LOG_REQUEST_DATA(LOG_REQUEST_DATA_DATA {
                ofs: transfer.next,
                count: transfer.window_end - transfer.next,
                id: transfer.number,
                target_system: transfer.target.0,
                target_component: transfer.target.1,
            }));
        if let Some(download) = cx.state.logs.download.as_mut() {
            download.requests += 1;
        }
    }

    fn abandon(&mut self, status: DownloadStatus, cx: &mut Ctx) {
        let Some(mut transfer) = self.transfer.take() else {
            return;
        };
        let _ = transfer.writer.flush();
        cx.out.push(Message::LOG_REQUEST_END(LOG_REQUEST_END_DATA {
            target_system: transfer.target.0,
            target_component: transfer.target.1,
        }));
        drop(transfer);
        if let Some(download) = cx.state.logs.download.as_mut() {
            download.status = status;
            download.ended = Some(cx.now);
        }
        cx.changed = true;
    }

    fn complete(&mut self, cx: &mut Ctx) {
        let Some(mut transfer) = self.transfer.take() else {
            return;
        };
        let status = match transfer.writer.flush() {
            Ok(()) => DownloadStatus::Done,
            Err(error) => {
                cx.out.push(Message::LOG_REQUEST_END(LOG_REQUEST_END_DATA {
                    target_system: transfer.target.0,
                    target_component: transfer.target.1,
                }));
                DownloadStatus::Failed(DownloadError::Sink(error.to_string()))
            }
        };
        drop(transfer);
        if let Some(download) = cx.state.logs.download.as_mut() {
            download.status = status;
            download.ended = Some(cx.now);
        }
        cx.changed = true;
    }

    fn on_data(&mut self, data: &LOG_DATA_DATA, cx: &mut Ctx) {
        let Some(transfer) = self.transfer.as_mut() else {
            return;
        };
        let count = usize::from(data.count).min(data.data.len());
        if data.id != transfer.number || count == 0 {
            return;
        }
        let start = u64::from(data.ofs);
        let end = (start + count as u64).min(u64::from(transfer.window_end));
        if start >= u64::from(transfer.window_end) || end <= u64::from(transfer.next) {
            return;
        }
        let from = start.max(u64::from(transfer.next));
        let bytes = &data.data[(from - start) as usize..(end - start) as usize];
        let from = from as u32;
        if from > transfer.next {
            let keep = transfer
                .pending
                .get(&from)
                .is_none_or(|old| old.len() < bytes.len());
            if keep {
                transfer.pending.insert(from, bytes.to_vec());
            }
            return;
        }
        let before = transfer.next;
        let mut failure = Self::write(transfer, bytes);
        while failure.is_none()
            && let Some(entry) = transfer.pending.first_entry()
            && *entry.key() <= transfer.next
        {
            let (at, held) = entry.remove_entry();
            let skip = (transfer.next - at) as usize;
            if skip < held.len() {
                failure = Self::write(transfer, &held[skip..]);
            }
        }
        let (next, window_end, size) = (transfer.next, transfer.window_end, transfer.size);
        if next > before {
            transfer.retries = 0;
            transfer.since = cx.now;
        }
        if let Some(download) = cx.state.logs.download.as_mut() {
            download.done = next;
        }
        cx.changed = true;
        if let Some(error) = failure {
            self.abandon(DownloadStatus::Failed(DownloadError::Sink(error)), cx);
        } else if next >= size {
            self.complete(cx);
        } else if next >= window_end {
            self.request(cx);
        }
    }

    fn write(transfer: &mut Transfer, bytes: &[u8]) -> Option<String> {
        match transfer.writer.write_all(bytes) {
            Ok(()) => {
                transfer.next += bytes.len() as u32;
                None
            }
            Err(error) => Some(error.to_string()),
        }
    }

    fn tick_transfer(&mut self, cx: &mut Ctx) {
        let Some(transfer) = self.transfer.as_mut() else {
            return;
        };
        if cx.now.saturating_sub(transfer.since) < RETRY_AFTER {
            return;
        }
        if transfer.retries >= RETRIES {
            let offset = transfer.next;
            self.abandon(
                DownloadStatus::Failed(DownloadError::Stalled { offset }),
                cx,
            );
            return;
        }
        transfer.retries += 1;
        self.request(cx);
        cx.changed = true;
    }
}

fn result_name(result: MavResult) -> String {
    let name = format!("{result:?}");
    name.strip_prefix("MAV_RESULT_")
        .unwrap_or(&name)
        .to_string()
}

impl Logs {
    fn on_enter_answer(&mut self, result: MavResult, cx: &mut Ctx) {
        match result {
            MavResult::MAV_RESULT_IN_PROGRESS => {
                if let Some(fast) = self.fast.as_mut()
                    && matches!(fast.phase, Phase::Entering)
                    && !fast.extended
                {
                    fast.extended = true;
                    fast.since = cx.now;
                }
            }
            MavResult::MAV_RESULT_ACCEPTED => {
                let Some(fast) = self.fast.as_mut() else {
                    return;
                };
                fast.phase = Phase::Reading(Reader::new(fast.number, fast.size));
                fast.since = cx.now;
                self.lane = Lane::Raw;
                cx.state.logs.mode = DownloadMode::Fast;
                cx.changed = true;
                self.ask_fast(cx);
            }
            other => self.fall_back(format!("the vehicle answered {}", result_name(other)), cx),
        }
    }

    fn fall_back(&mut self, why: String, cx: &mut Ctx) {
        let Some(mut fast) = self.fast.take() else {
            return;
        };
        self.lane = Lane::Mavlink;
        cx.state.logs.mode = DownloadMode::Mavlink;
        cx.state.logs.fallback = Some(why);
        cx.changed = true;
        if let Some(writer) = fast.writer.take() {
            self.begin_mavlink(fast.target, fast.number, fast.size, writer, cx);
        }
    }

    fn ask_fast(&mut self, cx: &mut Ctx) {
        let Some(Fast {
            phase: Phase::Reading(reader),
            ..
        }) = self.fast.as_mut()
        else {
            return;
        };
        let requests = reader.requests();
        for request in &requests {
            self.raw_out.extend_from_slice(request);
        }
        if let Some(download) = cx.state.logs.download.as_mut() {
            download.requests += requests.len() as u32;
        }
    }

    fn on_fast_event(&mut self, event: Event, cx: &mut Ctx) {
        let Some(fast) = self.fast.as_mut() else {
            return;
        };
        match (&mut fast.phase, event) {
            (Phase::Entering, _) => {}
            (Phase::Leaving(_), Event::Reply(reply)) if reply.op == rawdl::OP_EXIT => {
                self.finish_fast(cx);
            }
            (Phase::Leaving(_), _) => {}
            (Phase::Reading(_), Event::Corrupt { offset, .. }) => {
                self.leave(
                    DownloadStatus::Failed(DownloadError::Fast(ReadError::Corrupt { offset })),
                    cx,
                );
            }
            (Phase::Reading(reader), Event::Reply(reply)) => match reader.accept(&reply) {
                Ok(Accepted::Ignored) => {}
                Ok(Accepted::Data(n)) => {
                    let done = reader.done();
                    let complete = reader.complete();
                    fast.since = cx.now;
                    cx.state.link.last_heartbeat = Some(cx.now);
                    cx.changed = true;
                    let written = fast
                        .writer
                        .as_mut()
                        .map_or(Ok(()), |w| w.write_all(&reply.payload[..n]));
                    if let Err(error) = written {
                        let why = DownloadError::Sink(error.to_string());
                        self.leave(DownloadStatus::Failed(why), cx);
                        return;
                    }
                    if let Some(download) = cx.state.logs.download.as_mut() {
                        download.done = done;
                    }
                    if complete {
                        let flushed = fast.writer.as_mut().map_or(Ok(()), |w| w.flush());
                        let status = match flushed {
                            Ok(()) => DownloadStatus::Done,
                            Err(error) => {
                                DownloadStatus::Failed(DownloadError::Sink(error.to_string()))
                            }
                        };
                        self.leave(status, cx);
                    } else {
                        self.ask_fast(cx);
                    }
                }
                Err(error) => self.leave(DownloadStatus::Failed(DownloadError::Fast(error)), cx),
            },
        }
    }

    fn leave(&mut self, status: DownloadStatus, cx: &mut Ctx) {
        let Some(fast) = self.fast.as_mut() else {
            return;
        };
        drop(fast.writer.take());
        fast.phase = Phase::Leaving(status);
        fast.since = cx.now;
        self.raw_out
            .extend_from_slice(&rawdl::request(rawdl::OP_EXIT, 0, 0, 0));
        cx.changed = true;
    }

    fn finish_fast(&mut self, cx: &mut Ctx) {
        let Some(fast) = self.fast.take() else {
            return;
        };
        self.lane = Lane::Mavlink;
        if let Phase::Leaving(status) = fast.phase {
            Self::end(status, cx);
        }
    }

    fn end(status: DownloadStatus, cx: &mut Ctx) {
        if let Some(download) = cx.state.logs.download.as_mut() {
            download.status = status;
            download.ended = Some(cx.now);
        }
        cx.changed = true;
    }

    fn cancel_fast(&mut self, cx: &mut Ctx) {
        let entering = match self.fast.as_ref().map(|f| &f.phase) {
            None | Some(Phase::Leaving(_)) => return,
            Some(Phase::Entering) => true,
            Some(Phase::Reading(_)) => false,
        };
        if entering {
            self.raw_out
                .extend_from_slice(&rawdl::request(rawdl::OP_EXIT, 0, 0, 0));
            self.fast = None;
            self.lane = Lane::Mavlink;
            cx.state.logs.mode = DownloadMode::Mavlink;
            Self::end(DownloadStatus::Cancelled, cx);
        } else {
            self.leave(DownloadStatus::Cancelled, cx);
        }
    }

    fn tick_fast(&mut self, cx: &mut Ctx) {
        let Some(fast) = self.fast.as_ref() else {
            return;
        };
        let quiet = cx.now.saturating_sub(fast.since);
        match &fast.phase {
            Phase::Entering if quiet >= ENTER_WAIT => {
                self.raw_out
                    .extend_from_slice(&rawdl::request(rawdl::OP_EXIT, 0, 0, 0));
                self.fall_back(
                    format!(
                        "no answer to the fast-mode request within {:.1} s",
                        ENTER_WAIT.as_secs_f64()
                    ),
                    cx,
                );
            }
            Phase::Reading(reader) if quiet >= FAST_STALL => {
                let offset = reader.done();
                self.leave(
                    DownloadStatus::Failed(DownloadError::Fast(ReadError::Stalled { offset })),
                    cx,
                );
            }
            Phase::Leaving(_) if quiet >= EXIT_WAIT => self.finish_fast(cx),
            _ => {}
        }
    }
}

impl Service for Logs {
    fn on_frame(&mut self, frame: &Frame, cx: &mut Ctx) {
        let Body::Known(message) = &frame.body else {
            return;
        };
        let from_vehicle = |target: (u8, u8)| frame.system_id == target.0;
        match message {
            Message::LOG_ENTRY(entry)
                if self.list.as_ref().is_some_and(|t| from_vehicle(t.target)) =>
            {
                self.on_entry(entry, cx);
            }
            Message::LOG_DATA(data)
                if self
                    .transfer
                    .as_ref()
                    .is_some_and(|t| from_vehicle(t.target)) =>
            {
                self.on_data(data, cx);
            }
            Message::COMMAND_ACK(_)
                if self
                    .fast
                    .as_ref()
                    .is_some_and(|f| matches!(f.phase, Phase::Entering)) =>
            {
                if let Some(result) = rawdl::enter_answer(frame) {
                    self.on_enter_answer(result, cx);
                }
            }
            _ => {}
        }
    }

    fn on_tick(&mut self, cx: &mut Ctx) {
        self.tick_list(cx);
        self.tick_transfer(cx);
        self.tick_fast(cx);
    }

    fn on_raw(&mut self, bytes: &[u8], cx: &mut Ctx) {
        let Some(fast) = self.fast.as_mut() else {
            return;
        };
        let mut events = Vec::new();
        fast.deframer.push(bytes, &mut events);
        for event in events {
            if self.fast.is_none() {
                break;
            }
            self.on_fast_event(event, cx);
        }
    }

    fn lane(&mut self, out: &mut Vec<u8>) -> Option<Lane> {
        out.append(&mut self.raw_out);
        Some(self.lane)
    }

    fn on_close(&mut self, cx: &mut Ctx) {
        if let Some(fast) = self.fast.take() {
            self.lane = Lane::Mavlink;
            let status = match fast.phase {
                Phase::Leaving(status) => status,
                Phase::Entering | Phase::Reading(_) => {
                    let offset = cx.state.logs.download.as_ref().map_or(0, |d| d.done);
                    DownloadStatus::Failed(DownloadError::LinkLost { offset })
                }
            };
            drop(fast.writer);
            Self::end(status, cx);
        }
        if let Some(transfer) = &self.transfer {
            let offset = transfer.next;
            self.abandon(
                DownloadStatus::Failed(DownloadError::LinkLost { offset }),
                cx,
            );
        }
    }

    fn on_command(&mut self, command: &Command, cx: &mut Ctx) {
        match command {
            Command::ListLogs => self.start_list(cx),
            Command::DownloadLog { number, size, sink } => {
                self.start_download(*number, *size, sink.take(), false, cx)
            }
            Command::DownloadLogFast { number, size, sink } => {
                self.start_download(*number, *size, sink.take(), true, cx)
            }
            Command::CancelLogDownload => {
                self.abandon(DownloadStatus::Cancelled, cx);
                self.cancel_fast(cx);
            }
            _ => {}
        }
    }
}

#[cfg(test)]
#[path = "logs_tests.rs"]
mod tests;
