use std::fmt;
use std::time::Duration;

use super::{Ctx, Service};
use crate::dialect::{
    MISSION_ACK_DATA, MISSION_CLEAR_ALL_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA,
    MISSION_REQUEST_INT_DATA, MISSION_REQUEST_LIST_DATA, MavCmd, MavFrame, MavMissionResult,
    MavMissionType,
};
use crate::session::SessionConfig;
use crate::{Body, Command, Frame, LinkStatus, Message};

pub const RETRY_AFTER: Duration = Duration::from_millis(1500);
pub const RETRIES: u8 = 5;
pub const ITEM_WAIT: Duration = Duration::from_millis(9000);

const FRAME: MavFrame = MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT;
const WAYPOINT: MavCmd = MavCmd::MAV_CMD_NAV_WAYPOINT;
const RETURN: MavCmd = MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH;
pub const MAX_WAYPOINTS: usize = 16;
const PLAN: MavMissionType = MavMissionType::MAV_MISSION_TYPE_MISSION;

#[derive(Debug, Clone, Copy)]
pub struct MissionPoint {
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub z_m: f32,
}

impl PartialEq for MissionPoint {
    fn eq(&self, other: &Self) -> bool {
        self.lat_e7 == other.lat_e7
            && self.lon_e7 == other.lon_e7
            && self.z_m.to_bits() == other.z_m.to_bits()
    }
}

impl Eq for MissionPoint {}

pub fn degrees_to_e7(value_deg: f64) -> Option<i32> {
    let scaled = (value_deg * 1e7).round();
    (scaled.is_finite() && scaled >= f64::from(i32::MIN) && scaled <= f64::from(i32::MAX))
        .then_some(scaled as i32)
}

fn point_problem(point: &MissionPoint) -> Option<&'static str> {
    if !(-900_000_000..=900_000_000).contains(&point.lat_e7) {
        Some("latitude out of range")
    } else if !(-1_800_000_000..=1_800_000_000).contains(&point.lon_e7) {
        Some("longitude out of range")
    } else if !point.z_m.is_finite() {
        Some("altitude is not finite")
    } else {
        None
    }
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

pub fn plan_id(points: &[MissionPoint], return_height_m: f32) -> u32 {
    let mut bytes = Vec::with_capacity((points.len() + 1) * 12);
    for point in points {
        bytes.extend_from_slice(&point.lat_e7.to_le_bytes());
        bytes.extend_from_slice(&point.lon_e7.to_le_bytes());
        bytes.extend_from_slice(&point.z_m.to_bits().to_le_bytes());
    }
    bytes.extend_from_slice(&[0; 8]);
    bytes.extend_from_slice(&return_height_m.to_bits().to_le_bytes());
    match crc32(&bytes) {
        0 => 1,
        id => id,
    }
}

pub fn result_meaning(result: MavMissionResult) -> &'static str {
    match result {
        MavMissionResult::MAV_MISSION_ACCEPTED => "accepted",
        MavMissionResult::MAV_MISSION_ERROR => "the vehicle is armed, or no transfer was running",
        MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME => {
            "the vehicle takes only the frames 3 and 6"
        }
        MavMissionResult::MAV_MISSION_UNSUPPORTED => {
            "the vehicle takes only mission type 0 and the command 16"
        }
        MavMissionResult::MAV_MISSION_NO_SPACE => "the vehicle holds at most 16 waypoints",
        MavMissionResult::MAV_MISSION_INVALID => "the list does not end in a return item",
        MavMissionResult::MAV_MISSION_INVALID_PARAM5_X => "latitude out of range",
        MavMissionResult::MAV_MISSION_INVALID_PARAM6_Y => "longitude out of range",
        MavMissionResult::MAV_MISSION_INVALID_PARAM7 => {
            "a height is outside the vehicle's limits (GDN_ALT_MIN to GDN_ALT_MAX)"
        }
        MavMissionResult::MAV_MISSION_INVALID_SEQUENCE => {
            "a waypoint at or above the count was asked for"
        }
        MavMissionResult::MAV_MISSION_DENIED => "another owner's transfer is running",
        MavMissionResult::MAV_MISSION_OPERATION_CANCELLED => {
            "the vehicle gave up after its retries (timeout)"
        }
        _ => "a result this vehicle does not give",
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionKind {
    Upload,
    Download,
    Clear,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionPhase {
    Transfer,
    ReadBack,
}

#[derive(Debug, Clone, PartialEq)]
pub enum MissionFailure {
    NoVehicle,
    CountTooLarge,
    InvalidWaypoint {
        seq: u16,
        problem: &'static str,
    },
    InvalidReturnHeight,
    NoReturnItem,
    Refused(MavMissionResult),
    TimedOut,
    LinkLost,
    InvalidSequence {
        seq: u16,
    },
    CountDiffers {
        sent: u16,
        found: u16,
    },
    ReturnHeightDiffers {
        sent_m: Option<f32>,
        found_m: Option<f32>,
    },
    ItemDiffers {
        seq: u16,
    },
    PlanIdDiffers {
        sent: u32,
        found: u32,
    },
}

impl fmt::Display for MissionFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MissionFailure::NoVehicle => f.write_str("the vehicle is not connected"),
            MissionFailure::CountTooLarge => f.write_str(
                "more than 16 waypoints (the vehicle holds at most 16); nothing was sent",
            ),
            MissionFailure::InvalidWaypoint { seq, problem } => {
                write!(f, "waypoint {seq}: {problem}; nothing was sent")
            }
            MissionFailure::InvalidReturnHeight => {
                f.write_str("the return height is not finite; nothing was sent")
            }
            MissionFailure::NoReturnItem => {
                f.write_str("the vehicle's list does not end in a return item")
            }
            MissionFailure::ReturnHeightDiffers { sent_m, found_m } => {
                let text = |height: &Option<f32>| match height {
                    Some(metres) => format!("{metres} m"),
                    None => "none".to_string(),
                };
                write!(
                    f,
                    "return height {} read back, {} sent",
                    text(found_m),
                    text(sent_m)
                )
            }
            MissionFailure::Refused(result) => {
                write!(f, "refused: {}", result_meaning(*result))
            }
            MissionFailure::TimedOut => f.write_str("no answer from the vehicle"),
            MissionFailure::LinkLost => f.write_str("link lost"),
            MissionFailure::InvalidSequence { seq } => {
                write!(
                    f,
                    "the vehicle asked for waypoint {seq}, which is not in the list"
                )
            }
            MissionFailure::CountDiffers { sent, found } => {
                write!(f, "the vehicle holds {found} waypoints, {sent} were sent")
            }
            MissionFailure::ItemDiffers { seq } => {
                write!(f, "waypoint {seq} read back differs from the one sent")
            }
            MissionFailure::PlanIdDiffers { sent, found } => {
                write!(f, "plan id {found:#010X} read back, {sent:#010X} sent")
            }
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub enum MissionStatus {
    #[default]
    Idle,
    Uploading {
        sent: u16,
        total: u16,
    },
    Clearing,
    Downloading {
        received: u16,
        total: Option<u16>,
    },
    ReadingBack {
        received: u16,
        total: Option<u16>,
    },
    Verified,
    Complete,
    Failed {
        reason: MissionFailure,
        phase: MissionPhase,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct VehicleList {
    pub plan_id: u32,
    pub items: Vec<MissionPoint>,
    pub return_height_m: Option<f32>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct MissionsState {
    pub status: MissionStatus,
    pub kind: Option<MissionKind>,
    pub sent: Vec<MissionPoint>,
    pub vehicle: Option<VehicleList>,
    pub started: Option<Duration>,
    pub ended: Option<Duration>,
    pub refused: u32,
    pub runs: u32,
}

#[derive(Debug, Clone, Copy)]
enum Retry {
    Count,
    ClearAll,
    LastItem,
    RequestList,
    RequestInt(u16),
}

#[derive(Debug, Clone, Copy)]
enum Step {
    Await {
        what: Retry,
        sends: u8,
        since: Duration,
    },
    ItemWait {
        since: Duration,
    },
}

#[derive(Default)]
struct Download {
    count: Option<u16>,
    plan_id: u32,
    items: Vec<MissionPoint>,
    ret: Option<f32>,
    odd: Option<u16>,
}

struct Run {
    target: (u8, u8),
    kind: MissionKind,
    plan: Vec<MissionPoint>,
    return_height_m: Option<f32>,
    plan_id: u32,
    count: u16,
    last_sent: bool,
    sent_items: u16,
    step: Step,
    read_back: bool,
    transfer: Option<Result<(), MissionFailure>>,
    down: Download,
}

impl Run {
    fn downloading(&self) -> bool {
        self.kind == MissionKind::Download || self.read_back
    }

    fn message(&self, what: Retry) -> Message {
        let (system, component) = self.target;
        match what {
            Retry::Count => Message::MISSION_COUNT(MISSION_COUNT_DATA {
                count: self.count,
                target_system: system,
                target_component: component,
                mission_type: PLAN,
                opaque_id: 0,
            }),
            Retry::ClearAll => Message::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA {
                target_system: system,
                target_component: component,
                mission_type: PLAN,
            }),
            Retry::LastItem => self.item(self.count - 1),
            Retry::RequestList => Message::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
                target_system: system,
                target_component: component,
                mission_type: PLAN,
            }),
            Retry::RequestInt(seq) => Message::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
                seq,
                target_system: system,
                target_component: component,
                mission_type: PLAN,
            }),
        }
    }

    fn item(&self, seq: u16) -> Message {
        let (command, x, y, z) = match self.plan.get(usize::from(seq)) {
            Some(point) => (WAYPOINT, point.lat_e7, point.lon_e7, point.z_m),
            None => (RETURN, 0, 0, self.return_height_m.unwrap_or_default()),
        };
        Message::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            x,
            y,
            z,
            seq,
            command,
            target_system: self.target.0,
            target_component: self.target.1,
            frame: FRAME,
            current: 0,
            autocontinue: 1,
            mission_type: PLAN,
        })
    }

    fn ack(&self, result: MavMissionResult) -> Message {
        Message::MISSION_ACK(MISSION_ACK_DATA {
            target_system: self.target.0,
            target_component: self.target.1,
            mavtype: result,
            mission_type: PLAN,
            opaque_id: 0,
        })
    }

    fn download_status(&self) -> MissionStatus {
        let received = u16::try_from(self.down.items.len()).unwrap_or(u16::MAX);
        let total = self.down.count.map(|count| count.saturating_sub(1));
        if self.read_back {
            MissionStatus::ReadingBack { received, total }
        } else {
            MissionStatus::Downloading { received, total }
        }
    }
}

pub struct Missions {
    system_id: u8,
    component_id: u8,
    run: Option<Run>,
}

impl Missions {
    pub fn new(config: &SessionConfig) -> Self {
        Self {
            system_id: config.system_id,
            component_id: config.component_id,
            run: None,
        }
    }

    fn target(cx: &Ctx) -> Option<(u8, u8)> {
        let vehicle = cx.state.link.vehicle.as_ref()?;
        (cx.state.link.status == LinkStatus::Connected)
            .then_some((vehicle.system_id, vehicle.component_id))
    }

    fn begin(
        &mut self,
        kind: MissionKind,
        plan: Vec<MissionPoint>,
        return_height_m: Option<f32>,
        cx: &mut Ctx,
    ) {
        cx.changed = true;
        if self.run.is_some() {
            cx.state.missions.refused += 1;
            return;
        }
        let state = &mut cx.state.missions;
        state.runs += 1;
        state.kind = Some(kind);
        state.sent = plan.clone();
        state.vehicle = None;
        state.started = Some(cx.now);
        state.ended = None;
        let target = Self::target(cx);
        let count = if kind == MissionKind::Upload {
            u16::try_from(plan.len() + 1)
        } else {
            Ok(0)
        };
        let invalid = plan
            .iter()
            .enumerate()
            .find_map(|(at, point)| Some((at, point_problem(point)?)));
        let height_ok = return_height_m.is_none_or(f32::is_finite);
        let (Some(target), Ok(count), None, true, false) = (
            target,
            count,
            invalid,
            height_ok,
            plan.len() > MAX_WAYPOINTS,
        ) else {
            let reason = if target.is_none() {
                MissionFailure::NoVehicle
            } else if count.is_err() || plan.len() > MAX_WAYPOINTS {
                MissionFailure::CountTooLarge
            } else if let Some((at, problem)) = invalid {
                MissionFailure::InvalidWaypoint {
                    seq: u16::try_from(at).unwrap_or(u16::MAX),
                    problem,
                }
            } else {
                MissionFailure::InvalidReturnHeight
            };
            cx.state.missions.status = MissionStatus::Failed {
                reason,
                phase: MissionPhase::Transfer,
            };
            cx.state.missions.ended = Some(cx.now);
            return;
        };
        let (what, status) = match kind {
            MissionKind::Upload => (
                Retry::Count,
                MissionStatus::Uploading {
                    sent: 0,
                    total: count - 1,
                },
            ),
            MissionKind::Clear => (Retry::ClearAll, MissionStatus::Clearing),
            MissionKind::Download => (
                Retry::RequestList,
                MissionStatus::Downloading {
                    received: 0,
                    total: None,
                },
            ),
        };
        let run = Run {
            target,
            kind,
            plan_id: return_height_m.map_or(0, |height| plan_id(&plan, height)),
            plan,
            return_height_m,
            count,
            last_sent: kind != MissionKind::Upload,
            sent_items: 0,
            step: Step::Await {
                what,
                sends: 1,
                since: cx.now,
            },
            read_back: false,
            transfer: None,
            down: Download::default(),
        };
        cx.out.push(run.message(what));
        cx.state.missions.status = status;
        self.run = Some(run);
    }

    fn end(&mut self, status: MissionStatus, cx: &mut Ctx) {
        self.run = None;
        cx.state.missions.status = status;
        cx.state.missions.ended = Some(cx.now);
        cx.changed = true;
    }

    fn finish_transfer(&mut self, result: Result<(), MissionFailure>, cx: &mut Ctx) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        run.transfer = Some(result);
        run.read_back = true;
        run.down = Download::default();
        run.step = Step::Await {
            what: Retry::RequestList,
            sends: 1,
            since: cx.now,
        };
        cx.out.push(run.message(Retry::RequestList));
        cx.state.missions.status = run.download_status();
        cx.changed = true;
    }

    fn finish_download(&mut self, cx: &mut Ctx) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        let list = VehicleList {
            plan_id: run.down.plan_id,
            items: std::mem::take(&mut run.down.items),
            return_height_m: run.down.ret,
        };
        let status = if !run.read_back {
            MissionStatus::Complete
        } else if let Some(Err(reason)) = &run.transfer {
            MissionStatus::Failed {
                reason: reason.clone(),
                phase: MissionPhase::Transfer,
            }
        } else {
            match Self::compare(run, &list) {
                None => MissionStatus::Verified,
                Some(reason) => MissionStatus::Failed {
                    reason,
                    phase: MissionPhase::ReadBack,
                },
            }
        };
        cx.state.missions.vehicle = Some(list);
        self.end(status, cx);
    }

    fn compare(run: &Run, list: &VehicleList) -> Option<MissionFailure> {
        let sent = u16::try_from(run.plan.len()).unwrap_or(u16::MAX);
        let found = u16::try_from(list.items.len()).unwrap_or(u16::MAX);
        if found != sent {
            return Some(MissionFailure::CountDiffers { sent, found });
        }
        let first = (0..sent).find(|&seq| {
            let at = usize::from(seq);
            list.items[at] != run.plan[at] || run.down.odd == Some(seq)
        });
        if let Some(seq) = first {
            return Some(MissionFailure::ItemDiffers { seq });
        }
        let same_height = match (run.return_height_m, list.return_height_m) {
            (Some(sent), Some(found)) => sent.to_bits() == found.to_bits(),
            (None, None) => true,
            _ => false,
        };
        if !same_height {
            return Some(MissionFailure::ReturnHeightDiffers {
                sent_m: run.return_height_m,
                found_m: list.return_height_m,
            });
        }
        if run.down.odd == Some(sent) {
            return Some(MissionFailure::ItemDiffers { seq: sent });
        }
        (list.plan_id != run.plan_id).then_some(MissionFailure::PlanIdDiffers {
            sent: run.plan_id,
            found: list.plan_id,
        })
    }

    fn fail_download(&mut self, reason: MissionFailure, cx: &mut Ctx) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        let status = match &run.transfer {
            Some(Err(first)) => MissionStatus::Failed {
                reason: first.clone(),
                phase: MissionPhase::Transfer,
            },
            _ => MissionStatus::Failed {
                reason,
                phase: if run.read_back {
                    MissionPhase::ReadBack
                } else {
                    MissionPhase::Transfer
                },
            },
        };
        self.end(status, cx);
    }

    fn give_up(&mut self, cx: &mut Ctx) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        cx.out
            .push(run.ack(MavMissionResult::MAV_MISSION_OPERATION_CANCELLED));
        if run.downloading() {
            self.fail_download(MissionFailure::TimedOut, cx);
        } else {
            self.finish_transfer(Err(MissionFailure::TimedOut), cx);
        }
    }

    fn on_request(&mut self, seq: u16, cx: &mut Ctx) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        if run.kind != MissionKind::Upload || run.read_back {
            return;
        }
        if seq >= run.count {
            cx.out
                .push(run.ack(MavMissionResult::MAV_MISSION_INVALID_SEQUENCE));
            self.finish_transfer(Err(MissionFailure::InvalidSequence { seq }), cx);
            return;
        }
        cx.out.push(run.item(seq));
        run.sent_items = run.sent_items.max(seq + 1);
        run.step = if seq + 1 == run.count {
            run.last_sent = true;
            Step::Await {
                what: Retry::LastItem,
                sends: 1,
                since: cx.now,
            }
        } else {
            Step::ItemWait { since: cx.now }
        };
        cx.state.missions.status = MissionStatus::Uploading {
            sent: run.sent_items.min(run.count - 1),
            total: run.count - 1,
        };
        cx.changed = true;
    }

    fn on_ack(&mut self, ack: &MISSION_ACK_DATA, cx: &mut Ctx) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        let result = ack.mavtype;
        let accepted = result == MavMissionResult::MAV_MISSION_ACCEPTED;
        if run.downloading() {
            if !accepted {
                self.fail_download(MissionFailure::Refused(result), cx);
            }
        } else if !accepted {
            self.finish_transfer(Err(MissionFailure::Refused(result)), cx);
        } else if run.last_sent && ack.opaque_id == run.plan_id {
            self.finish_transfer(Ok(()), cx);
        }
    }

    fn on_count(&mut self, message: &MISSION_COUNT_DATA, cx: &mut Ctx) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        if !run.downloading()
            || !matches!(
                run.step,
                Step::Await {
                    what: Retry::RequestList,
                    ..
                }
            )
        {
            return;
        }
        run.down.count = Some(message.count);
        run.down.plan_id = message.opaque_id;
        if message.count == 0 {
            cx.out.push(run.ack(MavMissionResult::MAV_MISSION_ACCEPTED));
            self.finish_download(cx);
            return;
        }
        run.step = Step::Await {
            what: Retry::RequestInt(0),
            sends: 1,
            since: cx.now,
        };
        cx.out.push(run.message(Retry::RequestInt(0)));
        cx.state.missions.status = run.download_status();
        cx.changed = true;
    }

    fn on_item(&mut self, item: &MISSION_ITEM_INT_DATA, cx: &mut Ctx) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        let Step::Await {
            what: Retry::RequestInt(asked),
            sends,
            ..
        } = run.step
        else {
            return;
        };
        if !run.downloading() {
            return;
        }
        if item.seq != asked {
            run.step = Step::Await {
                what: Retry::RequestInt(asked),
                sends,
                since: cx.now,
            };
            cx.out.push(run.message(Retry::RequestInt(asked)));
            return;
        }
        let last = Some(asked + 1) == run.down.count;
        let (command, flat) = if last {
            (RETURN, item.x == 0 && item.y == 0)
        } else {
            (WAYPOINT, true)
        };
        if (item.frame != FRAME || item.command != command || !flat) && run.down.odd.is_none() {
            run.down.odd = Some(asked);
        }
        if last {
            run.down.ret = (item.command == RETURN).then_some(item.z);
        } else {
            run.down.items.push(MissionPoint {
                lat_e7: item.x,
                lon_e7: item.y,
                z_m: item.z,
            });
        }
        cx.changed = true;
        if last {
            cx.out.push(run.ack(MavMissionResult::MAV_MISSION_ACCEPTED));
            if run.down.ret.is_some() {
                self.finish_download(cx);
            } else {
                self.fail_download(MissionFailure::NoReturnItem, cx);
            }
            return;
        }
        run.step = Step::Await {
            what: Retry::RequestInt(asked + 1),
            sends: 1,
            since: cx.now,
        };
        cx.out.push(run.message(Retry::RequestInt(asked + 1)));
        cx.state.missions.status = run.download_status();
    }
}

impl Service for Missions {
    fn on_frame(&mut self, frame: &Frame, cx: &mut Ctx) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        let Body::Known(message) = &frame.body else {
            return;
        };
        if (frame.system_id, frame.component_id) != run.target {
            return;
        }
        let (system, component, plan) = match message {
            Message::MISSION_COUNT(m) => (m.target_system, m.target_component, m.mission_type),
            Message::MISSION_ACK(m) => (m.target_system, m.target_component, m.mission_type),
            Message::MISSION_REQUEST_INT(m) => {
                (m.target_system, m.target_component, m.mission_type)
            }
            Message::MISSION_ITEM_INT(m) => (m.target_system, m.target_component, m.mission_type),
            _ => return,
        };
        let ours = (system == 0 || system == self.system_id)
            && (component == 0 || component == self.component_id);
        if !ours || plan != PLAN {
            return;
        }
        match message {
            Message::MISSION_COUNT(m) => self.on_count(m, cx),
            Message::MISSION_ACK(m) => self.on_ack(m, cx),
            Message::MISSION_REQUEST_INT(m) => self.on_request(m.seq, cx),
            Message::MISSION_ITEM_INT(m) => self.on_item(m, cx),
            _ => {}
        }
    }

    fn on_tick(&mut self, cx: &mut Ctx) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        match run.step {
            Step::Await { what, sends, since } => {
                if cx.now.saturating_sub(since) < RETRY_AFTER {
                    return;
                }
                if sends <= RETRIES {
                    run.step = Step::Await {
                        what,
                        sends: sends + 1,
                        since: cx.now,
                    };
                    cx.out.push(run.message(what));
                    cx.changed = true;
                } else {
                    self.give_up(cx);
                }
            }
            Step::ItemWait { since } => {
                if cx.now.saturating_sub(since) >= ITEM_WAIT {
                    self.give_up(cx);
                }
            }
        }
    }

    fn on_close(&mut self, cx: &mut Ctx) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        let phase = if run.read_back {
            MissionPhase::ReadBack
        } else {
            MissionPhase::Transfer
        };
        self.end(
            MissionStatus::Failed {
                reason: MissionFailure::LinkLost,
                phase,
            },
            cx,
        );
    }

    fn on_command(&mut self, command: &Command, cx: &mut Ctx) {
        match command {
            Command::UploadMission {
                items,
                return_height_m,
            } => self.begin(
                MissionKind::Upload,
                items.clone(),
                Some(*return_height_m),
                cx,
            ),
            Command::ClearMission => self.begin(MissionKind::Clear, Vec::new(), None, cx),
            Command::DownloadMission => self.begin(MissionKind::Download, Vec::new(), None, cx),
            _ => {}
        }
    }
}

#[cfg(test)]
#[path = "missions_tests.rs"]
mod tests;
