use mavlink::dialects::common::{
    ATTITUDE_DATA, AUTOPILOT_VERSION_DATA, COMMAND_ACK_DATA, ESC_INFO_DATA, ESC_STATUS_DATA,
    GPS_RAW_INT_DATA, HEARTBEAT_DATA, HIGHRES_IMU_DATA, HOME_POSITION_DATA, LOG_DATA_DATA,
    LOG_ENTRY_DATA, MANUAL_CONTROL_DATA, MavMessage, MavModeFlag, MavProtocolCapability, MavResult,
    MavSeverity, MavState, PARAM_VALUE_DATA, RC_CHANNELS_DATA, SCALED_IMU2_DATA,
    SCALED_PRESSURE_DATA, STATUSTEXT_DATA, SYS_STATUS_DATA,
};
use mavlink::types::CharArray;
use mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message, MessageData};

use crate::actions::{self, Action, Admission};
use crate::devices;
use crate::logs::{
    self, FRAME_BYTES, HEARTBEAT_LOST_MS, LogDataDrop, Outbox, Queued, SLOT_FRAMES, SLOT_MS,
    SimLog, Transfer,
};
use crate::mag::{self, MagEnvironment};
use crate::missions::{self, Missions, Slot};
use crate::params::{ParamEncoding, ParamValue, SimParam, default_params, other_type_params};
use crate::presets::{self, Verdict};
use crate::rawdl::{self, Outcome, RawMode};
use crate::script::CalibrationUser;
use crate::{fwparams, rcmap, signals};

const STX_V2: u8 = 0xFD;
const V2_PREFIX: usize = 10;
const V2_CHECKSUM: usize = 2;
const V2_SIGNATURE: usize = 13;
const IFLAG_SIGNED: u8 = 0x01;
const MAV_CMD_REQUEST_MESSAGE: u16 = 512;
const AUTOPILOT_VERSION_ID: u32 = 148;
const MAX_CATCH_UP_MS: u64 = 1000;
const PARAM_NAME_LEN: usize = 16;
const PARAM_LIST_PERIOD_MS: u64 = 2;
const BOOT_TEXT: &str = "MARV simulator ready";

#[derive(Debug, Clone, PartialEq)]
pub struct Stream {
    pub message_id: u32,
    pub rate_hz: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimConfig {
    pub system_id: u8,
    pub component_id: u8,
    pub streams: Vec<Stream>,
    pub params: Vec<SimParam>,
    pub param_encoding: ParamEncoding,
    pub drop_tx_percent: u8,
    pub drop_rx_percent: u8,
    pub seed: u64,
    pub answer_version_request: bool,
    pub drop_first_commands: u32,
    pub never_final_ack: bool,
    pub drop_first_param_echoes: u32,
    pub stale_echo_delay_ms: u64,
    pub logs: Vec<SimLog>,
    pub drop_log_data: Vec<LogDataDrop>,
    pub raw_download: bool,
    pub mag: MagEnvironment,
    pub user: Option<CalibrationUser>,
    pub refuse_params: Vec<String>,
    pub silent_after_param_sets: u32,
    pub warn_after_writes: Option<(String, u64)>,
    pub list_differs: Vec<String>,
    pub drop_mission_rx_every: u32,
    pub drop_mission_tx_every: u32,
}

impl SimConfig {
    #[must_use]
    pub fn with_synthetic_params(mut self, n: usize) -> Self {
        let first = self.params.len();
        self.params.extend((0..n).map(|i| SimParam {
            name: format!("P{i:04}"),
            value: ParamValue::Real32 {
                value_meas: (first + i) as f32,
            },
            read_only: false,
        }));
        self
    }

    #[must_use]
    pub fn with_every_param_type(mut self) -> Self {
        self.params.extend(other_type_params());
        self
    }
}

impl SimConfig {
    #[must_use]
    pub fn with_device_status(mut self, rate_hz: f32) -> Self {
        self.streams.push(Stream {
            message_id: devices::MESSAGE_ID,
            rate_hz,
        });
        self
    }
}

impl Default for SimConfig {
    fn default() -> Self {
        let stream = |message_id, rate_hz| Stream {
            message_id,
            rate_hz,
        };
        Self {
            system_id: 1,
            component_id: 1,
            streams: vec![
                stream(HEARTBEAT_DATA::ID, 1.0),
                stream(SYS_STATUS_DATA::ID, 1.0),
                stream(HIGHRES_IMU_DATA::ID, 25.0),
                stream(SCALED_IMU2_DATA::ID, 25.0),
                stream(SCALED_PRESSURE_DATA::ID, 25.0),
                stream(GPS_RAW_INT_DATA::ID, 1.0),
                stream(RC_CHANNELS_DATA::ID, 5.0),
                stream(MANUAL_CONTROL_DATA::ID, 5.0),
                stream(ESC_STATUS_DATA::ID, 10.0),
                stream(ESC_INFO_DATA::ID, 1.0),
                stream(ATTITUDE_DATA::ID, 10.0),
            ],
            params: default_params(),
            param_encoding: ParamEncoding::default(),
            drop_tx_percent: 0,
            drop_rx_percent: 0,
            seed: 1,
            answer_version_request: true,
            drop_first_commands: 0,
            never_final_ack: false,
            drop_first_param_echoes: 0,
            stale_echo_delay_ms: 0,
            logs: logs::default_logs(),
            drop_log_data: Vec::new(),
            raw_download: true,
            mag: MagEnvironment::default(),
            user: None,
            refuse_params: Vec::new(),
            silent_after_param_sets: 0,
            warn_after_writes: None,
            list_differs: Vec::new(),
            drop_mission_rx_every: 0,
            drop_mission_tx_every: 0,
        }
    }
}

struct Schedule {
    message_id: u32,
    period_millis: f64,
    anchor_millis: f64,
    count: u64,
}

impl Schedule {
    fn due_millis(&self) -> f64 {
        self.anchor_millis + self.count as f64 * self.period_millis
    }
}

struct LossGate {
    state: u64,
    percent: u8,
}

impl LossGate {
    fn new(seed: u64, percent: u8) -> Self {
        Self {
            state: if seed == 0 {
                0x9E37_79B9_7F4A_7C15
            } else {
                seed
            },
            percent,
        }
    }

    fn drops(&mut self) -> bool {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        (x >> 32) % 100 < u64::from(self.percent)
    }
}

pub struct SimVehicle {
    config: SimConfig,
    schedules: Vec<Schedule>,
    last_now_ms: Option<u64>,
    sequence: u8,
    rx: Vec<u8>,
    heartbeats_received: u32,
    last_heartbeat_from: Option<(u8, u8)>,
    now_ms: u64,
    booted: bool,
    silent: bool,
    tx_loss: LossGate,
    rx_loss: LossGate,
    list_next: Option<usize>,
    list_due_ms: u64,
    action: Option<Action>,
    spin: Option<(usize, u32, u64)>,
    commands_dropped: u32,
    echoes_dropped: u32,
    held_echo: Option<(usize, u64)>,
    param_sets_received: u32,
    warning_due_ms: Option<u64>,
    logs_out: Outbox,
    last_heartbeat_ms: Option<u64>,
    armed: bool,
    home: Option<(i32, i32, i32)>,
    home_due_ms: Option<u64>,
    missions: Missions,
    mission_slot: Slot,
    mission_rx_count: u32,
    mission_tx_count: u32,
    raw: Option<RawMode>,
    raw_noise: u64,
    raw_entries: u32,
}

struct RawCommand {
    command: u16,
    params: [f32; 7],
    target_system: u8,
    target_component: u8,
}

enum Incoming {
    Message(Box<MavMessage>),
    Command(RawCommand),
    Mission((u8, u8), missions::In),
}

const COMMAND_LONG_ID: u32 = 76;
const COMMAND_LONG_LEN: usize = 33;

impl SimVehicle {
    pub fn new(config: SimConfig) -> Self {
        for p in &config.params {
            assert!(
                p.name.len() <= PARAM_NAME_LEN && p.name.is_ascii(),
                "simulator parameter {:?}: the name must be ASCII and at most {PARAM_NAME_LEN} bytes",
                p.name
            );
        }
        assert!(
            u16::try_from(config.params.len()).is_ok(),
            "simulator has {} parameters, at most 65535 are possible",
            config.params.len()
        );
        let schedules = config
            .streams
            .iter()
            .filter(|s| s.rate_hz.is_finite() && s.rate_hz > 0.0)
            .filter(|s| {
                s.message_id == devices::MESSAGE_ID
                    || s.message_id == MANUAL_CONTROL_DATA::ID
                    || !signals::messages(s.message_id, 0).is_empty()
            })
            .map(|s| Schedule {
                message_id: s.message_id,
                period_millis: 1000.0 / f64::from(s.rate_hz),
                anchor_millis: 0.0,
                count: 0,
            })
            .collect();
        let config_drops = config.drop_log_data.clone();
        Self {
            tx_loss: LossGate::new(config.seed, config.drop_tx_percent),
            rx_loss: LossGate::new(config.seed ^ 0xD1B5_4A32_D192_ED03, config.drop_rx_percent),
            config,
            schedules,
            last_now_ms: None,
            sequence: 0,
            rx: Vec::new(),
            heartbeats_received: 0,
            last_heartbeat_from: None,
            now_ms: 0,
            booted: false,
            silent: false,
            list_next: None,
            list_due_ms: 0,
            action: None,
            spin: None,
            commands_dropped: 0,
            echoes_dropped: 0,
            held_echo: None,
            param_sets_received: 0,
            warning_due_ms: None,
            logs_out: Outbox {
                drops: config_drops,
                ..Outbox::default()
            },
            last_heartbeat_ms: None,
            armed: false,
            home: None,
            home_due_ms: None,
            missions: Missions::default(),
            mission_slot: Slot::default(),
            mission_rx_count: 0,
            mission_tx_count: 0,
            raw: None,
            raw_noise: 0,
            raw_entries: 0,
        }
    }

    pub fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
        if armed {
            self.leave_raw();
        }
    }

    pub fn raw_active(&self) -> bool {
        self.raw.is_some()
    }

    pub fn raw_stats(&self) -> (u32, u64) {
        (
            self.raw_entries,
            self.raw_noise + self.raw.as_ref().map_or(0, |r| r.noise),
        )
    }

    fn leave_raw(&mut self) {
        if let Some(raw) = self.raw.take() {
            self.raw_noise += raw.noise;
        }
    }

    pub fn set_home(&mut self, home: Option<(i32, i32, i32)>) {
        self.home = home;
    }

    pub fn link_down(&mut self) {
        self.missions.link_down();
        self.mission_slot.clear();
        self.leave_raw();
    }

    pub fn param(&self, name: &str) -> Option<ParamValue> {
        self.config
            .params
            .iter()
            .find(|p| p.name == name)
            .map(|p| p.value)
    }

    pub fn set_silent(&mut self, silent: bool) {
        self.silent = silent;
    }

    pub fn step(&mut self, now_ms: u64, received: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        self.now_ms = now_ms;
        if !self.booted {
            self.booted = true;
            self.push_text(BOOT_TEXT, &mut out);
        }
        if let Some(raw) = self.raw.as_mut() {
            if let Outcome::Left = raw.step(now_ms, received, &self.config.logs, &mut out) {
                self.leave_raw();
            }
            return out;
        }
        self.run_missions(now_ms, &mut out);
        self.ingest(received, &mut out);
        if self.raw.is_some() {
            return out;
        }
        self.emit_params(&mut out);
        self.emit_held_echo(&mut out);
        self.emit_write_warning(now_ms, &mut out);
        self.emit_action(now_ms, &mut out);
        self.emit_logs(now_ms, &mut out);
        self.emit_due(now_ms, &mut out);
        out
    }

    pub fn heartbeats_received(&self) -> u32 {
        self.heartbeats_received
    }

    pub fn param_sets_received(&self) -> u32 {
        self.param_sets_received
    }

    pub fn last_heartbeat_from(&self) -> Option<(u8, u8)> {
        self.last_heartbeat_from
    }

    fn run_missions(&mut self, now_ms: u64, out: &mut Vec<u8>) {
        self.flush_mission_slot(now_ms, out);
        while let Some(due_ms) = self.missions.due_ms()
            && due_ms <= now_ms
        {
            for (to, message) in self.missions.fire() {
                self.mission_slot.hand_over(due_ms, to, message);
            }
            self.flush_mission_slot(now_ms, out);
        }
    }

    fn flush_mission_slot(&mut self, now_ms: u64, out: &mut Vec<u8>) {
        let Some((to, message)) = self.mission_slot.take_due(now_ms) else {
            return;
        };
        let (id, payload) = message.encode(to);
        let Some(crc_extra) = missions::crc_extra(id) else {
            return;
        };
        self.mission_tx_count = self.mission_tx_count.wrapping_add(1);
        let every = self.config.drop_mission_tx_every;
        if every != 0 && self.mission_tx_count.is_multiple_of(every) {
            self.push_raw(id, crc_extra, &payload, &mut Vec::new());
        } else {
            self.push_raw(id, crc_extra, &payload, out);
        }
    }

    fn handle_mission(&mut self, from: (u8, u8), target: (u8, u8), message: missions::In) {
        if from.0 == self.config.system_id || !self.is_addressed(target.0, target.1) {
            return;
        }
        self.mission_rx_count = self.mission_rx_count.wrapping_add(1);
        let every = self.config.drop_mission_rx_every;
        if every != 0 && self.mission_rx_count.is_multiple_of(every) {
            return;
        }
        for (to, reply) in self.missions.handle(self.now_ms, from, message, self.armed) {
            self.mission_slot.hand_over(self.now_ms, to, reply);
        }
    }

    fn emit_due(&mut self, now_ms: u64, out: &mut Vec<u8>) {
        let jumped = self
            .last_now_ms
            .is_none_or(|last| now_ms < last || now_ms - last > MAX_CATCH_UP_MS);
        if jumped {
            for s in &mut self.schedules {
                s.anchor_millis = now_ms as f64;
                s.count = 0;
            }
        }
        self.last_now_ms = Some(now_ms);

        let now = now_ms as f64;
        loop {
            let next = self
                .schedules
                .iter()
                .enumerate()
                .filter(|(_, s)| s.due_millis() <= now)
                .min_by(|(_, a), (_, b)| a.due_millis().total_cmp(&b.due_millis()))
                .map(|(i, _)| i);
            let Some(i) = next else { break };
            let stamp_ms = self.schedules[i].due_millis().floor() as u64;
            self.schedules[i].count += 1;
            if self.schedules[i].message_id == devices::MESSAGE_ID {
                for payload in devices::payloads(stamp_ms) {
                    self.push_raw(devices::MESSAGE_ID, devices::CRC_EXTRA, &payload, out);
                }
                continue;
            }
            for message in self.stream_messages(self.schedules[i].message_id, stamp_ms) {
                self.push_frame(&message, out);
            }
        }
        match self.home {
            Some((latitude, longitude, altitude)) if self.armed => {
                if self.home_due_ms.is_none_or(|due| now_ms >= due || jumped) {
                    self.home_due_ms = Some(now_ms + 1000);
                    let message = MavMessage::HOME_POSITION(HOME_POSITION_DATA {
                        latitude,
                        longitude,
                        altitude,
                        ..HOME_POSITION_DATA::default()
                    });
                    self.push_frame(&message, out);
                }
            }
            _ => self.home_due_ms = None,
        }
    }

    fn stream_messages(&self, message_id: u32, now_ms: u64) -> Vec<MavMessage> {
        if message_id == ESC_STATUS_DATA::ID {
            let mut messages = signals::messages(message_id, now_ms);
            if let Some((motor, level, until_ms)) = self.spin
                && now_ms < until_ms
            {
                for message in &mut messages {
                    if let MavMessage::ESC_STATUS(status) = message {
                        status.rpm[motor] =
                            (f64::from(level) * actions::RPM_PER_LEVEL_MEAS).round() as i32;
                    }
                }
            }
            return messages;
        }
        if message_id == HEARTBEAT_DATA::ID {
            let mut messages = signals::messages(message_id, now_ms);
            if self.armed {
                for message in &mut messages {
                    if let MavMessage::HEARTBEAT(beat) = message {
                        if self.home.is_some() {
                            beat.custom_mode = 1;
                        }
                        beat.base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
                        beat.system_status = MavState::MAV_STATE_ACTIVE;
                    }
                }
            }
            return messages;
        }
        if message_id == HIGHRES_IMU_DATA::ID {
            let mut messages = signals::messages(message_id, now_ms);
            for message in &mut messages {
                if let MavMessage::HIGHRES_IMU(imu) = message {
                    self.shape_highres_imu(imu, now_ms);
                }
            }
            return messages;
        }
        if message_id != MANUAL_CONTROL_DATA::ID {
            return signals::messages(message_id, now_ms);
        }
        let channels = rcmap::channels_of(&signals::rc_channels(now_ms));
        rcmap::manual_control(self.config.system_id, &channels, |name| self.param(name))
            .map(MavMessage::MANUAL_CONTROL)
            .into_iter()
            .collect()
    }

    fn shape_highres_imu(&self, imu: &mut HIGHRES_IMU_DATA, now_ms: u64) {
        let motion = self.config.user.as_ref().map(|u| u.motion(now_ms));
        let attitude = motion
            .as_ref()
            .map_or(mag::IDENTITY_NORM, |m| m.body_from_ned_norm);
        let raw = mag::raw_field_ut(&self.config.mag, &attitude, now_ms, self.config.seed);
        let f = |name: &str, default: f32| match self.param(name) {
            Some(ParamValue::Real32 { value_meas: v }) => v,
            _ => default,
        };
        let m = mag::published_gauss_meas(
            raw,
            [f("MAG_OFFX", 0.0), f("MAG_OFFY", 0.0), f("MAG_OFFZ", 0.0)],
            [
                f("MAG_DIAGX", 1.0),
                f("MAG_DIAGY", 1.0),
                f("MAG_DIAGZ", 1.0),
            ],
            [
                f("MAG_ODIAGXY", 0.0),
                f("MAG_ODIAGXZ", 0.0),
                f("MAG_ODIAGYZ", 0.0),
            ],
        );
        (imu.xmag, imu.ymag, imu.zmag) = (m[0], m[1], m[2]);
        if let Some(motion) = motion {
            (imu.xacc, imu.yacc, imu.zacc) = (
                motion.accel_mps2[0] as f32,
                motion.accel_mps2[1] as f32,
                motion.accel_mps2[2] as f32,
            );
            (imu.xgyro, imu.ygyro, imu.zgyro) = (
                motion.gyro_rads[0] as f32,
                motion.gyro_rads[1] as f32,
                motion.gyro_rads[2] as f32,
            );
        }
    }

    fn finish_action(&mut self, command: u16, params: &[f32; 7]) {
        let mut writes: Vec<(&str, ParamValue)> = Vec::new();
        if actions::is_quick_compass(command, params) {
            let o = self
                .config
                .mag
                .o_true_ut
                .map(|v| (v as f32).clamp(-200.0, 200.0));
            writes.extend([
                ("MAG_OFFX", ParamValue::Real32 { value_meas: o[0] }),
                ("MAG_OFFY", ParamValue::Real32 { value_meas: o[1] }),
                ("MAG_OFFZ", ParamValue::Real32 { value_meas: o[2] }),
                ("MAG_DIAGX", ParamValue::Real32 { value_meas: 1.0 }),
                ("MAG_DIAGY", ParamValue::Real32 { value_meas: 1.0 }),
                ("MAG_DIAGZ", ParamValue::Real32 { value_meas: 1.0 }),
                ("MAG_ODIAGXY", ParamValue::Real32 { value_meas: 0.0 }),
                ("MAG_ODIAGXZ", ParamValue::Real32 { value_meas: 0.0 }),
                ("MAG_ODIAGYZ", ParamValue::Real32 { value_meas: 0.0 }),
                ("MAG_CAL_TYPE", ParamValue::Int32(1)),
                ("MAG_FLD_UT", ParamValue::Real32 { value_meas: 0.0 }),
            ]);
        } else if actions::is_calibration_reset(command, params) {
            writes = fwparams::calibration_defaults();
        }
        for (name, value) in writes {
            if let Some(p) = self.config.params.iter_mut().find(|p| p.name == name) {
                p.value = value;
            }
        }
    }

    fn emit_held_echo(&mut self, out: &mut Vec<u8>) {
        if let Some((index, due_ms)) = self.held_echo
            && due_ms <= self.now_ms
        {
            self.held_echo = None;
            self.push_param_value(index, out);
        }
    }

    fn emit_params(&mut self, out: &mut Vec<u8>) {
        while let Some(index) = self.list_next {
            if index >= self.config.params.len() {
                self.list_next = None;
            } else if self.list_due_ms <= self.now_ms {
                self.list_next = Some(index + 1);
                self.list_due_ms += PARAM_LIST_PERIOD_MS;
                let held = self.config.params[index].value;
                if let ParamValue::Real32 { value_meas: v } = held
                    && self
                        .config
                        .list_differs
                        .contains(&self.config.params[index].name)
                {
                    self.config.params[index].value = ParamValue::Real32 {
                        value_meas: v + 1.0,
                    };
                }
                self.push_param_value(index, out);
                self.config.params[index].value = held;
            } else {
                break;
            }
        }
    }

    fn push_param_value(&mut self, index: usize, out: &mut Vec<u8>) {
        let param = &self.config.params[index];
        let message = MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: param.value.to_field_meas(self.config.param_encoding),
            param_count: self.config.params.len() as u16,
            param_index: index as u16,
            param_id: CharArray::from(param.name.as_str()),
            param_type: param.value.param_type(),
        });
        self.push_frame(&message, out);
    }

    fn emit_write_warning(&mut self, now_ms: u64, out: &mut Vec<u8>) {
        if self.warning_due_ms.is_some_and(|due| now_ms >= due) {
            self.warning_due_ms = None;
            if let Some((text, _)) = self.config.warn_after_writes.clone() {
                self.push_text_with(MavSeverity::MAV_SEVERITY_WARNING, &text, out);
            }
        }
    }

    fn push_text(&mut self, text: &str, out: &mut Vec<u8>) {
        self.push_text_with(MavSeverity::MAV_SEVERITY_INFO, text, out);
    }

    fn push_text_with(&mut self, severity: MavSeverity, text: &str, out: &mut Vec<u8>) {
        let message = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity,
            text: CharArray::from(text),
            ..STATUSTEXT_DATA::default()
        });
        self.push_frame(&message, out);
    }

    fn push_raw(&mut self, id: u32, crc_extra: u8, payload: &[u8], out: &mut Vec<u8>) {
        if self.silent {
            return;
        }
        let used = payload.iter().rposition(|&b| b != 0).map_or(1, |i| i + 1);
        let mut frame = vec![
            STX_V2,
            used as u8,
            0,
            0,
            self.sequence,
            self.config.system_id,
            self.config.component_id,
        ];
        frame.extend_from_slice(&id.to_le_bytes()[..3]);
        frame.extend_from_slice(&payload[..used]);
        let crc = mavlink::calculate_crc(&frame[1..], crc_extra);
        frame.extend_from_slice(&crc.to_le_bytes());
        self.sequence = self.sequence.wrapping_add(1);
        if !self.tx_loss.drops() {
            out.extend_from_slice(&frame);
        }
    }

    fn push_frame(&mut self, message: &MavMessage, out: &mut Vec<u8>) {
        if self.silent {
            return;
        }
        let header = MavHeader {
            system_id: u32::from(self.config.system_id),
            component_id: self.config.component_id,
            sequence: self.sequence,
        };
        self.sequence = self.sequence.wrapping_add(1);
        let mut raw = MAVLinkV2MessageRaw::new();
        raw.serialize_message(header, message);
        if !self.tx_loss.drops() {
            out.extend_from_slice(raw.raw_bytes());
        }
    }

    fn ingest(&mut self, received: &[u8], out: &mut Vec<u8>) {
        self.rx.extend_from_slice(received);
        let mut pos = 0;
        loop {
            let Some(offset) = self.rx[pos..].iter().position(|&b| b == STX_V2) else {
                pos = self.rx.len();
                break;
            };
            pos += offset;
            let rest = &self.rx[pos..];
            match frame_len(rest) {
                Some(total) if rest.len() >= total => match decode_frame(&rest[..total]) {
                    Some((system_id, component_id, incoming)) => {
                        pos += total;
                        if !self.rx_loss.drops() {
                            match incoming {
                                Incoming::Message(message) => {
                                    self.handle(system_id, component_id, &message, out);
                                }
                                Incoming::Command(command) => {
                                    self.handle_long(system_id, component_id, &command, out);
                                    if let Some(raw) = self.raw.as_mut() {
                                        raw.rx.extend_from_slice(&self.rx[pos..]);
                                        pos = self.rx.len();
                                        break;
                                    }
                                }
                                Incoming::Mission(target, message) => {
                                    self.handle_mission((system_id, component_id), target, message);
                                }
                            }
                        }
                    }
                    None => pos += 1,
                },
                _ => match later_valid_frame(rest) {
                    Some(start) => pos += start,
                    None => break,
                },
            }
        }
        self.rx.drain(..pos);
    }

    fn handle(&mut self, system_id: u8, component_id: u8, message: &MavMessage, out: &mut Vec<u8>) {
        if system_id == self.config.system_id {
            return;
        }
        match message {
            MavMessage::HEARTBEAT(_) => {
                self.heartbeats_received = self.heartbeats_received.saturating_add(1);
                self.last_heartbeat_from = Some((system_id, component_id));
                self.last_heartbeat_ms = Some(self.now_ms);
            }
            MavMessage::LOG_REQUEST_LIST(d)
                if self.is_addressed(d.target_system, d.target_component) =>
            {
                self.list_logs(d.start, d.end);
            }
            MavMessage::LOG_REQUEST_DATA(d)
                if self.is_addressed(d.target_system, d.target_component) =>
            {
                self.serve_log(d.id, d.ofs, d.count);
            }
            MavMessage::LOG_REQUEST_END(d)
                if self.is_addressed(d.target_system, d.target_component) =>
            {
                self.logs_out.transfer = None;
            }
            MavMessage::PARAM_REQUEST_LIST(d)
                if self.is_addressed(d.target_system, d.target_component) =>
            {
                self.list_next = Some(0);
                self.list_due_ms = self.now_ms;
            }
            MavMessage::PARAM_REQUEST_READ(d)
                if self.is_addressed(d.target_system, d.target_component) =>
            {
                let index = if d.param_index == -1 {
                    self.find_param(&d.param_id[..])
                } else {
                    usize::try_from(d.param_index).ok()
                };
                if let Some(index) = index.filter(|&i| i < self.config.params.len()) {
                    self.push_param_value(index, out);
                }
            }
            MavMessage::PARAM_SET(d) if self.is_addressed(d.target_system, d.target_component) => {
                self.param_sets_received += 1;
                let Some(index) = self.find_param(&d.param_id[..]) else {
                    return;
                };
                let param = &self.config.params[index];
                let reason = if param.read_only {
                    Some("read only")
                } else if self.config.refuse_params.contains(&param.name) {
                    Some("refused")
                } else if d.param_type != param.value.param_type()
                    || matches!(
                        param.value.same_type_from_field(d.param_value, self.config.param_encoding),
                        ParamValue::Int32(v) if rcmap::out_of_range(&param.name, v)
                    )
                {
                    Some("out of range")
                } else {
                    None
                };
                let mut refusal = reason.map(|reason| format!("{}: {reason}", param.name));
                let mut changes = Vec::new();
                let mut notice = None;
                if reason.is_none() {
                    let new = param
                        .value
                        .same_type_from_field(d.param_value, self.config.param_encoding);
                    let verdict = match fwparams::judge(&self.config.params, index, new) {
                        Verdict::Plain => presets::judge(&self.config.params, index, new),
                        decided => decided,
                    };
                    match verdict {
                        Verdict::Plain => changes.push((index, new)),
                        Verdict::Refuse(text) => refusal = Some(text),
                        Verdict::Accept { notice: text } => {
                            changes.push((index, new));
                            notice = text;
                        }
                    }
                }
                let stale = refusal.is_none() && self.config.stale_echo_delay_ms > 0;
                if stale {
                    self.push_param_value(index, out);
                    self.held_echo = Some((index, self.now_ms + self.config.stale_echo_delay_ms));
                }
                if refusal.is_none() {
                    for (at, value) in changes {
                        self.config.params[at].value = value;
                    }
                    if let Some((_, delay_ms)) = &self.config.warn_after_writes {
                        self.warning_due_ms = Some(self.now_ms + delay_ms);
                    }
                }
                if self.config.silent_after_param_sets != 0
                    && self.param_sets_received >= self.config.silent_after_param_sets
                {
                    self.silent = true;
                }
                if stale {
                } else if self.echoes_dropped < self.config.drop_first_param_echoes {
                    self.echoes_dropped += 1;
                } else {
                    self.push_param_value(index, out);
                }
                if let Some(text) = refusal {
                    self.push_text_with(MavSeverity::MAV_SEVERITY_WARNING, &text, out);
                } else if let Some(text) = notice {
                    self.push_text(&text, out);
                }
            }
            _ => {}
        }
    }

    fn wake_logs(&mut self) {
        if self.logs_out.queue.is_empty() && self.logs_out.transfer.is_none() {
            self.logs_out.due_ms = self.now_ms;
        }
    }

    fn list_logs(&mut self, start: u16, end: u16) {
        let mut logs = self.config.logs.clone();
        logs.sort_by_key(|l| l.number);
        let last_log_num = logs.last().map_or(0, |l| l.number);
        let num_logs = logs.len() as u16;
        self.wake_logs();
        self.logs_out.transfer = None;
        self.logs_out
            .queue
            .retain(|q| !matches!(q, Queued::Entry { .. }));
        if logs.is_empty() {
            self.logs_out.queue.push_back(Queued::Entry {
                id: 0,
                num_logs: 0,
                last_log_num: 0,
                size: 0,
            });
        }
        for log in logs.iter().filter(|l| (start..=end).contains(&l.number)) {
            self.logs_out.queue.push_back(Queued::Entry {
                id: log.number,
                num_logs,
                last_log_num,
                size: log.size,
            });
        }
    }

    fn serve_log(&mut self, id: u16, ofs: u32, count: u32) {
        let Some(log) = self.config.logs.iter().find(|l| l.number == id) else {
            return;
        };
        let size = log.size;
        self.wake_logs();
        self.logs_out.transfer = None;
        if ofs >= size {
            self.logs_out.queue.push_back(Queued::EndMarker { id, ofs });
            return;
        }
        self.logs_out.transfer = Some(Transfer {
            number: id,
            next: ofs,
            end: ofs.saturating_add(count).min(size),
            started_ms: self.now_ms,
        });
    }

    fn emit_logs(&mut self, now_ms: u64, out: &mut Vec<u8>) {
        if let Some(transfer) = &self.logs_out.transfer {
            let seen = self.last_heartbeat_ms.unwrap_or(transfer.started_ms);
            if now_ms.saturating_sub(seen) > HEARTBEAT_LOST_MS {
                self.logs_out.transfer = None;
            }
        }
        if self.logs_out.queue.is_empty() && self.logs_out.transfer.is_none() {
            return;
        }
        if now_ms.saturating_sub(self.logs_out.due_ms) > MAX_CATCH_UP_MS {
            self.logs_out.due_ms = now_ms;
        }
        while self.logs_out.due_ms <= now_ms
            && (!self.logs_out.queue.is_empty() || self.logs_out.transfer.is_some())
        {
            self.logs_out.due_ms += SLOT_MS;
            for _ in 0..SLOT_FRAMES {
                if let Some(queued) = self.logs_out.queue.pop_front() {
                    let message = match queued {
                        Queued::Entry {
                            id,
                            num_logs,
                            last_log_num,
                            size,
                        } => MavMessage::LOG_ENTRY(LOG_ENTRY_DATA {
                            time_utc: 0,
                            size,
                            id,
                            num_logs,
                            last_log_num,
                        }),
                        Queued::EndMarker { id, ofs } => MavMessage::LOG_DATA(LOG_DATA_DATA {
                            ofs,
                            id,
                            count: 0,
                            data: [0; 90],
                        }),
                    };
                    self.push_frame(&message, out);
                } else if let Some(frame) = self.next_log_frame() {
                    self.push_frame(&frame, out);
                }
            }
        }
    }

    fn next_log_frame(&mut self) -> Option<MavMessage> {
        let transfer = self.logs_out.transfer.as_mut()?;
        let (number, ofs) = (transfer.number, transfer.next);
        let count = (transfer.end - ofs).min(FRAME_BYTES);
        transfer.next += count;
        let finished = transfer.next >= transfer.end;
        let size = self.config.logs.iter().find(|l| l.number == number)?.size;
        if finished {
            self.logs_out.transfer = None;
        }
        if self.logs_out.drops_frame(ofs) {
            return None;
        }
        let bytes = logs::log_bytes_range(number, size, ofs, count);
        let mut data = [0u8; 90];
        data[..bytes.len()].copy_from_slice(&bytes);
        Some(MavMessage::LOG_DATA(LOG_DATA_DATA {
            ofs,
            id: number,
            count: count as u8,
            data,
        }))
    }

    fn handle_long(&mut self, system_id: u8, component_id: u8, d: &RawCommand, out: &mut Vec<u8>) {
        if system_id == self.config.system_id
            || !self.is_addressed(d.target_system, d.target_component)
        {
            return;
        }
        let from = (system_id, component_id);
        if d.command == rawdl::COMMAND {
            self.enter_raw(d, from, out);
            return;
        }
        if d.command == MAV_CMD_REQUEST_MESSAGE {
            self.handle_request_message(d, from, out);
            return;
        }
        if self.commands_dropped < self.config.drop_first_commands {
            self.commands_dropped += 1;
            return;
        }
        self.handle_action_command(d, from, out);
    }

    fn enter_raw(&mut self, d: &RawCommand, from: (u8, u8), out: &mut Vec<u8>) {
        let result = if !self.config.raw_download {
            MavResult::MAV_RESULT_UNSUPPORTED
        } else if d.params[0] != 1.0 || self.armed {
            MavResult::MAV_RESULT_DENIED
        } else if self.config.logs.is_empty() {
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED
        } else {
            MavResult::MAV_RESULT_ACCEPTED
        };
        self.push_ack(d.command, result, 0, from, out);
        if result == MavResult::MAV_RESULT_ACCEPTED {
            self.raw = Some(RawMode::new(self.now_ms));
            self.raw_entries += 1;
        }
    }

    fn handle_request_message(&mut self, d: &RawCommand, from: (u8, u8), out: &mut Vec<u8>) {
        let requested = Some(d.params[0])
            .filter(|v| v.is_finite() && *v >= 0.0 && v.fract() == 0.0 && *v < u32::MAX as f32)
            .map(|v| v as u32);
        let messages = match requested {
            Some(AUTOPILOT_VERSION_ID) if !self.config.answer_version_request => return,
            Some(AUTOPILOT_VERSION_ID) => vec![MavMessage::AUTOPILOT_VERSION(self.version())],
            Some(id) if self.config.streams.iter().any(|s| s.message_id == id) => {
                self.stream_messages(id, self.now_ms)
            }
            _ => Vec::new(),
        };
        if messages.is_empty() {
            self.push_ack(d.command, MavResult::MAV_RESULT_UNSUPPORTED, 0, from, out);
            return;
        }
        self.push_ack(d.command, MavResult::MAV_RESULT_ACCEPTED, 0, from, out);
        for message in &messages {
            self.push_frame(message, out);
        }
    }

    fn handle_action_command(&mut self, d: &RawCommand, from: (u8, u8), out: &mut Vec<u8>) {
        match actions::admit(d.command, &d.params) {
            Admission::Unsupported => {
                self.push_ack(d.command, MavResult::MAV_RESULT_UNSUPPORTED, 0, from, out);
            }
            Admission::Denied(reason) => {
                self.push_text(reason, out);
                self.push_ack(d.command, MavResult::MAV_RESULT_DENIED, 0, from, out);
            }
            Admission::Stop => {
                self.spin = None;
                self.push_ack(d.command, MavResult::MAV_RESULT_ACCEPTED, 0, from, out);
            }
            Admission::Spin {
                motor,
                level,
                duration_ms,
            } => {
                if self.action.is_some() {
                    self.push_text("another action is running", out);
                    self.push_ack(
                        d.command,
                        MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
                        0,
                        from,
                        out,
                    );
                    return;
                }
                self.spin = Some((motor, level, self.now_ms + duration_ms));
                self.push_ack(d.command, MavResult::MAV_RESULT_ACCEPTED, 0, from, out);
            }
            Admission::Cancel => {
                let running = self.action.as_ref().filter(|a| a.is_calibration());
                let Some(running) = running.cloned() else {
                    self.push_text("no calibration is running", out);
                    self.push_ack(d.command, MavResult::MAV_RESULT_DENIED, 0, from, out);
                    return;
                };
                self.push_ack(d.command, MavResult::MAV_RESULT_ACCEPTED, 0, from, out);
                self.action = None;
                if !self.config.never_final_ack {
                    self.push_ack(
                        running.command,
                        MavResult::MAV_RESULT_CANCELLED,
                        0,
                        running.from,
                        out,
                    );
                }
            }
            Admission::Run { duration_ms } => {
                if self
                    .spin
                    .is_some_and(|(_, _, until_ms)| self.now_ms < until_ms)
                {
                    self.push_text("a motor test is running", out);
                    self.push_ack(
                        d.command,
                        MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
                        0,
                        from,
                        out,
                    );
                    return;
                }
                if let Some(running) = &self.action {
                    if running.command == d.command && running.params_meas == d.params {
                        let percent = running.percent(self.now_ms);
                        self.push_ack(
                            d.command,
                            MavResult::MAV_RESULT_IN_PROGRESS,
                            percent,
                            from,
                            out,
                        );
                    } else {
                        self.push_text("another action is running", out);
                        self.push_ack(
                            d.command,
                            MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
                            0,
                            from,
                            out,
                        );
                    }
                    return;
                }
                self.action = Some(Action::new(
                    d.command,
                    d.params,
                    from,
                    self.now_ms,
                    duration_ms,
                ));
                self.push_ack(d.command, MavResult::MAV_RESULT_IN_PROGRESS, 0, from, out);
            }
        }
    }

    fn emit_action(&mut self, now_ms: u64, out: &mut Vec<u8>) {
        while let Some(action) = &mut self.action {
            let Some(due) = action.next_due(now_ms) else {
                break;
            };
            let (command, from, params) = (action.command, action.from, action.params_meas);
            match due {
                actions::Due::Progress(percent) => {
                    self.push_ack(
                        command,
                        MavResult::MAV_RESULT_IN_PROGRESS,
                        percent,
                        from,
                        out,
                    );
                }
                actions::Due::Final => {
                    self.action = None;
                    self.finish_action(command, &params);
                    if !self.config.never_final_ack {
                        self.push_ack(command, MavResult::MAV_RESULT_ACCEPTED, 0, from, out);
                    }
                }
            }
        }
    }

    fn version(&self) -> AUTOPILOT_VERSION_DATA {
        let encoding = match self.config.param_encoding {
            ParamEncoding::Bytewise => {
                MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE
            }
            ParamEncoding::CCast => {
                MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
            }
        };
        AUTOPILOT_VERSION_DATA {
            capabilities: MavProtocolCapability::MAV_PROTOCOL_CAPABILITY_MAVLINK2 | encoding,
            ..AUTOPILOT_VERSION_DATA::default()
        }
    }

    fn push_ack(
        &mut self,
        command: u16,
        result: MavResult,
        progress: u8,
        to: (u8, u8),
        out: &mut Vec<u8>,
    ) {
        let mut payload = Vec::with_capacity(10);
        payload.extend_from_slice(&command.to_le_bytes());
        payload.push(result as u8);
        payload.push(progress);
        payload.extend_from_slice(&0i32.to_le_bytes());
        payload.push(to.0);
        payload.push(to.1);
        self.push_raw(
            COMMAND_ACK_DATA::ID,
            COMMAND_ACK_DATA::EXTRA_CRC,
            &payload,
            out,
        );
    }

    fn is_addressed(&self, target_system: u8, target_component: u8) -> bool {
        (target_system == 0 || target_system == self.config.system_id)
            && (target_component == 0 || target_component == self.config.component_id)
    }

    fn find_param(&self, param_id: &[u8]) -> Option<usize> {
        let end = param_id
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(param_id.len());
        let name = &param_id[..end];
        self.config
            .params
            .iter()
            .position(|p| p.name.as_bytes() == name)
    }
}

fn frame_len(rest: &[u8]) -> Option<usize> {
    let flags = *rest.get(2)?;
    let signature = if flags & IFLAG_SIGNED != 0 {
        V2_SIGNATURE
    } else {
        0
    };
    Some(V2_PREFIX + usize::from(rest[1]) + V2_CHECKSUM + signature)
}

fn later_valid_frame(rest: &[u8]) -> Option<usize> {
    (1..rest.len()).filter(|&i| rest[i] == STX_V2).find(|&i| {
        frame_len(&rest[i..]).is_some_and(|total| {
            rest.len() - i >= total && decode_frame(&rest[i..i + total]).is_some()
        })
    })
}

fn decode_frame(frame: &[u8]) -> Option<(u8, u8, Incoming)> {
    if frame[2] != 0 {
        return None;
    }
    let mut raw = MAVLinkV2MessageRaw::new();
    raw.as_mut_slice()
        .get_mut(..frame.len())?
        .copy_from_slice(frame);
    if !raw.has_valid_crc::<MavMessage>() {
        return None;
    }
    let system_id = u8::try_from(raw.system_id()).ok()?;
    if raw.message_id() == COMMAND_LONG_ID {
        let mut payload = [0u8; COMMAND_LONG_LEN];
        let given = raw.payload();
        payload.get_mut(..given.len())?.copy_from_slice(given);
        let mut params = [0f32; 7];
        for (i, param) in params.iter_mut().enumerate() {
            *param = f32::from_le_bytes(payload[4 * i..4 * i + 4].try_into().ok()?);
        }
        let command = RawCommand {
            command: u16::from_le_bytes([payload[28], payload[29]]),
            params,
            target_system: payload[30],
            target_component: payload[31],
        };
        return Some((system_id, raw.component_id(), Incoming::Command(command)));
    }
    if let Some((target, message)) = missions::parse(raw.message_id(), raw.payload()) {
        return Some((
            system_id,
            raw.component_id(),
            Incoming::Mission(target, message),
        ));
    }
    let message = MavMessage::parse(MavlinkVersion::V2, raw.message_id(), raw.payload()).ok()?;
    Some((
        system_id,
        raw.component_id(),
        Incoming::Message(Box::new(message)),
    ))
}
