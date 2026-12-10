use std::time::Duration;

use crate::RxStats;
use crate::dialect::MavCmd;
use crate::flight::{FlightCommand, FlightState};
use crate::services::logs::LogsState;
use crate::services::messages::MessageStore;
use crate::services::missions::{MissionPoint, MissionsState};
use crate::services::params::{ParamTable, ParamValue};
use crate::services::texts::TextLog;
use crate::tlog::{LogSink, LogState, SessionLogState};

#[derive(Debug, Clone, Default, PartialEq)]
pub struct VehicleState {
    pub link: LinkState,
    pub messages: MessageStore,
    pub params: ParamTable,
    pub texts: TextLog,
    pub log: LogState,
    pub session_log: SessionLogState,
    pub logs: LogsState,
    pub missions: MissionsState,
    pub command: Option<CommandRecord>,
    pub calibration: UnsavedCalibration,
    pub flight: FlightState,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct UnsavedCalibration {
    pub gyro: bool,
    pub accel: bool,
    pub compass: bool,
    pub lost_at_reboot: bool,
}

impl UnsavedCalibration {
    pub fn any(&self) -> bool {
        self.gyro || self.accel || self.compass
    }

    pub fn offsets(gyro: bool, accel: bool, compass: bool) -> Vec<&'static str> {
        let mut names = Vec::new();
        if gyro {
            names.extend([
                "IMU1_GYR_OFFX",
                "IMU1_GYR_OFFY",
                "IMU1_GYR_OFFZ",
                "IMU2_GYR_OFFX",
                "IMU2_GYR_OFFY",
                "IMU2_GYR_OFFZ",
            ]);
        }
        if accel {
            names.extend([
                "IMU1_ACC_OFFX",
                "IMU1_ACC_OFFY",
                "IMU1_ACC_OFFZ",
                "IMU2_ACC_OFFX",
                "IMU2_ACC_OFFY",
                "IMU2_ACC_OFFZ",
            ]);
        }
        if compass {
            names.extend(["MAG_OFFX", "MAG_OFFY", "MAG_OFFZ"]);
        }
        names
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CommandStatus {
    Waiting,
    InProgress { percent: Option<u8> },
    Finished { text: &'static str, accepted: bool },
    NoAnswer,
    NoResult,
    Refused(String),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CancelStatus {
    Waiting,
    Answered(&'static str),
    NoAnswer,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RefusedCommand {
    pub command: u32,
    pub count: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CommandRecord {
    pub command: u32,
    pub name: Option<String>,
    pub params_meas: [f32; 7],
    pub status: CommandStatus,
    pub sends: u8,
    pub started: Duration,
    pub ended: Option<Duration>,
    pub refused: Option<RefusedCommand>,
    pub cancel: Option<CancelStatus>,
}

impl CommandRecord {
    pub fn outstanding(&self) -> bool {
        matches!(
            self.status,
            CommandStatus::Waiting | CommandStatus::InProgress { .. }
        )
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum LinkStatus {
    #[default]
    Connecting,
    Connected,
    Lost,
    Closed(String),
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinkState {
    pub status: LinkStatus,
    pub vehicle: Option<VehicleId>,
    pub last_heartbeat: Option<Duration>,
    pub rx: RxStats,
    pub tx_frames: u64,
    pub refused: Option<Refused>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Refused {
    pub command: &'static str,
    pub count: u64,
}

impl Refused {
    pub const TEXT: &'static str = "refused: this link is operate-only";
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    Operate,
    Configure,
}

impl Access {
    pub fn allows(self, needed: Access) -> bool {
        match (self, needed) {
            (Access::Configure, _) | (Access::Operate, Access::Operate) => true,
            (Access::Operate, Access::Configure) => false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VehicleId {
    pub system_id: u8,
    pub component_id: u8,
    pub mav_type: String,
    pub autopilot: String,
}

#[derive(Debug)]
pub enum Command {
    RefreshParams,
    SetParam {
        name: String,
        value: ParamValue,
    },
    StartLog {
        sink: LogSink,
        label: String,
    },
    StopLog,
    StartSessionLog {
        sink: LogSink,
        label: String,
    },
    StopSessionLog,
    SendCommand {
        command: MavCmd,
        params_meas: [f32; 7],
    },
    ListLogs,
    DownloadLog {
        number: u16,
        size: u32,
        sink: LogSink,
    },
    DownloadLogFast {
        number: u16,
        size: u32,
        sink: LogSink,
    },
    CancelLogDownload,
    UploadMission {
        items: Vec<MissionPoint>,
        return_height_m: f32,
    },
    DownloadMission,
    ClearMission,
    Flight(FlightCommand),
}

impl Command {
    pub fn access(&self) -> Access {
        match self {
            Command::RefreshParams => Access::Operate,
            Command::SetParam { .. } => Access::Configure,
            Command::StartLog { .. } => Access::Operate,
            Command::StopLog => Access::Operate,
            Command::StartSessionLog { .. } => Access::Operate,
            Command::StopSessionLog => Access::Operate,
            Command::SendCommand { .. } => Access::Configure,
            Command::ListLogs => Access::Configure,
            Command::DownloadLog { .. } => Access::Configure,
            Command::DownloadLogFast { .. } => Access::Configure,
            Command::CancelLogDownload => Access::Configure,
            Command::UploadMission { .. } => Access::Operate,
            Command::DownloadMission => Access::Operate,
            Command::ClearMission => Access::Operate,
            Command::Flight(_) => Access::Operate,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Command::RefreshParams => "RefreshParams",
            Command::SetParam { .. } => "SetParam",
            Command::StartLog { .. } => "StartLog",
            Command::StopLog => "StopLog",
            Command::StartSessionLog { .. } => "StartSessionLog",
            Command::StopSessionLog => "StopSessionLog",
            Command::SendCommand { .. } => "SendCommand",
            Command::ListLogs => "ListLogs",
            Command::DownloadLog { .. } => "DownloadLog",
            Command::DownloadLogFast { .. } => "DownloadLogFast",
            Command::CancelLogDownload => "CancelLogDownload",
            Command::UploadMission { .. } => "UploadMission",
            Command::DownloadMission => "DownloadMission",
            Command::ClearMission => "ClearMission",
            Command::Flight(_) => "Flight",
        }
    }
}
