use std::time::Duration;

use crate::dialect::{MavCmd, MavResult};

const HOLD: u32 = 3;
const LAND: u32 = 6;
const CUSTOM_MODE_ENABLED: f32 = 1.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightCommand {
    Start,
    Pause,
    Abort,
    Land,
    Return,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WireCommand {
    pub command: MavCmd,
    pub params_meas: [f32; 7],
}

impl FlightCommand {
    pub const ALL: [FlightCommand; 5] = [
        FlightCommand::Start,
        FlightCommand::Pause,
        FlightCommand::Abort,
        FlightCommand::Land,
        FlightCommand::Return,
    ];

    pub fn label(self) -> &'static str {
        match self {
            FlightCommand::Start => "Start",
            FlightCommand::Pause => "Pause",
            FlightCommand::Abort => "Abort",
            FlightCommand::Land => "Land",
            FlightCommand::Return => "Return",
        }
    }

    pub fn wire(self) -> WireCommand {
        let mode = |custom: f32| [CUSTOM_MODE_ENABLED, custom, 0.0, 0.0, 0.0, 0.0, 0.0];
        let (command, params_meas) = match self {
            FlightCommand::Start => (MavCmd::MAV_CMD_MISSION_START, [0.0; 7]),
            FlightCommand::Pause => (MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, [0.0; 7]),
            FlightCommand::Abort => (MavCmd::MAV_CMD_DO_SET_MODE, mode(HOLD as f32)),
            FlightCommand::Land => (MavCmd::MAV_CMD_DO_SET_MODE, mode(LAND as f32)),
            FlightCommand::Return => (MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7]),
        };
        WireCommand {
            command,
            params_meas,
        }
    }

    pub fn from_wire(command: MavCmd, params_meas: &[f32; 7]) -> Option<FlightCommand> {
        FlightCommand::ALL.into_iter().find(|f| {
            f.wire()
                == WireCommand {
                    command,
                    params_meas: *params_meas,
                }
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightOutcome {
    Accepted,
    Denied { code: i32 },
    Other(&'static str),
    NoAnswer,
    NotSent,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlightResult {
    pub command: FlightCommand,
    pub outcome: FlightOutcome,
}

impl FlightResult {
    pub fn reason(&self) -> Option<String> {
        match self.outcome {
            FlightOutcome::Accepted | FlightOutcome::NoAnswer => None,
            FlightOutcome::Denied { code: 15 } if self.command == FlightCommand::Abort => {
                Some(format!("{}: the landing continues", deny_text(15)))
            }
            FlightOutcome::Denied { code } => Some(deny_text(code)),
            FlightOutcome::Other(text) => Some(text.to_string()),
            FlightOutcome::NotSent => Some("the vehicle is not connected".to_string()),
        }
    }

    pub fn error(&self) -> Option<String> {
        let button = self.command.label();
        match self.outcome {
            FlightOutcome::Accepted => None,
            FlightOutcome::Denied { code: 15 } if self.command == FlightCommand::Abort => Some(
                format!("{}: the landing continues: {button} refused", deny_text(15)),
            ),
            FlightOutcome::Denied { code } => {
                Some(format!("{}: {button} refused", deny_text(code)))
            }
            FlightOutcome::Other(text) => Some(format!("{button} not accepted: {text}")),
            FlightOutcome::NoAnswer => Some(format!("{button}: no answer from the vehicle")),
            FlightOutcome::NotSent => Some(format!("{button}: the vehicle is not connected")),
        }
    }
}

pub fn outcome_of(result: MavResult, result_param2: i32, text: &'static str) -> FlightOutcome {
    match result {
        MavResult::MAV_RESULT_ACCEPTED => FlightOutcome::Accepted,
        MavResult::MAV_RESULT_DENIED => FlightOutcome::Denied {
            code: result_param2,
        },
        _ => FlightOutcome::Other(text),
    }
}

pub fn deny_text(code: i32) -> String {
    match code {
        0 => "Refused, no reason given",
        1 => "Not on the radio link: connect through the transmitter's WiFi backpack",
        3 => "Flying on the CRSF model: missions need the MAVLink model",
        4 => "The vehicle is not in a state that takes this command",
        5 => {
            "The vehicle does not hear this station on the radio link: check the link and try again"
        }
        6 => "No waypoints are stored on the vehicle: upload a mission first",
        7 => "A stored height is outside the height limits in force: upload the mission again",
        8 => "The vehicle has no home point: it is set at arming, before take-off",
        9 => "The vehicle is more than 1 km from the take-off point",
        10 => "The distance to a waypoint is unknown: the vehicle has no valid position",
        11 => "A waypoint is more than 1 km from the take-off point",
        12 => "The vehicle's heading is not OK: wait for it to settle",
        13 => "The vehicle has lost its position estimate",
        14 => "The battery is not OK",
        15 => "The arm switch is OFF",
        16 => "The mode switch is not in Position",
        17 => "The battery is critical",
        18 => "The link to this station was lost for more than 10 s",
        19 => "The mission switch (channel 8) is not confirmed ON: no live stick report with it ON",
        other => return format!("Refused, reason not known (code {other})"),
    }
    .to_string()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightMode {
    NotReported,
    Pilot,
    Takeover,
    Hold,
    Auto,
    Return,
    Land,
    Stop,
    Blind,
    Unknown(u32),
}

impl FlightMode {
    pub fn from_code(code: u32) -> FlightMode {
        match code {
            0 => FlightMode::NotReported,
            1 => FlightMode::Pilot,
            2 => FlightMode::Takeover,
            3 => FlightMode::Hold,
            4 => FlightMode::Auto,
            5 => FlightMode::Return,
            6 => FlightMode::Land,
            7 => FlightMode::Stop,
            8 => FlightMode::Blind,
            other => FlightMode::Unknown(other),
        }
    }

    pub fn hands_off(self) -> bool {
        matches!(
            self,
            FlightMode::Hold
                | FlightMode::Auto
                | FlightMode::Return
                | FlightMode::Land
                | FlightMode::Blind
        )
    }

    pub fn text(self) -> String {
        match self {
            FlightMode::NotReported => "Mode not reported by the vehicle".to_string(),
            FlightMode::Pilot => "Pilot flying (radio control)".to_string(),
            FlightMode::Takeover => {
                "Take-over: holding, control locked until the switches are set".to_string()
            }
            FlightMode::Hold => "Holding position".to_string(),
            FlightMode::Auto => "Flying the stored mission".to_string(),
            FlightMode::Return => "Returning to the take-off point".to_string(),
            FlightMode::Land => "Landing".to_string(),
            FlightMode::Stop => "Stopped (disarmed)".to_string(),
            FlightMode::Blind => "Descending level, no height estimate".to_string(),
            FlightMode::Unknown(code) => format!("Unknown mode ({code})"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Home {
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub alt_mm: i32,
}

impl Home {
    pub fn lat_deg(&self) -> f64 {
        f64::from(self.lat_e7) / 1e7
    }

    pub fn lon_deg(&self) -> f64 {
        f64::from(self.lon_e7) / 1e7
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FlightState {
    pub mode_code: Option<u32>,
    pub home: Option<Home>,
    pub last: Option<FlightResult>,
    pub pending: Option<FlightCommand>,
    pub sent: Option<Duration>,
    pub answered: Option<Duration>,
}

impl FlightState {
    pub fn heartbeat(&mut self, custom_mode: u32) {
        self.mode_code = Some(custom_mode);
        if custom_mode == 7 || custom_mode == 0 {
            self.home = None;
        }
    }

    pub fn begin(&mut self, command: FlightCommand, now: Duration) {
        self.last = None;
        self.pending = Some(command);
        self.sent = Some(now);
        self.answered = None;
    }

    pub fn finish(&mut self, result: FlightResult, now: Duration) {
        self.last = Some(result);
        self.pending = None;
        self.answered = Some(now);
    }
}

#[cfg(test)]
#[path = "flight_tests.rs"]
mod tests;
