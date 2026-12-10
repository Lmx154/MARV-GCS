use crate::Vec3;
use crate::accept::{self, Accepted, Refusal};
use crate::collect::Collector;
use crate::fit;
use crate::pose::Pose;
use crate::turn::{Ring, SECTORS, TurnTracker};
use crate::undo::{Calibration, INVALID_MATRIX_MESSAGE};
use crate::wmm::{self, Field, WmmError};

pub const POSE_TIMEOUT_S: f64 = 90.0;
pub const GPS_MIN_FIX_TYPE: u8 = 2;
pub const GPS_MAX_AGE_S: f64 = 100.0;

pub const NO_POSITION_MESSAGE: &str =
    "Needs a GPS position to know the Earth's field here; take the vehicle outside";

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gps {
    pub fix_type: u8,
    pub age_s: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub height_m: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StartRefusal {
    InvalidMatrix,
    NoPosition,
    Model(WmmError),
}

impl StartRefusal {
    pub fn message(&self) -> String {
        match self {
            StartRefusal::InvalidMatrix => INVALID_MATRIX_MESSAGE.to_string(),
            StartRefusal::NoPosition => NO_POSITION_MESSAGE.to_string(),
            StartRefusal::Model(e) => format!("The Earth's field model cannot be used: {e}"),
        }
    }
}

impl std::fmt::Display for StartRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message())
    }
}

impl std::error::Error for StartRefusal {}

#[derive(Clone, Debug, PartialEq)]
pub enum Ending {
    Refused(Refusal),
    TimedOut(Pose),
    ParamChanged(String),
    Armed,
    Cancelled,
}

impl Ending {
    pub fn message(&self) -> String {
        match self {
            Ending::Refused(r) => r.message(),
            Ending::TimedOut(p) => format!("Timed out waiting for {p}: start again"),
            Ending::ParamChanged(name) => {
                format!("{name} changed during the calibration: stopped, start again")
            }
            Ending::Armed => "The vehicle was armed: calibration stopped".to_string(),
            Ending::Cancelled => "Calibration cancelled".to_string(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParamValue {
    F32 { value_meas: f32 },
    I32(i32),
}

impl ParamValue {
    pub fn as_f32_meas(self) -> f32 {
        match self {
            ParamValue::F32 { value_meas: v } => v,
            ParamValue::I32(v) => v as f32,
        }
    }
}

pub const CAL_TYPE_NONE: i32 = 0;
pub const CAL_TYPE_GUIDED: i32 = 2;

pub const WATCHED_PARAMS: [&str; 9] = [
    "MAG_OFFX",
    "MAG_OFFY",
    "MAG_OFFZ",
    "MAG_DIAGX",
    "MAG_DIAGY",
    "MAG_DIAGZ",
    "MAG_ODIAGXY",
    "MAG_ODIAGXZ",
    "MAG_ODIAGYZ",
];

pub type Write = (&'static str, ParamValue);

pub fn write_plan(accepted: &Accepted) -> Vec<Write> {
    let c = &accepted.calibration;
    let f = |v: f64| ParamValue::F32 {
        value_meas: v as f32,
    };
    vec![
        ("MAG_CAL_TYPE", ParamValue::I32(CAL_TYPE_NONE)),
        ("MAG_OFFX", f(c.offsets_ut[0])),
        ("MAG_OFFY", f(c.offsets_ut[1])),
        ("MAG_OFFZ", f(c.offsets_ut[2])),
        ("MAG_DIAGX", f(c.diag_ratio[0])),
        ("MAG_DIAGY", f(c.diag_ratio[1])),
        ("MAG_DIAGZ", f(c.diag_ratio[2])),
        ("MAG_ODIAGXY", f(c.offdiag_ratio[0])),
        ("MAG_ODIAGXZ", f(c.offdiag_ratio[1])),
        ("MAG_ODIAGYZ", f(c.offdiag_ratio[2])),
        ("MAG_FLD_UT", f(accepted.field_ut)),
        ("MAG_FLD_INC", f(accepted.inclination_deg)),
        ("MAG_CAL_TYPE", ParamValue::I32(CAL_TYPE_GUIDED)),
    ]
}

pub fn verify_read_back(plan: &[Write], read_back_meas: &[(&str, f32)]) -> Result<(), String> {
    for (i, &(name, value)) in plan.iter().enumerate() {
        if plan[i + 1..].iter().any(|&(n, _)| n == name) {
            continue;
        }
        let want = value.as_f32_meas();
        match read_back_meas.iter().find(|&&(n, _)| n == name) {
            None => return Err(format!("{name} was not read back")),
            Some(&(_, got)) if got != want => {
                return Err(format!("{name} reads back {got}, written {want}"));
            }
            Some(_) => {}
        }
    }
    Ok(())
}

#[derive(Clone, Debug, PartialEq)]
pub struct Success {
    pub accepted: Accepted,
    pub plan: Vec<Write>,
    pub samples: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Outcome {
    Running,
    Accepted(Box<Success>),
    Ended(Ending),
}

impl Outcome {
    pub fn message(&self) -> Option<String> {
        match self {
            Outcome::Running => None,
            Outcome::Accepted(_) => Some(accept::ACCEPTED_MESSAGE.to_string()),
            Outcome::Ended(e) => Some(e.message()),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PoseStatus {
    pub pose: Pose,
    pub visited: [bool; SECTORS],
    pub visited_count: usize,
    pub complete: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    pub recognised: Option<Pose>,
    pub target: Option<Pose>,
    pub poses: [PoseStatus; 6],
    pub seconds_left_s: f64,
    pub samples_kept: usize,
    pub instruction: String,
}

#[derive(Clone, Debug)]
pub struct Session {
    model: Field,
    tracker: TurnTracker,
    collector: Collector,
    clock: f64,
    deadline_from: f64,
    recognised: Option<Pose>,
    outcome: Outcome,
}

impl Session {
    pub fn start(
        calibration: Calibration,
        gps: Option<Gps>,
        decimal_year_meas: f64,
        now_s: f64,
    ) -> Result<Session, StartRefusal> {
        let undo = calibration
            .undo()
            .map_err(|_| StartRefusal::InvalidMatrix)?;
        let gps = gps
            .filter(|g| {
                g.fix_type >= GPS_MIN_FIX_TYPE && g.age_s.is_finite() && g.age_s < GPS_MAX_AGE_S
            })
            .ok_or(StartRefusal::NoPosition)?;
        let model = wmm::field(gps.lat_deg, gps.lon_deg, gps.height_m, decimal_year_meas)
            .map_err(StartRefusal::Model)?;
        Ok(Session {
            collector: Collector::new(undo, model.intensity_ut),
            model,
            tracker: TurnTracker::new(),
            clock: now_s,
            deadline_from: now_s,
            recognised: None,
            outcome: Outcome::Running,
        })
    }

    pub fn outcome(&self) -> &Outcome {
        &self.outcome
    }

    pub fn is_running(&self) -> bool {
        self.outcome == Outcome::Running
    }

    pub fn model(&self) -> &Field {
        &self.model
    }

    pub fn sample(
        &mut self,
        time_usec: u64,
        accel_mps2: [f32; 3],
        gyro_rads: [f32; 3],
        mag_meas: [f32; 3],
    ) -> &Outcome {
        if !self.is_running() {
            return &self.outcome;
        }
        let a = accel_mps2.map(f64::from);
        let g = gyro_rads.map(f64::from);
        let update = self.tracker.update(time_usec, a, g);
        self.recognised = update.pose;
        if update.pose.is_some() {
            let norm = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            let down: Vec3 = [-a[0] / norm, -a[1] / norm, -a[2] / norm];
            self.collector.offer(mag_meas, down);
        }
        if update.completed.is_some() {
            self.deadline_from = self.clock;
            if self.tracker.all_complete() {
                self.finish();
            }
        }
        &self.outcome
    }

    pub fn param_changed(&mut self, name: &str) -> &Outcome {
        if self.is_running() && WATCHED_PARAMS.contains(&name) {
            self.outcome = Outcome::Ended(Ending::ParamChanged(name.to_string()));
        }
        &self.outcome
    }

    pub fn armed(&mut self) -> &Outcome {
        self.end(Ending::Armed)
    }

    pub fn cancel(&mut self) -> &Outcome {
        self.end(Ending::Cancelled)
    }

    pub fn tick(&mut self, now_s: f64) -> &Outcome {
        if !self.is_running() {
            return &self.outcome;
        }
        self.clock = now_s;
        if now_s - self.deadline_from >= POSE_TIMEOUT_S
            && let Some(pose) = self.target()
        {
            self.outcome = Outcome::Ended(Ending::TimedOut(pose));
        }
        &self.outcome
    }

    pub fn status(&self, now_s: f64) -> Status {
        let poses = Pose::ALL.map(|pose| {
            let ring: &Ring = self.tracker.ring(pose);
            PoseStatus {
                pose,
                visited: std::array::from_fn(|i| ring.is_visited(i)),
                visited_count: ring.visited_count(),
                complete: ring.is_complete(),
            }
        });
        let running = self.is_running();
        let target = if running { self.target() } else { None };
        let instruction = match (&self.outcome, self.recognised, target) {
            (Outcome::Running, None, _) => "hold it as shown".to_string(),
            (Outcome::Running, Some(p), _) if !self.tracker.is_complete(p) => {
                "turn it slowly once round about the vertical".to_string()
            }
            (Outcome::Running, Some(_), Some(next)) => {
                format!("this one is done: put it {next}")
            }
            (outcome, _, _) => outcome.message().unwrap_or_default(),
        };
        Status {
            recognised: self.recognised,
            target,
            poses,
            seconds_left_s: if running {
                (POSE_TIMEOUT_S - (now_s - self.deadline_from)).clamp(0.0, POSE_TIMEOUT_S)
            } else {
                0.0
            },
            samples_kept: self.collector.len(),
            instruction,
        }
    }

    fn target(&self) -> Option<Pose> {
        match self.recognised {
            Some(p) if !self.tracker.is_complete(p) => Some(p),
            _ => self.tracker.incomplete().first().copied(),
        }
    }

    fn end(&mut self, ending: Ending) -> &Outcome {
        if self.is_running() {
            self.outcome = Outcome::Ended(ending);
        }
        &self.outcome
    }

    fn finish(&mut self) {
        let raw = self.collector.raws_ut();
        let down = self.collector.downs_norm();
        let fit = fit::fit(&raw, self.model.intensity_ut);
        let result = accept::accept(&accept::Inputs {
            incomplete_poses: &[],
            fit: &fit,
            samples_ut: &raw,
            down_norm: &down,
            model: &self.model,
            inclination_tolerance_deg: accept::INCLINATION_TOLERANCE_DEG,
        });
        self.outcome = match result {
            Ok(accepted) => Outcome::Accepted(Box::new(Success {
                plan: write_plan(&accepted),
                accepted,
                samples: raw.len(),
            })),
            Err(refusal) => Outcome::Ended(Ending::Refused(refusal)),
        };
    }
}
