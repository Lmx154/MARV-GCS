use std::collections::VecDeque;
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime};

mod controller;
mod estimator;
pub mod live;
mod parse;
mod process;

pub use controller::{
    CONTROLLERS, Controller, FALLBACK_TEXT, LAB_WITH_ESTIMATOR, build_features, combination_error,
    feature_string,
};
pub use estimator::{
    Availability, ESTIMATORS, Estimator, Identity, Verdict, feature_text, parse_identity, verdict,
};
pub use parse::{
    EnvReport, Health, Line, Status, Summary, card_mass_kg_meas, classify, delay_health,
    hover_learned_n, hover_notice, ms, rate_health,
};
pub use process::{Polled, Proc, STOP_GRACE, Spec, Wake};

pub const LOG_LINES: usize = 500;
pub const FLASH_TIMEOUT_S: u32 = 70;
pub const FLASH_TYPICAL_S: f64 = 35.0;
pub const SEND_EVERY: Duration = Duration::from_millis(50);
pub const BY_ID: &str = "/dev/serial/by-id";
pub const GRAVITY_MPS2: f64 = 9.80665;
pub const PAYLOAD_MIN_KG_MEAS: f64 = -0.3;
pub const PAYLOAD_MAX_KG_MEAS: f64 = 0.8;
pub const THRUST_GAIN_MIN_RATIO: f64 = 0.5;
pub const THRUST_GAIN_MAX_RATIO: f64 = 1.5;
pub const WIND_MIN_MPS: f64 = 0.0;
pub const WIND_MAX_MPS: f64 = 15.0;
pub const GUST_MIN_MPS: f64 = 0.0;
pub const GUST_MAX_MPS: f64 = 5.0;
pub const MAX_LEVEL_COUNT: f64 = 2000.0;
const BOARD_NAME: &str = "MARV_V2";
const SCAN_EVERY: Duration = Duration::from_secs(1);
const LINK_RETRY: Duration = Duration::from_secs(3);
const FLASH_LOG_CHECK: Duration = Duration::from_secs(1);
const FLASH_LOG_READ: u64 = 1 << 20;
const GZ_VERSION: &str = "8.15.0";
pub const CENTER_THROTTLE_NORM: f32 = 0.5;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Paths {
    pub firmware: String,
    pub sim: String,
}

impl Paths {
    pub fn defaults(home: Option<&str>) -> Paths {
        let under = |name: &str| match home {
            Some(home) if !home.is_empty() => format!("{home}/Documents/{name}"),
            _ => format!("Documents/{name}"),
        };
        Paths {
            firmware: under("MARV-V2-firmware"),
            sim: under("MARV-sim"),
        }
    }

    pub fn firmware_dir(&self, home: Option<&str>) -> PathBuf {
        expand(&self.firmware, home)
    }

    pub fn sim_dir(&self, home: Option<&str>) -> PathBuf {
        expand(&self.sim, home)
    }

    fn to_text(&self) -> String {
        format!("firmware={}\nsim={}\n", self.firmware, self.sim)
    }

    fn from_text(text: &str, defaults: Paths) -> Paths {
        let mut paths = defaults;
        for line in text.lines() {
            match line.split_once('=') {
                Some(("firmware", value)) if !value.trim().is_empty() => {
                    paths.firmware = value.trim().to_string();
                }
                Some(("sim", value)) if !value.trim().is_empty() => {
                    paths.sim = value.trim().to_string();
                }
                _ => {}
            }
        }
        paths
    }
}

pub fn expand(text: &str, home: Option<&str>) -> PathBuf {
    let text = text.trim();
    match (text.strip_prefix("~/"), home) {
        (Some(rest), Some(home)) if !home.is_empty() => Path::new(home).join(rest),
        _ => PathBuf::from(text),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Store {
    path: PathBuf,
}

impl Store {
    pub fn new(path: PathBuf) -> Store {
        Store { path }
    }

    pub fn config_file(xdg_config_home: Option<&str>, home: Option<&str>) -> Option<PathBuf> {
        let absolute =
            |value: Option<&str>| value.map(PathBuf::from).filter(|path| path.is_absolute());
        let base =
            absolute(xdg_config_home).or_else(|| absolute(home).map(|h| h.join(".config")))?;
        Some(base.join("marv-gcs").join("development.txt"))
    }

    pub fn environment() -> Option<Store> {
        Store::config_file(
            std::env::var("XDG_CONFIG_HOME").ok().as_deref(),
            std::env::var("HOME").ok().as_deref(),
        )
        .map(Store::new)
    }

    pub fn load(&self, defaults: Paths) -> Paths {
        match fs::read_to_string(&self.path) {
            Ok(text) => Paths::from_text(&text, defaults),
            Err(_) => defaults,
        }
    }

    pub fn save(&self, paths: &Paths) -> Result<(), String> {
        let fail = |e: &dyn std::fmt::Display| format!("cannot save {}: {e}", self.path.display());
        if let Some(dir) = self.path.parent() {
            fs::create_dir_all(dir).map_err(|e| fail(&e))?;
        }
        fs::write(&self.path, paths.to_text()).map_err(|e| fail(&e))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Image {
    Absent,
    Flight,
    Hil,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Board {
    pub image: Image,
    pub mavlink: Option<String>,
}

impl Board {
    pub fn from_names<'a>(dir: &Path, names: impl IntoIterator<Item = &'a str>) -> Board {
        let mut mavlink = None;
        let mut hil = false;
        for name in names.into_iter().filter(|name| name.contains(BOARD_NAME)) {
            if name.ends_with("-if00") {
                mavlink = Some(dir.join(name).display().to_string());
            } else if name.ends_with("-if02") {
                hil = true;
            }
        }
        let image = match (&mavlink, hil) {
            (_, true) => Image::Hil,
            (Some(_), false) => Image::Flight,
            (None, false) => Image::Absent,
        };
        Board { image, mavlink }
    }

    pub fn scan(dir: &Path) -> Board {
        let names: Vec<String> = fs::read_dir(dir)
            .map(|entries| {
                entries
                    .filter_map(Result::ok)
                    .filter_map(|entry| entry.file_name().into_string().ok())
                    .collect()
            })
            .unwrap_or_default();
        Board::from_names(dir, names.iter().map(String::as_str))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Env {
    pub payload_kg_meas: f64,
    pub thrust_gain_ratio: f64,
    pub wind_mps: f64,
    pub wind_from_deg: f64,
    pub gust_mps: f64,
}

impl Default for Env {
    fn default() -> Self {
        Env {
            payload_kg_meas: 0.0,
            thrust_gain_ratio: 1.0,
            wind_mps: 0.0,
            wind_from_deg: 0.0,
            gust_mps: 0.0,
        }
    }
}

fn within(value: f64, (low, high): (f64, f64), fallback: f64) -> f64 {
    if value.is_finite() {
        value.clamp(low, high)
    } else {
        fallback
    }
}

impl Env {
    pub fn clamped(self) -> Env {
        Env {
            payload_kg_meas: within(
                self.payload_kg_meas,
                (PAYLOAD_MIN_KG_MEAS, PAYLOAD_MAX_KG_MEAS),
                0.0,
            ),
            thrust_gain_ratio: within(
                self.thrust_gain_ratio,
                (THRUST_GAIN_MIN_RATIO, THRUST_GAIN_MAX_RATIO),
                1.0,
            ),
            wind_mps: within(self.wind_mps, (WIND_MIN_MPS, WIND_MAX_MPS), 0.0),
            wind_from_deg: within(self.wind_from_deg, (0.0, 360.0), 0.0),
            gust_mps: within(self.gust_mps, (GUST_MIN_MPS, GUST_MAX_MPS), 0.0),
        }
    }

    pub fn args(&self) -> Vec<String> {
        let env = self.clamped();
        vec![
            "--payload-kg".to_string(),
            format!("{:.3}", env.payload_kg_meas),
            "--thrust-gain".to_string(),
            format!("{:.2}", env.thrust_gain_ratio),
            "--wind-mps".to_string(),
            format!("{:.1}", env.wind_mps),
            "--wind-from-deg".to_string(),
            format!("{:.0}", env.wind_from_deg),
            "--gust-mps".to_string(),
            format!("{:.1}", env.gust_mps),
        ]
    }

    pub fn lines(&self) -> [String; 3] {
        let env = self.clamped();
        [
            format!("payload {:.3}", env.payload_kg_meas),
            format!("thrust {:.2}", env.thrust_gain_ratio),
            format!(
                "wind {:.1} {:.0} {:.1}",
                env.wind_mps, env.wind_from_deg, env.gust_mps
            ),
        ]
    }

    pub fn total_kg_meas(&self, card_kg_meas: f64) -> f64 {
        card_kg_meas + self.clamped().payload_kg_meas
    }

    pub fn matches(&self, report: &EnvReport) -> bool {
        let env = self.clamped();
        (env.payload_kg_meas - report.payload_kg_meas).abs() < 0.0006
            && (env.thrust_gain_ratio - report.thrust_gain_ratio).abs() < 0.006
            && (env.wind_mps - report.wind_mps).abs() < 0.06
            && (env.wind_from_deg.round() - report.wind_from_deg).abs() < 0.6
            && (env.gust_mps - report.gust_mps).abs() < 0.06
    }
}

pub fn compass_word(from_deg: f64) -> &'static str {
    const WORDS: [&str; 8] = [
        "north",
        "north-east",
        "east",
        "south-east",
        "south",
        "south-west",
        "west",
        "north-west",
    ];
    let sector = (from_deg.rem_euclid(360.0) / 45.0).round() as usize % 8;
    WORDS.get(sector).copied().unwrap_or("north")
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Preset {
    pub name: &'static str,
    pub tip: &'static str,
    pub total_kg_meas: Option<f64>,
    pub thrust_gain_ratio: f64,
}

pub const PRESETS: [Preset; 4] = [
    Preset {
        name: "Stock",
        tip: "The vehicle exactly as the card describes it: no payload, new propellers.",
        total_kg_meas: None,
        thrust_gain_ratio: 1.0,
    },
    Preset {
        name: "Light 992 g",
        tip: "The light rig that flies today: 992 g in all, 78 g over the card.",
        total_kg_meas: Some(0.992),
        thrust_gain_ratio: 1.0,
    },
    Preset {
        name: "Heavy rig 1518 g",
        tip: "The planned heavy rig: lidar deck, Raspberry Pi 5 and the 5000 mAh pack, 1518 g in all.",
        total_kg_meas: Some(1.518),
        thrust_gain_ratio: 1.0,
    },
    Preset {
        name: "Props worn 0.85",
        tip: "Stock mass with worn or chipped propellers: every motor gives 85 % of its new thrust.",
        total_kg_meas: None,
        thrust_gain_ratio: 0.85,
    },
];

impl Preset {
    pub fn apply(&self, env: &mut Env, card_kg_meas: Option<f64>) {
        env.payload_kg_meas = match (self.total_kg_meas, card_kg_meas) {
            (Some(total), Some(card)) => within(
                total - card,
                (PAYLOAD_MIN_KG_MEAS, PAYLOAD_MAX_KG_MEAS),
                0.0,
            ),
            _ => 0.0,
        };
        env.thrust_gain_ratio = self.thrust_gain_ratio;
    }

    pub fn selected(&self, env: &Env, card_kg_meas: Option<f64>) -> bool {
        let mut preset = *env;
        self.apply(&mut preset, card_kg_meas);
        (preset.payload_kg_meas - env.payload_kg_meas).abs() < 0.0006
            && (preset.thrust_gain_ratio - env.thrust_gain_ratio).abs() < 0.006
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    Sticks,
    Transmitter,
}

impl Control {
    pub fn rc_arg(self) -> &'static str {
        match self {
            Control::Sticks => "virtual",
            Control::Transmitter => "none",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Run {
    Fly,
    Test(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkSeen {
    NoSession,
    Closed,
    Open,
}

pub fn flash_spec(firmware: &Path, features: &[String]) -> Spec {
    Spec {
        program: firmware.join("tools").join("run.sh").display().to_string(),
        args: vec![FLASH_TIMEOUT_S.to_string()],
        cwd: firmware.to_path_buf(),
        env: if features.is_empty() {
            Vec::new()
        } else {
            vec![("FEATURES".to_string(), feature_text(features))]
        },
    }
}

pub fn gazebo_specs(sim: &Path) -> [Spec; 2] {
    let gz = sim.join("gz");
    [
        Spec {
            program: "gz".to_string(),
            args: vec![
                "sim".to_string(),
                "-r".to_string(),
                "--force-version".to_string(),
                GZ_VERSION.to_string(),
                gz.join("world.sdf").display().to_string(),
            ],
            cwd: sim.to_path_buf(),
            env: vec![("GZ_SIM_RESOURCE_PATH".to_string(), gz.display().to_string())],
        },
        Spec {
            program: "python3".to_string(),
            args: vec![gz.join("pose_bridge.py").display().to_string()],
            cwd: sim.to_path_buf(),
            env: Vec::new(),
        },
    ]
}

pub fn hil_spec(sim: &Path, control: Control, script: Option<&str>, env: &Env) -> Spec {
    let mut args = vec!["--rc".to_string(), control.rc_arg().to_string()];
    if control == Control::Sticks
        && let Some(script) = script
    {
        args.push("--script".to_string());
        args.push(sim.join("hil").join(script).display().to_string());
    }
    args.extend(env.args());
    Spec {
        program: sim
            .join("target")
            .join("release")
            .join("marv-hil")
            .display()
            .to_string(),
        args,
        cwd: sim.to_path_buf(),
        env: Vec::new(),
    }
}

pub fn list_scripts(sim: &Path) -> Vec<String> {
    let Ok(entries) = fs::read_dir(sim.join("hil")) else {
        return Vec::new();
    };
    let mut names: Vec<String> = entries
        .filter_map(Result::ok)
        .filter(|entry| entry.path().extension().is_some_and(|e| e == "txt"))
        .filter_map(|entry| entry.file_name().into_string().ok())
        .collect();
    names.sort();
    names
}

#[derive(Debug, Clone, PartialEq)]
pub struct ScriptInfo {
    pub name: String,
    pub title: String,
    pub about: String,
    pub duration_s: f64,
}

pub fn describe_script(name: &str, text: &str) -> ScriptInfo {
    let stem = name.strip_suffix(".txt").unwrap_or(name);
    let duration_s = text
        .lines()
        .filter_map(|line| line.trim().strip_prefix("sleep "))
        .filter_map(|value| value.trim().parse::<f64>().ok())
        .filter(|value| value.is_finite() && *value > 0.0)
        .sum();
    let comment = text
        .lines()
        .find_map(|line| line.trim().strip_prefix('#'))
        .map(|line| line.trim().to_string())
        .filter(|line| !line.is_empty());
    let about = match stem {
        "hop" => "Takes off to about 3 m, holds there, then lands and disarms.".to_string(),
        "demo" => "Takes off and flies a pattern: forward, sideways, a turn and back, then lands."
            .to_string(),
        "benchmark" => {
            "Three hops in a row; its result tells how well the board and the USB link keep up."
                .to_string()
        }
        _ => comment.unwrap_or_else(|| format!("Transmitter commands from {name}.")),
    };
    let mut title = stem.replace(['-', '_'], " ");
    if let Some(first) = title.get(..1) {
        title = format!(
            "{}{}",
            first.to_uppercase(),
            title.get(1..).unwrap_or_default()
        );
    }
    ScriptInfo {
        name: name.to_string(),
        title,
        about,
        duration_s,
    }
}

pub fn script_infos(sim: &Path, names: &[String]) -> Vec<ScriptInfo> {
    names
        .iter()
        .map(|name| {
            let text = fs::read_to_string(sim.join("hil").join(name)).unwrap_or_default();
            describe_script(name, &text)
        })
        .collect()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightMode {
    Angle,
    Alt,
    Pos,
}

impl FlightMode {
    pub const ALL: [(FlightMode, &'static str); 3] = [
        (FlightMode::Angle, "Angle"),
        (FlightMode::Alt, "Alt"),
        (FlightMode::Pos, "Pos"),
    ];

    fn word(self) -> &'static str {
        match self {
            FlightMode::Angle => "angle",
            FlightMode::Alt => "alt",
            FlightMode::Pos => "pos",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Button {
    Arm,
    Disarm,
    Mode(FlightMode),
    Mission(bool),
    Center,
}

impl Button {
    pub fn line(self) -> String {
        match self {
            Button::Arm => "arm".to_string(),
            Button::Disarm => "disarm".to_string(),
            Button::Mode(mode) => format!("mode {}", mode.word()),
            Button::Mission(true) => "mission on".to_string(),
            Button::Mission(false) => "mission off".to_string(),
            Button::Center => "center".to_string(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Virtual {
    pub throttle_norm: f32,
    pub roll_norm: f32,
    pub pitch_norm: f32,
    pub yaw_norm: f32,
    pub mode: Option<FlightMode>,
    pub mission: bool,
    sent_throttle: String,
    sent_sticks: String,
    last_send: Option<Instant>,
}

impl Default for Virtual {
    fn default() -> Self {
        Virtual {
            throttle_norm: 0.0,
            roll_norm: 0.0,
            pitch_norm: 0.0,
            yaw_norm: 0.0,
            mode: Some(FlightMode::Pos),
            mission: false,
            sent_throttle: String::new(),
            sent_sticks: String::new(),
            last_send: None,
        }
    }
}

fn unit(value: f32, low: f32) -> f32 {
    if value.is_finite() {
        value.clamp(low, 1.0)
    } else {
        0.0
    }
}

fn throttle_line(throttle: f32) -> String {
    format!("thr {:.3}", unit(throttle, 0.0))
}

fn sticks_line(roll: f32, pitch: f32, yaw: f32) -> String {
    format!(
        "stick {:.3} {:.3} {:.3}",
        unit(roll, -1.0),
        unit(pitch, -1.0),
        unit(yaw, -1.0)
    )
}

impl Virtual {
    pub fn press(&mut self, button: Button) -> String {
        match button {
            Button::Mode(mode) => self.mode = Some(mode),
            Button::Mission(on) => self.mission = on,
            Button::Center => {
                self.roll_norm = 0.0;
                self.pitch_norm = 0.0;
                self.yaw_norm = 0.0;
                self.throttle_norm = CENTER_THROTTLE_NORM;
                self.sent_sticks = sticks_line(0.0, 0.0, 0.0);
                self.sent_throttle = throttle_line(CENTER_THROTTLE_NORM);
            }
            Button::Arm | Button::Disarm => {}
        }
        button.line()
    }

    pub fn pending(&self) -> bool {
        throttle_line(self.throttle_norm) != self.sent_throttle
            || sticks_line(self.roll_norm, self.pitch_norm, self.yaw_norm) != self.sent_sticks
    }

    pub fn next_line(&mut self, now: Instant) -> Option<String> {
        if self
            .last_send
            .is_some_and(|at| now.saturating_duration_since(at) < SEND_EVERY)
        {
            return None;
        }
        let throttle = throttle_line(self.throttle_norm);
        if throttle != self.sent_throttle {
            self.sent_throttle.clone_from(&throttle);
            self.last_send = Some(now);
            return Some(throttle);
        }
        let sticks = sticks_line(self.roll_norm, self.pitch_norm, self.yaw_norm);
        if sticks != self.sent_sticks {
            self.sent_sticks.clone_from(&sticks);
            self.last_send = Some(now);
            return Some(sticks);
        }
        None
    }
}

#[derive(Debug, Clone, Default)]
pub struct Tail {
    lines: VecDeque<String>,
}

impl Tail {
    pub fn push(&mut self, line: String) {
        if self.lines.len() == LOG_LINES {
            self.lines.pop_front();
        }
        self.lines.push_back(line);
    }

    pub fn iter(&self) -> impl Iterator<Item = &String> {
        self.lines.iter()
    }

    pub fn len(&self) -> usize {
        self.lines.len()
    }

    pub fn is_empty(&self) -> bool {
        self.lines.is_empty()
    }

    pub fn clear(&mut self) {
        self.lines.clear();
    }
}

#[derive(Default)]
pub struct Slot {
    proc: Option<Proc>,
}

impl Slot {
    pub fn running(&self) -> bool {
        self.proc.is_some()
    }

    pub fn start(&mut self, spec: &Spec, wake: &Wake) -> Result<(), String> {
        if self.proc.is_some() {
            return Err("already running".to_string());
        }
        self.proc = Some(Proc::spawn(spec, wake)?);
        Ok(())
    }

    pub fn start_with(&mut self, proc: Proc) -> Result<(), String> {
        if self.proc.is_some() {
            return Err("already running".to_string());
        }
        self.proc = Some(proc);
        Ok(())
    }

    pub fn stop(&mut self, quit_line: Option<&str>) {
        if let Some(proc) = &mut self.proc {
            proc.stop(quit_line);
        }
    }

    pub fn send_line(&self, line: &str) {
        if let Some(proc) = &self.proc {
            proc.send_line(line);
        }
    }

    pub fn signal_named(&mut self, name: &str, signal: i32) -> usize {
        self.proc
            .as_mut()
            .map_or(0, |proc| proc.signal_named(name, signal))
    }

    pub fn poll(&mut self) -> Polled {
        let Some(proc) = &mut self.proc else {
            return Polled::default();
        };
        let polled = proc.poll();
        if polled.exited.is_some() {
            self.proc = None;
        }
        polled
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Phase {
    Idle,
    Starting,
    Settling { before_rc_s: f64 },
    Ready,
    Ended(Option<i32>),
}

const CONSOLE_WORDS: [&str; 12] = [
    "arm", "disarm", "mode", "mission", "thr", "stick", "center", "payload", "thrust", "wind",
    "status", "mute",
];

fn echoed(rest: &str) -> bool {
    rest.split_whitespace()
        .next()
        .is_some_and(|word| CONSOLE_WORDS.contains(&word))
}

#[derive(Debug, Clone)]
pub struct HilState {
    pub phase: Phase,
    pub status: Option<Status>,
    pub env: Option<EnvReport>,
    pub summary: Option<Summary>,
    pub settle_at: Option<Instant>,
    pub complaint: Option<String>,
    pub log: Tail,
}

impl Default for HilState {
    fn default() -> Self {
        HilState {
            phase: Phase::Idle,
            status: None,
            env: None,
            summary: None,
            settle_at: None,
            complaint: None,
            log: Tail::default(),
        }
    }
}

impl HilState {
    pub fn started() -> HilState {
        HilState {
            phase: Phase::Starting,
            ..HilState::default()
        }
    }

    pub fn apply(&mut self, line: &str, now: Instant) {
        match classify(line) {
            Line::Status(status) => self.status = Some(status),
            Line::Settling { before_rc_s } => {
                self.phase = Phase::Settling { before_rc_s };
                self.settle_at = Some(now);
                self.log.push(line.to_string());
            }
            Line::Ready => {
                self.phase = Phase::Ready;
                self.log.push(line.to_string());
            }
            Line::Env(env) => {
                self.env = Some(env);
                self.log.push(line.to_string());
            }
            Line::Summary(summary) => {
                self.summary = Some(summary);
                self.log.push(line.to_string());
            }
            Line::Text(text) => {
                if let Some(rest) = text
                    .strip_prefix("marv-hil: ")
                    .or_else(|| text.strip_prefix("hil> ").filter(|rest| !echoed(rest)))
                    .or_else(|| text.strip_prefix("hil: rc none: "))
                {
                    self.complaint = Some(rest.lines().next().unwrap_or(rest).to_string());
                }
                self.log.push(text);
            }
        }
    }

    pub fn settle_left_s(&self, now: Instant) -> Option<f64> {
        let Phase::Settling { before_rc_s } = self.phase else {
            return None;
        };
        let since = self
            .settle_at
            .map_or(0.0, |at| now.saturating_duration_since(at).as_secs_f64());
        Some((before_rc_s - since).max(0.0))
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FlashResult {
    Idle,
    Running,
    Flashed,
    GatesFailed,
    Failed(String),
    Stopped,
}

pub fn flash_finished(text: &str) -> bool {
    text.lines().any(|line| {
        line.find("Finished in ")
            .and_then(|at| line[at + "Finished in ".len()..].chars().next())
            .is_some_and(|c| c.is_ascii_digit())
    })
}

fn latest_flash_log(firmware: &Path, since: SystemTime) -> Option<PathBuf> {
    fs::read_dir(firmware.join("logs"))
        .ok()?
        .filter_map(Result::ok)
        .filter(|entry| {
            let name = entry.file_name();
            let name = name.to_string_lossy();
            name.starts_with("marv-v2-firmware-") && name.ends_with(".log")
        })
        .filter_map(|entry| Some((entry.metadata().ok()?.modified().ok()?, entry.path())))
        .filter(|(modified, _)| *modified >= since)
        .max()
        .map(|(_, path)| path)
}

fn read_head(path: &Path) -> String {
    let mut bytes = Vec::new();
    if let Ok(file) = fs::File::open(path) {
        let _ = file.take(FLASH_LOG_READ).read_to_end(&mut bytes);
    }
    String::from_utf8_lossy(&bytes).into_owned()
}

pub struct Flash {
    slot: Slot,
    pub log: Tail,
    pub result: FlashResult,
    pub hil_image: bool,
    pub estimator: &'static str,
    pub controller: &'static str,
    pub built: bool,
    pub failure: Option<String>,
    pub started_at: Option<Instant>,
    pub took: Option<Duration>,
    started: Option<SystemTime>,
    log_file: Option<PathBuf>,
    next_check: Option<Instant>,
    stopped: bool,
}

impl Default for Flash {
    fn default() -> Self {
        Flash {
            slot: Slot::default(),
            log: Tail::default(),
            result: FlashResult::Idle,
            hil_image: true,
            estimator: ESTIMATORS[0].name,
            controller: CONTROLLERS[0].name,
            built: false,
            failure: None,
            started_at: None,
            took: None,
            started: None,
            log_file: None,
            next_check: None,
            stopped: false,
        }
    }
}

impl Flash {
    pub fn running(&self) -> bool {
        self.slot.running()
    }

    pub fn working(&self) -> bool {
        self.result == FlashResult::Running
    }

    pub fn elapsed(&self, now: Instant) -> Duration {
        self.took.unwrap_or_else(|| {
            self.started_at
                .map_or(Duration::ZERO, |at| now.saturating_duration_since(at))
        })
    }

    pub fn progress_frac(&self, now: Instant) -> f32 {
        match self.result {
            FlashResult::Flashed => 1.0,
            _ => (self.elapsed(now).as_secs_f64() / FLASH_TYPICAL_S).min(0.95) as f32,
        }
    }
}

#[derive(Default)]
pub struct Gazebo {
    slots: [Slot; 2],
    pub log: Tail,
}

impl Gazebo {
    pub fn running(&self) -> bool {
        self.slots.iter().any(Slot::running)
    }
}

#[derive(Default)]
pub struct Hil {
    slot: Slot,
    pub state: HilState,
    pub run: Option<Run>,
}

impl Hil {
    pub fn running(&self) -> bool {
        self.slot.running()
    }

    pub fn flying(&self) -> bool {
        self.running()
            && self
                .state
                .status
                .as_ref()
                .is_some_and(|status| status.armed_looking)
    }

    pub fn running_test(&self) -> Option<&str> {
        match &self.run {
            Some(Run::Test(name)) if self.running() => Some(name),
            _ => None,
        }
    }
}

pub struct Development {
    pub paths: Paths,
    pub control: Control,
    pub scripts: Vec<String>,
    pub script_infos: Vec<ScriptInfo>,
    pub virt: Virtual,
    pub flash: Flash,
    pub gazebo: Gazebo,
    pub hil: Hil,
    pub env: Env,
    pub sent_env: Option<Env>,
    pub card_kg_meas: Option<f64>,
    pub board: Board,
    pub notice: Option<String>,
    pub queued: Option<Run>,
    board_dir: PathBuf,
    next_scan: Option<Instant>,
    link_wanted: bool,
    next_link_try: Option<Instant>,
    store: Option<Store>,
    home: Option<String>,
    wake: Wake,
}

impl Development {
    pub fn new(store: Option<Store>, home: Option<String>, wake: Wake) -> Development {
        let defaults = Paths::defaults(home.as_deref());
        let paths = match &store {
            Some(store) => store.load(defaults),
            None => defaults,
        };
        let mut development = Development {
            paths,
            control: Control::Transmitter,
            scripts: Vec::new(),
            script_infos: Vec::new(),
            virt: Virtual::default(),
            flash: Flash::default(),
            gazebo: Gazebo::default(),
            hil: Hil::default(),
            env: Env::default(),
            sent_env: None,
            card_kg_meas: None,
            board: Board {
                image: Image::Absent,
                mavlink: None,
            },
            notice: None,
            queued: None,
            board_dir: PathBuf::from(BY_ID),
            next_scan: None,
            link_wanted: false,
            next_link_try: None,
            store,
            home,
            wake,
        };
        development.refresh_scripts();
        development
    }

    pub fn environment(wake: Wake) -> Development {
        Development::new(Store::environment(), std::env::var("HOME").ok(), wake)
    }

    pub fn set_board_dir(&mut self, dir: PathBuf) {
        self.board_dir = dir;
        self.next_scan = None;
    }

    fn firmware_dir(&self) -> PathBuf {
        self.paths.firmware_dir(self.home.as_deref())
    }

    pub fn sim_dir(&self) -> PathBuf {
        self.paths.sim_dir(self.home.as_deref())
    }

    pub fn card_file(&self) -> PathBuf {
        self.sim_dir().join("marv-card").join("marv.toml")
    }

    pub fn paths_edited(&mut self) {
        self.refresh_scripts();
        if let Some(store) = &self.store
            && let Err(e) = store.save(&self.paths)
        {
            self.notice = Some(e);
        }
    }

    pub fn refresh_scripts(&mut self) {
        let sim = self.sim_dir();
        self.scripts = list_scripts(&sim);
        self.script_infos = script_infos(&sim, &self.scripts);
        self.card_kg_meas = fs::read_to_string(self.card_file())
            .ok()
            .and_then(|text| card_mass_kg_meas(&text));
    }

    pub fn busy(&self) -> bool {
        self.flash.working() || self.hil.running()
    }

    pub fn active(&self) -> bool {
        self.flash.running() || self.hil.running() || self.gazebo.running() || self.queued.is_some()
    }

    pub fn start_flash(&mut self, hil_image: bool) -> Result<(), String> {
        self.start_flash_with(&ESTIMATORS[0], &CONTROLLERS[0], hil_image)
    }

    pub fn start_flash_with(
        &mut self,
        estimator: &Estimator,
        controller: &Controller,
        hil_image: bool,
    ) -> Result<(), String> {
        if !estimator.available() {
            return Err(format!("{} is not in the firmware yet", estimator.name));
        }
        if estimator.hil_only && !hil_image {
            return Err(format!(
                "{} is a lab estimator and lab estimators are HIL only: build a lab est-* feature with hil",
                estimator.name
            ));
        }
        if !controller.available() {
            return Err(format!("{} is not in the firmware yet", controller.name));
        }
        if controller.hil_only && !hil_image {
            return Err(format!(
                "{} is a lab controller and lab controllers are HIL only: build a lab ctl-* feature with hil",
                controller.name
            ));
        }
        if let Some(refusal) = combination_error(estimator, controller) {
            return Err(refusal);
        }
        if self.busy() {
            return Err("wait for the flash or stop the simulation first".to_string());
        }
        if self.flash.running() {
            self.flash.slot.stop(None);
            return Err("the last flash is still closing; try again in a moment".to_string());
        }
        let firmware = self.firmware_dir();
        if !firmware.join("tools").join("run.sh").is_file() {
            return Err(format!(
                "{} has no tools/run.sh: set the firmware folder",
                firmware.display()
            ));
        }
        self.flash.slot.start(
            &flash_spec(&firmware, &build_features(estimator, controller, hil_image)),
            &self.wake,
        )?;
        self.flash.log.clear();
        self.flash.hil_image = hil_image;
        self.flash.estimator = estimator.name;
        self.flash.controller = controller.identity;
        self.flash.result = FlashResult::Running;
        self.flash.built = false;
        self.flash.failure = None;
        self.flash.started_at = Some(Instant::now());
        self.flash.took = None;
        self.flash.started = SystemTime::now().checked_sub(Duration::from_secs(2));
        self.flash.log_file = None;
        self.flash.next_check = Some(Instant::now() + FLASH_LOG_CHECK);
        self.flash.stopped = false;
        Ok(())
    }

    pub fn stop_flash(&mut self) {
        self.flash.stopped = true;
        self.flash.slot.stop(None);
    }

    pub fn start_gazebo(&mut self) -> Result<(), String> {
        if self.gazebo.running() {
            return Err("Gazebo is already open".to_string());
        }
        let sim = self.sim_dir();
        if !sim.join("gz").join("world.sdf").is_file() {
            return Err(format!(
                "{} has no gz/world.sdf: set the simulator folder",
                sim.display()
            ));
        }
        self.gazebo.log.clear();
        for (slot, spec) in self.gazebo.slots.iter_mut().zip(gazebo_specs(&sim)) {
            if let Err(e) = slot.start(&spec, &self.wake) {
                self.stop_gazebo();
                return Err(e);
            }
        }
        Ok(())
    }

    pub fn stop_gazebo(&mut self) {
        for slot in &mut self.gazebo.slots {
            slot.stop(None);
        }
    }

    pub fn start_flying(&mut self) -> Result<(), String> {
        self.start_hil(Run::Fly)
    }

    pub fn start_test(&mut self, name: &str) -> Result<(), String> {
        if !self.scripts.iter().any(|script| script == name) {
            return Err(format!("there is no test {name} in the hil folder"));
        }
        self.start_hil(Run::Test(name.to_string()))
    }

    fn start_hil(&mut self, run: Run) -> Result<(), String> {
        if self.busy() {
            return Err("wait for the flash or stop the simulation first".to_string());
        }
        let sim = self.sim_dir();
        let (control, script) = match &run {
            Run::Fly => (self.control, None),
            Run::Test(name) => (Control::Sticks, Some(name.as_str())),
        };
        let env = self.env.clamped();
        let spec = hil_spec(&sim, control, script, &env);
        if !Path::new(&spec.program).is_file() {
            return Err(format!(
                "{} is missing: build it with cargo build --release in the simulator folder",
                spec.program
            ));
        }
        self.hil.slot.start(&spec, &self.wake)?;
        self.hil.state = HilState::started();
        self.hil.run = Some(run);
        self.sent_env = Some(env);
        self.virt = Virtual::default();
        self.queued = None;
        Ok(())
    }

    pub fn stop_hil(&mut self) {
        self.queued = None;
        self.hil.slot.stop(Some("quit"));
    }

    pub fn switch_to(&mut self, run: Run) -> Result<(), String> {
        if let Run::Test(name) = &run
            && !self.scripts.iter().any(|script| script == name)
        {
            return Err(format!("there is no test {name} in the hil folder"));
        }
        if self.hil.running() {
            self.hil.slot.stop(Some("quit"));
            self.queued = Some(run);
            Ok(())
        } else {
            self.start_hil(run)
        }
    }

    pub fn choose_control(&mut self, control: Control) {
        if control == self.control {
            return;
        }
        self.control = control;
        if self.hil.running() && self.hil.run == Some(Run::Fly) {
            self.hil.slot.stop(Some("quit"));
            self.queued = Some(Run::Fly);
        }
    }

    pub fn env_pending(&self) -> bool {
        self.hil.running() && self.sent_env != Some(self.env.clamped())
    }

    pub fn apply_env(&mut self) {
        if !self.hil.running() {
            return;
        }
        let env = self.env.clamped();
        for line in env.lines() {
            self.hil.slot.send_line(&line);
        }
        self.sent_env = Some(env);
    }

    pub fn sticks_live(&self) -> bool {
        self.hil.running() && self.hil.run == Some(Run::Fly) && self.control == Control::Sticks
    }

    pub fn send_button(&mut self, button: Button) {
        if self.sticks_live() {
            let line = self.virt.press(button);
            self.hil.slot.send_line(&line);
        }
    }

    pub fn pump_virtual(&mut self, now: Instant) {
        if self.sticks_live()
            && let Some(line) = self.virt.next_line(now)
        {
            self.hil.slot.send_line(&line);
        }
    }

    pub fn connect_requested(&mut self, now: Instant) {
        self.link_wanted = true;
        self.next_link_try = Some(now + LINK_RETRY);
    }

    pub fn reconnect(&mut self, seen: LinkSeen, now: Instant) -> Option<String> {
        if !self.link_wanted {
            return None;
        }
        match seen {
            LinkSeen::NoSession => {
                if self.next_link_try.is_none_or(|at| now >= at) {
                    self.link_wanted = false;
                }
                None
            }
            LinkSeen::Open => None,
            LinkSeen::Closed => {
                if self.next_link_try.is_some_and(|at| now < at) {
                    return None;
                }
                let path = self.board.mavlink.clone()?;
                self.next_link_try = Some(now + LINK_RETRY);
                Some(path)
            }
        }
    }

    pub fn poll(&mut self, now: Instant) {
        if self.next_scan.is_none_or(|at| now >= at) {
            self.board = Board::scan(&self.board_dir);
            self.next_scan = Some(now + SCAN_EVERY);
        }

        let polled = self.hil.slot.poll();
        for line in &polled.lines {
            self.hil.state.apply(line, now);
        }
        if let Some(code) = polled.exited {
            self.hil.state.phase = Phase::Ended(code);
            self.sent_env = None;
            if let Some(run) = self.queued.take() {
                self.notice = self.start_hil(run).err();
            }
        }

        let polled = self.flash.slot.poll();
        for line in polled.lines {
            if let Some(path) = line.strip_prefix("log: ") {
                self.flash.log_file = Some(self.firmware_dir().join(path.trim()));
            }
            if line.trim_start().starts_with("Finished `release`") {
                self.flash.built = true;
            }
            self.flash.log.push(line);
        }
        if self.flash.running() {
            self.check_flash_log(now);
        }
        if let Some(code) = polled.exited {
            self.check_flash_log_now();
            if self.flash.result != FlashResult::Flashed {
                self.flash.result = match code {
                    _ if self.flash.stopped => FlashResult::Stopped,
                    Some(3) => {
                        self.flash.failure = self.flash_failure();
                        FlashResult::GatesFailed
                    }
                    Some(code) => FlashResult::Failed(format!(
                        "run.sh ended with status {code} before the flash finished"
                    )),
                    None => FlashResult::Failed("run.sh was ended by a signal".to_string()),
                };
            }
        }
        if self.flash.result != FlashResult::Running && self.flash.took.is_none() {
            self.flash.took = self
                .flash
                .started_at
                .map(|at| now.saturating_duration_since(at));
        }
        if self.flash.result == FlashResult::Flashed && self.flash.running() && !self.flash.stopped
        {
            self.flash.stopped = self.flash.slot.signal_named("probe-rs", libc::SIGTERM) > 0;
        }

        for slot in &mut self.gazebo.slots {
            for line in slot.poll().lines {
                self.gazebo.log.push(line);
            }
        }
    }

    fn check_flash_log(&mut self, now: Instant) {
        if self.flash.result == FlashResult::Flashed
            || self.flash.next_check.is_some_and(|at| now < at)
        {
            return;
        }
        self.flash.next_check = Some(now + FLASH_LOG_CHECK);
        self.check_flash_log_now();
    }

    fn flash_failure(&self) -> Option<String> {
        let path = match (&self.flash.log_file, self.flash.started) {
            (Some(path), _) => Some(path.clone()),
            (None, Some(since)) => latest_flash_log(&self.firmware_dir(), since),
            (None, None) => None,
        }?;
        read_head(&path)
            .lines()
            .chain(self.flash.log.iter().map(String::as_str))
            .find_map(|line| line.trim().strip_prefix("FAIL").map(str::trim))
            .map(|line| line.trim_start_matches(':').trim().to_string())
    }

    fn check_flash_log_now(&mut self) {
        let path = match (&self.flash.log_file, self.flash.started) {
            (Some(path), _) => Some(path.clone()),
            (None, Some(since)) => latest_flash_log(&self.firmware_dir(), since),
            (None, None) => None,
        };
        if let Some(path) = path
            && flash_finished(&read_head(&path))
        {
            self.flash.result = FlashResult::Flashed;
        }
    }
}

#[cfg(test)]
mod tests;
