//! The command line, parsed by hand: `marv-cli --connect <endpoint> <command> [args]`.

use std::path::PathBuf;
use std::time::Duration;

use gcs_mavlink::FlightCommand;
use gcs_mavlink::dialect::MavCmd;
use gcs_transport::Endpoint;

pub const USAGE: &str = "\
marv-cli: the MARV ground station on the command line

Usage: marv-cli --connect <endpoint> [--timeout <s>] <command> [args]
       marv-cli session export <file.tlog> [--name <name>] [--out <dir>]
       marv-cli session list [<dir>]
       marv-cli log report <file.BIN> --mass-kg <kg> --kf <N/(rad/s)^2> [--poles <n>] [--accel-lpf-hz <Hz>]... [--level-range <min> <max>] [--json <file>]
       marv-cli log tune <file.BIN> [--json] [--from <s>] [--to <s>] [--<constant> <value>]...
       marv-cli log survey <file.BIN> [--name <list>] [--alt <m>] [--channel <n>] [--force]

Endpoint: serial:PATH[:BAUD], tcp:HOST:PORT or udp:ADDR:PORT. serial and tcp are
configure links; udp is operate-only (every command that writes is refused).

Commands:
  status                           one summary of the link and the vehicle
  devices [--for <s>]              the device rows, with flags (HIL, self-test) (default 2 s of collecting)
  texts [--for <s>]                STATUSTEXTs as they arrive (default 10 s)
  watch [--for <s>]                device changes and texts (default 30 s)
  param list | get <NAME> | set <NAME> <VALUE>
                                   a sensor field a preset sets needs --debug
  param save | reload              store the parameters / read them back from flash
  param reset-all --yes            all parameters to their defaults
  param reset-calibration --yes    the calibration parameters to their defaults
  calibrate gyro | accel | compass | cancel
  device restart <NAME>            NAME: IMU1 IMU2 BARO MAG GNSS BATT (RC SD PSRAM LED ESC are sent and the vehicle decides)
  device selftest <NAME>
  reboot --yes
  learn show                       the motor learner's map, disarmed: per motor and knot the saved theta (or the card
                                   prior when none is saved) and coverage, the live theta and coverage, the difference
                                   in %, `*` on a covered knot that changed by more than 5 %; the saved map's state
                                   and the K_Fs (about 160 command round trips; USB or TCP)
  learn save                       disarmed: the live map's covered knots replace the saved ones and are written to
                                   flash; prints the vehicle's answer, re-reads the map and prints `verified` (exit 1
                                   when refused, e.g. armed, or when the read-back differs). Used from the next boot as
                                   the learner's starting point only
  learn clear --yes                disarmed: the saved map back to the card prior (written to flash), re-read, `verified`
  record <FILE> [--for <s>]        record the link to a .tlog (default 60 s)
  logs list                        the logs on the vehicle's card: NUMBER<TAB>SIZE, then last<TAB>N (USB or TCP only)
  logs get <N> [-o FILE] [--force] download log N (default file NNNNNNNN.BIN here; an existing file is kept without --force)
  mission upload <file.waypoints> [--return-height <m>]
                                   send the waypoints of a QGC WPL 110 file (row 0, the home placeholder, is skipped) and the
                                   return item (the file's last row, command 20, altitude = the return height in m above
                                   home; --return-height supplies it for a file without one), read the list back and print
                                   `verified`, the count, the return height and the plan id (hex), or why not (exit 1)
  mission download [<out.waypoints>]  the vehicle's list: one line per waypoint, then the return height on its own line and
                                   the count and the plan id; with a file name also writes it as a .waypoints file with the
                                   return height as its last row, command 20 (an existing file is kept without --force)
  mission clear                    empty the vehicle's list and read it back; prints `verified`, 0 waypoints, plan id 0x00000000
  mission start | pause | abort | land | return
                                   a flight command (radio link through the WiFi backpack): prints accepted, or the
                                   vehicle's reason; exit 1 when refused or when the vehicle gives no answer.
                                   Abort drops the mission and holds position. No command here arms, disarms or stops the motors
  session export <file.tlog>       a recording into a session folder (CSV per message, session.json, a copy of the .tlog);
                                   no vehicle and no --connect; --name (default the file's name), --out (default
                                   <the file's directory>/sessions); an existing folder is never overwritten
  session list [<dir>]             the sessions in <dir> (default logs/sessions): FOLDER NAME START DURATION MARKS
  log report <file.BIN>            the flight report of a DataFlash log written by the firmware: health, armed windows,
                                   flights, hover figures, motor identification, vibration; no --connect, no vehicle.
                                   --mass-kg and --kf are required (any airframe); --poles (default: the log's
                                   MOT_POLES; with neither, what needs the rotor speed says so); --accel-lpf-hz
                                   (repeatable) adds a low-passed 1 g window share to the vibration section;
                                   --json also writes the report as JSON (an existing file is never overwritten).
                                   No position is read or printed.
  log tune <file.BIN>              the post-flight tuning analysis of a log with the PIDT and NTCH records, per armed span
                                   that was airborne: context (modes, gains in force, notch, log health), the stick-driven
                                   events found in the rate target, the response of the achieved rate to the target
                                   (delay, rise, overshoot, settling), the frequency response where coherent, the
                                   P, I, D terms, the gyro noise against the rotor frequencies, and the measured facts
                                   in words. It proposes no gain. A log without the records gets its context and the
                                   lines saying what needs newer firmware. No --connect, no vehicle; no position is read.
                                   --json prints the same content as JSON on stdout instead of text; --from and --to
                                   (log seconds) limit the analysis; every threshold and window is a named constant
                                   printed in the header and overridable by a flag of its name (the header lists them).
  log survey <file.BIN>            survey mode: each press of RC channel 9 (--channel; low to high, held for 2 RCIN samples)
                                   becomes a waypoint at the median position of the receiver's 3D fixes during the press,
                                   saved as a list in the window's store (<name>.waypoints; default survey-<date>-<file
                                   name>; an existing list is kept without --force). --alt is the height of every point
                                   above take-off in metres (default 5). At most 16 points. No --connect, no vehicle; the
                                   output has no coordinate, they are only in the list.

Options:
  --connect <endpoint>   where the vehicle is (required)
  --timeout <s>          wait this long for the vehicle's heartbeat (default 5)
  --for <s>              how long a collecting command runs
  --yes                  confirm reset-all, reset-calibration, reboot and learn clear
  --debug                allow param set of a field a sensor preset sets
  -o, --output <file>    where logs get writes the log
  --name <name>          session export: the session's name; log survey: the list's name
  --out <dir>            session export: where the session folder goes
  --mass-kg <kg>         log report: the vehicle's mass (required)
  --kf <k>               log report: the thrust constant of one motor, N/(rad/s)^2 (required)
  --poles <n>            log report: the motor's pole count (the magnet count)
  --accel-lpf-hz <Hz>    log report: a cut-off of the accelerometer low-pass of the 1 g window; repeat for more
  --level-range <min> <max>  log report: the ends of the motor command range; the closing block prints the
                         motor line's speed at both
  --json <file>          log report: also write the report as JSON
  --json                 log tune: print the analysis as JSON on stdout instead of text (a flag, no file)
  --return-height <m>    mission upload: the return height, m above home, for a file with no command-20 row
  --force                let logs get, mission download and log survey overwrite an existing file
  --alt <m>, --channel <n>  log survey: the height of the points above take-off (default 5), the RC channel (default 9)
  --from <s>, --to <s>   log tune: only the part of the log between these log times (TimeUS seconds)
  --help                 this text

Exit status: 0 success; 1 the command failed or the vehicle did not accept it;
2 usage error; 3 no link or no heartbeat; 4 refused (the link is operate-only).
";

pub const DEFAULT_TIMEOUT: Duration = Duration::from_secs(5);
pub const DEFAULT_DEVICES: Duration = Duration::from_secs(2);
pub const DEFAULT_TEXTS: Duration = Duration::from_secs(10);
pub const DEFAULT_WATCH: Duration = Duration::from_secs(30);
pub const DEFAULT_RECORD: Duration = Duration::from_secs(60);
/// Where the window puts its sessions: `logs` (its `--log-dir` default) and `sessions`.
pub const DEFAULT_SESSIONS: &str = "logs/sessions";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Calibration {
    Gyro,
    Accel,
    Compass,
    Cancel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    Restart,
    SelfTest,
}

/// `learn show | save | clear`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Learn {
    Show,
    Save,
    Clear,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Storage {
    Reload,
    Save,
    ResetAll,
    ResetCalibration,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    Status,
    Devices,
    Texts,
    Watch,
    ParamList,
    ParamGet(String),
    ParamSet(String, f64),
    Param(Storage),
    Calibrate(Calibration),
    Device {
        action: Action,
        id: u8,
        name: String,
    },
    Reboot,
    /// `learn show | save | clear --yes`: the motor learner's saved map (firmware `MAV_CMD_USER_1`).
    Learn(Learn),
    Record(PathBuf),
    LogsList,
    LogsGet {
        number: u16,
        /// `None`: `NNNNNNNN.BIN` in the current directory.
        output: Option<PathBuf>,
        force: bool,
    },
    /// `mission upload FILE [--return-height M]`: the return height M supplies the file's missing command-20 row.
    MissionUpload {
        file: PathBuf,
        return_height: Option<f32>,
    },
    MissionDownload {
        /// Where to write the list as a `.waypoints` file; `None`: print only.
        file: Option<PathBuf>,
        force: bool,
    },
    MissionClear,
    /// `mission start|pause|abort|land|return`: the five flight commands.
    Flight(FlightCommand),
}

/// The commands that need no link.
#[derive(Debug, Clone, PartialEq)]
pub enum SessionCommand {
    Export {
        file: PathBuf,
        name: Option<String>,
        out: Option<PathBuf>,
    },
    List {
        dir: Option<PathBuf>,
    },
}

/// The commands on a log file.
#[derive(Debug, Clone, PartialEq)]
pub enum LogCommand {
    Report {
        file: PathBuf,
        mass_kg: f64,
        kf: f64,
        poles: Option<f64>,
        /// The cut-offs given with `--accel-lpf-hz`, in order.
        accel_lpf_hz: Vec<f64>,
        /// The ends given with `--level-range`.
        level_range: Option<(f64, f64)>,
        json: Option<PathBuf>,
    },
}

/// `log tune FILE [--json] [--from S] [--to S] [--<constant> V]...`.
#[derive(Debug, Clone, PartialEq)]
pub struct TuneCommand {
    pub file: PathBuf,
    pub json: bool,
    pub from_s: Option<f64>,
    pub to_s: Option<f64>,
    pub settings: crate::log_tune::Settings,
}

/// `log survey FILE [--name N] [--alt M] [--channel C] [--force]`.
#[derive(Debug, Clone, PartialEq)]
pub struct SurveyCommand {
    pub file: PathBuf,
    pub name: Option<String>,
    pub alt_m: f64,
    pub channel: u8,
    pub force: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Invocation {
    pub endpoint: Endpoint,
    pub timeout: Duration,
    /// How long a collecting command runs; the command's own default when `None`.
    pub duration: Option<Duration>,
    pub command: Command,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Parsed {
    Help,
    Run(Invocation),
    /// `session ...`: works on files, with no `--connect`.
    Session(SessionCommand),
    /// `log ...`: works on a file, with no `--connect`.
    Log(LogCommand),
    /// `log tune ...`: the tuning analysis of a log file.
    LogTune(TuneCommand),
    /// `log survey ...`: the survey presses of a log file as a waypoint list.
    LogSurvey(SurveyCommand),
}

/// The `MARV_DEVICE` ids by name (docs/link-contract.md, section 8).
pub fn device_id(name: &str) -> Option<u8> {
    Some(match name.to_ascii_uppercase().as_str() {
        "IMU1" => 1,
        "IMU2" => 2,
        "BARO" => 3,
        "MAG" => 4,
        "GNSS" => 5,
        "BATT" => 6,
        "RC" => 7,
        "SD" => 9,
        "PSRAM" => 10,
        "LED" => 11,
        "ESC" => 12,
        _ => return None,
    })
}

fn seconds(option: &str, text: &str) -> Result<Duration, String> {
    match text.parse::<f64>() {
        Ok(s) if s.is_finite() && s > 0.0 && s <= 86_400.0 => Ok(Duration::from_secs_f64(s)),
        _ => Err(format!(
            "{option} needs a number of seconds above 0 (and at most 86400), not {text:?}"
        )),
    }
}

/// Parses the arguments after the program name. The error text is the whole message.
pub fn parse(args: &[String]) -> Result<Parsed, String> {
    if args.first().map(String::as_str) == Some("session") {
        return session(&args[1..]);
    }
    if args.first().map(String::as_str) == Some("log") {
        return log(&args[1..]);
    }
    let mut connect = None;
    let mut timeout = DEFAULT_TIMEOUT;
    let mut duration = None;
    let mut yes = false;
    let mut debug = false;
    let mut output = None;
    let mut force = false;
    let mut return_height = None;
    let mut words: Vec<&str> = Vec::new();
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let mut value = |option: &str| {
            iter.next()
                .map(String::as_str)
                .ok_or_else(|| format!("{option} needs a value"))
        };
        match arg.as_str() {
            "--help" | "-h" => return Ok(Parsed::Help),
            "--return-height" => {
                let text = value("--return-height")?;
                return_height = match text.parse::<f32>() {
                    Ok(metres) if metres.is_finite() => Some(metres),
                    _ => {
                        return Err(format!(
                            "--return-height needs a number of metres above home, not {text:?}"
                        ));
                    }
                };
            }
            "--connect" => {
                let text = value("--connect")?;
                connect = Some(text.parse::<Endpoint>().map_err(|e| e.to_string())?);
            }
            "--timeout" => timeout = seconds("--timeout", value("--timeout")?)?,
            "--for" => duration = Some(seconds("--for", value("--for")?)?),
            "--yes" => yes = true,
            "--debug" => debug = true,
            "-o" | "--output" => output = Some(PathBuf::from(value(arg)?)),
            "--force" => force = true,
            option if option.starts_with("--") => return Err(format!("unknown option {option}")),
            word => words.push(word),
        }
    }
    let Some(endpoint) = connect else {
        return Err("missing --connect <endpoint>".to_string());
    };
    let (mut command, takes_for) = command(&words, yes)?;
    match &mut command {
        Command::MissionUpload {
            return_height: supplied,
            ..
        } => *supplied = return_height,
        _ if return_height.is_some() => {
            return Err("--return-height only applies to mission upload".to_string());
        }
        _ => {}
    }
    match &mut command {
        Command::LogsGet {
            output: file,
            force: forced,
            ..
        } => {
            *file = output;
            *forced = force;
        }
        Command::MissionDownload { force: forced, .. } if output.is_none() => *forced = force,
        _ if output.is_some() => return Err("-o only applies to logs get".to_string()),
        _ if force => {
            return Err("--force only applies to logs get and mission download".to_string());
        }
        _ => {}
    }
    match &command {
        Command::ParamSet(name, _) => {
            if !debug && let Some(why) = needs_debug(name) {
                return Err(format!(
                    "param set {name} refused: {why}; it needs --debug (the station's gate for raw sensor settings)"
                ));
            }
        }
        _ if debug => return Err("--debug only applies to param set".to_string()),
        _ => {}
    }
    if yes
        && !matches!(
            &command,
            Command::Param(Storage::ResetAll | Storage::ResetCalibration)
                | Command::Reboot
                | Command::Learn(Learn::Clear)
        )
    {
        return Err(
            "--yes only applies to param reset-all, param reset-calibration, reboot and learn clear"
                .to_string(),
        );
    }
    if duration.is_some() && !takes_for {
        return Err("--for only applies to status, devices, texts, watch and record".to_string());
    }
    Ok(Parsed::Run(Invocation {
        endpoint,
        timeout,
        duration,
        command,
    }))
}

/// A number above 0 for `option`.
fn positive(option: &str, text: &str) -> Result<f64, String> {
    match text.parse::<f64>() {
        Ok(x) if x.is_finite() && x > 0.0 => Ok(x),
        _ => Err(format!("{option} needs a number above 0, not {text:?}")),
    }
}

/// `log report <file> --mass-kg M --kf K [--poles N] [--accel-lpf-hz F]... [--level-range MIN MAX] [--json FILE]`.
fn log(args: &[String]) -> Result<Parsed, String> {
    if args.first().map(String::as_str) == Some("tune") {
        return tune(&args[1..]);
    }
    if args.first().map(String::as_str) == Some("survey") {
        return survey(&args[1..]);
    }
    let (mut mass, mut kf, mut poles, mut json) = (None, None, None, None);
    let mut lpf = Vec::new();
    let mut level_range = None;
    let mut words: Vec<&str> = Vec::new();
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let mut value = |option: &str| {
            iter.next()
                .map(String::as_str)
                .ok_or_else(|| format!("{option} needs a value"))
        };
        match arg.as_str() {
            "--help" | "-h" => return Ok(Parsed::Help),
            "--mass-kg" => mass = Some(positive("--mass-kg", value("--mass-kg")?)?),
            "--kf" => kf = Some(positive("--kf", value("--kf")?)?),
            "--poles" => poles = Some(positive("--poles", value("--poles")?)?),
            "--accel-lpf-hz" => {
                lpf.push(positive("--accel-lpf-hz", value("--accel-lpf-hz")?)?);
            }
            "--level-range" => {
                let number = |text: &str| match text.parse::<f64>() {
                    Ok(x) if x.is_finite() => Ok(x),
                    _ => Err(format!("--level-range needs two numbers, not {text:?}")),
                };
                let lo = number(value("--level-range")?)?;
                let hi = number(value("--level-range")?)?;
                if lo >= hi {
                    return Err(format!(
                        "--level-range needs min below max, not {lo} and {hi}"
                    ));
                }
                level_range = Some((lo, hi));
            }
            "--json" => json = Some(PathBuf::from(value("--json")?)),
            option if option.starts_with("--") => return Err(format!("unknown option {option}")),
            word => words.push(word),
        }
    }
    match words.as_slice() {
        ["report", file] => Ok(Parsed::Log(LogCommand::Report {
            file: PathBuf::from(file),
            mass_kg: mass.ok_or("log report needs --mass-kg <kg>: the vehicle's mass")?,
            kf: kf
                .ok_or("log report needs --kf <N/(rad/s)^2>: the thrust constant of one motor")?,
            poles,
            accel_lpf_hz: lpf,
            level_range,
            json,
        })),
        ["report"] => Err("log report needs a FILE.BIN".to_string()),
        ["report", _, extra, ..] => Err(format!("unexpected argument {extra:?}")),
        [] => Err("log needs report".to_string()),
        [other, ..] => Err(format!("unknown log command {other:?}: report")),
    }
}

/// `log tune <file> [--json] [--from S] [--to S] [--<constant> V]...`: the constants are the flags of
/// `log_tune::Settings`.
fn tune(args: &[String]) -> Result<Parsed, String> {
    let mut settings = crate::log_tune::Settings::default();
    let (mut json, mut from_s, mut to_s) = (false, None, None);
    let mut words: Vec<&str> = Vec::new();
    let mut iter = args.iter();
    let log_second = |option: &str, text: &str| match text.parse::<f64>() {
        Ok(x) if x.is_finite() && x >= 0.0 => Ok(x),
        _ => Err(format!(
            "{option} needs a number of seconds from 0, not {text:?}"
        )),
    };
    while let Some(arg) = iter.next() {
        let mut value = |option: &str| {
            iter.next()
                .map(String::as_str)
                .ok_or_else(|| format!("{option} needs a value"))
        };
        match arg.as_str() {
            "--help" | "-h" => return Ok(Parsed::Help),
            "--json" => json = true,
            "--from" => from_s = Some(log_second("--from", value("--from")?)?),
            "--to" => to_s = Some(log_second("--to", value("--to")?)?),
            option if option.starts_with("--") => {
                let flag = &option[2..];
                if !crate::log_tune::Settings::is_flag(flag) {
                    return Err(format!("unknown option {option}"));
                }
                settings.set_flag(flag, value(option)?)?;
            }
            word => words.push(word),
        }
    }
    if let (Some(f), Some(t)) = (from_s, to_s)
        && f >= t
    {
        return Err(format!("--from needs a time before --to, not {f} and {t}"));
    }
    match words.as_slice() {
        [file] => Ok(Parsed::LogTune(TuneCommand {
            file: PathBuf::from(file),
            json,
            from_s,
            to_s,
            settings,
        })),
        [] => Err("log tune needs a FILE.BIN".to_string()),
        [_, extra, ..] => Err(format!("unexpected argument {extra:?}")),
    }
}

/// `log survey <file> [--name N] [--alt M] [--channel C] [--force]`.
fn survey(args: &[String]) -> Result<Parsed, String> {
    let (mut name, mut alt_m, mut channel, mut force) = (None, 5.0, 9u8, false);
    let mut words: Vec<&str> = Vec::new();
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let mut value = |option: &str| {
            iter.next()
                .map(String::as_str)
                .ok_or_else(|| format!("{option} needs a value"))
        };
        match arg.as_str() {
            "--help" | "-h" => return Ok(Parsed::Help),
            "--name" => name = Some(value("--name")?.to_string()),
            "--alt" => alt_m = positive("--alt", value("--alt")?)?,
            "--channel" => {
                let text = value("--channel")?;
                channel = match text.parse::<u8>() {
                    Ok(n) if (1..=14).contains(&n) => n,
                    _ => {
                        return Err(format!(
                            "--channel needs a number from 1 to 14, not {text:?}"
                        ));
                    }
                };
            }
            "--force" => force = true,
            option if option.starts_with("--") => return Err(format!("unknown option {option}")),
            word => words.push(word),
        }
    }
    match words.as_slice() {
        [file] => Ok(Parsed::LogSurvey(SurveyCommand {
            file: PathBuf::from(file),
            name,
            alt_m,
            channel,
            force,
        })),
        [] => Err("log survey needs a FILE.BIN".to_string()),
        [_, extra, ..] => Err(format!("unexpected argument {extra:?}")),
    }
}

/// `session export <file> [--name N] [--out DIR]` and `session list [DIR]`.
fn session(args: &[String]) -> Result<Parsed, String> {
    let mut name = None;
    let mut out = None;
    let mut words: Vec<&str> = Vec::new();
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let mut value = |option: &str| {
            iter.next()
                .map(String::as_str)
                .ok_or_else(|| format!("{option} needs a value"))
        };
        match arg.as_str() {
            "--help" | "-h" => return Ok(Parsed::Help),
            "--name" => name = Some(value("--name")?.to_string()),
            "--out" => out = Some(PathBuf::from(value("--out")?)),
            option if option.starts_with("--") => return Err(format!("unknown option {option}")),
            word => words.push(word),
        }
    }
    match words.as_slice() {
        ["export", file] => Ok(Parsed::Session(SessionCommand::Export {
            file: PathBuf::from(file),
            name,
            out,
        })),
        ["export"] => Err("session export needs a FILE.tlog".to_string()),
        ["export", _, extra, ..] => Err(format!("unexpected argument {extra:?}")),
        _ if name.is_some() || out.is_some() => {
            Err("--name and --out only apply to session export".to_string())
        }
        ["list"] => Ok(Parsed::Session(SessionCommand::List { dir: None })),
        ["list", dir] => Ok(Parsed::Session(SessionCommand::List {
            dir: Some(PathBuf::from(dir)),
        })),
        ["list", _, extra, ..] => Err(format!("unexpected argument {extra:?}")),
        [] => Err("session needs export or list".to_string()),
        [other, ..] => Err(format!("unknown session command {other:?}: export or list")),
    }
}

/// Why a write to the parameter `name` is a raw sensor setting, if it is: a field a sensor preset sets
/// (the station's table, `gcs_mavlink::presets`).
fn needs_debug(name: &str) -> Option<&'static str> {
    gcs_mavlink::presets::SENSORS
        .iter()
        .any(|sensor| sensor.fields.iter().any(|f| f.eq_ignore_ascii_case(name)))
        .then_some("a field a sensor preset sets")
}

/// The command and whether it takes `--for`.
fn command(words: &[&str], yes: bool) -> Result<(Command, bool), String> {
    let none = |command: Command, rest: &[&str]| -> Result<(Command, bool), String> {
        if rest.is_empty() {
            Ok((command, false))
        } else {
            Err(format!("unexpected argument {:?}", rest[0]))
        }
    };
    let Some((&name, rest)) = words.split_first() else {
        return Err("missing command".to_string());
    };
    match name {
        "status" | "devices" | "texts" | "watch" => {
            let (command, _) = none(
                match name {
                    "status" => Command::Status,
                    "devices" => Command::Devices,
                    "texts" => Command::Texts,
                    _ => Command::Watch,
                },
                rest,
            )?;
            Ok((command, true))
        }
        "param" => {
            let Some((&sub, rest)) = rest.split_first() else {
                return Err(
                    "param needs list, get, set, save, reload, reset-all or reset-calibration"
                        .to_string(),
                );
            };
            match (sub, rest) {
                ("list", _) => none(Command::ParamList, rest),
                ("get", [name]) => Ok((Command::ParamGet((*name).to_string()), false)),
                ("get", _) => Err("param get needs exactly one NAME".to_string()),
                ("set", [name, value]) => match value.parse::<f64>() {
                    Ok(number) if number.is_finite() => {
                        Ok((Command::ParamSet((*name).to_string(), number), false))
                    }
                    _ => Err(format!("param set needs a number as VALUE, not {value:?}")),
                },
                ("set", _) => Err("param set needs a NAME and a VALUE".to_string()),
                ("save", _) => none(Command::Param(Storage::Save), rest),
                ("reload", _) => none(Command::Param(Storage::Reload), rest),
                ("reset-all", _) | ("reset-calibration", _) => {
                    if !yes {
                        return Err(format!(
                            "param {sub} refused: it needs --yes (it discards the stored values)"
                        ));
                    }
                    let storage = if sub == "reset-all" {
                        Storage::ResetAll
                    } else {
                        Storage::ResetCalibration
                    };
                    none(Command::Param(storage), rest)
                }
                (other, _) => Err(format!("unknown param command {other:?}")),
            }
        }
        "calibrate" => match rest {
            ["gyro"] => Ok((Command::Calibrate(Calibration::Gyro), false)),
            ["accel"] => Ok((Command::Calibrate(Calibration::Accel), false)),
            ["compass"] => Ok((Command::Calibrate(Calibration::Compass), false)),
            ["cancel"] => Ok((Command::Calibrate(Calibration::Cancel), false)),
            [] => Err("calibrate needs gyro, accel, compass or cancel".to_string()),
            [other, ..] => Err(format!(
                "unknown calibration {other:?}: gyro, accel, compass or cancel"
            )),
        },
        "device" => {
            let action = match rest.first() {
                Some(&"restart") => Action::Restart,
                Some(&"selftest") => Action::SelfTest,
                Some(other) => {
                    return Err(format!(
                        "unknown device command {other:?}: restart or selftest"
                    ));
                }
                None => return Err("device needs restart or selftest".to_string()),
            };
            match &rest[1..] {
                [device] => {
                    let id = device_id(device).ok_or_else(|| {
                        format!("unknown device {device:?}: IMU1 IMU2 BARO MAG GNSS BATT RC SD PSRAM LED ESC")
                    })?;
                    Ok((
                        Command::Device {
                            action,
                            id,
                            name: device.to_ascii_uppercase(),
                        },
                        false,
                    ))
                }
                [] => Err("device needs a NAME".to_string()),
                [_, extra, ..] => Err(format!("unexpected argument {extra:?}")),
            }
        }
        "learn" => match rest {
            ["show"] => Ok((Command::Learn(Learn::Show), false)),
            ["save"] => Ok((Command::Learn(Learn::Save), false)),
            ["clear"] if !yes => Err(
                "learn clear refused: it needs --yes (it discards the saved motor map)".to_string(),
            ),
            ["clear"] => Ok((Command::Learn(Learn::Clear), false)),
            [_, extra, ..] => Err(format!("unexpected argument {extra:?}")),
            [] => Err("learn needs show, save or clear".to_string()),
            [other] => Err(format!("unknown learn command {other:?}: show, save or clear")),
        },
        "reboot" => {
            if !yes {
                return Err("reboot refused: it needs --yes (the vehicle restarts)".to_string());
            }
            none(Command::Reboot, rest)
        }
        "record" => match rest {
            [file] => Ok((Command::Record(PathBuf::from(file)), true)),
            [] => Err("record needs a FILE".to_string()),
            [_, extra, ..] => Err(format!("unexpected argument {extra:?}")),
        },
        "logs" => match rest {
            ["list"] => Ok((Command::LogsList, false)),
            ["list", extra, ..] => Err(format!("unexpected argument {extra:?}")),
            ["get", number] => match number.parse::<u16>() {
                Ok(number) if number > 0 => Ok((
                    Command::LogsGet {
                        number,
                        output: None,
                        force: false,
                    },
                    false,
                )),
                _ => Err(format!(
                    "logs get needs a log number from 1 to 65535, not {number:?}"
                )),
            },
            ["get"] => Err("logs get needs a log NUMBER".to_string()),
            ["get", _, extra, ..] => Err(format!("unexpected argument {extra:?}")),
            [] => Err("logs needs list or get".to_string()),
            [other, ..] => Err(format!("unknown logs command {other:?}: list or get")),
        },
        "mission" => match rest {
            ["upload", file] => Ok((
                Command::MissionUpload {
                    file: PathBuf::from(file),
                    return_height: None,
                },
                false,
            )),
            ["upload"] => Err("mission upload needs a FILE.waypoints".to_string()),
            ["upload", _, extra, ..] => Err(format!("unexpected argument {extra:?}")),
            ["download"] => Ok((
                Command::MissionDownload {
                    file: None,
                    force: false,
                },
                false,
            )),
            ["download", file] => Ok((
                Command::MissionDownload {
                    file: Some(PathBuf::from(file)),
                    force: false,
                },
                false,
            )),
            ["download", _, extra, ..] => Err(format!("unexpected argument {extra:?}")),
            ["clear"] => Ok((Command::MissionClear, false)),
            ["clear", extra, ..] => Err(format!("unexpected argument {extra:?}")),
            [
                word @ ("start" | "pause" | "abort" | "land" | "return"),
                tail @ ..,
            ] => {
                if let Some(extra) = tail.first() {
                    return Err(format!("unexpected argument {extra:?}"));
                }
                let flight = match *word {
                    "start" => FlightCommand::Start,
                    "pause" => FlightCommand::Pause,
                    "abort" => FlightCommand::Abort,
                    "land" => FlightCommand::Land,
                    _ => FlightCommand::Return,
                };
                Ok((Command::Flight(flight), false))
            }
            [] => Err(
                "mission needs upload, download or clear, or start, pause, abort, land or return"
                    .to_string(),
            ),
            [other, ..] => Err(format!(
                "unknown mission command {other:?}: upload, download, clear, start, pause, abort, land or return"
            )),
        },
        "session" => Err(
            "session works on files: marv-cli session export|list, without --connect".to_string(),
        ),
        other => Err(format!("unknown command {other:?}")),
    }
}

/// What `Command::SendCommand` carries for the commands that send one: the words for the
/// progress lines, the `MAV_CMD` and its seven parameters (docs/link-contract.md, section 10).
pub fn mav_command(command: &Command) -> Option<(String, MavCmd, [f32; 7])> {
    let zero = [0.0f32; 7];
    Some(match command {
        Command::Calibrate(Calibration::Gyro) => (
            "gyro calibration".into(),
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ),
        Command::Calibrate(Calibration::Accel) => (
            "accelerometer calibration".into(),
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [0.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0],
        ),
        Command::Calibrate(Calibration::Compass) => (
            "compass calibration".into(),
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ),
        Command::Calibrate(Calibration::Cancel) => (
            "cancel calibration".into(),
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            zero,
        ),
        Command::Param(storage) => {
            let (label, p1) = match storage {
                Storage::Reload => ("reload parameters", 0.0),
                Storage::Save => ("save parameters", 1.0),
                Storage::ResetAll => ("reset all parameters", 2.0),
                Storage::ResetCalibration => ("reset calibration parameters", 3.0),
            };
            (
                label.into(),
                MavCmd::MAV_CMD_PREFLIGHT_STORAGE,
                [p1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            )
        }
        Command::Device { action, id, name } => {
            let (word, p2) = match action {
                Action::Restart => ("restart", 1.0),
                Action::SelfTest => ("self-test", 2.0),
            };
            (
                format!("{word} {name}"),
                MavCmd::MAV_CMD_MARV_DEVICE,
                [f32::from(*id), p2, 0.0, 0.0, 0.0, 0.0, 0.0],
            )
        }
        Command::Reboot => (
            "reboot".into(),
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ),
        _ => return None,
    })
}
