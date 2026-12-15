use std::fs::OpenOptions;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use gcs_mavlink::param_file::{self, ParamEntry};
use gcs_mavlink::services::logs::{DownloadStatus, EXIT_WAIT, ListStatus, LogList};
use gcs_mavlink::services::messages::{FieldValue, MessageEntry, flags_text};
use gcs_mavlink::services::missions::{
    MissionFailure, MissionPhase, MissionPoint, MissionStatus, MissionsState, result_meaning,
};
use gcs_mavlink::services::params::{FetchStatus, WriteStatus};
use gcs_mavlink::services::texts::{Severity, TextEntry};
use gcs_mavlink::tlog::LogSink;
use gcs_mavlink::{
    Access, Command as SessionCommand, CommandRecord, CommandStatus, FlightCommand, LinkStatus,
    Refused, Session, VehicleState,
};

use crate::args::{
    Calibration, Command, DEFAULT_DEVICES, DEFAULT_RECORD, DEFAULT_TEXTS, DEFAULT_WATCH,
    Invocation, mav_command,
};
use crate::exit;
use crate::waypoints;

const POLL: Duration = Duration::from_millis(10);
const REASON_GRACE: Duration = Duration::from_millis(300);
const TEXT_WINDOW: Duration = Duration::from_secs(3);
const LIST_DEADLINE: Duration = Duration::from_secs(30);
const WRITE_DEADLINE: Duration = Duration::from_secs(8);
const COMMAND_DEADLINE: Duration = Duration::from_secs(90);
const LOGS_LIST_DEADLINE: Duration = Duration::from_secs(15);
const LOGS_GET_BASE: Duration = Duration::from_secs(30);
const LOGS_GET_BYTES_PER_S: u64 = 5_000;
const PROGRESS_EVERY: Duration = Duration::from_millis(500);
const FILE_BUFFER: usize = 256 * 1024;
const MISSION_DEADLINE: Duration = Duration::from_secs(900);
const FLIGHT_DEADLINE: Duration = Duration::from_secs(15);
const DEVICE_MESSAGE: &str = "MARV_DEVICE_STATUS";
const STATUS_TEXTS: usize = 3;

#[derive(Debug)]
pub struct Fail {
    pub code: i32,
    pub message: String,
}

impl Fail {
    fn new(code: i32, message: impl Into<String>) -> Self {
        Fail {
            code,
            message: message.into(),
        }
    }
}

impl From<io::Error> for Fail {
    fn from(error: io::Error) -> Self {
        if error.kind() == io::ErrorKind::BrokenPipe {
            Fail::new(exit::OK, "")
        } else {
            Fail::new(exit::FAILED, format!("cannot write the output: {error}"))
        }
    }
}

type Outcome = Result<(), Fail>;

pub fn execute(
    invocation: &Invocation,
    session: &Session,
    access: Access,
    out: &mut dyn Write,
    err: &mut dyn Write,
) -> i32 {
    let on = !matches!(
        invocation.command,
        Command::Texts | Command::Watch | Command::Status
    );
    let mut echo = Echo::new(err, on);
    let result = run_command(invocation, session, access, out, &mut echo);
    echo.pump(session);
    let err = echo.err;
    let code = match result {
        Ok(()) => exit::OK,
        Err(fail) => {
            if !fail.message.is_empty() {
                let _ = writeln!(err, "marv-cli: {}", fail.message);
            }
            fail.code
        }
    };
    let _ = out.flush();
    code
}

fn run_command(
    invocation: &Invocation,
    session: &Session,
    access: Access,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    let upload = match &invocation.command {
        Command::MissionUpload {
            file,
            return_height_m,
        } => Some(upload_list(file, *return_height_m)?),
        _ => None,
    };
    if let Command::MissionDownload {
        file: Some(path),
        force: false,
    } = &invocation.command
        && path.exists()
    {
        return Err(Fail::new(
            exit::FAILED,
            format!("{} exists (--force overwrites it)", path.display()),
        ));
    }
    let wanted = match &invocation.command {
        Command::ParamDump { file, force: false } if file.exists() => {
            return Err(Fail::new(
                exit::FAILED,
                format!("{} exists (--force overwrites it)", file.display()),
            ));
        }
        Command::ParamLoad { file, .. } => Some(read_param_file(file)?),
        _ => None,
    };
    wait_for_vehicle(session, invocation.timeout, echo)?;
    let duration = |default| invocation.duration.unwrap_or(default);
    match &invocation.command {
        Command::Status => status(session, access, duration(DEFAULT_DEVICES), out, echo),
        Command::Devices => devices(session, duration(DEFAULT_DEVICES), out, echo),
        Command::Texts => texts(session, duration(DEFAULT_TEXTS), out),
        Command::Watch => watch(session, duration(DEFAULT_WATCH), out),
        Command::ParamList => {
            wait_for_params(session, access, echo)?;
            let state = session.state();
            for param in state.params.params.values() {
                writeln!(
                    out,
                    "{}\t{}\t{}",
                    param.name,
                    param.value(state.params.encoding),
                    param.kind.name()
                )?;
            }
            Ok(())
        }
        Command::ParamGet(name) => {
            wait_for_params(session, access, echo)?;
            let state = session.state();
            let Some(param) = state.params.params.get(name) else {
                return Err(Fail::new(exit::FAILED, format!("unknown parameter {name}")));
            };
            writeln!(
                out,
                "{}\t{}\t{}",
                param.name,
                param.value(state.params.encoding),
                param.kind.name()
            )?;
            Ok(())
        }
        Command::ParamSet { name, value_meas } => {
            wait_for_params(session, access, echo)?;
            param_set(session, name, *value_meas, out, echo)
        }
        Command::ParamDump { file, .. } => {
            wait_for_params(session, access, echo)?;
            let state = session.state();
            std::fs::write(file, param_file::to_text(&state.params)).map_err(|e| {
                Fail::new(
                    exit::FAILED,
                    format!("cannot write {}: {e}", file.display()),
                )
            })?;
            writeln!(
                out,
                "wrote {} parameters to {}",
                state.params.params.len(),
                file.display()
            )?;
            Ok(())
        }
        Command::ParamLoad { dry_run, .. } => {
            wait_for_params(session, access, echo)?;
            param_load(session, &wanted.unwrap_or_default(), *dry_run, out, echo)
        }
        Command::Record(path) => record(session, path, duration(DEFAULT_RECORD), out, echo),
        Command::LogsList => logs_list(session, out, echo),
        Command::LogsGet {
            number,
            output,
            force,
        } => {
            let fast = invocation.logs_route.asks_fast(&invocation.endpoint);
            logs_get(session, *number, output.as_deref(), *force, fast, out, echo)
        }
        Command::MissionUpload { .. } => {
            let (points, return_height) = upload.unwrap_or_default();
            let state = mission_run(
                session,
                SessionCommand::UploadMission {
                    items: points.clone(),
                    return_height_m: return_height,
                },
                echo,
            )?;
            mission_verdict("upload", &state)?;
            writeln!(
                out,
                "verified\t{} waypoints\treturn height {return_height} m\tplan id {:#010X}",
                points.len(),
                state.vehicle.as_ref().map_or(0, |v| v.plan_id)
            )?;
            Ok(())
        }
        Command::MissionClear => {
            let state = mission_run(session, SessionCommand::ClearMission, echo)?;
            mission_verdict("clear", &state)?;
            writeln!(
                out,
                "verified\t0 waypoints\tplan id {:#010X}",
                state.vehicle.as_ref().map_or(0, |v| v.plan_id)
            )?;
            Ok(())
        }
        Command::MissionDownload { file, force } => {
            let state = mission_run(session, SessionCommand::DownloadMission, echo)?;
            mission_verdict("download", &state)?;
            let Some(list) = state.vehicle.as_ref() else {
                return Err(Fail::new(exit::FAILED, "mission download: no list arrived"));
            };
            for (seq, point) in list.items.iter().enumerate() {
                writeln!(
                    out,
                    "{seq}\t{}\t{}\t{}",
                    waypoints::degrees(point.lat_e7),
                    waypoints::degrees(point.lon_e7),
                    point.z_m
                )?;
            }
            let height = list
                .return_height_m
                .map_or("none".to_string(), |height| format!("{height} m"));
            writeln!(out, "return height\t{height}")?;
            writeln!(
                out,
                "{} waypoints\tplan id {:#010X}",
                list.items.len(),
                list.plan_id
            )?;
            if let Some(path) = file {
                write_waypoints(path, &list.items, list.return_height_m, *force)?;
                writeln!(out, "written\t{}", path.display())?;
            }
            Ok(())
        }
        Command::Flight(flight) => flight_run(session, *flight, out, echo),
        command => {
            let Some(call) = mav_command(command) else {
                return Err(Fail::new(exit::FAILED, "internal error: no such command"));
            };
            send(
                session,
                SessionCommand::SendCommand {
                    command: call.command,
                    params_meas: call.params_meas,
                },
            )?;
            if matches!(command, Command::Calibrate(Calibration::Compass)) {
                writeln!(
                    out,
                    "{}: rotate the vehicle through all orientations for 30 s",
                    call.label
                )?;
            }
            follow_command(session, &call.label, out, echo)
        }
    }
}

fn flight_run(
    session: &Session,
    flight: FlightCommand,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    send(session, SessionCommand::Flight(flight))?;
    let end = wait_with(
        FLIGHT_DEADLINE,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            state.flight.last.map(Ok)
        },
        &mut || echo.pump(session),
    );
    let Some(result) = end.transpose()? else {
        return Err(Fail::new(
            exit::FAILED,
            format!("{}: gave up waiting", flight.label()),
        ));
    };
    match result.error() {
        None => {
            writeln!(out, "{}: accepted", flight.label())?;
            Ok(())
        }
        Some(error) => Err(Fail::new(exit::FAILED, error)),
    }
}

fn upload_list(path: &Path, supplied: Option<f32>) -> Result<(Vec<MissionPoint>, f32), Fail> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| Fail::new(exit::FAILED, format!("cannot read {}: {e}", path.display())))?;
    let waypoints::WaypointFile {
        points,
        return_height_m: in_file,
    } = waypoints::parse(&text)
        .map_err(|why| Fail::new(exit::FAILED, format!("{}: {why}", path.display())))?;
    match supplied.or(in_file) {
        Some(height) => Ok((points, height)),
        None => Err(Fail::new(
            exit::FAILED,
            format!(
                "{} has no return row (a last row with command 20, its altitude the return height in m above home), and the vehicle refuses a list without a return item; add the row or give the height with --return-height <m>",
                path.display()
            ),
        )),
    }
}

fn write_waypoints(
    path: &Path,
    points: &[MissionPoint],
    return_height: Option<f32>,
    force: bool,
) -> Outcome {
    let mut options = OpenOptions::new();
    options.write(true);
    if force {
        options.create(true).truncate(true);
    } else {
        options.create_new(true);
    }
    let mut file = options.open(path).map_err(|e| {
        Fail::new(
            exit::FAILED,
            format!("cannot create {}: {e}", path.display()),
        )
    })?;
    file.write_all(waypoints::to_wpl(points, return_height).as_bytes())
        .map_err(|e| {
            Fail::new(
                exit::FAILED,
                format!("cannot write {}: {e}", path.display()),
            )
        })
}

fn mission_run(
    session: &Session,
    command: SessionCommand,
    echo: &mut Echo,
) -> Result<MissionsState, Fail> {
    let before = session.state().missions.runs;
    send(session, command)?;
    let ended = wait_with(
        MISSION_DEADLINE,
        || {
            let state = session.state();
            if state.missions.runs == before {
                return None;
            }
            matches!(
                state.missions.status,
                MissionStatus::Verified | MissionStatus::Complete | MissionStatus::Failed { .. }
            )
            .then(|| state.missions.clone())
        },
        &mut || echo.pump(session),
    );
    ended.ok_or_else(|| Fail::new(exit::FAILED, "the mission operation did not end in time"))
}

fn mission_verdict(what: &str, state: &MissionsState) -> Outcome {
    let MissionStatus::Failed { reason, phase } = &state.status else {
        return Ok(());
    };
    let why = match reason {
        MissionFailure::Refused(result) => {
            format!(
                "refused by the vehicle: {result:?} ({}): {}",
                *result as u32,
                result_meaning(*result)
            )
        }
        other => other.to_string(),
    };
    let stage = match phase {
        MissionPhase::Transfer => "",
        MissionPhase::ReadBack => " (read-back)",
    };
    let holds = state.vehicle.as_ref().map_or(String::new(), |v| {
        format!(
            "; the vehicle holds {} waypoints{}, plan id {:#010X}",
            v.items.len(),
            v.return_height_m
                .map_or(String::new(), |h| format!(", return height {h} m")),
            v.plan_id
        )
    });
    let code = match reason {
        MissionFailure::LinkLost | MissionFailure::NoVehicle => exit::NO_VEHICLE,
        _ => exit::FAILED,
    };
    Err(Fail::new(
        code,
        format!("mission {what} failed{stage}: {why}{holds}"),
    ))
}

fn wait<T>(deadline: Duration, check: impl FnMut() -> Option<T>) -> Option<T> {
    wait_with(deadline, check, &mut || {})
}

fn wait_with<T>(
    deadline: Duration,
    mut check: impl FnMut() -> Option<T>,
    between: &mut dyn FnMut(),
) -> Option<T> {
    let end = Instant::now() + deadline;
    loop {
        let found = check();
        between();
        if let Some(found) = found {
            return Some(found);
        }
        if Instant::now() >= end {
            return None;
        }
        std::thread::sleep(POLL);
    }
}

fn closed(state: &VehicleState) -> Option<Fail> {
    match &state.link.status {
        LinkStatus::Closed(reason) => Some(Fail::new(
            exit::NO_VEHICLE,
            format!("the link closed: {reason}"),
        )),
        _ => None,
    }
}

fn wait_for_vehicle(session: &Session, timeout: Duration, echo: &mut Echo) -> Outcome {
    let seen = wait_with(
        timeout,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            (state.link.status == LinkStatus::Connected && state.link.vehicle.is_some())
                .then_some(Ok(()))
        },
        &mut || echo.pump(session),
    );
    seen.unwrap_or_else(|| {
        Err(Fail::new(
            exit::NO_VEHICLE,
            format!(
                "no heartbeat from a vehicle within {} s",
                timeout.as_secs_f64()
            ),
        ))
    })
}

fn send(session: &Session, command: SessionCommand) -> Outcome {
    let before = session.state().link.refused.as_ref().map_or(0, |r| r.count);
    let name = command.name();
    session.send(command);
    match &session.state().link.refused {
        Some(refused) if refused.count > before => Err(Fail::new(
            exit::REFUSED,
            format!("{} ({name})", Refused::TEXT),
        )),
        _ => Ok(()),
    }
}

fn wait_for_params(session: &Session, access: Access, echo: &mut Echo) -> Outcome {
    let mut began = true;
    let echoes_before = echo_count(&session.state());
    if access == Access::Operate {
        send(session, SessionCommand::RefreshParams)?;
        began = false;
    }
    let result = wait_with(
        LIST_DEADLINE,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            began = began
                || matches!(state.params.fetch, FetchStatus::Fetching { .. })
                || echo_count(&state) > echoes_before;
            if !began {
                return None;
            }
            match &state.params.fetch {
                FetchStatus::Complete => Some(Ok(())),
                FetchStatus::Failed(why) => Some(Err(Fail::new(
                    exit::FAILED,
                    format!("the parameter list failed: {why}"),
                ))),
                _ => None,
            }
        },
        &mut || echo.pump(session),
    );
    result.unwrap_or_else(|| {
        let state = session.state();
        let how = match &state.params.fetch {
            FetchStatus::Fetching { received, expected } => {
                format!("{received} of {expected} received")
            }
            _ => "none received".to_string(),
        };
        Err(Fail::new(
            exit::FAILED,
            format!("the parameter list did not arrive in time ({how})"),
        ))
    })
}

fn param_set(
    session: &Session,
    name: &str,
    number: f64,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    let (value, before_echoes) = {
        let state = session.state();
        let Some(param) = state.params.params.get(name) else {
            return Err(Fail::new(exit::FAILED, format!("unknown parameter {name}")));
        };
        let Some(value) = param.kind.value_from(number) else {
            return Err(Fail::new(
                exit::FAILED,
                format!(
                    "{number} does not fit the type {} of {name}",
                    param.kind.name()
                ),
            ));
        };
        (value, echo_count(&state))
    };
    send(
        session,
        SessionCommand::SetParam {
            name: name.to_string(),
            value,
        },
    )?;
    use gcs_mavlink::services::params::WriteStatus;
    let result = wait_with(
        WRITE_DEADLINE,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            match state.params.writes.get(name) {
                Some(WriteStatus::Pending { .. }) => None,
                Some(WriteStatus::Refused { in_effect, .. }) => Some(Err(Fail::new(
                    exit::FAILED,
                    format!("{name}: asked {value}, the vehicle keeps {in_effect}"),
                ))),
                Some(WriteStatus::Unanswered { .. }) => Some(Err(Fail::new(
                    exit::FAILED,
                    format!("{name}: no echo from the vehicle"),
                ))),
                None if echo_count(&state) > before_echoes => Some(Ok(())),
                None => None,
            }
        },
        &mut || echo.pump(session),
    );
    let mut result = result.unwrap_or_else(|| {
        Err(Fail::new(
            exit::FAILED,
            format!("{name}: no echo from the vehicle in time"),
        ))
    });
    let refused = matches!(
        session.state().params.writes.get(name),
        Some(WriteStatus::Refused { .. })
    );
    if refused {
        let printed = echo.printed;
        let end = Instant::now() + REASON_GRACE;
        while Instant::now() < end {
            echo.pump(session);
            let confirmed = {
                let state = session.state();
                !state.params.writes.contains_key(name)
                    && state.params.value(name).is_some_and(|now| now == value)
            };
            if confirmed {
                result = Ok(());
                break;
            }
            if echo.printed != printed {
                break;
            }
            std::thread::sleep(POLL);
        }
    }
    let state = session.state();
    if let Some(param) = state.params.params.get(name) {
        writeln!(
            out,
            "{}\t{}\t{}",
            param.name,
            param.value(state.params.encoding),
            param.kind.name()
        )?;
    }
    result
}

fn read_param_file(file: &Path) -> Result<Vec<ParamEntry>, Fail> {
    let text = std::fs::read_to_string(file)
        .map_err(|e| Fail::new(exit::FAILED, format!("cannot read {}: {e}", file.display())))?;
    param_file::parse(&text)
        .map_err(|why| Fail::new(exit::FAILED, format!("{}: {why}", file.display())))
}

fn is_armed(state: &VehicleState) -> bool {
    state
        .messages
        .entry("HEARTBEAT", 0)
        .is_some_and(|entry| match entry.number_meas("base_mode") {
            Some(mode) => (mode as u32) & 128 != 0,
            None => entry
                .text("base_mode")
                .is_some_and(|text| text.contains("SAFETY_ARMED")),
        })
}

fn param_load(
    session: &Session,
    wanted: &[ParamEntry],
    dry_run: bool,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    let (changes, problems, texts_from) = {
        let state = session.state();
        let (changes, problems) = param_file::changes(&state.params, wanted);
        for (name, value) in &changes {
            let vehicle = state
                .params
                .value(name)
                .map_or_else(|| "?".to_string(), |v| v.to_string());
            writeln!(out, "{name}\t{vehicle}\t{value}")?;
        }
        (changes, problems, state.texts.total)
    };
    for problem in &problems {
        writeln!(out, "problem\t{problem}")?;
    }
    if !problems.is_empty() {
        return Err(Fail::new(
            exit::FAILED,
            format!("{} problems in the file, nothing written", problems.len()),
        ));
    }
    if dry_run {
        writeln!(
            out,
            "dry run: {} differences, nothing written",
            changes.len()
        )?;
        return Ok(());
    }
    if changes.is_empty() {
        writeln!(out, "loaded 0 values, 0 refused, 0 unanswered")?;
        return Ok(());
    }
    if is_armed(&session.state()) {
        return Err(Fail::new(
            exit::FAILED,
            "the vehicle is armed, nothing written (disarm first)",
        ));
    }
    for (name, value) in &changes {
        send(
            session,
            SessionCommand::SetParam {
                name: name.clone(),
                value: *value,
            },
        )?;
    }
    let tally = |session: &Session| {
        let state = session.state();
        let (mut confirmed, mut refused, mut unanswered, mut waiting) = (0, 0, 0, 0);
        for (name, value) in &changes {
            match state.params.writes.get(name) {
                Some(WriteStatus::Refused { .. }) => refused += 1,
                Some(WriteStatus::Unanswered { .. }) => unanswered += 1,
                Some(WriteStatus::Pending { .. }) => waiting += 1,
                None if state.params.value(name) == Some(*value) => confirmed += 1,
                None => waiting += 1,
            }
        }
        (confirmed, refused, unanswered, waiting, closed(&state))
    };
    let deadline = WRITE_DEADLINE + Duration::from_millis(500) * changes.len() as u32;
    let settled = wait_with(
        deadline,
        || {
            let (_, _, _, waiting, closed) = tally(session);
            if let Some(fail) = closed {
                return Some(Err(fail));
            }
            (waiting == 0).then_some(Ok(()))
        },
        &mut || echo.pump(session),
    );
    if let Some(Err(fail)) = settled {
        return Err(fail);
    }
    let end = Instant::now() + REASON_GRACE;
    while Instant::now() < end && tally(session).1 > 0 {
        echo.pump(session);
        std::thread::sleep(POLL);
    }
    let end = Instant::now() + TEXT_WINDOW;
    while Instant::now() < end {
        echo.pump(session);
        std::thread::sleep(POLL);
    }
    echo.pump(session);
    let (confirmed, refused, mut unanswered, waiting, _) = tally(session);
    unanswered += waiting;
    let state = session.state();
    for (name, value) in &changes {
        match state.params.writes.get(name) {
            Some(WriteStatus::Refused { in_effect, .. }) => {
                writeln!(
                    out,
                    "refused\t{name}\tasked {value}, the vehicle keeps {in_effect}"
                )?;
            }
            Some(_) => writeln!(out, "no answer\t{name}")?,
            None if state.params.value(name) != Some(*value) => {
                writeln!(out, "no answer\t{name}")?;
            }
            None => {}
        }
    }
    let fresh = usize::try_from(state.texts.total.saturating_sub(texts_from))
        .unwrap_or(usize::MAX)
        .min(state.texts.entries.len());
    let reported: Vec<String> = state
        .texts
        .entries
        .iter()
        .skip(state.texts.entries.len() - fresh)
        .filter(|entry| entry.severity <= Severity::Warning)
        .map(|entry| {
            format!(
                "{}: {}",
                entry.severity.name(),
                entry.text.replace(['\n', '\t'], " ")
            )
        })
        .collect();
    if confirmed > 0 {
        writeln!(out, "not saved to flash: run param save to keep the values")?;
    }
    writeln!(
        out,
        "loaded {confirmed} values, {refused} refused, {unanswered} unanswered"
    )?;
    if !reported.is_empty() {
        writeln!(out, "the vehicle reported: {}", reported.join("; "))?;
    }
    if refused + unanswered > 0 || !reported.is_empty() {
        return Err(Fail::new(exit::FAILED, ""));
    }
    Ok(())
}

fn echo_count(state: &VehicleState) -> u64 {
    state
        .messages
        .entry("PARAM_VALUE", 0)
        .map_or(0, |entry| entry.count)
}

fn follow_command(session: &Session, label: &str, out: &mut dyn Write, echo: &mut Echo) -> Outcome {
    let mut last = String::new();
    let end = wait_with(
        COMMAND_DEADLINE,
        || {
            let record = {
                let state = session.state();
                if let Some(fail) = closed(&state) {
                    return Some(Err(fail));
                }
                state.command.clone()
            };
            let record = record?;
            let line = describe(&record);
            if line != last {
                if let Err(error) = writeln!(out, "{label}: {line}") {
                    return Some(Err(error.into()));
                }
                last = line;
            }
            if record.outstanding() {
                return None;
            }
            Some(match &record.status {
                CommandStatus::Finished { accepted: true, .. } => Ok(()),
                _ => Err(Fail::new(exit::FAILED, format!("{label}: {last}"))),
            })
        },
        &mut || echo.pump(session),
    );
    end.unwrap_or_else(|| Err(Fail::new(exit::FAILED, format!("{label}: gave up waiting"))))
}

fn describe(record: &CommandRecord) -> String {
    match &record.status {
        CommandStatus::Waiting if record.sends > 1 => {
            format!("waiting for the vehicle (send {} of 3)", record.sends)
        }
        CommandStatus::Waiting => "waiting for the vehicle".to_string(),
        CommandStatus::InProgress {
            percent: Some(percent),
        } => format!("{percent} %"),
        CommandStatus::InProgress { percent: None } => "in progress".to_string(),
        CommandStatus::Finished { text, .. } => (*text).to_string(),
        CommandStatus::NoAnswer => format!("no answer after {} sends", record.sends),
        CommandStatus::NoResult => "no result (the vehicle stopped reporting)".to_string(),
        CommandStatus::Refused(why) => format!("refused ({why})"),
    }
}

struct DeviceRow {
    device: u8,
    sender: (u8, u8),
    cells: [String; 9],
}

fn word(entry: &MessageEntry, field: &str, prefix: &str) -> String {
    entry.text(field).map_or_else(String::new, |t| {
        t.strip_prefix(prefix).unwrap_or(t).to_string()
    })
}

fn count(entry: &MessageEntry, field: &str) -> String {
    entry
        .number_meas(field)
        .map_or_else(String::new, |n| format!("{}", n as u64))
}

fn device_rows(state: &VehicleState) -> Vec<DeviceRow> {
    let mut rows: Vec<DeviceRow> = state
        .messages
        .entries
        .iter()
        .filter(|(_, entry)| entry.name == DEVICE_MESSAGE && !entry.fields.is_empty())
        .map(|(key, entry)| DeviceRow {
            device: key.instance,
            sender: (key.system_id, key.component_id),
            cells: [
                word(entry, "device_id", "MARV_DEVICE_"),
                word(entry, "state", "MARV_DEVICE_STATE_"),
                word(entry, "last_error", "MARV_DEVICE_ERROR_"),
                count(entry, "samples"),
                count(entry, "errors"),
                count(entry, "timeouts"),
                count(entry, "recoveries"),
                match entry.number_meas("last_sample_age_ms") {
                    Some(ms) if ms as u16 == u16::MAX => "never".to_string(),
                    Some(ms) => format!("{}", ms as u16),
                    None => String::new(),
                },
                entry
                    .number_meas("flags")
                    .map_or_else(String::new, |flags| flags_text(flags as u8)),
            ],
        })
        .collect();
    rows.sort_by_key(|row| (row.device, row.sender));
    rows
}

fn events_of(row: &DeviceRow) -> Vec<String> {
    let c = &row.cells;
    [&c[0], &c[1], &c[2], &c[4], &c[5]]
        .iter()
        .map(|cell| (*cell).clone())
        .collect()
}

fn device_line(row: &DeviceRow) -> String {
    row.cells.join("\t")
}

fn collect(session: &Session, duration: Duration, echo: &mut Echo) -> Outcome {
    let end = Instant::now() + duration;
    let result = wait_with(
        duration + POLL,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            (Instant::now() >= end).then_some(Ok(()))
        },
        &mut || echo.pump(session),
    );
    result.unwrap_or(Ok(()))
}

fn devices(session: &Session, duration: Duration, out: &mut dyn Write, echo: &mut Echo) -> Outcome {
    collect(session, duration, echo)?;
    let state = session.state();
    for row in device_rows(&state) {
        writeln!(out, "{}", device_line(&row))?;
    }
    Ok(())
}

fn text_line(entry: &TextEntry) -> String {
    format!(
        "{:.3}\t{}\t{}",
        entry.time.as_secs_f64(),
        entry.severity.name(),
        entry.text.replace(['\n', '\t'], " ")
    )
}

struct Echo<'a> {
    err: &'a mut dyn Write,
    cursor: TextCursor,
    on: bool,
    printed: usize,
}

impl<'a> Echo<'a> {
    fn new(err: &'a mut dyn Write, on: bool) -> Self {
        Echo {
            err,
            cursor: TextCursor::default(),
            on,
            printed: 0,
        }
    }

    fn pump(&mut self, session: &Session) {
        if !self.on {
            return;
        }
        let state = session.state();
        for entry in self.cursor.fresh(&state) {
            let _ = writeln!(
                self.err,
                "text\t{}\t{}",
                entry.severity.name(),
                entry.text.replace(['\n', '\t'], " ")
            );
            self.printed += 1;
        }
        let _ = self.err.flush();
    }
}

#[derive(Default)]
struct TextCursor {
    time: Duration,
    seen_at_time: usize,
}

impl TextCursor {
    fn fresh<'a>(&mut self, state: &'a VehicleState) -> Vec<&'a TextEntry> {
        let mut fresh = Vec::new();
        let mut skipped = 0;
        for entry in &state.texts.entries {
            if entry.time < self.time {
                continue;
            }
            if entry.time == self.time && skipped < self.seen_at_time {
                skipped += 1;
                continue;
            }
            fresh.push(entry);
        }
        if let Some(last) = fresh.last() {
            let same = fresh.iter().filter(|e| e.time == last.time).count();
            if last.time == self.time {
                self.seen_at_time += same;
            } else {
                self.time = last.time;
                self.seen_at_time = same;
            }
        }
        fresh
    }
}

fn texts(session: &Session, duration: Duration, out: &mut dyn Write) -> Outcome {
    let end = Instant::now() + duration;
    let mut cursor = TextCursor::default();
    let result = wait(duration + POLL, || {
        let state = session.state();
        if let Some(fail) = closed(&state) {
            return Some(Err(fail));
        }
        for entry in cursor.fresh(&state) {
            if let Err(error) = writeln!(out, "{}", text_line(entry)) {
                return Some(Err(error.into()));
            }
        }
        (Instant::now() >= end).then_some(Ok(()))
    });
    result.unwrap_or(Ok(()))
}

fn watch(session: &Session, duration: Duration, out: &mut dyn Write) -> Outcome {
    let end = Instant::now() + duration;
    let mut cursor = TextCursor::default();
    let mut shown: std::collections::BTreeMap<(u8, (u8, u8)), Vec<String>> = Default::default();
    let result = wait(duration + POLL, || {
        let state = session.state();
        if let Some(fail) = closed(&state) {
            return Some(Err(fail));
        }
        for row in device_rows(&state) {
            let events = events_of(&row);
            if shown.get(&(row.device, row.sender)) != Some(&events) {
                if let Err(error) = writeln!(out, "device\t{}", device_line(&row)) {
                    return Some(Err(error.into()));
                }
                shown.insert((row.device, row.sender), events);
            }
        }
        for entry in cursor.fresh(&state) {
            if let Err(error) = writeln!(out, "text\t{}", text_line(entry)) {
                return Some(Err(error.into()));
            }
        }
        (Instant::now() >= end).then_some(Ok(()))
    });
    result.unwrap_or(Ok(()))
}

fn health(state: &VehicleState) -> Option<String> {
    let entry = state.messages.entry("SYS_STATUS", 0)?;
    let field = entry
        .fields
        .iter()
        .find(|f| f.name == "onboard_control_sensors_health")?;
    Some(match &field.value {
        FieldValue::Text(text) if text.trim().is_empty() => "none".to_string(),
        FieldValue::Text(text) => text.clone(),
        FieldValue::Number { value_meas: n } if *n == 0.0 => "none".to_string(),
        FieldValue::Number { value_meas: n } => format!("0x{:x}", *n as u64),
    })
}

fn status(
    session: &Session,
    access: Access,
    duration: Duration,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    collect(session, duration, echo)?;
    let state = session.state();
    let Some(vehicle) = &state.link.vehicle else {
        return Err(Fail::new(exit::NO_VEHICLE, "no vehicle"));
    };
    writeln!(
        out,
        "vehicle\tsystem={} component={} type={}",
        vehicle.system_id, vehicle.component_id, vehicle.mav_type
    )?;
    let role = match access {
        Access::Operate => "Operate",
        Access::Configure => "Configure",
    };
    writeln!(out, "role\t{role}")?;
    writeln!(
        out,
        "health\t{}",
        health(&state).unwrap_or_else(|| "not received".to_string())
    )?;
    writeln!(out, "devices\t{}", device_rows(&state).len())?;
    let skip = state.texts.entries.len().saturating_sub(STATUS_TEXTS);
    for entry in state.texts.entries.iter().skip(skip) {
        writeln!(out, "text\t{}", text_line(entry))?;
    }
    Ok(())
}

fn record(
    session: &Session,
    path: &std::path::Path,
    duration: Duration,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    let file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|e| {
            Fail::new(
                exit::FAILED,
                format!(
                    "cannot create {} (an existing file is never overwritten): {e}",
                    path.display()
                ),
            )
        })?;
    let label = path.display().to_string();
    send(
        session,
        SessionCommand::StartLog {
            sink: LogSink::new(file),
            label,
        },
    )?;
    let started = wait_with(
        Duration::from_secs(2),
        || {
            let state = session.state();
            (state.log.recording.is_some() || state.log.error.is_some()).then_some(())
        },
        &mut || echo.pump(session),
    );
    if started.is_none() || session.state().log.error.is_some() {
        let why = session.state().log.error.clone().unwrap_or_default();
        return Err(Fail::new(
            exit::FAILED,
            format!("the recording did not start {why}"),
        ));
    }
    let end = Instant::now() + duration;
    let result = wait_with(
        duration + POLL,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            if let Some(why) = &state.log.error {
                return Some(Err(Fail::new(
                    exit::FAILED,
                    format!("the recording stopped: {why}"),
                )));
            }
            (Instant::now() >= end).then_some(Ok(()))
        },
        &mut || echo.pump(session),
    );
    let result = result.unwrap_or(Ok(()));
    let _ = send(session, SessionCommand::StopLog);
    let _ = wait_with(
        Duration::from_secs(2),
        || session.state().log.recording.is_none().then_some(()),
        &mut || echo.pump(session),
    );
    let state = session.state();
    writeln!(
        out,
        "recorded\t{}\t{} frames\t{} bytes",
        path.display(),
        state.log.frames,
        state.log.bytes
    )?;
    result
}

fn fetch_logs(session: &Session, echo: &mut Echo) -> Result<LogList, Fail> {
    let before = session.state().logs.lists;
    send(session, SessionCommand::ListLogs)?;
    let result = wait_with(
        LOGS_LIST_DEADLINE,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            if state.logs.lists == before {
                return None;
            }
            match &state.logs.list {
                ListStatus::Done(list) => Some(Ok(list.clone())),
                ListStatus::Failed(why) => Some(Err(Fail::new(
                    exit::FAILED,
                    format!("the list of logs failed: {why}"),
                ))),
                _ => None,
            }
        },
        &mut || echo.pump(session),
    );
    result.unwrap_or_else(|| {
        Err(Fail::new(
            exit::FAILED,
            "the list of logs did not arrive in time",
        ))
    })
}

fn logs_list(session: &Session, out: &mut dyn Write, echo: &mut Echo) -> Outcome {
    let list = fetch_logs(session, echo)?;
    if list.logs.is_empty() {
        return Err(Fail::new(exit::OK, "no logs on the vehicle"));
    }
    for log in &list.logs {
        writeln!(out, "{}\t{}", log.number, log.size)?;
    }
    writeln!(out, "last\t{}", list.last_log_num)?;
    Ok(())
}

fn log_file_name(number: u16) -> PathBuf {
    PathBuf::from(format!("{number:08}.BIN"))
}

fn download_summary(number: u16, state: &VehicleState) -> String {
    let Some(download) = state.logs.download.as_ref() else {
        return String::new();
    };
    let seconds = download
        .ended
        .unwrap_or(download.started)
        .saturating_sub(download.started)
        .as_secs_f64();
    let rate = if seconds > 0.0 {
        f64::from(download.done) / 1e6 / seconds
    } else {
        0.0
    };
    let mut line = format!(
        "speed of log {number}: {} bytes in {seconds:.2} s = {rate:.3} MB/s, mode {}",
        download.done,
        state.logs.mode.name()
    );
    if let Some(why) = &state.logs.fallback {
        line.push_str(&format!(" (fast mode not used: {why})"));
    }
    line
}

fn logs_get(
    session: &Session,
    number: u16,
    output: Option<&Path>,
    force: bool,
    fast: bool,
    out: &mut dyn Write,
    echo: &mut Echo,
) -> Outcome {
    let list = fetch_logs(session, echo)?;
    let Some(log) = list.logs.iter().find(|log| log.number == number) else {
        let listed: Vec<String> = list.logs.iter().map(|l| l.number.to_string()).collect();
        let listed = if listed.is_empty() {
            "none".to_string()
        } else {
            listed.join(" ")
        };
        return Err(Fail::new(
            exit::FAILED,
            format!("log {number} is not on the vehicle (logs: {listed})"),
        ));
    };
    let size = log.size;
    let path = output.map_or_else(|| log_file_name(number), Path::to_path_buf);
    let mut options = std::fs::OpenOptions::new();
    options.write(true);
    if force {
        options.create(true).truncate(true);
    } else {
        options.create_new(true);
    }
    let file = options.open(&path).map_err(|e| {
        let hint = if e.kind() == io::ErrorKind::AlreadyExists {
            " (it exists: --force overwrites it)"
        } else {
            ""
        };
        Fail::new(
            exit::FAILED,
            format!("cannot create {}{hint}: {e}", path.display()),
        )
    })?;
    let before = session.state().logs.downloads;
    let sink = LogSink::new(BufWriter::with_capacity(FILE_BUFFER, file));
    send(
        session,
        if fast {
            SessionCommand::DownloadLogFast { number, size, sink }
        } else {
            SessionCommand::DownloadLog { number, size, sink }
        },
    )?;
    let deadline = LOGS_GET_BASE + Duration::from_secs(u64::from(size) / LOGS_GET_BYTES_PER_S);
    let mut last_line: Option<Instant> = None;
    let result = wait_with(
        deadline,
        || {
            let state = session.state();
            if let Some(fail) = closed(&state) {
                return Some(Err(fail));
            }
            if state.logs.downloads == before {
                return None;
            }
            let download = state.logs.download.as_ref()?;
            match &download.status {
                DownloadStatus::Running => None,
                DownloadStatus::Done => Some(Ok(())),
                DownloadStatus::Failed(why) => Some(Err(Fail::new(
                    exit::FAILED,
                    format!(
                        "log {number}: {why}; {} of {size} bytes are in {}",
                        download.done,
                        path.display()
                    ),
                ))),
                DownloadStatus::Cancelled => Some(Err(Fail::new(
                    exit::FAILED,
                    format!("log {number}: cancelled"),
                ))),
            }
        },
        &mut || {
            echo.pump(session);
            if last_line.is_some_and(|at| at.elapsed() < PROGRESS_EVERY) {
                return;
            }
            let state = session.state();
            let Some(download) = state.logs.download.as_ref() else {
                return;
            };
            if state.logs.downloads == before {
                return;
            }
            if download.status == DownloadStatus::Running {
                last_line = Some(Instant::now());
                let percent = u64::from(download.done) * 100 / u64::from(size.max(1));
                let _ = writeln!(
                    echo.err,
                    "log {number}: {} of {size} bytes ({percent} %)",
                    download.done
                );
            }
        },
    );
    let result = result.unwrap_or_else(|| {
        session.send(SessionCommand::CancelLogDownload);
        let _ = wait_with(
            EXIT_WAIT + Duration::from_secs(1),
            || {
                let state = session.state();
                let ended = state
                    .logs
                    .download
                    .as_ref()
                    .is_some_and(|download| download.status != DownloadStatus::Running);
                (ended || closed(&state).is_some()).then_some(())
            },
            &mut || {},
        );
        let done = session.state().logs.download.as_ref().map_or(0, |d| d.done);
        Err(Fail::new(
            exit::FAILED,
            format!(
                "log {number}: gave up waiting; {done} of {size} bytes are in {}",
                path.display()
            ),
        ))
    });
    let _ = writeln!(echo.err, "{}", download_summary(number, &session.state()));
    result?;
    writeln!(out, "downloaded\t{}\t{size} bytes", path.display())?;
    Ok(())
}
