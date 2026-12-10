use std::collections::HashMap;
use std::io::{self, Read};
use std::path::Path;

use crate::format::Value;
use crate::reader::{Control, Progress, Reader, Record, scan};

const RCIN_GAP_US: u64 = 1_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EventSource {
    Dev,
    Msg,
    Parm,
    Gps,
    Rcin,
    Dsf,
}

impl EventSource {
    pub const ALL: [EventSource; 6] = [
        EventSource::Dev,
        EventSource::Msg,
        EventSource::Parm,
        EventSource::Gps,
        EventSource::Rcin,
        EventSource::Dsf,
    ];

    pub fn name(self) -> &'static str {
        match self {
            EventSource::Dev => "DEV",
            EventSource::Msg => "MSG",
            EventSource::Parm => "PARM",
            EventSource::Gps => "GPS",
            EventSource::Rcin => "RCIN",
            EventSource::Dsf => "DSF",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    pub time_us: u64,
    pub source: EventSource,
    pub text: String,
    pub initial: bool,
}

fn device_name(id: u32) -> String {
    match id {
        1 => "IMU1".to_owned(),
        2 => "IMU2".to_owned(),
        3 => "BARO".to_owned(),
        4 => "MAG".to_owned(),
        5 => "GNSS".to_owned(),
        6 => "BATT".to_owned(),
        7 => "RC".to_owned(),
        9 => "SD".to_owned(),
        10 => "PSRAM".to_owned(),
        11 => "LED".to_owned(),
        12 => "ESC".to_owned(),
        n => format!("device {n}"),
    }
}

fn state_name(s: u32) -> String {
    match s {
        0 => "ABSENT".to_owned(),
        1 => "STARTING".to_owned(),
        2 => "OK".to_owned(),
        3 => "DEGRADED".to_owned(),
        4 => "RECOVERING".to_owned(),
        5 => "FAILED".to_owned(),
        n => format!("state {n}"),
    }
}

fn error_name(e: u32) -> String {
    match e {
        0 => "NONE".to_owned(),
        1 => "BUS".to_owned(),
        2 => "TIMEOUT".to_owned(),
        3 => "ID_MISMATCH".to_owned(),
        4 => "CONFIG_MISMATCH".to_owned(),
        5 => "POR".to_owned(),
        6 => "STUCK".to_owned(),
        n => format!("error {n}"),
    }
}

fn gps_status_name(s: u32) -> String {
    match s {
        0 => "none".to_owned(),
        1 => "no fix".to_owned(),
        2 => "2D".to_owned(),
        3 => "3D".to_owned(),
        n => format!("status {n}"),
    }
}

fn param_text(v: f64) -> String {
    format!("{}", v as f32)
}

fn differs(a: f64, b: f64) -> bool {
    a != b && !(a.is_nan() && b.is_nan())
}

#[derive(Default)]
struct Tracker {
    events: Vec<Event>,
    dev: HashMap<u32, (u32, u32)>,
    params: HashMap<String, f64>,
    gps: Option<u32>,
    rcin_last: Option<u64>,
    dsf: Option<f64>,
    last_time: Option<u64>,
}

impl Tracker {
    fn push(&mut self, time_us: u64, source: EventSource, text: String, initial: bool) {
        self.events.push(Event {
            time_us,
            source,
            text,
            initial,
        });
    }

    fn feed(&mut self, r: &Record<'_>) {
        let Some(t) = r.time_us() else { return };
        self.last_time = Some(t);
        match r.type_name() {
            "DEV" => self.dev(r, t),
            "MSG" => {
                if let Some(Value::Text(text)) = r.get("Message") {
                    self.push(t, EventSource::Msg, text.into_owned(), false);
                }
            }
            "PARM" => self.parm(r, t),
            "GPS" => self.gps(r, t),
            "RCIN" => self.rcin(t),
            "DSF" => self.dsf(r, t),
            _ => {}
        }
    }

    fn dev(&mut self, r: &Record<'_>, t: u64) {
        let (Some(id), Some(state), Some(err)) = (
            r.number_of_meas("Id"),
            r.number_of_meas("State"),
            r.number_of_meas("Err"),
        ) else {
            return;
        };
        let (id, state, err) = (id as u32, state as u32, err as u32);
        let name = device_name(id);
        match self.dev.insert(id, (state, err)) {
            None => {
                let mut text = format!("{name} {}", state_name(state));
                if err != 0 {
                    text.push_str(&format!(" ({})", error_name(err)));
                }
                self.push(t, EventSource::Dev, text, true);
            }
            Some((old_state, old_err)) if old_state != state => {
                let mut text =
                    format!("{name}: {} -> {}", state_name(old_state), state_name(state));
                if err != 0 || err != old_err {
                    text.push_str(&format!(" ({})", error_name(err)));
                }
                self.push(t, EventSource::Dev, text, false);
            }
            Some((_, old_err)) if old_err != err => {
                let text = format!(
                    "{name}: {} (error {} -> {})",
                    state_name(state),
                    error_name(old_err),
                    error_name(err)
                );
                self.push(t, EventSource::Dev, text, false);
            }
            Some(_) => {}
        }
    }

    fn parm(&mut self, r: &Record<'_>, t: u64) {
        let (Some(Value::Text(name)), Some(value)) = (r.get("Name"), r.number_of_meas("Value"))
        else {
            return;
        };
        match self.params.get_mut(name.as_ref()) {
            None => {
                self.params.insert(name.into_owned(), value);
            }
            Some(old) => {
                if differs(*old, value) {
                    let text = format!("{name}: {} -> {}", param_text(*old), param_text(value));
                    *old = value;
                    self.push(t, EventSource::Parm, text, false);
                }
            }
        }
    }

    fn gps(&mut self, r: &Record<'_>, t: u64) {
        let Some(status) = r.number_of_meas("Status") else {
            return;
        };
        let status = status as u32;
        match self.gps.replace(status) {
            None => self.push(
                t,
                EventSource::Gps,
                format!("GPS {}", gps_status_name(status)),
                true,
            ),
            Some(old) if old != status => self.push(
                t,
                EventSource::Gps,
                format!(
                    "GPS: {} -> {}",
                    gps_status_name(old),
                    gps_status_name(status)
                ),
                false,
            ),
            Some(_) => {}
        }
    }

    fn rcin(&mut self, t: u64) {
        match self.rcin_last.replace(t) {
            None => self.push(t, EventSource::Rcin, "sticks present".to_owned(), false),
            Some(last) if t.saturating_sub(last) > RCIN_GAP_US => {
                self.push(last, EventSource::Rcin, "sticks absent".to_owned(), false);
                self.push(t, EventSource::Rcin, "sticks present".to_owned(), false);
            }
            Some(_) => {}
        }
    }

    fn dsf(&mut self, r: &Record<'_>, t: u64) {
        let Some(dp) = r.number_of_meas("Dp") else {
            return;
        };
        match self.dsf.replace(dp) {
            None => self.push(
                t,
                EventSource::Dsf,
                format!("logger: {} records dropped so far", dp as u64),
                true,
            ),
            Some(old) if dp > old => self.push(
                t,
                EventSource::Dsf,
                format!(
                    "{} records dropped ({} in all)",
                    (dp - old) as u64,
                    dp as u64
                ),
                false,
            ),
            Some(_) => {}
        }
    }

    fn finish(mut self) -> Vec<Event> {
        if let (Some(last), Some(end)) = (self.rcin_last, self.last_time)
            && end.saturating_sub(last) > RCIN_GAP_US
        {
            self.push(last, EventSource::Rcin, "sticks absent".to_owned(), false);
        }
        self.events.sort_by_key(|e| e.time_us);
        self.events
    }
}

pub fn events_with<R: Read>(
    reader: &mut Reader<R>,
    on_progress: impl FnMut(Progress) -> Control,
) -> io::Result<Option<Vec<Event>>> {
    let mut tracker = Tracker::default();
    let done = scan(reader, |r| tracker.feed(r), on_progress)?;
    Ok(done.then(|| tracker.finish()))
}

pub fn events_of<R: Read>(source: R, total: Option<u64>) -> io::Result<Vec<Event>> {
    let mut reader = Reader::new(source, total);
    Ok(events_with(&mut reader, |_| Control::Continue)?
        .expect("a pass that is never stopped completes"))
}

pub fn events(path: impl AsRef<Path>) -> io::Result<Vec<Event>> {
    let mut reader = Reader::open(path)?;
    Ok(events_with(&mut reader, |_| Control::Continue)?
        .expect("a pass that is never stopped completes"))
}
