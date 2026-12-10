//! Motors view: the four ESCs from `ESC_STATUS` (rpm, voltage, current) and `ESC_INFO` (online,
//! temperature, error counters), `docs/link-contract.md` section 14, and the motor test controls of
//! section 15: a strip above the four boxes and a Spin button in each box. Nothing is sent without a click.

use std::time::Duration;

use eframe::egui::{self, Color32, RichText};
use gcs_mavlink::dialect::MavCmd;
use gcs_mavlink::services::messages::{MessageEntry, MessageStore, Series};
use gcs_mavlink::{Command, CommandStatus, VehicleState};

use super::actions;
use super::devices;
use super::plot;
use super::sensors::{self, Preset};
use super::{View, ViewCtx};
use crate::status::{self, GREEN, GREY, RED, YELLOW};
use crate::theme;

const STATUS: &str = "ESC_STATUS";
const INFO: &str = "ESC_INFO";
/// A message older than this is shown grey (the HUD's `ATTITUDE_STALE`).
const STALE_AFTER: Duration = Duration::from_secs(2);
/// Two `ESC_INFO` further apart than this give no error percentage.
const MAX_INFO_GAP_US: u64 = 60_000_000;
/// `MARV_DEVICE` of the ESCs.
const ESC_DEVICE: u8 = 12;
/// `ESC_INFO.temperature` when the ESC gave none.
const NO_TEMPERATURE: f64 = 32_767.0;
const PLOT_HEIGHT: f32 = 220.0;

/// The four rpm series as one preset, so the plot is drawn as the Sensors tab draws its own.
const RPM: Preset = Preset {
    title: "Motor speed (rpm)",
    message: STATUS,
    instance: 0,
    fields: &["rpm[0]", "rpm[1]", "rpm[2]", "rpm[3]"],
    scale: 1.0,
    unavailable: &[],
};

/// The motor test limits of `docs/link-contract.md` section 15: throttle in percent, duration in seconds.
const PERCENT_MIN: f64 = 0.05;
const PERCENT_MAX: f64 = 5.0;
const SECONDS_MIN: f64 = 0.1;
const SECONDS_MAX: f64 = 3.0;
const PERCENT_DEFAULT: f64 = 5.0;
const SECONDS_DEFAULT: f64 = 2.0;
/// Why Spin is disabled while the switch is off.
const SWITCH_OFF: &str =
    "switch on \"Propellers are removed and I accept the risk\" to spin a motor";

pub struct Motors {
    /// "Propellers are removed and I accept the risk": off at every session.
    confirmed: bool,
    percent_text: String,
    seconds_text: String,
    /// The motor (1 to 4) last spun, which Stop addresses.
    last_motor: Option<u8>,
}

impl Default for Motors {
    fn default() -> Self {
        Self {
            confirmed: false,
            percent_text: format!("{PERCENT_DEFAULT:.2}"),
            seconds_text: format!("{SECONDS_DEFAULT:.1}"),
            last_motor: None,
        }
    }
}

/// The value of a text field: its number rounded to hundredths and kept within `min..=max`; `min`
/// when the text is not a finite number (a garbled entry fails low, to `min`).
pub fn clamp_field(text: &str, min: f64, max: f64) -> f64 {
    let value = text
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .unwrap_or(min);
    ((value * 100.0).round() / 100.0).clamp(min, max)
}

/// The seven parameters of `MAV_CMD_DO_MOTOR_TEST` for a spin of `motor` (1 to 4) at `percent` for
/// `seconds`: percent throttle type, one motor, board order.
pub fn spin_params(motor: u8, percent: f64, seconds: f64) -> [f32; 7] {
    [
        f32::from(motor),
        0.0,
        percent as f32,
        seconds as f32,
        1.0,
        2.0,
        0.0,
    ]
}

/// The parameters of the stop of `motor`: throttle 0, the duration is ignored.
pub fn stop_params(motor: u8) -> [f32; 7] {
    spin_params(motor, 0.0, 0.0)
}

fn motor_test(params: [f32; 7]) -> Command {
    Command::SendCommand {
        command: MavCmd::MAV_CMD_DO_MOTOR_TEST,
        params,
    }
}

/// After a refused or failed motor test command: the vehicle's latest STATUSTEXT since it started.
fn refusal_text(state: &VehicleState) -> Option<&str> {
    let record = state.command.as_ref()?;
    let refused = matches!(
        record.status,
        CommandStatus::Finished {
            accepted: false,
            ..
        }
    );
    if record.command != 209 || !refused {
        return None;
    }
    state
        .texts
        .entries
        .iter()
        .rev()
        .find(|t| t.time >= record.started)
        .map(|t| t.text.as_str())
}

/// What one `ESC_INFO` says about the error counters of one ESC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InfoSample {
    pub time_usec: u64,
    pub counter: u16,
    pub error_count: u32,
}

/// The share of the exchanges between two `ESC_INFO` in which the ESC gave no valid reply, in percent:
/// 100 x change of `error_count` / change of `counter` (modulo 65536). `None` when the two are more
/// than 60 s apart, when `time_usec` went back, or when the counter did not move.
pub fn error_percent(previous: InfoSample, latest: InfoSample) -> Option<f64> {
    let elapsed = latest.time_usec.checked_sub(previous.time_usec)?;
    if elapsed > MAX_INFO_GAP_US {
        return None;
    }
    let exchanges = latest.counter.wrapping_sub(previous.counter);
    if exchanges == 0 {
        return None;
    }
    let errors = latest.error_count.wrapping_sub(previous.error_count);
    Some(100.0 * f64::from(errors) / f64::from(exchanges))
}

/// The two latest `ESC_INFO` of ESC `index` as the store's 60 s series keep them; `None` while there are
/// fewer than two, or when the three series do not agree on the time of their last two points.
fn info_samples(store: &MessageStore, index: usize) -> Option<(InfoSample, InfoSample)> {
    let error_field = format!("error_count[{index}]");
    let last_two = |field: &str| -> Option<[[f64; 2]; 2]> {
        let points = &store.series(INFO, 0, field)?.points;
        let n = points.len();
        (n >= 2).then(|| [points[n - 2], points[n - 1]])
    };
    let time = last_two("time_usec")?;
    let counter = last_two("counter")?;
    let errors = last_two(&error_field)?;
    if (0..2).any(|k| time[k][0] != counter[k][0] || time[k][0] != errors[k][0]) {
        return None;
    }
    let sample = |k: usize| InfoSample {
        time_usec: time[k][1] as u64,
        counter: counter[k][1] as u16,
        error_count: errors[k][1] as u32,
    };
    Some((sample(0), sample(1)))
}

/// How old a message is: `None` when it never arrived.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Age {
    Never,
    Fresh,
    Stale,
}

pub(super) fn age_of(entry: Option<&MessageEntry>, now: Option<Duration>) -> Age {
    let Some(entry) = entry else {
        return Age::Never;
    };
    match now {
        Some(now) if now.saturating_sub(entry.last_seen) <= STALE_AFTER => Age::Fresh,
        _ => Age::Stale,
    }
}

/// The colour of a value: its own when the message is fresh, grey otherwise.
fn value_colour(age: Age, fresh: Color32) -> Color32 {
    if age == Age::Fresh { fresh } else { GREY }
}

/// The frame of a box: green online, red offline, grey when that is not known or not current.
pub(super) fn frame_colour(online: Option<bool>, info: Age) -> Color32 {
    match (online, info) {
        (Some(true), Age::Fresh) => GREEN,
        (Some(false), Age::Fresh) => RED,
        _ => GREY,
    }
}

pub(super) fn voltage_text(volts: Option<f64>) -> String {
    volts
        .filter(|v| v.is_finite())
        .map_or_else(|| "n/a".to_string(), |v| format!("{v:.2} V"))
}

fn current_text(amps: Option<f64>) -> String {
    amps.filter(|a| a.is_finite())
        .map_or_else(|| "n/a".to_string(), |a| format!("{a:.2} A"))
}

/// `ESC_INFO.temperature` is in cdegC; 32767 (INT16_MAX) means the ESC gave none.
pub(super) fn temperature_text(centidegrees: Option<f64>) -> String {
    centidegrees
        .filter(|t| t.is_finite() && *t != NO_TEMPERATURE)
        .map_or_else(|| "n/a".to_string(), |t| format!("{:.1} °C", t / 100.0))
}

fn error_text(percent: Option<f64>) -> String {
    percent.map_or_else(|| "—".to_string(), |p| format!("{p:.1} %"))
}

pub(super) fn rpm_text(rpm: Option<f64>) -> String {
    rpm.filter(|r| r.is_finite())
        .map_or_else(|| "n/a".to_string(), |r| format!("{r:.0}"))
}

/// Whether ESC `index` is online by `ESC_INFO.info`; `None` when there is no `info`.
pub(super) fn online(info: Option<&MessageEntry>, index: usize) -> Option<bool> {
    let bits = info?.number("info")? as u32;
    Some(bits >> index & 1 == 1)
}

/// ESCs online of the `count` that `ESC_INFO` announces (at most 4), with that count.
pub(super) fn online_count(info: &MessageEntry) -> Option<(usize, usize)> {
    let count = (info.number("count")? as usize).min(4);
    let n = (0..count)
        .filter(|&i| online(Some(info), i) == Some(true))
        .count();
    Some((n, count))
}

/// The link type: `ESC_CONNECTION_TYPE_DSHOT` reads "DShot".
fn link_text(info: &MessageEntry) -> String {
    match info.text("connection_type") {
        Some(text) => match devices::variant(text, "ESC_CONNECTION_TYPE_").as_str() {
            "DSHOT" => "DShot".to_string(),
            other => other.to_string(),
        },
        None => info
            .number("connection_type")
            .map_or_else(|| "—".to_string(), |n| format!("type {n}")),
    }
}

impl View for Motors {
    fn name(&self) -> &'static str {
        "Motors"
    }

    fn session_changed(&mut self) {
        *self = Self::default();
    }

    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut ViewCtx) {
        let store = &cx.state.messages;
        let status = store.entry(STATUS, 0);
        let info = store.entry(INFO, 0);
        let status_age = age_of(status, cx.now);
        let info_age = age_of(info, cx.now);
        if status.is_none() && info.is_none() {
            ui.label("No ESC telemetry from the vehicle");
            return;
        }
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            summary(ui, store, info, info_age, status_age, status, cx.now);
        });
        ui.add_space(theme::GAP);
        let gate = status::command_gate(cx.access, cx.state, cx.now.is_some());
        let spin_reason = gate.or((!self.confirmed).then_some(SWITCH_OFF));
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            self.test_strip(ui, cx, gate, spin_reason);
        });
        ui.add_space(theme::GAP);
        let mut spin = None;
        ui.columns(4, |columns| {
            for (index, ui) in columns.iter_mut().enumerate() {
                if motor_box(
                    ui,
                    store,
                    index,
                    status,
                    info,
                    status_age,
                    info_age,
                    spin_reason,
                ) {
                    spin = Some(index as u8 + 1);
                }
            }
        });
        if let Some(motor) = spin {
            let percent = clamp_field(&self.percent_text, PERCENT_MIN, PERCENT_MAX);
            let seconds = clamp_field(&self.seconds_text, SECONDS_MIN, SECONDS_MAX);
            self.last_motor = Some(motor);
            cx.commands
                .push(motor_test(spin_params(motor, percent, seconds)));
        }
        ui.add_space(theme::GAP);
        let window = plot::window_selector(ui, "motors");
        ui.label(theme::title_text(RPM.title));
        let owned = sensors::preset_traces(store, &RPM, window);
        let traces: Vec<(String, &Series)> = owned
            .iter()
            .map(|(field, series)| (motor_name(field), series))
            .collect();
        if traces.is_empty() {
            ui.label("no data");
        } else {
            plot::draw_with_readout(ui, "motors_plot", PLOT_HEIGHT, window, &traces, "rpm");
        }
    }
}

impl Motors {
    /// "Motor test (propellers off)": the switch, the two fields, Stop and what the last test command
    /// came to. Spin itself is in each box.
    fn test_strip(
        &mut self,
        ui: &mut egui::Ui,
        cx: &mut ViewCtx,
        gate: Option<&'static str>,
        spin_reason: Option<&'static str>,
    ) {
        theme::section_title(ui, "Motor test (propellers off)");
        ui.checkbox(
            &mut self.confirmed,
            "Propellers are removed and I accept the risk",
        );
        ui.horizontal(|ui| {
            for (name, text, min, max) in [
                (
                    "Throttle (%)",
                    &mut self.percent_text,
                    PERCENT_MIN,
                    PERCENT_MAX,
                ),
                (
                    "Duration (s)",
                    &mut self.seconds_text,
                    SECONDS_MIN,
                    SECONDS_MAX,
                ),
            ] {
                let label = ui.label(name);
                let edit = ui
                    .add(egui::TextEdit::singleline(text).desired_width(50.0))
                    .labelled_by(label.id);
                if edit.lost_focus() {
                    *text = format!("{:.2}", clamp_field(text, min, max));
                }
            }
            if actions::button(ui, "Stop", gate) {
                let motor = self.last_motor.unwrap_or(1);
                cx.commands.push(motor_test(stop_params(motor)));
            }
        });
        if let Some(reason) = spin_reason {
            ui.colored_label(YELLOW, format!("Spin disabled: {reason}"));
        }
        if cx.state.command.as_ref().is_some_and(|r| r.command == 209) {
            ui.horizontal_wrapped(|ui| {
                actions::status_line(ui, cx.state);
                if let Some(text) = refusal_text(cx.state) {
                    ui.colored_label(RED, format!("Vehicle: {text}"));
                }
            });
        }
    }
}

/// `rpm[2]` is "Motor 3".
fn motor_name(field: &str) -> String {
    let index = field
        .trim_start_matches("rpm[")
        .trim_end_matches(']')
        .parse::<usize>()
        .unwrap_or(0);
    format!("Motor {}", index + 1)
}

fn summary(
    ui: &mut egui::Ui,
    store: &MessageStore,
    info: Option<&MessageEntry>,
    info_age: Age,
    status_age: Age,
    status: Option<&MessageEntry>,
    now: Option<Duration>,
) {
    ui.horizontal_wrapped(|ui| {
        let online_text = info
            .and_then(online_count)
            .map_or_else(|| "n/a".to_string(), |(n, count)| format!("{n}/{count}"));
        ui.label(
            RichText::new(format!("ESCs online {online_text}"))
                .strong()
                .color(value_colour(info_age, ui.visuals().text_color())),
        );
        ui.separator();
        match devices::rows(store, now)
            .iter()
            .find(|row| row.device == ESC_DEVICE)
        {
            Some(row) => {
                let colour = if row.stale {
                    GREY
                } else {
                    devices::state_colour(&row.state)
                };
                ui.label("ESC device");
                ui.label(RichText::new(row.state.clone()).strong().color(colour));
            }
            None => {
                ui.label("ESC device: no status");
            }
        }
        ui.separator();
        ui.label(format!(
            "Link {}",
            info.map_or_else(|| "—".to_string(), link_text)
        ));
        if let (Some(entry), Some(now)) = (status, now) {
            ui.separator();
            let age = now.saturating_sub(entry.last_seen);
            let stale = if status_age == Age::Stale {
                " (stale)"
            } else {
                ""
            };
            ui.label(format!("Updated {:.1} s ago{stale}", age.as_secs_f64()));
        }
    });
}

/// True when this box's Spin button was clicked.
#[allow(
    clippy::too_many_arguments,
    reason = "the box's messages and ages are passed as separate borrows"
)]
fn motor_box(
    ui: &mut egui::Ui,
    store: &MessageStore,
    index: usize,
    status: Option<&MessageEntry>,
    info: Option<&MessageEntry>,
    status_age: Age,
    info_age: Age,
    spin_reason: Option<&str>,
) -> bool {
    let online = online(info, index);
    let title = if online == Some(false) {
        format!("Motor {} OFFLINE", index + 1)
    } else {
        format!("Motor {}", index + 1)
    };
    let number = |entry: Option<&MessageEntry>, field: &str| {
        entry.and_then(|e| e.number(&format!("{field}[{index}]")))
    };
    let percent = info_samples(store, index).and_then(|(a, b)| error_percent(a, b));
    let normal = ui.visuals().text_color();
    let status_colour = value_colour(status_age, normal);
    let headline_colour = value_colour(status_age, ui.visuals().strong_text_color());
    let info_colour = value_colour(info_age, normal);
    let mut spin = false;
    theme::card()
        .stroke(egui::Stroke::new(
            1.0,
            frame_colour(online, info_age).gamma_multiply(0.55),
        ))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::status_dot(ui, frame_colour(online, info_age));
                ui.label(
                    RichText::new(title)
                        .strong()
                        .color(frame_colour(online, info_age)),
                );
            });
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(rpm_text(number(status, "rpm")))
                        .size(32.0)
                        .monospace()
                        .strong()
                        .color(headline_colour),
                );
                ui.label(RichText::new("rpm").color(status_colour));
            });
            let line = |ui: &mut egui::Ui, name: &str, text: String, colour: Color32| {
                ui.label(RichText::new(format!("{name} {text}")).color(colour));
            };
            line(
                ui,
                "Voltage",
                voltage_text(number(status, "voltage")),
                status_colour,
            );
            line(
                ui,
                "Temperature",
                temperature_text(number(info, "temperature")),
                info_colour,
            );
            line(
                ui,
                "Current",
                current_text(number(status, "current")),
                status_colour,
            );
            line(ui, "Errors", error_text(percent), info_colour);
            spin = actions::button(ui, "Spin", spin_reason);
        });
    spin
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(time_s: u64, counter: u16, error_count: u32) -> InfoSample {
        InfoSample {
            time_usec: time_s * 1_000_000,
            counter,
            error_count,
        }
    }

    #[test]
    fn the_error_percentage_is_errors_over_exchanges() {
        let got = error_percent(sample(10, 1000, 5), sample(11, 2000, 15)).expect("a value");
        assert!((got - 1.0).abs() < 1e-9, "{got}");
        assert_eq!(
            error_percent(sample(10, 1000, 5), sample(11, 2000, 5)),
            Some(0.0)
        );
    }

    #[test]
    fn the_counter_wraps_at_65536_and_so_does_the_error_count() {
        let got = error_percent(sample(10, 65_036, 100), sample(11, 500, 110)).expect("a value");
        // 65036 -> 500 is 1000 exchanges.
        assert!((got - 1.0).abs() < 1e-9, "{got}");
        let got =
            error_percent(sample(10, 1000, u32::MAX - 4), sample(11, 2000, 5)).expect("a value");
        assert!((got - 1.0).abs() < 1e-9, "{got}");
    }

    #[test]
    fn two_samples_more_than_60_s_apart_give_no_percentage() {
        assert_eq!(
            error_percent(sample(10, 1000, 0), sample(71, 2000, 10)),
            None
        );
        assert!(error_percent(sample(10, 1000, 0), sample(70, 2000, 10)).is_some());
    }

    #[test]
    fn time_going_back_gives_no_percentage() {
        assert_eq!(
            error_percent(sample(20, 1000, 0), sample(19, 2000, 10)),
            None
        );
    }

    #[test]
    fn a_counter_that_did_not_move_gives_no_percentage() {
        assert_eq!(
            error_percent(sample(10, 1000, 0), sample(11, 1000, 10)),
            None
        );
    }

    #[test]
    fn missing_values_read_n_a() {
        assert_eq!(voltage_text(Some(f64::NAN)), "n/a");
        assert_eq!(voltage_text(None), "n/a");
        assert_eq!(voltage_text(Some(15.5)), "15.50 V");
        assert_eq!(current_text(Some(f64::NAN)), "n/a");
        assert_eq!(temperature_text(Some(32_767.0)), "n/a");
        assert_eq!(temperature_text(Some(3_750.0)), "37.5 °C");
        assert_eq!(error_text(None), "—");
        assert_eq!(error_text(Some(1.04)), "1.0 %");
    }

    #[test]
    fn the_command_has_the_seven_parameters_of_the_table() {
        assert_eq!(
            spin_params(3, 5.0, 2.0),
            [3.0, 0.0, 5.0, 2.0, 1.0, 2.0, 0.0]
        );
        assert_eq!(
            spin_params(1, 0.05, 0.1),
            [1.0, 0.0, 0.05, 0.1, 1.0, 2.0, 0.0]
        );
        assert_eq!(stop_params(4), [4.0, 0.0, 0.0, 0.0, 1.0, 2.0, 0.0]);
    }

    #[test]
    fn a_field_is_kept_within_its_range() {
        let percent = |t: &str| clamp_field(t, PERCENT_MIN, PERCENT_MAX);
        assert_eq!(percent("2.5"), 2.5);
        assert_eq!(percent(" 0.05 "), 0.05);
        assert_eq!(percent("9"), 5.0);
        assert_eq!(percent("0"), 0.05);
        assert_eq!(percent("-3"), 0.05);
        assert_eq!(percent("5.004"), 5.0);
        assert_eq!(percent("abc"), 0.05);
        assert_eq!(percent(""), 0.05);
        assert_eq!(percent("NaN"), 0.05);
        assert_eq!(percent("inf"), 0.05);
        assert_eq!(percent("2,5"), 0.05);
        let seconds = |t: &str| clamp_field(t, SECONDS_MIN, SECONDS_MAX);
        assert_eq!(seconds("3.5"), 3.0);
        assert_eq!(seconds("0.01"), 0.1);
        assert_eq!(seconds("x"), 0.1);
        assert_eq!(seconds("2,5"), 0.1);
        assert_eq!(seconds(""), 0.1);
    }

    #[test]
    fn colours_follow_online_and_age() {
        assert_eq!(frame_colour(Some(true), Age::Fresh), GREEN);
        assert_eq!(frame_colour(Some(false), Age::Fresh), RED);
        assert_eq!(frame_colour(Some(true), Age::Stale), GREY);
        assert_eq!(frame_colour(None, Age::Never), GREY);
        assert_eq!(value_colour(Age::Stale, GREEN), GREY);
        assert_eq!(value_colour(Age::Fresh, GREEN), GREEN);
    }
}
