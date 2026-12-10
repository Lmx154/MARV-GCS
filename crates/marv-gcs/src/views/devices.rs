use std::time::Duration;

use eframe::egui::{self, Color32};
use egui_extras::{Column, TableBuilder};
use gcs_mavlink::dialect::MavCmd;
use gcs_mavlink::services::messages::{
    MessageEntry, MessageKey, MessageStore, SeriesKey, flags_text,
};
use gcs_mavlink::{Command, UnsavedCalibration, VehicleState};

use super::actions;
use super::{View, ViewCtx};
use crate::status::{self, GREEN, GREY, RED, YELLOW};
use crate::theme;

const ROW_HEIGHT: f32 = 20.0;
const MESSAGE: &str = "MARV_DEVICE_STATUS";
const NEVER: u16 = u16::MAX;
pub const STALE_AFTER: Duration = Duration::from_secs(15);

const TITLES: [&str; 15] = [
    "Device",
    "State",
    "Last error",
    "Samples",
    "Samples/s",
    "Last sample",
    "Errors",
    "Timeouts",
    "Recoveries",
    "Attempts",
    "Overflows",
    "Config restored",
    "Flags",
    "Received",
    "Sender",
];

pub struct Devices {
    presets: super::presets::SensorPresets,
    compass: super::compass::Compass,
}

impl Devices {
    pub fn new(debug: super::presets::DebugFlag) -> Self {
        Self {
            presets: super::presets::SensorPresets::new(debug),
            compass: super::compass::Compass::default(),
        }
    }
}

impl View for Devices {
    fn name(&self) -> &'static str {
        "Devices"
    }

    fn session_changed(&mut self) {
        self.presets.session_changed();
        self.compass.session_changed();
    }

    fn update(&mut self, state: &VehicleState, now: Option<Duration>) {
        self.compass.update(state, now);
    }

    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut ViewCtx) {
        let gate = status::command_gate(cx.access, cx.state, cx.now.is_some());
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            calibration_buttons(ui, cx, gate);
            unsaved_bar(ui, cx, gate, self.compass.unsaved());
        });
        ui.add_space(theme::GAP_MEAS);
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            self.compass.ui(ui, cx, gate);
        });
        ui.add_space(theme::GAP_MEAS);
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            self.presets.ui(ui, cx);
        });
        ui.add_space(theme::GAP_MEAS);
        let rows = rows(&cx.state.messages, cx.now);
        if rows.is_empty() {
            ui.label("No device status yet");
            return;
        }
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            Self::table(ui, cx, gate, &rows);
        });
    }
}

impl Devices {
    fn table(ui: &mut egui::Ui, cx: &mut ViewCtx, gate: Option<&'static str>, rows: &[DeviceRow]) {
        egui::ScrollArea::horizontal()
            .id_salt("devices_table_h")
            .auto_shrink([false, true])
            .show(ui, |ui| Self::table_inner(ui, cx, gate, rows));
    }

    fn table_inner(
        ui: &mut egui::Ui,
        cx: &mut ViewCtx,
        gate: Option<&'static str>,
        rows: &[DeviceRow],
    ) {
        let mut table = TableBuilder::new(ui)
            .id_salt("devices_table")
            .striped(true)
            .vscroll(false);
        for _ in 0..TITLES.len() {
            table = table.column(Column::auto().at_least(60.0));
        }
        table
            .column(Column::remainder().at_least(60.0))
            .header(ROW_HEIGHT, |mut header| {
                for (i, title) in TITLES.into_iter().enumerate() {
                    header.col(|ui| {
                        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                        ui.label(theme::muted(title).strong());
                    });
                    if i == 0 {
                        header.col(|ui| {
                            ui.label(theme::muted("Actions").strong());
                        });
                    }
                }
            })
            .body(|body| {
                body.rows(ROW_HEIGHT, rows.len(), |mut row| {
                    let device = &rows[row.index()];
                    let colour = if device.stale {
                        GREY
                    } else {
                        state_colour(&device.state)
                    };
                    for (i, text) in device.cells().into_iter().enumerate() {
                        row.col(|ui| {
                            ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                            if i == 1 {
                                theme::status_dot(ui, colour);
                                ui.colored_label(colour, text);
                            } else if device.stale {
                                ui.label(theme::value(text).color(GREY));
                            } else if i == 0 {
                                ui.label(text);
                            } else {
                                ui.label(theme::value(text));
                            }
                        });
                        if i == 0 {
                            row.col(|ui| {
                                ui.horizontal(|ui| {
                                    if can_restart(device.device)
                                        && actions::button(ui, "Restart", gate)
                                    {
                                        cx.commands.push(device_command(device.device, 1.0));
                                    }
                                    if can_self_test(device.device)
                                        && actions::button(ui, "Self-test", gate)
                                    {
                                        cx.commands.push(device_command(device.device, 2.0));
                                    }
                                });
                            });
                        }
                    }
                });
            });
    }
}

pub fn can_restart(device: u8) -> bool {
    matches!(device, 1..=6 | SD)
}

pub const SD: u8 = 9;

pub fn can_self_test(device: u8) -> bool {
    matches!(device, 1 | 2 | 4)
}

pub(super) fn device_command(device: u8, action_meas: f32) -> Command {
    Command::SendCommand {
        command: MavCmd::MAV_CMD_MARV_DEVICE,
        params_meas: [f32::from(device), action_meas, 0.0, 0.0, 0.0, 0.0, 0.0],
    }
}

fn calibration_buttons(ui: &mut egui::Ui, cx: &mut ViewCtx, gate: Option<&'static str>) {
    let calibrate = |params: [f32; 7]| Command::SendCommand {
        command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
        params_meas: params,
    };
    let cancel_gate = status::cancel_gate(cx.access, cx.state, cx.now.is_some());
    ui.horizontal(|ui| {
        if actions::button(ui, "Calibrate gyro", gate) {
            cx.commands
                .push(calibrate([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        }
        if actions::button(ui, "Calibrate accelerometer (level)", gate) {
            cx.commands
                .push(calibrate([0.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0]));
        }
        if actions::button(ui, "Cancel calibration", cancel_gate) {
            cx.commands.push(calibrate([0.0; 7]));
        }
    });
    if let Some(reason) = gate
        && cx.access == gcs_mavlink::Access::Configure
    {
        ui.colored_label(YELLOW, reason);
    }
    ui.horizontal(|ui| {
        actions::status_line(ui, cx.state);
        if let Some(hint) = status::compass_hint(cx.state) {
            ui.colored_label(YELLOW, hint);
        }
    });
}

pub fn unsaved_text(calibration: &UnsavedCalibration) -> Option<String> {
    let kinds: Vec<&str> = [
        (calibration.gyro, "gyro"),
        (calibration.accel, "accel"),
        (calibration.compass, "compass"),
    ]
    .into_iter()
    .filter_map(|(done, name)| done.then_some(name))
    .collect();
    let list = kinds.join(", ");
    let mut chars = list.chars();
    let first = chars.next()?;
    Some(format!(
        "{}{} calibrated: in use now, not saved to flash",
        first.to_uppercase(),
        chars.as_str()
    ))
}

pub const LOST_AT_REBOOT_TEXT: &str = "unsaved calibration lost at reboot";
pub const DISCARD_TEXT: &str = "Discard returns to the saved settings and drops every unsaved change, not only the calibrations";

fn unsaved_bar(ui: &mut egui::Ui, cx: &mut ViewCtx, gate: Option<&'static str>, guided: bool) {
    if cx.state.calibration.lost_at_reboot {
        ui.colored_label(YELLOW, LOST_AT_REBOOT_TEXT);
    }
    let text = unsaved_text(&cx.state.calibration);
    if text.is_none() && !guided {
        return;
    }
    let storage = |action: f32| Command::SendCommand {
        command: MavCmd::MAV_CMD_PREFLIGHT_STORAGE,
        params_meas: [action, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    };
    ui.horizontal(|ui| {
        if let Some(text) = text {
            ui.colored_label(YELLOW, text);
        }
        if guided {
            ui.colored_label(YELLOW, super::compass::GUIDED_UNSAVED_TEXT);
        }
        if actions::button(ui, "Save to flash", gate) {
            cx.commands.push(storage(1.0));
        }
        if actions::button(ui, "Discard", gate) {
            cx.commands.push(storage(0.0));
        }
        ui.label(DISCARD_TEXT);
    });
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceRow {
    pub device: u8,
    pub name: String,
    pub state: String,
    pub last_error: String,
    pub samples: String,
    pub samples_per_second: String,
    pub last_sample: String,
    pub errors: String,
    pub timeouts: String,
    pub recoveries: String,
    pub attempts: String,
    pub overflows: String,
    pub config_restored: String,
    pub flags: String,
    pub received: String,
    pub sender: String,
    pub stale: bool,
}

impl DeviceRow {
    fn cells(&self) -> [String; 15] {
        [
            self.name.clone(),
            self.state.clone(),
            self.last_error.clone(),
            self.samples.clone(),
            self.samples_per_second.clone(),
            self.last_sample.clone(),
            self.errors.clone(),
            self.timeouts.clone(),
            self.recoveries.clone(),
            self.attempts.clone(),
            self.overflows.clone(),
            self.config_restored.clone(),
            self.flags.clone(),
            self.received.clone(),
            self.sender.clone(),
        ]
    }
}

pub fn rows(store: &MessageStore, now: Option<Duration>) -> Vec<DeviceRow> {
    let mut rows: Vec<DeviceRow> = store
        .entries
        .iter()
        .filter(|(_, entry)| entry.name == MESSAGE && !entry.fields.is_empty())
        .map(|(key, entry)| row(store, key, entry, now))
        .collect();
    rows.sort_by_key(|row| (row.device, row.sender.clone()));
    rows
}

fn row(
    store: &MessageStore,
    key: &MessageKey,
    entry: &MessageEntry,
    now: Option<Duration>,
) -> DeviceRow {
    let count = |field: &str| entry.number_meas(field).map_or_else(String::new, counter);
    let word = |field: &str, prefix: &str| {
        entry
            .text(field)
            .map_or_else(String::new, |text| variant(text, prefix))
    };
    let age = now.map(|now| now.saturating_sub(entry.last_seen));
    DeviceRow {
        device: key.instance,
        name: word("device_id", "MARV_DEVICE_"),
        state: word("state", "MARV_DEVICE_STATE_"),
        last_error: word("last_error", "MARV_DEVICE_ERROR_"),
        samples: count("samples"),
        samples_per_second: rate_of(store, key)
            .map_or_else(String::new, |rate| format!("{rate:.1}")),
        last_sample: entry
            .number_meas("last_sample_age_ms")
            .map_or_else(String::new, |ms| last_sample_text(ms as u16)),
        errors: count("errors"),
        timeouts: count("timeouts"),
        recoveries: count("recoveries"),
        attempts: count("attempts"),
        overflows: count("overflows"),
        config_restored: count("config_restored"),
        flags: entry
            .number_meas("flags")
            .map_or_else(String::new, |flags| flags_text(flags as u8)),
        received: age.map_or_else(|| "—".to_string(), received_text),
        sender: format!("{}/{}", key.system_id, key.component_id),
        stale: age.is_some_and(is_stale),
    }
}

fn counter(n: f64) -> String {
    format!("{}", n as u64)
}

pub fn variant(text: &str, prefix: &str) -> String {
    text.strip_prefix(prefix).unwrap_or(text).to_string()
}

pub fn last_sample_text(ms: u16) -> String {
    if ms == NEVER {
        "never".to_string()
    } else {
        format!("{ms} ms")
    }
}

pub fn samples_per_second_hz(previous: (u32, u32), now: (u32, u32)) -> Option<f64> {
    let milliseconds = now.0.checked_sub(previous.0).filter(|&ms| ms > 0)?;
    let samples = now.1.checked_sub(previous.1)?;
    Some(f64::from(samples) * 1000.0 / f64::from(milliseconds))
}

fn rate_of(store: &MessageStore, key: &MessageKey) -> Option<f64> {
    let last_two = |field: &str| {
        let series = store.series.get(&SeriesKey {
            system_id: key.system_id,
            component_id: key.component_id,
            message: MESSAGE.to_string(),
            instance: key.instance,
            field: field.to_string(),
        })?;
        let mut points = series.points_meas.iter().rev();
        let (latest, before) = (points.next()?, points.next()?);
        Some((*before, *latest))
    };
    let (time_before, time_now) = last_two("time_boot_ms")?;
    let (samples_before, samples_now) = last_two("samples")?;
    if time_before[0] != samples_before[0] || time_now[0] != samples_now[0] {
        return None;
    }
    samples_per_second_hz(
        (time_before[1] as u32, samples_before[1] as u32),
        (time_now[1] as u32, samples_now[1] as u32),
    )
}

pub fn is_stale(age: Duration) -> bool {
    age > STALE_AFTER
}

pub fn received_text(age: Duration) -> String {
    let text = format!("{:.1} s", age.as_secs_f64());
    if is_stale(age) {
        format!("{text} (stale)")
    } else {
        text
    }
}

pub fn state_colour(state: &str) -> Color32 {
    match state {
        "OK" => GREEN,
        "STARTING" | "DEGRADED" | "RECOVERING" => YELLOW,
        "FAILED" => RED,
        _ => GREY,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use gcs_mavlink::services::messages::{Field, FieldValue, Series};

    fn number(name: &str, value: f64) -> Field {
        Field {
            name: name.into(),
            value: FieldValue::Number { value_meas: value },
        }
    }

    fn text(name: &str, value: &str) -> Field {
        Field {
            name: name.into(),
            value: FieldValue::Text(value.into()),
        }
    }

    fn key(device: u8) -> MessageKey {
        MessageKey {
            system_id: 1,
            component_id: 1,
            message_id: 42_421,
            instance: device,
        }
    }

    fn series_key(device: u8, field: &str) -> SeriesKey {
        SeriesKey {
            system_id: 1,
            component_id: 1,
            message: MESSAGE.into(),
            instance: device,
            field: field.into(),
        }
    }

    fn put(
        store: &mut MessageStore,
        device: u8,
        name: &str,
        last_seen: Duration,
        history: &[(f64, u32, u32)],
    ) {
        let &(_, time_boot_ms, samples) = history.last().expect("one row at least");
        store.entries.insert(
            key(device),
            MessageEntry {
                name: MESSAGE.into(),
                label: format!("{MESSAGE}[{device}]"),
                count: history.len() as u64,
                rate_hz: 1.0,
                last_seen,
                fields: vec![
                    number("time_boot_ms", f64::from(time_boot_ms)),
                    number("samples", f64::from(samples)),
                    number("errors", 3.0),
                    number("timeouts", 2.0),
                    number("last_sample_age_ms", 65_535.0),
                    number("recoveries", 4.0),
                    number("attempts", 5.0),
                    number("overflows", 6.0),
                    number("config_restored", 7.0),
                    text("device_id", &format!("MARV_DEVICE_{name}")),
                    text("state", "MARV_DEVICE_STATE_OK"),
                    text("last_error", "MARV_DEVICE_ERROR_NONE"),
                    number("flags", 3.0),
                ],
            },
        );
        for (field, pick) in [("time_boot_ms", 0), ("samples", 1)] {
            let points = history
                .iter()
                .map(|&(at, time, samples)| [at, f64::from([time, samples][pick])])
                .collect();
            store.series.insert(
                series_key(device, field),
                Series {
                    points_meas: points,
                },
            );
        }
    }

    fn secs(s: f64) -> Duration {
        Duration::from_secs_f64(s)
    }

    #[test]
    fn rate_is_the_difference_of_samples_over_the_difference_of_boot_time() {
        assert_eq!(
            samples_per_second_hz((10_000, 1_000), (11_000, 1_640)),
            Some(640.0)
        );
        assert_eq!(
            samples_per_second_hz((10_000, 0), (12_000, 100)),
            Some(50.0)
        );
        assert_eq!(samples_per_second_hz((10_000, 5), (10_500, 5)), Some(0.0));
    }

    #[test]
    fn rate_is_blank_when_the_time_does_not_advance_or_a_counter_goes_backwards() {
        assert_eq!(samples_per_second_hz((10_000, 1), (10_000, 2)), None);
        assert_eq!(samples_per_second_hz((10_000, 100), (11_000, 99)), None);
        assert_eq!(samples_per_second_hz((10_000, 100), (9_000, 200)), None);
    }

    #[test]
    fn the_row_shows_the_rate_from_two_rows_of_the_same_device() {
        let mut store = MessageStore::default();
        put(
            &mut store,
            1,
            "IMU1",
            secs(2.0),
            &[(1.0, 10_000, 1_000), (2.0, 11_000, 1_640)],
        );
        let rows = rows(&store, Some(secs(2.0)));
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].samples, "1640");
        assert_eq!(rows[0].samples_per_second, "640.0");
    }

    #[test]
    fn the_rate_is_blank_with_one_row() {
        let mut store = MessageStore::default();
        put(&mut store, 1, "IMU1", secs(1.0), &[(1.0, 10_000, 1_000)]);
        assert_eq!(rows(&store, Some(secs(1.0)))[0].samples_per_second, "");
    }

    #[test]
    fn after_a_counter_reset_the_rate_is_blank_once() {
        let mut store = MessageStore::default();
        put(
            &mut store,
            1,
            "IMU1",
            secs(2.0),
            &[(1.0, 10_000, 5_000), (2.0, 1_000, 40)],
        );
        assert_eq!(rows(&store, Some(secs(2.0)))[0].samples_per_second, "");
        put(
            &mut store,
            1,
            "IMU1",
            secs(3.0),
            &[(1.0, 10_000, 5_000), (2.0, 1_000, 40), (3.0, 2_000, 90)],
        );
        assert_eq!(rows(&store, Some(secs(3.0)))[0].samples_per_second, "50.0");
    }

    #[test]
    fn series_that_do_not_pair_up_give_no_rate() {
        let mut store = MessageStore::default();
        put(
            &mut store,
            1,
            "IMU1",
            secs(2.0),
            &[(1.0, 10_000, 1_000), (2.0, 11_000, 1_640)],
        );
        store
            .series
            .get_mut(&series_key(1, "samples"))
            .unwrap()
            .points_meas[1][0] = 2.5;
        assert_eq!(rows(&store, Some(secs(2.0)))[0].samples_per_second, "");
    }

    #[test]
    fn a_sample_age_of_65535_is_never() {
        assert_eq!(last_sample_text(65_535), "never");
        assert_eq!(last_sample_text(65_534), "65534 ms");
        assert_eq!(last_sample_text(0), "0 ms");
        let mut store = MessageStore::default();
        put(&mut store, 1, "IMU1", secs(1.0), &[(1.0, 1, 1)]);
        assert_eq!(rows(&store, Some(secs(1.0)))[0].last_sample, "never");
    }

    #[test]
    fn a_row_is_stale_after_more_than_fifteen_seconds_and_not_at_fifteen() {
        assert!(!is_stale(Duration::from_millis(14_999)));
        assert!(!is_stale(Duration::from_secs(15)));
        assert!(is_stale(Duration::from_millis(15_001)));
        let mut store = MessageStore::default();
        put(&mut store, 1, "IMU1", secs(10.0), &[(10.0, 1, 1)]);
        let at = |now| rows(&store, Some(secs(now)))[0].clone();
        assert!(!at(25.0).stale);
        assert_eq!(at(25.0).received, "15.0 s");
        assert!(at(25.001).stale);
        assert_eq!(at(26.0).received, "16.0 s (stale)");
        assert_eq!(rows(&store, Some(secs(600.0))).len(), 1);
        assert!(!rows(&store, None)[0].stale);
        assert_eq!(rows(&store, None)[0].received, "—");
    }

    #[test]
    fn every_state_error_and_device_is_shown_as_its_word() {
        for (text, word) in [
            ("MARV_DEVICE_STATE_ABSENT", "ABSENT"),
            ("MARV_DEVICE_STATE_STARTING", "STARTING"),
            ("MARV_DEVICE_STATE_OK", "OK"),
            ("MARV_DEVICE_STATE_DEGRADED", "DEGRADED"),
            ("MARV_DEVICE_STATE_RECOVERING", "RECOVERING"),
            ("MARV_DEVICE_STATE_FAILED", "FAILED"),
        ] {
            assert_eq!(variant(text, "MARV_DEVICE_STATE_"), word);
        }
        for (text, word) in [
            ("MARV_DEVICE_ERROR_NONE", "NONE"),
            ("MARV_DEVICE_ERROR_BUS", "BUS"),
            ("MARV_DEVICE_ERROR_TIMEOUT", "TIMEOUT"),
            ("MARV_DEVICE_ERROR_ID_MISMATCH", "ID_MISMATCH"),
            ("MARV_DEVICE_ERROR_CONFIG_MISMATCH", "CONFIG_MISMATCH"),
            ("MARV_DEVICE_ERROR_POR", "POR"),
            ("MARV_DEVICE_ERROR_STUCK", "STUCK"),
        ] {
            assert_eq!(variant(text, "MARV_DEVICE_ERROR_"), word);
        }
        for name in [
            "IMU1", "IMU2", "BARO", "MAG", "GNSS", "BATT", "RC", "SD", "PSRAM", "LED", "ESC",
        ] {
            assert_eq!(
                variant(&format!("MARV_DEVICE_{name}"), "MARV_DEVICE_"),
                name
            );
        }
        assert_eq!(variant("something else", "MARV_DEVICE_"), "something else");
    }

    #[test]
    fn a_state_has_a_colour_of_the_applications_status_colours() {
        assert_eq!(state_colour("OK"), GREEN);
        for yellow in ["STARTING", "DEGRADED", "RECOVERING"] {
            assert_eq!(state_colour(yellow), YELLOW);
        }
        assert_eq!(state_colour("FAILED"), RED);
        assert_eq!(state_colour("ABSENT"), GREY);
        assert_eq!(state_colour(""), GREY);
    }

    #[test]
    fn the_cells_of_a_row() {
        let mut store = MessageStore::default();
        put(
            &mut store,
            3,
            "BARO",
            secs(4.0),
            &[(3.0, 10_000, 100), (4.0, 11_000, 110)],
        );
        let row = &rows(&store, Some(secs(4.5)))[0];
        assert_eq!(
            row.cells(),
            [
                "BARO",
                "OK",
                "NONE",
                "110",
                "10.0",
                "never",
                "3",
                "2",
                "4",
                "5",
                "6",
                "7",
                "HIL, self-test",
                "0.5 s",
                "1/1"
            ]
        );
    }

    #[test]
    fn rows_are_in_device_id_order_and_undecoded_rows_are_left_out() {
        let mut store = MessageStore::default();
        for (device, name) in [(12, "ESC"), (3, "BARO"), (1, "IMU1"), (9, "SD")] {
            put(&mut store, device, name, secs(1.0), &[(1.0, 1, 1)]);
        }
        store.entries.insert(
            key(0),
            MessageEntry {
                name: MESSAGE.into(),
                label: format!("{MESSAGE}[0]"),
                count: 1,
                rate_hz: 0.0,
                last_seen: secs(1.0),
                fields: Vec::new(),
            },
        );
        let names: Vec<_> = rows(&store, Some(secs(1.0)))
            .into_iter()
            .map(|row| (row.device, row.name))
            .collect();
        assert_eq!(
            names,
            [
                (1, "IMU1".to_string()),
                (3, "BARO".to_string()),
                (9, "SD".to_string()),
                (12, "ESC".to_string())
            ]
        );
    }

    #[test]
    fn other_messages_are_not_devices() {
        let mut store = MessageStore::default();
        put(&mut store, 1, "IMU1", secs(1.0), &[(1.0, 1, 1)]);
        let mut other = store.entries[&key(1)].clone();
        other.name = "HEARTBEAT".into();
        store.entries.insert(
            MessageKey {
                message_id: 0,
                ..key(0)
            },
            other,
        );
        assert_eq!(rows(&store, Some(secs(1.0))).len(), 1);
    }
}
