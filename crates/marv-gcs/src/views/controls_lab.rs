use std::time::{Duration, Instant};

use eframe::egui::{self, RadioButton, RichText};
use gcs_mavlink::{FlightMode, LinkStatus, VehicleState};

use super::actions::Confirm;
use super::development::{
    Hub, flash_line, flash_progress, help, link_row, log_area, primary, state_line,
};
use super::hud;
use super::{View, ViewCtx};
use crate::development::{
    Availability, Development, ESTIMATORS, Estimator, FlashResult, Identity, Image, Verdict,
    feature_text, parse_identity, verdict,
};
use crate::{status, theme};

pub const INTRO: &str = "Everything about how the board knows where it is and how it flies. The estimator turns the \
sensor readings into the attitude, velocity and position the controllers act on. The board runs one estimator, chosen \
when its firmware is built: pick one below, flash it, and the board reports which one it really runs. To fly a \
flashed HIL image in the simulator, go on to the Development tab.";
pub const IDENTITY_UNKNOWN: &str = "unknown (image predates the identity line)";
pub const CONTROLLER_ROW: &str =
    "CascadedPid (the only controller today); controller choice comes after the estimators";
const IDENTITY_HELP: &str = "The board sends one text line when it starts: \"estimator <name>, controller <name>\". The \
ground station keeps the newest one since the link opened. An image built before the line existed sends none. The line \
is sent at start-up only, so a link opened after the board started does not see it: restart the board to read it.";
const FEATURES_HELP: &str = "The firmware's tools/run.sh builds with the cargo features named in its FEATURES \
variable and flashes the result through the debug probe, as the Development tab does.";
const LIVE_NOTE: &str = "The board sends no estimator state over the link (no estimated position, velocity or filter \
health), only the messages listed here.";
const MODE_NOTE: &str = "The heartbeat names who is flying (pilot, stored mission, return, landing, stopped); it does not \
say which of Angle, Altitude or Position the switch selects.";
const NO_ATTITUDE: &str = "No attitude message received: this firmware does not send one.";
const STALE_AFTER: Duration = Duration::from_secs(3);

pub struct ControlsLab {
    hub: Hub,
    opened: Instant,
    confirm: Confirm,
    selected: usize,
    hil: bool,
    texts_seen: u64,
    identity: Option<Identity>,
    flash_seen: Option<Instant>,
}

impl ControlsLab {
    pub(super) fn sharing(hub: Hub) -> ControlsLab {
        ControlsLab {
            hub,
            opened: Instant::now(),
            confirm: Confirm::default(),
            selected: 0,
            hil: true,
            texts_seen: 0,
            identity: None,
            flash_seen: None,
        }
    }

    fn read_identity(&mut self, state: &VehicleState) {
        let texts = &state.texts;
        if texts.total < self.texts_seen {
            self.texts_seen = texts.total;
        }
        let fresh = usize::try_from(texts.total - self.texts_seen).unwrap_or(usize::MAX);
        let found = texts
            .entries
            .iter()
            .rev()
            .take(fresh)
            .find_map(|entry| parse_identity(&entry.text));
        self.texts_seen = texts.total;
        if found.is_some() {
            self.identity = found;
        }
    }
}

impl View for ControlsLab {
    fn name(&self) -> &'static str {
        "Controls Lab"
    }

    fn session_changed(&mut self) {
        self.texts_seen = 0;
        self.identity = None;
    }

    fn update(&mut self, state: &VehicleState, _now: Option<Duration>) {
        let started = self.hub.lock().flash.started_at;
        if started != self.flash_seen {
            self.flash_seen = started;
            self.identity = None;
        }
        self.read_identity(state);
    }

    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut ViewCtx) {
        self.hub.remember(ui.ctx());
        let now = Instant::now();
        let clock = Some(self.opened.elapsed());
        let mut guard = self.hub.lock();
        let dev = &mut *guard;
        intro(ui, dev);
        ui.add_space(theme::GAP_MEAS);
        estimators(ui, &mut self.selected);
        ui.add_space(theme::GAP_MEAS);
        let chosen = ESTIMATORS[self.selected.min(ESTIMATORS.len() - 1)];
        flash(
            ui,
            dev,
            &chosen,
            &mut self.hil,
            &mut self.confirm,
            clock,
            now,
        );
        ui.add_space(theme::GAP_MEAS);
        running(ui, dev, cx, self.identity.as_ref(), now);
        ui.add_space(theme::GAP_MEAS);
        live(ui, cx);
        ui.add_space(theme::GAP_MEAS);
        controller(ui, self.identity.as_ref());
    }
}

fn intro(ui: &mut egui::Ui, dev: &Development) {
    theme::section(ui, "1 · Controls Lab: what this is", |ui| {
        ui.label(INTRO);
        ui.label(format!(
            "Firmware folder: {} (set it in the Development tab).",
            dev.paths.firmware
        ));
    });
}

pub fn availability_text(availability: Availability) -> (&'static str, egui::Color32) {
    match availability {
        Availability::Available => ("Available", status::GREEN),
        Availability::Coming => ("Coming", status::GREY),
    }
}

fn estimators(ui: &mut egui::Ui, selected: &mut usize) {
    theme::section(ui, "2 · Estimators", |ui| {
        ui.label(
            "Choose the estimator to flash. The ones marked Coming are not in the firmware yet.",
        );
        for (index, estimator) in ESTIMATORS.iter().enumerate() {
            ui.separator();
            ui.horizontal(|ui| {
                let button = RadioButton::new(*selected == index, estimator.name);
                if ui.add_enabled(estimator.available(), button).clicked() {
                    *selected = index;
                }
                let (text, colour) = availability_text(estimator.availability);
                theme::status_dot(ui, colour);
                ui.colored_label(colour, text);
            });
            facts(ui, estimator);
        }
    });
}

fn facts(ui: &mut egui::Ui, estimator: &Estimator) {
    for (title, text) in [
        ("Sensors used", estimator.sensors),
        ("Provides", estimator.provides),
        ("Flight modes the board allows", estimator.modes),
        ("Note", estimator.notes),
    ] {
        if !text.is_empty() {
            ui.horizontal_wrapped(|ui| {
                ui.label(theme::muted(format!("{title}:")));
                ui.label(text);
            });
        }
    }
}

fn image_text(image: Image) -> (&'static str, egui::Color32) {
    match image {
        Image::Hil => (
            "The board shows the HIL image's simulator port.",
            status::GREEN,
        ),
        Image::Flight => (
            "The board shows no simulator port: it runs a normal flight image.",
            status::YELLOW,
        ),
        Image::Absent => (
            "No board found on USB. Plug it into this computer with a USB cable; it shows here within a second.",
            status::RED,
        ),
    }
}

fn flash_reason(dev: &Development, estimator: &Estimator) -> Option<&'static str> {
    if !estimator.available() {
        Some("this estimator is not in the firmware yet")
    } else if dev.flash.working() {
        Some("a flash is running")
    } else if dev.hil.running() {
        Some("stop the simulation in the Development tab first")
    } else {
        None
    }
}

fn flash(
    ui: &mut egui::Ui,
    dev: &mut Development,
    estimator: &Estimator,
    hil: &mut bool,
    confirm: &mut Confirm,
    clock: Option<Duration>,
    now: Instant,
) {
    theme::section(ui, "3 · Flash an image", |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label("Image");
            ui.radio_value(hil, true, "HIL image (motors compiled out)");
            ui.radio_value(hil, false, "Normal flight image");
        });
        let features = estimator.features(*hil);
        ui.horizontal_wrapped(|ui| {
            let text = if features.is_empty() {
                "none (the default flight image)".to_string()
            } else {
                feature_text(&features)
            };
            ui.label(format!("Build features: {text}"));
            help(ui, FEATURES_HELP);
        });
        let (image, colour) = image_text(dev.board.image);
        state_line(ui, colour, image);
        if !*hil {
            ui.colored_label(
                status::YELLOW,
                "A normal flight image can spin the motors: remove the propellers and keep the battery unplugged \
                 when you flash it.",
            );
        }
        let reason = flash_reason(dev, estimator);
        let kind = if *hil { "HIL image" } else { "normal image" };
        let label = format!("Flash {} ({kind})", estimator.name);
        ui.horizontal(|ui| {
            let go = if *hil {
                primary(ui, &label, reason)
            } else {
                confirm.button(ui, clock, &label, reason)
            };
            if go {
                dev.notice = dev.start_flash_with(estimator, *hil).err();
            }
            if dev.flash.working() && ui.button("Cancel flash").clicked() {
                dev.stop_flash();
            }
        });
        if let Some(notice) = &dev.notice {
            ui.colored_label(status::RED, notice);
        }
        flash_progress(ui, dev, now);
        if let Some((text, colour)) = flash_result_line(dev) {
            state_line(ui, colour, &text);
        }
        if dev.flash.result != FlashResult::Idle {
            egui::CollapsingHeader::new("Flash details")
                .id_salt("controls_lab_flash_details")
                .show(ui, |ui| {
                    log_area(ui, "controls_lab_flash_log", &dev.flash.log)
                });
        }
    });
}

pub fn flash_result_line(dev: &Development) -> Option<(String, egui::Color32)> {
    let took_s = dev.flash.took.map(|took| took.as_secs_f64());
    if dev.flash.result == FlashResult::Flashed {
        let kind = if dev.flash.hil_image {
            "HIL image"
        } else {
            "normal image"
        };
        let took = took_s.map_or_else(String::new, |s| format!(" in {s:.0} s"));
        return Some((
            format!(
                "Done{took}: {} on the {kind} is written. The board restarts and shows up on USB again in a few \
                 seconds; connect the ground station to read what it reports in step 4.",
                dev.flash.estimator
            ),
            status::GREEN,
        ));
    }
    flash_line(
        &dev.flash.result,
        dev.flash.hil_image,
        took_s,
        dev.flash.failure.as_deref(),
    )
}

pub fn verdict_line(verdict: &Verdict, identity: Option<&Identity>) -> (String, egui::Color32) {
    match verdict {
        Verdict::NotConnected => (
            "Connect the ground station to the board to read which estimator it runs.".to_string(),
            status::GREY,
        ),
        Verdict::Unknown => (
            format!("The board runs: {IDENTITY_UNKNOWN}."),
            status::YELLOW,
        ),
        Verdict::Reported => (identity_text(identity), status::GREEN),
        Verdict::Matches => (
            format!("{} This is what you flashed.", identity_text(identity)),
            status::GREEN,
        ),
        Verdict::Mismatch { expected, found } => (
            format!(
                "WARNING: you flashed {expected} but the board reports {found}. The board is not running what you \
                 asked for: flash again and check the Flash details."
            ),
            status::RED,
        ),
    }
}

fn identity_text(identity: Option<&Identity>) -> String {
    identity.map_or_else(String::new, |identity| {
        format!(
            "The board runs estimator {}, controller {}.",
            identity.estimator, identity.controller
        )
    })
}

fn running(
    ui: &mut egui::Ui,
    dev: &mut Development,
    cx: &ViewCtx,
    identity: Option<&Identity>,
    now: Instant,
) {
    theme::section(ui, "4 · What the board runs", |ui| {
        let connected = cx.now.is_some() && cx.state.link.status == LinkStatus::Connected;
        let flashed = (dev.flash.result == FlashResult::Flashed).then_some(dev.flash.estimator);
        let outcome = verdict(flashed, connected, identity);
        let (text, colour) = verdict_line(&outcome, identity);
        ui.horizontal_wrapped(|ui| {
            theme::status_dot(ui, colour);
            ui.colored_label(colour, text);
            help(ui, IDENTITY_HELP);
        });
        if let Some(identity) = identity
            && let Some(known) = ESTIMATORS.iter().find(|e| e.name == identity.estimator)
        {
            facts(ui, known);
        }
        if identity.is_some() && flashed.is_some() {
            let wrong = match dev.board.image {
                Image::Flight => dev.flash.hil_image,
                Image::Hil => !dev.flash.hil_image,
                Image::Absent => false,
            };
            if wrong {
                ui.colored_label(
                    status::RED,
                    "WARNING: the board's USB ports show a different kind of image (HIL or normal) than the one you \
                     flashed.",
                );
            }
        }
        ui.separator();
        link_row(ui, dev, cx, now);
    });
}

fn age_text(age: Duration) -> String {
    format!("{:.0} s ago", age.as_secs_f64())
}

fn live(ui: &mut egui::Ui, cx: &ViewCtx) {
    theme::section(ui, "5 · Live from the board", |ui| {
        let connected = cx.now.is_some() && cx.state.link.status == LinkStatus::Connected;
        if !connected {
            ui.colored_label(
                status::GREY,
                "Not connected: nothing to show. Connect the ground station in step 4.",
            );
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::muted("Flight state:"));
            match cx.state.flight.mode_code {
                Some(code) => ui.label(FlightMode::from_code(code).text()),
                None => ui.label("not reported yet"),
            };
            help(ui, MODE_NOTE);
        });
        let data = hud::data(&cx.state.messages, cx.now);
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::muted("Attitude:"));
            match data.attitude {
                Some(attitude) => ui.label(theme::value(format!(
                    "roll {:.1}°  pitch {:.1}°  heading {:03}°",
                    attitude.roll_rad.to_degrees(),
                    attitude.pitch_rad.to_degrees(),
                    hud::heading_deg(attitude.yaw_rad)
                ))),
                None => ui.label(NO_ATTITUDE),
            };
        });
        ui.label(theme::muted("Messages the board sends:"));
        for (message, about) in [
            ("HIGHRES_IMU", "IMU readings"),
            ("SCALED_PRESSURE", "barometer"),
            ("GPS_RAW_INT", "GNSS fix"),
            ("ATTITUDE", "attitude"),
        ] {
            let line = match cx.state.messages.entry(message, 0) {
                Some(entry) => {
                    let age = cx
                        .now
                        .map_or(Duration::ZERO, |now| now.saturating_sub(entry.last_seen));
                    let colour = if age > STALE_AFTER {
                        status::YELLOW
                    } else {
                        status::GREEN
                    };
                    (
                        format!(
                            "{message} ({about}): {:.1} Hz, last {}",
                            entry.rate_hz,
                            age_text(age)
                        ),
                        colour,
                    )
                }
                None => (format!("{message} ({about}): not received"), status::GREY),
            };
            state_line(ui, line.1, &line.0);
        }
        ui.label(theme::muted(LIVE_NOTE));
    });
}

fn controller(ui: &mut egui::Ui, identity: Option<&Identity>) {
    theme::section(ui, "6 · Controller", |ui| {
        ui.label(CONTROLLER_ROW);
        if let Some(identity) = identity {
            ui.label(
                RichText::new(format!("The board reports: {}", identity.controller)).monospace(),
            );
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn identity(name: &str) -> Identity {
        Identity {
            estimator: name.to_string(),
            controller: "CascadedPid".to_string(),
        }
    }

    #[test]
    fn a_mismatch_is_a_red_warning_naming_both_and_a_match_is_green() {
        let found = identity("ESKF3");
        let mismatch = Verdict::Mismatch {
            expected: "Mahony".to_string(),
            found: "ESKF3".to_string(),
        };
        let (text, colour) = verdict_line(&mismatch, Some(&found));
        assert_eq!(colour, status::RED);
        assert!(
            text.starts_with("WARNING: you flashed Mahony but the board reports ESKF3."),
            "{text}"
        );
        let (text, colour) = verdict_line(&Verdict::Matches, Some(&found));
        assert_eq!(colour, status::GREEN);
        assert_eq!(
            text,
            "The board runs estimator ESKF3, controller CascadedPid. This is what you flashed."
        );
        let (text, colour) = verdict_line(&Verdict::Unknown, None);
        assert_eq!(colour, status::YELLOW);
        assert!(text.contains(IDENTITY_UNKNOWN));
    }
}
