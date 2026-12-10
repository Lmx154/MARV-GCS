use std::time::{Duration, Instant};

use eframe::egui::{self, RadioButton, RichText};
use gcs_mavlink::{FlightMode, LinkStatus, VehicleState};

use super::actions::Confirm;
use super::development::{
    Hub, flash_line, flash_progress, help, link_row, log_area, primary, state_line,
};
use super::hud;
use super::{View, ViewCtx};
use crate::development::live;
use crate::development::{
    Availability, CONTROLLERS, Controller, Development, ESTIMATORS, Estimator, FALLBACK_TEXT,
    FlashResult, Identity, Image, LAB_WITH_ESTIMATOR, Verdict, build_features, feature_text,
    parse_identity, verdict,
};
use crate::{status, theme};

pub const INTRO: &str = "Everything about how the board knows where it is and how it flies. The estimator turns the \
sensor readings into the attitude, velocity and position the controllers act on. The board runs one estimator, chosen \
when its firmware is built: pick one below, flash it, and the board reports which one it really runs. To fly a \
flashed HIL image in the simulator, go on to the Development tab.";
pub const IDENTITY_UNKNOWN: &str = "unknown (image predates the identity line)";
pub const FALLBACK_LINE: &str = "The lab controller's safety fallback has latched: the board flies the PID torque until it \
is reset. (LQR torque refused: PID torque until reset)";
const HIL_ONLY_REASON: &str = "lab estimators fly in HIL only; flying the real vehicle needs it promoted into the locked flight code";
const IDENTITY_HELP: &str = "The board sends one text line when it starts: \"estimator <name>, controller <name>\". The \
ground station keeps the newest one since the link opened. An image built before the line existed sends none. The line \
is sent at start-up only, so a link opened after the board started does not see it: restart the board to read it.";
const FEATURES_HELP: &str = "The firmware's tools/run.sh builds with the cargo features named in its FEATURES \
variable and flashes the result through the debug probe, as the Development tab does.";
const LIVE_NOTE: &str = "The estimator messages come over the USB link at about 10 Hz, not over the radio link, and \
stop when the flight core has no fresh estimate. The filter's innovation ratios are not sent. The attitude panel on the \
left draws from ATTITUDE_QUATERNION when no ATTITUDE message arrives; its heading shows -- without a valid heading.";
const NO_ESTIMATE: &str = "This firmware sends no estimator state: none of ATTITUDE_QUATERNION, LOCAL_POSITION_NED or \
ESTIMATOR_STATUS has arrived. An image built before they were added does not send them, and a link over the radio \
does not carry them.";
const STALE_TEXT: &str = "Stale: the board has stopped sending the estimator messages, which it does when the flight \
core has no fresh estimate. The values are hidden until they come back.";
const MODES_HELP: &str = "Angle needs a valid tilt. Altitude also needs height and vertical speed. Position, \
missions and return to launch also need heading, horizontal velocity and horizontal position.";
const MODE_NOTE: &str = "The heartbeat names who is flying (pilot, stored mission, return, landing, stopped); it does not \
say which of Angle, Altitude or Position the switch selects.";
const NO_ATTITUDE: &str = "No attitude message received.";
const STALE_AFTER: Duration = Duration::from_secs(3);

pub struct ControlsLab {
    hub: Hub,
    opened: Instant,
    confirm: Confirm,
    selected: usize,
    selected_controller: usize,
    hil: bool,
    texts_seen: u64,
    fallback: bool,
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
            selected_controller: 0,
            hil: true,
            texts_seen: 0,
            fallback: false,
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
        if texts
            .entries
            .iter()
            .rev()
            .take(fresh)
            .any(|entry| entry.text.contains(FALLBACK_TEXT))
        {
            self.fallback = true;
        }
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
        self.fallback = false;
    }

    fn update(&mut self, state: &VehicleState, _now: Option<Duration>) {
        let started = self.hub.lock().flash.started_at;
        if started != self.flash_seen {
            self.flash_seen = started;
            self.identity = None;
            self.fallback = false;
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
        let lab = CONTROLLERS[self.selected_controller.min(CONTROLLERS.len() - 1)].lab();
        if lab {
            self.selected = 0;
        }
        estimators(ui, &mut self.selected, lab);
        ui.add_space(theme::GAP_MEAS);
        let chosen = ESTIMATORS[self.selected.min(ESTIMATORS.len() - 1)];
        let chosen_controller = CONTROLLERS[self.selected_controller.min(CONTROLLERS.len() - 1)];
        flash(
            ui,
            dev,
            (&chosen, &chosen_controller),
            &mut self.hil,
            &mut self.confirm,
            clock,
            now,
        );
        ui.add_space(theme::GAP_MEAS);
        running(ui, dev, cx, self.identity.as_ref(), now);
        ui.add_space(theme::GAP_MEAS);
        live(ui, cx, self.identity.as_ref());
        ui.add_space(theme::GAP_MEAS);
        controller(
            ui,
            &mut self.selected_controller,
            ESTIMATORS[self.selected.min(ESTIMATORS.len() - 1)]
                .feature
                .is_some(),
            self.identity.as_ref(),
            self.fallback,
        );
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

fn estimators(ui: &mut egui::Ui, selected: &mut usize, lab_controller: bool) {
    theme::section(ui, "2 · Estimators", |ui| {
        ui.label(
            "Choose the estimator to flash. The ones marked Coming are not in the firmware yet.",
        );
        for (index, estimator) in ESTIMATORS.iter().enumerate() {
            ui.separator();
            ui.horizontal(|ui| {
                let button = RadioButton::new(*selected == index, estimator.name);
                let allowed =
                    estimator.available() && (!lab_controller || estimator.feature.is_none());
                let mut response = ui.add_enabled(allowed, button);
                if estimator.available() && lab_controller && estimator.feature.is_some() {
                    response = response.on_disabled_hover_text(LAB_WITH_ESTIMATOR);
                }
                if response.clicked() {
                    *selected = index;
                }
                let (text, colour) = availability_text(estimator.availability);
                theme::status_dot(ui, colour);
                ui.colored_label(colour, text);
                if estimator.hil_only {
                    ui.colored_label(status::YELLOW, "Lab · HIL only");
                }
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

fn flash_reason(
    dev: &Development,
    estimator: &Estimator,
    controller: &Controller,
) -> Option<&'static str> {
    if !estimator.available() {
        Some("this estimator is not in the firmware yet")
    } else if !controller.available() {
        Some("this controller is not in the firmware yet")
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
    (estimator, controller): (&Estimator, &Controller),
    hil: &mut bool,
    confirm: &mut Confirm,
    clock: Option<Duration>,
    now: Instant,
) {
    theme::section(ui, "3 · Flash an image", |ui| {
        let lab = estimator.hil_only || controller.hil_only;
        if lab {
            *hil = true;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label("Image");
            ui.radio_value(hil, true, "HIL image (motors compiled out)");
            ui.add_enabled_ui(!lab, |ui| {
                ui.radio_value(hil, false, "Normal flight image")
                    .on_disabled_hover_text(HIL_ONLY_REASON);
            });
        });
        let features = build_features(estimator, controller, *hil);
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
        let reason = flash_reason(dev, estimator, controller);
        let kind = if *hil { "HIL image" } else { "normal image" };
        let label = if controller.feature.is_some() {
            format!("Flash {} with {} ({kind})", estimator.name, controller.name)
        } else {
            format!("Flash {} ({kind})", estimator.name)
        };
        ui.horizontal(|ui| {
            let go = if *hil {
                primary(ui, &label, reason)
            } else {
                confirm.button(ui, clock, &label, reason)
            };
            if go {
                dev.notice = dev.start_flash_with(estimator, controller, *hil).err();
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
        Verdict::ControllerMismatch { expected, found } => (
            format!(
                "WARNING: you flashed controller {expected} but the board reports controller {found}. The board is \
                 not running what you asked for: flash again and check the Flash details."
            ),
            status::RED,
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
        let flashed = (dev.flash.result == FlashResult::Flashed)
            .then_some((dev.flash.estimator, dev.flash.controller));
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

fn state_word(valid: Option<bool>) -> (&'static str, egui::Color32) {
    match valid {
        Some(true) => ("valid", status::GREEN),
        Some(false) => ("not valid", status::YELLOW),
        None => ("unknown", status::GREY),
    }
}

fn validity_table(ui: &mut egui::Ui, validity: &live::Validity) {
    egui::Grid::new("controls_lab_validity")
        .num_columns(2)
        .spacing([24.0, 4.0])
        .show(ui, |ui| {
            for (name, valid) in [
                ("Tilt (roll and pitch)", validity.tilt),
                ("Body rates", validity.rates),
                ("Heading (yaw)", validity.heading),
                ("Velocity north and east", validity.velocity_ne),
                ("Velocity down", validity.velocity_d),
                ("Position north and east", validity.position_ne),
                ("Position down (height)", validity.position_d),
            ] {
                let (word, colour) = state_word(valid);
                ui.label(name);
                ui.horizontal(|ui| {
                    theme::status_dot(ui, colour);
                    ui.colored_label(colour, word);
                });
                ui.end_row();
            }
        });
}

pub fn attitude_text(estimate: &live::Estimate) -> (String, String) {
    let Some(quat) = estimate.tilt_quat().and_then(live::euler) else {
        let text = "not valid".to_string();
        return (text.clone(), text);
    };
    let tilt = format!(
        "roll {:.1}°  pitch {:.1}°",
        quat.roll_rad.to_degrees(),
        quat.pitch_rad.to_degrees()
    );
    let yaw = if estimate.heading_valid() {
        format!("{:03}°", hud::heading_deg(quat.yaw_rad))
    } else {
        "not valid (no heading)".to_string()
    };
    (tilt, yaw)
}

pub fn rates_text(estimate: &live::Estimate) -> String {
    match estimate
        .attitude
        .filter(live::Seen::fresh)
        .and_then(|seen| seen.value.rates_rads)
    {
        Some([roll, pitch, yaw]) => format!(
            "roll {:.1} °/s  pitch {:.1} °/s  yaw {:.1} °/s",
            roll.to_degrees(),
            pitch.to_degrees(),
            yaw.to_degrees()
        ),
        None => "not valid".to_string(),
    }
}

fn metres(value_m: Option<f64>, unit: &str) -> String {
    value_m.map_or_else(
        || "not valid".to_string(),
        |value| format!("{:.2} {unit}", value + 0.0),
    )
}

fn pair(north: Option<f64>, east: Option<f64>, unit: &str) -> String {
    match (north, east) {
        (Some(north), Some(east)) => format!("north {north:.2} {unit}  east {east:.2} {unit}"),
        _ => "not valid".to_string(),
    }
}

pub fn modes_line(validity: &live::Validity) -> String {
    let modes = live::modes(validity);
    if validity.tilt.is_none() {
        "Which modes the board can fly is unknown until the estimator messages are fresh."
            .to_string()
    } else if modes.is_empty() {
        "With what is valid now the board can fly no mode: there is no valid tilt.".to_string()
    } else {
        format!(
            "With what is valid now this estimator can fly: {}.",
            modes.join(", ")
        )
    }
}

fn estimate_values(ui: &mut egui::Ui, estimate: &live::Estimate) {
    let position = estimate
        .position
        .filter(live::Seen::fresh)
        .map(|seen| seen.value);
    let status = estimate
        .status
        .filter(live::Seen::fresh)
        .map(|seen| seen.value);
    let (tilt, yaw) = attitude_text(estimate);
    let none_position = || live::Position {
        north_m: None,
        east_m: None,
        down_m: None,
        north_mps: None,
        east_mps: None,
        down_mps: None,
    };
    let position = position.unwrap_or_else(none_position);
    let climb = position.down_mps.map(|down| -down);
    let height = position.down_m.map(|down| -down);
    egui::Grid::new("controls_lab_values")
        .num_columns(2)
        .spacing([24.0, 4.0])
        .show(ui, |ui| {
            for (name, text) in [
                ("Roll and pitch", tilt),
                ("Yaw (heading)", yaw),
                ("Body rates", rates_text(estimate)),
                ("Height (up from the start point)", metres(height, "m")),
                ("Vertical speed (up positive)", metres(climb, "m/s")),
                (
                    "Position from the start point",
                    pair(position.north_m, position.east_m, "m"),
                ),
                (
                    "Velocity over the ground",
                    pair(position.north_mps, position.east_mps, "m/s"),
                ),
                (
                    "Horizontal position accuracy (1 sigma)",
                    metres(status.and_then(|s| s.horizontal_accuracy_m), "m"),
                ),
                (
                    "Vertical position accuracy (1 sigma)",
                    metres(status.and_then(|s| s.vertical_accuracy_m), "m"),
                ),
            ] {
                ui.label(theme::muted(name));
                ui.label(theme::value(text));
                ui.end_row();
            }
        });
}

fn message_line(
    store: &gcs_mavlink::services::messages::MessageStore,
    now: Duration,
    message: &str,
    about: &str,
    stale_after: Duration,
) -> (String, egui::Color32) {
    match store.entry(message, 0) {
        Some(entry) => {
            let age = now.saturating_sub(entry.last_seen);
            let stale = age > stale_after;
            let colour = if stale { status::YELLOW } else { status::GREEN };
            let tail = if stale { ", stale" } else { "" };
            (
                format!(
                    "{message} ({about}): {:.1} Hz, last {}{tail}",
                    entry.rate_hz,
                    age_text(age)
                ),
                colour,
            )
        }
        None => (format!("{message} ({about}): not received"), status::GREY),
    }
}

fn live(ui: &mut egui::Ui, cx: &ViewCtx, identity: Option<&Identity>) {
    theme::section(ui, "5 · Live from the board", |ui| {
        let Some(now) = cx
            .now
            .filter(|_| cx.state.link.status == LinkStatus::Connected)
        else {
            ui.colored_label(
                status::GREY,
                "Not connected: nothing to show. Connect the ground station in step 4.",
            );
            return;
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::muted("Flight state:"));
            match cx.state.flight.mode_code {
                Some(code) => ui.label(FlightMode::from_code(code).text()),
                None => ui.label("not reported yet"),
            };
            help(ui, MODE_NOTE);
        });
        let estimate = live::read(&cx.state.messages, now);
        if !estimate.any_received() {
            state_line(ui, status::YELLOW, NO_ESTIMATE);
            let data = hud::data(&cx.state.messages, cx.now);
            if let Some(attitude) = data.attitude {
                ui.horizontal_wrapped(|ui| {
                    ui.label(theme::muted("Attitude (ATTITUDE):"));
                    ui.label(theme::value(format!(
                        "roll {:.1}°  pitch {:.1}°",
                        attitude.roll_rad.to_degrees(),
                        attitude.pitch_rad.to_degrees(),
                    )));
                });
            } else {
                ui.label(NO_ATTITUDE);
            }
        } else if !estimate.any_fresh() {
            state_line(ui, status::YELLOW, STALE_TEXT);
        } else {
            ui.separator();
            ui.label(theme::muted("What is valid right now"));
            validity_table(ui, &estimate.validity());
            ui.add_space(theme::GAP_MEAS);
            ui.label(theme::muted("The estimate"));
            estimate_values(ui, &estimate);
            ui.add_space(theme::GAP_MEAS);
            ui.horizontal_wrapped(|ui| {
                ui.label(modes_line(&estimate.validity()));
                help(ui, MODES_HELP);
            });
            if let Some(known) =
                identity.and_then(|i| ESTIMATORS.iter().find(|e| e.name == i.estimator))
            {
                ui.label(theme::muted(format!(
                    "The {} row in step 2 lists: {}.",
                    known.name, known.modes
                )));
            }
            ui.separator();
        }
        ui.label(theme::muted("Messages the board sends:"));
        for (message, about, stale_after) in [
            (
                live::QUATERNION_MESSAGE,
                "attitude and rates",
                live::STALE_AFTER,
            ),
            (
                live::POSITION_MESSAGE,
                "velocity and position",
                live::STALE_AFTER,
            ),
            (
                live::STATUS_MESSAGE,
                "validity flags and accuracy",
                live::STALE_AFTER,
            ),
            ("HIGHRES_IMU", "IMU readings", STALE_AFTER),
            ("SCALED_PRESSURE", "barometer", STALE_AFTER),
            ("GPS_RAW_INT", "GNSS fix", STALE_AFTER),
            ("ATTITUDE", "attitude", STALE_AFTER),
        ] {
            let (text, colour) = message_line(&cx.state.messages, now, message, about, stale_after);
            state_line(ui, colour, &text);
        }
        ui.label(theme::muted(LIVE_NOTE));
    });
}

fn controller(
    ui: &mut egui::Ui,
    selected: &mut usize,
    other_estimator: bool,
    identity: Option<&Identity>,
    fallback: bool,
) {
    theme::section(ui, "6 · Controller", |ui| {
        ui.label(
            "Choose the controller to flash. Lab controllers replace only the attitude and rate loops; the thrust, \
             altitude and position loops stay CascadedPid's, and a bad torque falls back to the PID. The ones \
             marked Coming are not in the firmware yet.",
        );
        for (index, controller) in CONTROLLERS.iter().enumerate() {
            ui.separator();
            ui.horizontal(|ui| {
                let button = RadioButton::new(*selected == index, controller.name);
                let blocked = controller.lab() && other_estimator;
                let mut response = ui.add_enabled(controller.available() && !blocked, button);
                if controller.available() && blocked {
                    response = response.on_disabled_hover_text(LAB_WITH_ESTIMATOR);
                }
                if response.clicked() {
                    *selected = index;
                }
                let (text, colour) = availability_text(controller.availability);
                theme::status_dot(ui, colour);
                ui.colored_label(colour, text);
                if controller.hil_only {
                    ui.colored_label(status::YELLOW, "Lab · HIL only");
                }
            });
            for (title, text) in [("Kind", controller.kind), ("Note", controller.notes)] {
                ui.horizontal_wrapped(|ui| {
                    ui.label(theme::muted(format!("{title}:")));
                    ui.label(text);
                });
            }
        }
        ui.separator();
        if let Some(identity) = identity {
            ui.label(
                RichText::new(format!("The board reports: {}", identity.controller)).monospace(),
            );
        }
        if fallback {
            ui.colored_label(status::RED, FALLBACK_LINE);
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
        let controller_mismatch = Verdict::ControllerMismatch {
            expected: "CascadedPid".to_string(),
            found: "LQR".to_string(),
        };
        let (text, colour) = verdict_line(&controller_mismatch, Some(&found));
        assert_eq!(colour, status::RED);
        assert!(
            text.starts_with(
                "WARNING: you flashed controller CascadedPid but the board reports controller LQR."
            ),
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
