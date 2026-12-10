use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use eframe::egui::{self, RichText, Sense};
use gcs_mavlink::{Command, LinkStatus, VehicleState};
use gcs_transport::{DEFAULT_BAUD, Endpoint};

use super::actions::{self, Confirm};
use super::{View, ViewCtx};
use crate::connection;
use crate::development::{
    self, Control, Development, EnvReport, FlashResult, GRAVITY_MPS2, Health, Image, LinkSeen,
    MAX_LEVEL_COUNT, PRESETS, Phase, Run, Status, Summary, Tail,
};
use crate::{status, theme};

const LOG_HEIGHT: f32 = 170.0;
const POLL_EVERY: Duration = Duration::from_millis(250);
const DIAL: f32 = 104.0;
const RESTART_S: f64 = 17.0;
const NOTICES: usize = 3;
const RESTART_AFTER_FLASH: Duration = Duration::from_secs(30);

pub const INTRO: &str = "Here the real MARV flight controller flies a drone that exists only in a simulator on this \
computer: the simulator feeds the board sensor readings and moves the drone by the board's motor commands. The board \
runs a special image with its motor outputs removed, so no motor can spin.";
pub const HOVER_EXPLAINED: &str = "The hover reference is the thrust the drone believes it needs to hover; half \
throttle in Angle mode asks for exactly that. While it hovers level at least 2 m above where it was armed for 10 s or \
more, the board measures the thrust it really needs and adopts it when you disarm. In this simulation the learned value \
is never saved: a restart brings back the saved one.";
const TRANSMITTER_ABOUT: &str = "Turn your ELRS transmitter on. Arm with its arm switch; its mode switch picks Angle, \
Altitude or Position. To fly a mission from the GCS, connect the GCS over the radio link (the board accepts mission \
Start only from the radio), then upload and start it from the Map tab as in real life.";
pub const SAME_IMAGE: &str =
    "Both use the same HIL image; the simulator restarts the board when you switch.";
const WIND_NOTE: &str = "The wind model is simple (a drag of 0.2 N for each m/s): it shows how the drone holds against \
a push, not how it would do in real wind.";
const LINK_HELP: &str = "Updates per second: how many motor commands the board sends the simulator each second. About \
830 is normal, about 560 while the ground station is also connected over USB (its traffic shares the board's USB \
link); both are normal. Delay: the time from the simulator sending sensor readings to the board answering. Green is \
normal, yellow is slower than normal, red is much slower than normal.";
const BOARD_HELP: &str = "Found from the board's USB serial ports. Both images have a port for the ground station \
(MAVLink); the HIL image adds a second port that the simulator uses for sensor readings and motor commands.";
const CARD_HELP: &str = "The vehicle card (marv-card/marv.toml in the simulator folder) holds the measured mass, \
inertia, motors and propellers the simulator uses.";

type SharedContext = Arc<Mutex<Option<egui::Context>>>;

#[derive(Clone)]
pub(super) struct Hub {
    development: Arc<Mutex<Development>>,
    context: SharedContext,
}

impl Hub {
    pub(super) fn new() -> Hub {
        let context: SharedContext = Arc::new(Mutex::new(None));
        let wake: development::Wake = {
            let context = Arc::clone(&context);
            Arc::new(move || {
                if let Ok(guard) = context.lock()
                    && let Some(ctx) = guard.as_ref()
                {
                    ctx.request_repaint();
                }
            })
        };
        Hub {
            development: Arc::new(Mutex::new(Development::environment(wake))),
            context,
        }
    }

    pub(super) fn lock(&self) -> MutexGuard<'_, Development> {
        self.development
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    pub(super) fn remember(&self, ctx: &egui::Context) {
        if let Ok(mut guard) = self.context.lock() {
            *guard = Some(ctx.clone());
        }
    }

    pub(super) fn poll(&self) {
        let active = {
            let mut development = self.lock();
            development.poll(Instant::now());
            development.active()
        };
        if let Ok(guard) = self.context.lock()
            && let Some(ctx) = guard.as_ref()
        {
            ctx.request_repaint_after(if active {
                POLL_EVERY
            } else {
                Duration::from_secs(1)
            });
        }
    }
}

pub struct DevelopmentView {
    hub: Hub,
    opened: Instant,
    confirm: Confirm,
    texts_seen: u64,
}

impl Default for DevelopmentView {
    fn default() -> Self {
        DevelopmentView::sharing(Hub::new())
    }
}

impl DevelopmentView {
    pub(super) fn sharing(hub: Hub) -> DevelopmentView {
        DevelopmentView {
            hub,
            opened: Instant::now(),
            confirm: Confirm::default(),
            texts_seen: 0,
        }
    }
}

impl View for DevelopmentView {
    fn name(&self) -> &'static str {
        "Development"
    }

    fn session_changed(&mut self) {
        self.texts_seen = 0;
    }

    fn update(&mut self, _state: &VehicleState, _now: Option<Duration>) {
        self.hub.poll();
    }

    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut ViewCtx) {
        self.hub.remember(ui.ctx());
        let now = Instant::now();
        let clock = Some(self.opened.elapsed());
        self.follow_link(ui.ctx(), cx, now);
        let mut guard = self.hub.lock();
        let dev = &mut *guard;
        intro(ui, dev);
        ui.add_space(theme::GAP_MEAS);
        board(ui, dev, cx, &mut self.confirm, clock, now);
        ui.add_space(theme::GAP_MEAS);
        vehicle(ui, dev, cx.state);
        ui.add_space(theme::GAP_MEAS);
        gazebo(ui, dev);
        ui.add_space(theme::GAP_MEAS);
        fly(ui, dev, cx.state, now);
        ui.add_space(theme::GAP_MEAS);
        tests(ui, dev, now);
    }
}

impl DevelopmentView {
    fn follow_link(&mut self, ctx: &egui::Context, cx: &mut ViewCtx, now: Instant) {
        let seen = match (cx.now, &cx.state.link.status) {
            (None, _) => LinkSeen::NoSession,
            (Some(_), LinkStatus::Closed(_)) => LinkSeen::Closed,
            (Some(_), _) => LinkSeen::Open,
        };
        let reconnect = self.hub.lock().reconnect(seen, now);
        if let Some(path) = reconnect {
            connection::request_connect(
                ctx,
                Endpoint::Serial {
                    path,
                    baud: DEFAULT_BAUD,
                },
            );
        }
        let texts = &cx.state.texts;
        if texts.total < self.texts_seen {
            self.texts_seen = texts.total;
        }
        let fresh = usize::try_from(texts.total - self.texts_seen).unwrap_or(usize::MAX);
        let learned = texts
            .entries
            .iter()
            .rev()
            .take(fresh)
            .any(|entry| development::hover_learned_n(&entry.text).is_some());
        self.texts_seen = texts.total;
        if learned && seen == LinkSeen::Open {
            cx.commands.push(Command::RefreshParams);
        }
    }
}

pub(super) fn help(ui: &mut egui::Ui, text: &str) {
    ui.label(theme::muted("(?)")).on_hover_text(text);
}

pub(super) fn primary(ui: &mut egui::Ui, label: &str, reason: Option<&str>) -> bool {
    let button = egui::Button::new(RichText::new(label).strong().color(theme::TEXT_STRONG))
        .fill(theme::ACCENT_FILL)
        .min_size(egui::vec2(0.0, 30.0));
    let response = ui.add_enabled(reason.is_none(), button);
    if let Some(reason) = reason {
        response.clone().on_disabled_hover_text(reason);
    }
    response.clicked()
}

pub(super) fn state_line(ui: &mut egui::Ui, colour: egui::Color32, text: &str) {
    ui.horizontal_wrapped(|ui| {
        theme::status_dot(ui, colour);
        ui.colored_label(colour, text);
    });
}

fn named_field(ui: &mut egui::Ui, label: &str, text: &mut String) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        let named = ui.label(label);
        changed = ui
            .add(egui::TextEdit::singleline(text).desired_width(460.0))
            .labelled_by(named.id)
            .changed();
    });
    changed
}

pub(super) fn log_area(ui: &mut egui::Ui, id: &str, tail: &Tail) {
    egui::ScrollArea::vertical()
        .id_salt(id)
        .auto_shrink([false, true])
        .max_height(LOG_HEIGHT)
        .stick_to_bottom(true)
        .show(ui, |ui| {
            if tail.is_empty() {
                ui.label(theme::muted("No output yet"));
            }
            for line in tail.iter() {
                ui.label(RichText::new(line).monospace());
            }
        });
}

fn intro(ui: &mut egui::Ui, dev: &mut Development) {
    theme::section(ui, "1 · Simulated flight: what this is", |ui| {
        ui.label(INTRO);
        ui.label(
            "Go down the steps in order: check the board, set the vehicle and the wind, then either fly it yourself \
             with your ELRS transmitter (step 5) or run the ready-made test flights (step 6).",
        );
        ui.label(SAME_IMAGE);
        ui.colored_label(
            status::YELLOW,
            "Keep the drone's battery unplugged all the same: the board is powered by USB.",
        );
        egui::CollapsingHeader::new("Folders on this computer")
            .id_salt("development_folders")
            .show(ui, |ui| {
                let mut edited = named_field(ui, "Firmware folder", &mut dev.paths.firmware);
                edited |= named_field(ui, "Simulator folder", &mut dev.paths.sim);
                if edited {
                    dev.paths_edited();
                }
            });
        if let Some(notice) = &dev.notice {
            ui.colored_label(status::RED, notice);
        }
    });
}

pub fn image_line(image: Image) -> (&'static str, egui::Color32) {
    match image {
        Image::Hil => (
            "The board runs the HIL image: ready to simulate. Go on to step 3.",
            status::GREEN,
        ),
        Image::Flight => (
            "The board runs the normal flight image. Flash the HIL image to simulate with it.",
            status::YELLOW,
        ),
        Image::Absent => (
            "No board found on USB. Plug the board into this computer with a USB cable (battery unplugged); it shows \
             here within a second.",
            status::RED,
        ),
    }
}

fn board(
    ui: &mut egui::Ui,
    dev: &mut Development,
    cx: &ViewCtx,
    confirm: &mut Confirm,
    clock: Option<Duration>,
    now: Instant,
) {
    theme::section(ui, "2 · The board", |ui| {
        let restarting = dev.board.image == Image::Absent
            && dev.flash.result == FlashResult::Flashed
            && dev
                .flash
                .started_at
                .zip(dev.flash.took)
                .is_some_and(|(at, took)| {
                    now.saturating_duration_since(at + took) < RESTART_AFTER_FLASH
                });
        ui.horizontal_wrapped(|ui| {
            let (text, colour) = if restarting {
                (
                    "The board is restarting after the flash; it shows up on USB again in a few seconds.",
                    status::YELLOW,
                )
            } else {
                image_line(dev.board.image)
            };
            theme::status_dot(ui, colour);
            ui.colored_label(colour, text);
            help(ui, BOARD_HELP);
        });
        let reason = if dev.flash.working() {
            Some("a flash is running")
        } else if dev.hil.running() {
            Some("stop the simulation first (step 6)")
        } else {
            None
        };
        ui.horizontal(|ui| {
            let flash_hil = if dev.board.image == Image::Flight {
                primary(ui, "Flash HIL image", reason)
            } else {
                actions::button(ui, "Flash HIL image", reason)
            };
            if flash_hil {
                dev.notice = dev.start_flash(true).err();
            }
            if confirm.button(ui, clock, "Restore flight image", reason) {
                dev.notice = dev.start_flash(false).err();
            }
            help(
                ui,
                "Builds the image from the firmware folder and writes it to the board through the debug probe \
                 (about 35 s). Restore flight image puts the normal flying firmware back; it asks you to click twice.",
            );
            if dev.flash.working() && ui.button("Cancel flash").clicked() {
                dev.stop_flash();
            }
        });
        flash_progress(ui, dev, now);
        if let Some((text, colour)) = flash_line(
            &dev.flash.result,
            dev.flash.hil_image,
            dev.flash.took.map(|took| took.as_secs_f64()),
            dev.flash.failure.as_deref(),
        ) {
            state_line(ui, colour, &text);
        }
        if dev.flash.result != FlashResult::Idle {
            egui::CollapsingHeader::new("Flash details")
                .id_salt("development_flash_details")
                .show(ui, |ui| {
                    log_area(ui, "development_flash_log", &dev.flash.log)
                });
        }
        ui.separator();
        link_row(ui, dev, cx, now);
    });
}

pub(super) fn flash_progress(ui: &mut egui::Ui, dev: &Development, now: Instant) {
    if dev.flash.working() {
        let stage = if dev.flash.built {
            "Checking the build and writing it to the board"
        } else {
            "Building the firmware"
        };
        let seconds = dev.flash.elapsed(now).as_secs_f64();
        ui.add(
            egui::ProgressBar::new(dev.flash.progress_frac(now))
                .desired_width(520.0)
                .text(format!(
                    "{stage}: {seconds:.0} s of about {:.0} s",
                    development::FLASH_TYPICAL_S
                )),
        );
    }
}

pub fn flash_line(
    result: &FlashResult,
    hil_image: bool,
    took_s: Option<f64>,
    failure: Option<&str>,
) -> Option<(String, egui::Color32)> {
    let image = if hil_image {
        "the HIL image"
    } else {
        "the flight image again"
    };
    let took = took_s.map_or_else(String::new, |s| format!(" in {s:.0} s"));
    Some(match result {
        FlashResult::Idle | FlashResult::Running => return None,
        FlashResult::Flashed => (
            format!(
                "Done{took}: the board now runs {image}. It restarts and shows up on USB again in a few seconds."
            ),
            status::GREEN,
        ),
        FlashResult::GatesFailed => (
            format!(
                "Not flashed: the build failed the firmware's own check {}, so nothing was written. The board keeps \
                 the image it had; see Flash details.",
                failure.map_or_else(|| "(its log names it)".to_string(), |f| format!("\"{f}\""))
            ),
            status::RED,
        ),
        FlashResult::Failed(reason) => (
            format!("The flash failed ({reason}). See Flash details."),
            status::RED,
        ),
        FlashResult::Stopped => (
            "Flash cancelled before it finished: flash again before simulating.".to_string(),
            status::YELLOW,
        ),
    })
}

pub(super) fn link_row(ui: &mut egui::Ui, dev: &mut Development, cx: &ViewCtx, now: Instant) {
    let session = cx.now.is_some();
    let (text, colour) = match (session, &cx.state.link.status) {
        (false, _) => (
            "The ground station is not connected to the board.",
            status::GREY,
        ),
        (true, LinkStatus::Connecting) => ("Connecting the ground station…", status::YELLOW),
        (true, LinkStatus::Connected) => (
            "The ground station is connected: the Map tab shows the drone at its GPS position. An image that sends the \
             estimator messages fills the attitude panel on the left and the Controls Lab tab; an older image sends no \
             attitude and the panel stays empty.",
            status::GREEN,
        ),
        (true, LinkStatus::Lost) => (
            "The ground station hears nothing from the board (it may be restarting).",
            status::YELLOW,
        ),
        (true, LinkStatus::Closed(_)) => (
            "The board restarted and the link closed; a link started here reconnects by itself.",
            status::YELLOW,
        ),
    };
    state_line(ui, colour, text);
    let reason = if dev.board.mavlink.is_none() {
        Some("no board on USB")
    } else if session && !matches!(cx.state.link.status, LinkStatus::Closed(_)) {
        Some("already connected; Disconnect in the bar at the top first")
    } else {
        None
    };
    ui.horizontal(|ui| {
        if actions::button(ui, "Connect the GCS to the board", reason)
            && let Some(path) = dev.board.mavlink.clone()
        {
            connection::request_connect(
                ui.ctx(),
                Endpoint::Serial {
                    path,
                    baud: DEFAULT_BAUD,
                },
            );
            dev.connect_requested(now);
        }
        help(
            ui,
            "Opens the board's USB port for the ground station, as the connection bar at the top would. It is \
             optional: the simulation runs without it, but the Map, the attitude panel, the parameters and the \
             hover reference below need it.",
        );
    });
}

pub fn env_text(report: &EnvReport) -> String {
    format!(
        "mass {:.3} kg, motor strength {:.0} %, wind {:.1} m/s from the {} ({:.0}°), gusts {:.1} m/s",
        report.mass_kg_meas,
        report.thrust_gain_ratio * 100.0,
        report.wind_mps,
        development::compass_word(report.wind_from_deg),
        report.wind_from_deg,
        report.gust_mps
    )
}

fn hover_ref_n(state: &VehicleState) -> Option<f64> {
    state
        .params
        .value("HOV_REF_N")
        .map(|value| value.as_f64_meas())
        .filter(|n| n.is_finite())
}

fn vehicle(ui: &mut egui::Ui, dev: &mut Development, state: &VehicleState) {
    theme::section(ui, "3 · Vehicle and environment", |ui| {
        ui.horizontal_wrapped(|ui| {
            match dev.card_kg_meas {
                Some(card) => {
                    ui.label(format!("Base mass from the vehicle card: {card:.3} kg"));
                }
                None => {
                    ui.colored_label(
                        status::RED,
                        format!(
                            "The vehicle card was not found at {}: set the simulator folder in step 1.",
                            dev.card_file().display()
                        ),
                    );
                }
            }
            help(ui, CARD_HELP);
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Presets");
            for preset in PRESETS {
                let selected = preset.selected(&dev.env, dev.card_kg_meas);
                if ui
                    .selectable_label(selected, preset.name)
                    .on_hover_text(preset.tip)
                    .clicked()
                {
                    preset.apply(&mut dev.env, dev.card_kg_meas);
                }
            }
        });
        ui.horizontal(|ui| {
            let named = ui.label("Extra payload");
            ui.add(
                egui::Slider::new(
                    &mut dev.env.payload_kg_meas,
                    development::PAYLOAD_MIN_KG_MEAS..=development::PAYLOAD_MAX_KG_MEAS,
                )
                .suffix(" kg")
                .fixed_decimals(3)
                .step_by(0.001),
            )
            .labelled_by(named.id);
            help(
                ui,
                "Weight added at the drone's centre; below zero makes it lighter (a smaller battery, say).",
            );
        });
        if let Some(card) = dev.card_kg_meas {
            let total = dev.env.total_kg_meas(card);
            let change = (total / card - 1.0) * 100.0;
            let reference = hover_ref_n(state).map_or_else(String::new, |n| {
                format!("; the board's hover reference is {n:.2} N")
            });
            ui.label(theme::value(format!(
                "Total mass {total:.3} kg ({change:+.0} % against the card): hovering takes {:.2} N{reference}",
                total * GRAVITY_MPS2
            )));
        }
        ui.horizontal(|ui| {
            let named = ui.label("Motor and propeller strength");
            let mut percent = dev.env.thrust_gain_ratio * 100.0;
            let response = ui
                .add(
                    egui::Slider::new(
                        &mut percent,
                        development::THRUST_GAIN_MIN_RATIO * 100.0
                            ..=development::THRUST_GAIN_MAX_RATIO * 100.0,
                    )
                    .suffix(" %")
                    .fixed_decimals(0),
                )
                .labelled_by(named.id);
            if response.changed() {
                dev.env.thrust_gain_ratio = percent.round() / 100.0;
            }
            help(
                ui,
                "Scales the thrust of all four motors: below 100 % is like worn propellers or tired motors.",
            );
        });
        ui.horizontal(|ui| {
            wind_dial(ui, &mut dev.env.wind_from_deg, dev.env.wind_mps);
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    let named = ui.label("Wind speed");
                    ui.add(
                        egui::Slider::new(
                            &mut dev.env.wind_mps,
                            development::WIND_MIN_MPS..=development::WIND_MAX_MPS,
                        )
                        .suffix(" m/s")
                        .fixed_decimals(1),
                    )
                    .labelled_by(named.id);
                });
                ui.horizontal(|ui| {
                    let named = ui.label("Wind from");
                    ui.add(
                        egui::Slider::new(&mut dev.env.wind_from_deg, 0.0..=360.0)
                            .suffix("°")
                            .fixed_decimals(0)
                            .step_by(1.0),
                    )
                    .labelled_by(named.id);
                    ui.label(theme::muted(format!(
                        "from the {}",
                        development::compass_word(dev.env.wind_from_deg)
                    )));
                    help(
                        ui,
                        "Where the wind blows from, as a weather report says it: 0° from the north, 90° from the \
                         east. Click or drag on the dial to set it.",
                    );
                });
                ui.horizontal(|ui| {
                    let named = ui.label("Gusts");
                    ui.add(
                        egui::Slider::new(
                            &mut dev.env.gust_mps,
                            development::GUST_MIN_MPS..=development::GUST_MAX_MPS,
                        )
                        .suffix(" m/s")
                        .fixed_decimals(1),
                    )
                    .labelled_by(named.id);
                    help(
                        ui,
                        "How much the wind varies around its speed, changing over a couple of seconds.",
                    );
                });
                ui.label(theme::muted(WIND_NOTE));
            });
        });
        ui.separator();
        if dev.hil.running() {
            if dev.env_pending() {
                ui.horizontal_wrapped(|ui| {
                    if primary(ui, "Apply now", None) {
                        dev.apply_env();
                    }
                    ui.colored_label(
                        status::YELLOW,
                        "Changed: not yet in the simulator. Apply now changes it at once, mid-flight, like adding \
                         weight to a flying drone.",
                    );
                });
            } else if let Some(report) = &dev.hil.state.env {
                state_line(
                    ui,
                    status::GREEN,
                    &format!("In the simulator now: {}", env_text(report)),
                );
            }
        } else {
            ui.label(theme::muted(
                "Used when the simulation starts (step 6). While it runs, change anything here and press Apply now.",
            ));
        }
    });
}

fn wind_dial(ui: &mut egui::Ui, from_deg: &mut f64, speed: f64) {
    let (rect, response) = ui.allocate_exact_size(egui::vec2(DIAL, DIAL), Sense::click_and_drag());
    if (response.dragged() || response.clicked())
        && let Some(pos) = response.interact_pointer_pos()
    {
        let d = pos - rect.center();
        if d.length() > 4.0 {
            *from_deg = f64::from(d.x.atan2(-d.y).to_degrees())
                .rem_euclid(360.0)
                .round();
        }
    }
    let response =
        response.on_hover_text("Wind direction: click or drag where the wind comes from");
    let painter = ui.painter_at(rect.expand(2.0));
    let centre = rect.center();
    let radius = DIAL / 2.0 - 12.0;
    painter.circle_filled(centre, radius + 10.0, theme::INSET);
    painter.circle_stroke(centre, radius, egui::Stroke::new(1.0, theme::BORDER_STRONG));
    for (word, deg) in [("N", 0.0f32), ("E", 90.0), ("S", 180.0), ("W", 270.0)] {
        let rad = deg.to_radians();
        let at = centre + egui::vec2(rad.sin(), -rad.cos()) * (radius + 3.0);
        painter.text(
            at,
            egui::Align2::CENTER_CENTER,
            word,
            egui::FontId::proportional(11.0),
            theme::TEXT_SECONDARY,
        );
    }
    let rad = (*from_deg as f32).to_radians();
    let dir = egui::vec2(rad.sin(), -rad.cos());
    let colour = if speed > 0.0 {
        theme::ACCENT
    } else {
        theme::TEXT_MUTED
    };
    let tail = centre + dir * (radius - 6.0);
    let head = centre - dir * (radius - 18.0);
    painter.line_segment([tail, head], egui::Stroke::new(2.5, colour));
    let side = egui::vec2(-dir.y, dir.x) * 6.0;
    painter.add(egui::Shape::convex_polygon(
        vec![head - dir * 10.0, head + side, head - side],
        colour,
        egui::Stroke::NONE,
    ));
    response
        .widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, "Wind direction dial"));
}

fn gazebo(ui: &mut egui::Ui, dev: &mut Development) {
    theme::section(ui, "4 · 3D view", |ui| {
        let open = dev.gazebo.running();
        ui.horizontal(|ui| {
            if open {
                if ui.button("Close Gazebo").clicked() {
                    dev.stop_gazebo();
                }
            } else if ui.button("Show in Gazebo (MARV world)").clicked() {
                dev.notice = dev.start_gazebo().err();
            }
            help(
                ui,
                "Gazebo is a 3D viewer. This opens the MARV world in its own window (it takes a few seconds); the 3D \
                 model follows the simulated drone while the simulation runs. It is optional: the simulation runs the \
                 same without it.",
            );
        });
        if open {
            state_line(
                ui,
                status::GREEN,
                "Gazebo is open with the MARV world; the 3D model follows the simulated drone while the simulation \
                 runs.",
            );
        } else {
            state_line(
                ui,
                status::GREY,
                "Gazebo is closed. The button opens the MARV world, the one the simulator drives.",
            );
        }
        egui::CollapsingHeader::new("Gazebo messages")
            .id_salt("development_gazebo_output")
            .show(ui, |ui| {
                log_area(ui, "development_gazebo_log", &dev.gazebo.log);
            });
    });
}

fn start_reason(dev: &Development) -> Option<&'static str> {
    if dev.flash.working() {
        Some("wait for the flash to finish")
    } else if dev.board.image == Image::Absent {
        Some("no board on USB (step 2)")
    } else if dev.board.image == Image::Flight {
        Some("the board runs the flight image: flash the HIL image in step 2")
    } else {
        None
    }
}

pub fn phase_line(
    phase: Phase,
    left_s: Option<f64>,
    control: Control,
    complaint: Option<&str>,
) -> (String, egui::Color32) {
    match phase {
        Phase::Idle => (
            "Not running. Start it once step 2 shows the HIL image.".to_string(),
            status::GREY,
        ),
        Phase::Starting => (
            "Starting: the board restarts and comes back on USB (a few seconds)…".to_string(),
            status::YELLOW,
        ),
        Phase::Settling { .. } => (
            format!(
                "The drone sits on the ground while the board's sensors settle: {:.0} s left. The controls unlock \
                 when it is ready.",
                left_s.unwrap_or(0.0).ceil()
            ),
            status::YELLOW,
        ),
        Phase::Ready => match control {
            Control::Sticks => (
                "Ready: press Arm, then raise the throttle.".to_string(),
                status::GREEN,
            ),
            Control::Transmitter => (
                "Ready, waiting for your transmitter: arm with its arm switch and fly.".to_string(),
                status::GREEN,
            ),
        },
        Phase::Ended(Some(code)) if code != 0 => (
            format!(
                "The simulator stopped with an error{}",
                complaint.map_or_else(|| ".".to_string(), |c| format!(": {c}"))
            ),
            status::RED,
        ),
        Phase::Ended(_) => ("Stopped.".to_string(), status::GREY),
    }
}

fn fly(ui: &mut egui::Ui, dev: &mut Development, state: &VehicleState, now: Instant) {
    theme::section(ui, "5 · Fly it yourself — your ELRS transmitter", |ui| {
        ui.label(TRANSMITTER_ABOUT);
        let fly_run = dev.hil.run == Some(Run::Fly);
        let running = dev.hil.running();
        ui.horizontal(|ui| {
            if running && fly_run {
                if primary(ui, "Stop simulation", None) {
                    dev.stop_hil();
                }
            } else if dev.queued == Some(Run::Fly) {
                ui.add_enabled(false, egui::Button::new("Starting…"));
            } else {
                let label = if running {
                    "Stop the test and start the simulation"
                } else {
                    "Start simulation"
                };
                if primary(ui, label, start_reason(dev)) {
                    dev.control = Control::Transmitter;
                    dev.notice = dev.switch_to(Run::Fly).err();
                }
            }
            help(
                ui,
                "Starts the simulator with the vehicle and wind of step 3, listening to your transmitter through the \
                 board as in a real flight. It restarts the board first, so every run starts from a clean boot.",
            );
        });
        if fly_run || dev.queued == Some(Run::Fly) {
            let (text, colour) = phase_line(
                dev.hil.state.phase,
                dev.hil.state.settle_left_s(now),
                Control::Transmitter,
                dev.hil.state.complaint.as_deref(),
            );
            state_line(ui, colour, &text);
            if let (Phase::Settling { before_rc_s: total }, Some(left)) =
                (dev.hil.state.phase, dev.hil.state.settle_left_s(now))
                && total > 0.0
            {
                ui.add(
                    egui::ProgressBar::new((1.0 - left / total) as f32)
                        .desired_width(520.0)
                        .text(format!("Settling: {:.0} s left", left.ceil())),
                );
            }
        } else {
            let (text, colour) = phase_line(Phase::Idle, None, Control::Transmitter, None);
            state_line(ui, colour, &text);
        }
        if fly_run && let Some(status) = dev.hil.state.status.clone() {
            ui.separator();
            readout(ui, &status);
        }
        hover(ui, dev, state);
        if fly_run
            && !running
            && let Some(summary) = dev.hil.state.summary.clone()
        {
            ui.add_space(theme::GAP_MEAS);
            ui.label(theme::title_text("How the last flight went"));
            summary_table(ui, "development_fly_summary", &summary);
        }
        if fly_run {
            egui::CollapsingHeader::new("Simulator messages")
                .id_salt("development_fly_log")
                .show(ui, |ui| {
                    log_area(ui, "development_hil_log", &dev.hil.state.log)
                });
        }
    });
}

pub fn position_words(north_m: f64, east_m: f64) -> String {
    let part = |value: f64, plus: &str, minus: &str| {
        (value.abs() >= 0.05).then(|| {
            format!(
                "{:.1} m {}",
                value.abs(),
                if value > 0.0 { plus } else { minus }
            )
        })
    };
    let parts: Vec<String> = [
        part(north_m, "north", "south"),
        part(east_m, "east", "west"),
    ]
    .into_iter()
    .flatten()
    .collect();
    if parts.is_empty() {
        "At the start point".to_string()
    } else {
        format!("{} of the start point", parts.join(", "))
    }
}

fn health_colour(health: Health) -> egui::Color32 {
    match health {
        Health::Good => status::GREEN,
        Health::Fair => status::YELLOW,
        Health::Bad => status::RED,
    }
}

pub fn link_words(status: &Status) -> (String, Health) {
    let rate = development::rate_health(status.motors_per_s);
    let (delay, health) = match status.rtt_us_meas {
        Some(us) => (
            format!("delay {}", development::ms(us)),
            rate.max(development::delay_health(us)),
        ),
        None => ("no delay measured yet".to_string(), rate),
    };
    let word = match health {
        Health::Good => "normal",
        Health::Fair => "slower than normal",
        Health::Bad => "much slower than normal",
    };
    (
        format!("{:.0} updates/s, {delay}: {word}", status.motors_per_s),
        health,
    )
}

fn readout(ui: &mut egui::Ui, status: &Status) {
    ui.label(theme::title_text("The simulated drone now"));
    let outputs = status
        .levels_count
        .iter()
        .map(|level| format!("{:.0} %", level / MAX_LEVEL_COUNT * 100.0))
        .collect::<Vec<_>>()
        .join(" · ");
    egui::Grid::new("development_readout")
        .num_columns(2)
        .spacing([32.0, 6.0])
        .striped(true)
        .show(ui, |ui| {
            ui.label(theme::muted("Altitude"));
            ui.label(theme::value(format!(
                "{:.2} m above the start",
                -status.ned_m[2] + 0.0
            )));
            ui.end_row();
            ui.label(theme::muted("Position"));
            ui.label(theme::value(position_words(
                status.ned_m[0],
                status.ned_m[1],
            )));
            ui.end_row();
            ui.label(theme::muted("Motors"));
            ui.label(theme::value(if status.armed_looking {
                "Spinning (in the simulator)"
            } else {
                "Stopped"
            }));
            ui.end_row();
            ui.label(theme::muted("Motor output"))
                .on_hover_text("What the board asks of each of the four motors, 0 to 100 %");
            ui.label(theme::value(outputs));
            ui.end_row();
            ui.label(theme::muted("Link to the board"))
                .on_hover_text(LINK_HELP);
            let (text, health) = link_words(status);
            ui.horizontal(|ui| {
                theme::status_dot(ui, health_colour(health));
                ui.colored_label(health_colour(health), text);
                help(ui, LINK_HELP);
            });
            ui.end_row();
            if status.bad_bytes > 0 {
                ui.label(theme::muted("Damaged bytes"));
                ui.colored_label(status::YELLOW, status.bad_bytes.to_string())
                    .on_hover_text("Bytes from the board the simulator could not read; 0 is right");
                ui.end_row();
            }
        });
}

fn hover(ui: &mut egui::Ui, dev: &Development, state: &VehicleState) {
    ui.add_space(theme::GAP_MEAS);
    ui.label(theme::title_text("Hover reference (adaptive thrust)"));
    match hover_ref_n(state) {
        Some(n) => {
            let source = match state.params.value("HOV_REF_SRC").map(|v| v.as_f64_meas()) {
                Some(1.0) => "learned",
                Some(2.0) => "seeded by hand",
                _ => "the default from the card",
            };
            ui.label(theme::value(format!(
                "{n:.2} N: the thrust that holds {:.3} kg ({source})",
                n / GRAVITY_MPS2
            )));
        }
        None => {
            ui.label(theme::muted(
                "Connect the GCS in step 2 to see the board's hover reference (parameter HOV_REF_N).",
            ));
        }
    }
    if let Some(card) = dev.card_kg_meas {
        let total = dev
            .hil
            .state
            .env
            .as_ref()
            .filter(|_| dev.hil.running())
            .map_or_else(|| dev.env.total_kg_meas(card), |report| report.mass_kg_meas);
        ui.label(theme::value(format!(
            "The simulated drone weighs {total:.3} kg and needs {:.2} N to hover.",
            total * GRAVITY_MPS2
        )));
    }
    ui.label(theme::muted(HOVER_EXPLAINED));
    let notices: Vec<(Duration, String)> = state
        .texts
        .entries
        .iter()
        .filter_map(|entry| development::hover_notice(&entry.text).map(|text| (entry.time, text)))
        .collect();
    for (time, text) in notices.iter().rev().take(NOTICES) {
        ui.horizontal_wrapped(|ui| {
            theme::status_dot(ui, status::GREEN);
            ui.label(theme::muted(format!("{:.0} s", time.as_secs_f64())));
            ui.label(text);
        });
    }
}

fn summary_table(ui: &mut egui::Ui, id: &str, summary: &Summary) {
    let colour = health_colour(summary.health());
    state_line(ui, colour, &summary.verdict());
    ui.push_id(id, |ui| {
        for (name, value, about) in summary.rows() {
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(name).strong());
                ui.label(theme::value(value));
            });
            ui.label(theme::muted(about));
        }
    });
    if ui.button("Copy result").clicked() {
        ui.ctx().copy_text(summary.text());
    }
}

fn tests(ui: &mut egui::Ui, dev: &mut Development, now: Instant) {
    theme::section(ui, "6 · Run tests — the test controller", |ui| {
        ui.label(
            "Each test is a script played by the test controller, a virtual transmitter made for test runs; your own \
             transmitter is ignored meanwhile. It flies with the vehicle and wind of step 3 (Apply now works during a \
             test too) and reports how the flight and the link to the board went.",
        );
        if dev.scripts.is_empty() {
            ui.colored_label(
                status::YELLOW,
                format!(
                    "No tests found in {}: set the simulator folder in step 1.",
                    dev.sim_dir().join("hil").display()
                ),
            );
        }
        let reason = if dev.hil.flying() && dev.hil.run == Some(Run::Fly) {
            Some("land and disarm first")
        } else if dev.queued.is_some() {
            Some("the simulator is restarting")
        } else {
            start_reason(dev)
        };
        let running_test = dev.hil.running_test().map(str::to_string);
        let mut start = None;
        let infos = dev.script_infos.clone();
        egui::Grid::new("development_tests")
            .num_columns(4)
            .spacing([20.0, 8.0])
            .striped(true)
            .show(ui, |ui| {
                for info in &infos {
                    ui.label(RichText::new(&info.title).strong());
                    ui.label(&info.about);
                    ui.label(theme::muted(format!(
                        "about {:.0} s",
                        info.duration_s + RESTART_S
                    )))
                    .on_hover_text(
                        "The script's own length plus the board restart and settling time",
                    );
                    if running_test.as_deref() == Some(info.name.as_str()) {
                        if ui.button(format!("Stop {}", info.title)).clicked() {
                            dev.stop_hil();
                        }
                    } else if actions::button(ui, &format!("Run {}", info.title), reason) {
                        start = Some(Run::Test(info.name.clone()));
                    }
                    ui.end_row();
                }
            });
        if let Some(run) = start {
            dev.notice = dev.switch_to(run).err();
        }
        let Some(Run::Test(name)) = dev.hil.run.clone() else {
            return;
        };
        let title = dev
            .script_infos
            .iter()
            .find(|info| info.name == name)
            .map_or_else(|| name.clone(), |info| info.title.clone());
        ui.separator();
        if dev.hil.running() {
            let (text, colour) = match dev.hil.state.phase {
                Phase::Ready => (format!("{title} is flying…"), status::GREEN),
                phase => phase_line(
                    phase,
                    dev.hil.state.settle_left_s(now),
                    Control::Sticks,
                    None,
                ),
            };
            state_line(ui, colour, &text);
            if let Some(status) = dev.hil.state.status.clone() {
                readout(ui, &status);
            }
        } else if let Some(summary) = dev.hil.state.summary.clone() {
            ui.label(theme::title_text(&format!("Result of {title}")));
            summary_table(ui, "development_test_summary", &summary);
        } else {
            let (text, colour) = phase_line(
                dev.hil.state.phase,
                None,
                Control::Sticks,
                dev.hil.state.complaint.as_deref(),
            );
            state_line(ui, colour, &format!("{title}: {text}"));
        }
        egui::CollapsingHeader::new("Test messages")
            .id_salt("development_test_log")
            .show(ui, |ui| {
                log_area(ui, "development_test_log_area", &dev.hil.state.log)
            });
    });
}
