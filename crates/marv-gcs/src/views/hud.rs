use std::time::Duration;

use eframe::egui::{
    self, Align2, Color32, FontId, Label, Pos2, Rect, RichText, Role, Sense, Shape, Stroke, Vec2,
    WidgetInfo, pos2, vec2,
};
use gcs_mavlink::services::messages::{MessageEntry, MessageStore};
use gcs_mavlink::{LinkStatus, VehicleState};

use super::sidebar;
use crate::development::live;
use crate::status::GREY;

pub const PANEL_DEFAULT_WIDTH_MEAS: f32 = 320.0;
pub const PANEL_MIN_WIDTH_MEAS: f32 = 240.0;
pub const PANEL_MAX_WIDTH_MEAS: f32 = 480.0;
const DESIGN_SIDE: f32 = 240.0;
pub(super) const ATTITUDE_STALE: Duration = Duration::from_secs(2);
pub(super) const GPS_STALE: Duration = Duration::from_secs(3);
const UNKNOWN_U16: f64 = 65_535.0;
const UNKNOWN_SATELLITES: f64 = 255.0;
const HEADING_SPAN: f32 = 45.0;
const STRIP_HEIGHT: f32 = 22.0;
const ARC_LIMIT: f32 = 60.0;
const ARC_TICKS: [f32; 5] = [10.0, 20.0, 30.0, 45.0, 60.0];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attitude {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: Option<f64>,
}

pub(super) struct Data {
    pub(super) attitude: Option<Attitude>,
    speed: Option<f64>,
    altitude: Option<f64>,
    course: Option<f64>,
    pub(super) fix: Option<String>,
    pub(super) satellites: Option<u32>,
}

pub(super) fn fresh<'a>(
    store: &'a MessageStore,
    name: &str,
    now: Option<Duration>,
    limit: Duration,
) -> Option<&'a MessageEntry> {
    let entry = store.entry(name, 0)?;
    let age = now?.saturating_sub(entry.last_seen);
    (age <= limit).then_some(entry)
}

pub(super) fn data(store: &MessageStore, now: Option<Duration>) -> Data {
    let attitude = fresh(store, "ATTITUDE", now, ATTITUDE_STALE).and_then(|e| {
        Some(Attitude {
            roll_rad: e.number_meas("roll")?,
            pitch_rad: e.number_meas("pitch")?,
            yaw_rad: Some(e.number_meas("yaw")?),
        })
    });
    let attitude = attitude.or_else(|| {
        let estimate = live::read(store, now?);
        let angles = live::euler(estimate.tilt_quat()?)?;
        Some(Attitude {
            roll_rad: angles.roll_rad,
            pitch_rad: angles.pitch_rad,
            yaw_rad: estimate.heading_valid().then_some(angles.yaw_rad),
        })
    });
    let gps = fresh(store, "GPS_RAW_INT", now, GPS_STALE);
    let known = |field: &str| {
        gps?.number_meas(field)
            .filter(|v| *v != UNKNOWN_U16 && v.is_finite())
    };
    Data {
        attitude,
        speed: known("vel").map(|v| v / 100.0),
        altitude: gps
            .and_then(|g| g.number_meas("alt"))
            .filter(|v| v.is_finite())
            .map(|v| v / 1000.0),
        course: known("cog").map(|v| v / 100.0),
        fix: gps.and_then(|g| match g.text("fix_type") {
            Some(text) => Some(fix_text(text)),
            None => g.number_meas("fix_type").map(|n| format!("{n}")),
        }),
        satellites: gps
            .and_then(|g| g.number_meas("satellites_visible"))
            .filter(|v| *v != UNKNOWN_SATELLITES)
            .map(|v| v as u32),
    }
}

fn fix_text(name: &str) -> String {
    name.strip_prefix("GPS_FIX_TYPE_")
        .unwrap_or(name)
        .replace('_', " ")
}

pub(super) fn one_decimal(v_meas: f64) -> String {
    format!("{:.1}", (v_meas * 10.0).round() / 10.0 + 0.0)
}

pub(super) fn heading_deg(yaw_rad: f64) -> u32 {
    (yaw_rad.to_degrees().round().rem_euclid(360.0) as u32) % 360
}

pub fn horizon_line(rect: Rect, roll_rad: f32, pitch_rad: f32) -> [Pos2; 2] {
    let side = rect.width();
    let along = vec2(roll_rad.cos(), -roll_rad.sin());
    let centre =
        rect.center() + ground_direction(roll_rad) * (px_per_deg(side) * pitch_rad.to_degrees());
    [centre - along * side, centre + along * side]
}

fn ground_direction(roll: f32) -> Vec2 {
    vec2(roll.sin(), roll.cos())
}

fn px_per_deg(side: f32) -> f32 {
    side / 80.0
}

pub(super) struct Colours {
    sky: Color32,
    ground: Color32,
    line: Color32,
    symbol: Color32,
    text: Color32,
}

impl Colours {
    pub(super) fn live() -> Self {
        Colours {
            sky: Color32::from_rgb(70, 130, 200),
            ground: Color32::from_rgb(130, 90, 50),
            line: Color32::WHITE,
            symbol: Color32::from_rgb(255, 200, 0),
            text: Color32::WHITE,
        }
    }

    pub(super) fn grey() -> Self {
        Colours {
            sky: Color32::from_gray(105),
            ground: Color32::from_gray(75),
            line: Color32::from_gray(190),
            symbol: Color32::from_gray(200),
            text: Color32::from_gray(210),
        }
    }
}

pub const DRAWING_NAME: &str = "HUD drawing";

fn place(ui: &mut egui::Ui, area: Rect, label: Label) {
    ui.new_child(egui::UiBuilder::new().max_rect(area).layout(
        egui::Layout::centered_and_justified(egui::Direction::TopDown),
    ))
    .add(label);
}

fn scale(side: f32) -> f32 {
    side / DESIGN_SIDE
}

pub fn ui(ui: &mut egui::Ui, state: &VehicleState, now: Option<Duration>) {
    let max_side = ui.available_height() * MAX_HEIGHT_SHARE_FRAC;
    egui::ScrollArea::vertical()
        .id_salt("side_panel")
        .auto_shrink([false, false])
        .show(ui, |ui| instrument(ui, state, now, max_side));
}

pub const MAX_HEIGHT_SHARE_FRAC: f32 = 0.4;

fn instrument(ui: &mut egui::Ui, state: &VehicleState, now: Option<Duration>, max_side: f32) {
    let connected = now.is_some() && state.link.status == LinkStatus::Connected;
    let data = data(&state.messages, now);
    let colours = if connected {
        Colours::live()
    } else {
        Colours::grey()
    };
    let side = ui.available_width().min(max_side).max(1.0);
    let k = scale(side);
    let (rect, response) = ui
        .vertical_centered(|ui| ui.allocate_exact_size(vec2(side, side), Sense::hover()))
        .inner;
    response.widget_info(|| WidgetInfo::labeled(Role::Image, true, DRAWING_NAME));
    let painter = ui.painter_at(rect);
    let grey = Colours::grey();
    let horizon = if data.attitude.is_some() {
        &colours
    } else {
        &grey
    };
    draw_horizon(&painter, rect, horizon, data.attitude);
    draw_arc(&painter, rect, &colours, data.attitude);
    draw_strip(
        &painter,
        rect,
        &colours,
        data.attitude.and_then(|a| a.yaw_rad),
        data.course,
    );
    draw_aircraft(&painter, rect, &colours);
    draw_boxes(ui, &painter, rect, &colours, &data);
    if data.attitude.is_none() {
        place(
            ui,
            Rect::from_center_size(
                rect.center() + vec2(0.0, 0.2 * side),
                vec2(side - 20.0 * k, 20.0 * k),
            ),
            Label::new(
                RichText::new("no attitude from the vehicle")
                    .size(font(13.0, k))
                    .color(colours.text),
            ),
        );
    }

    let text = |ui: &mut egui::Ui, s: String| {
        let colour = if connected {
            ui.visuals().text_color()
        } else {
            GREY
        };
        ui.label(RichText::new(s).color(colour));
    };
    ui.add_space(4.0);
    let a = data.attitude;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0 * k.max(1.0);
        text(
            ui,
            format!(
                "Roll {}°",
                a.map_or("--".into(), |a| one_decimal(a.roll_rad.to_degrees()))
            ),
        );
        text(
            ui,
            format!(
                "Pitch {}°",
                a.map_or("--".into(), |a| one_decimal(a.pitch_rad.to_degrees()))
            ),
        );
        text(
            ui,
            format!(
                "Heading {}",
                a.and_then(|a| a.yaw_rad)
                    .map_or("--".into(), |yaw| format!("{}°", heading_deg(yaw)))
            ),
        );
    });
    sidebar::ui(ui, state, now);
}

fn font(design: f32, k: f32) -> f32 {
    (design * k).max(8.0)
}

fn width(design: f32, k: f32) -> f32 {
    (design * k).max(1.0)
}

pub(super) fn draw_horizon(
    painter: &egui::Painter,
    rect: Rect,
    colours: &Colours,
    attitude: Option<Attitude>,
) {
    let (roll, pitch) = attitude.map_or((0.0, 0.0), |a| {
        (a.roll_rad as f32, (a.pitch_rad as f32).clamp(-1.57, 1.57))
    });
    let [a, b] = horizon_line(rect, roll, pitch);
    let down = ground_direction(roll);
    painter.rect_filled(rect, 0.0, colours.sky);
    let reach = down * (4.0 * rect.width());
    painter.add(Shape::convex_polygon(
        vec![a, b, b + reach, a + reach],
        colours.ground,
        Stroke::NONE,
    ));
    let side = rect.width();
    let k = scale(side);
    painter.line_segment([a, b], Stroke::new(width(2.0, k), colours.line));
    if attitude.is_none() {
        return;
    }
    let along = vec2(roll.cos(), -roll.sin());
    let centre = (a.to_vec2() + b.to_vec2()) / 2.0;
    for step in (-18..=18).filter(|s| *s != 0) {
        let degrees = (step * 5) as f32;
        let at = centre.to_pos2() - down * (px_per_deg(side) * degrees);
        if (at - rect.center()).length() > 0.36 * side {
            continue;
        }
        let long = step % 2 == 0;
        let half = side * if long { 0.12 } else { 0.06 };
        painter.line_segment(
            [at - along * half, at + along * half],
            Stroke::new(width(1.5, k), colours.line),
        );
        if long {
            let label = format!("{}", degrees as i32);
            let font = FontId::proportional(font(10.0, k));
            painter.text(
                at - along * (half + 3.0 * k),
                Align2::RIGHT_CENTER,
                &label,
                font.clone(),
                colours.text,
            );
            painter.text(
                at + along * (half + 3.0 * k),
                Align2::LEFT_CENTER,
                &label,
                font,
                colours.text,
            );
        }
    }
}

fn on_circle(centre: Pos2, r: f32, degrees: f32) -> Pos2 {
    let rad = degrees.to_radians();
    centre + vec2(rad.sin(), -rad.cos()) * r
}

fn draw_arc(painter: &egui::Painter, rect: Rect, colours: &Colours, attitude: Option<Attitude>) {
    let centre = rect.center();
    let radius = 0.40 * rect.width();
    let k = scale(rect.width());
    let stroke = Stroke::new(width(1.5, k), colours.line);
    let points: Vec<Pos2> = (-12..=12)
        .map(|i| on_circle(centre, radius, i as f32 * 5.0))
        .collect();
    painter.add(Shape::line(points, stroke));
    for degrees in [0.0]
        .into_iter()
        .chain(ARC_TICKS.into_iter().flat_map(|t| [t, -t]))
    {
        let length = k * if degrees == 0.0 { 10.0 } else { 6.0 };
        painter.line_segment(
            [
                on_circle(centre, radius, degrees),
                on_circle(centre, radius - length, degrees),
            ],
            stroke,
        );
    }
    if let Some(attitude) = attitude {
        let at = (-(attitude.roll_rad.to_degrees() as f32)).clamp(-ARC_LIMIT, ARC_LIMIT);
        painter.add(Shape::convex_polygon(
            vec![
                on_circle(centre, radius + k, at),
                on_circle(centre, radius + 11.0 * k, at - 4.0),
                on_circle(centre, radius + 11.0 * k, at + 4.0),
            ],
            colours.symbol,
            Stroke::NONE,
        ));
    }
}

fn wrap_180(degrees: f32) -> f32 {
    (degrees + 180.0).rem_euclid(360.0) - 180.0
}

fn draw_strip(
    painter: &egui::Painter,
    rect: Rect,
    colours: &Colours,
    yaw: Option<f64>,
    course: Option<f64>,
) {
    let k = scale(rect.width());
    let strip = Rect::from_min_size(rect.min, vec2(rect.width(), STRIP_HEIGHT * k));
    painter.rect_filled(strip, 0.0, Color32::from_black_alpha(150));
    let Some(yaw) = yaw else {
        return;
    };
    let yaw = yaw.to_degrees() as f32;
    let per_deg = rect.width() / (2.0 * HEADING_SPAN);
    let x_of = |degrees: f32| rect.center().x + wrap_180(degrees - yaw) * per_deg;
    for tick in 0..36 {
        let degrees = tick as f32 * 10.0;
        if wrap_180(degrees - yaw).abs() > HEADING_SPAN {
            continue;
        }
        let x = x_of(degrees);
        let cardinal = match tick {
            0 => Some("N"),
            9 => Some("E"),
            18 => Some("S"),
            27 => Some("W"),
            _ => None,
        };
        let length = k * if cardinal.is_some() { 4.0 } else { 7.0 };
        painter.line_segment(
            [
                pos2(x, strip.bottom()),
                pos2(x, strip.bottom() - length - 2.0 * k),
            ],
            Stroke::new(width(1.0, k), colours.line),
        );
        if let Some(letter) = cardinal {
            painter.text(
                pos2(x, strip.top() + 8.0 * k),
                Align2::CENTER_CENTER,
                letter,
                FontId::proportional(font(12.0, k)),
                colours.text,
            );
        }
    }
    painter.add(Shape::convex_polygon(
        vec![
            pos2(rect.center().x, strip.bottom()),
            pos2(rect.center().x - 4.0 * k, strip.bottom() + 6.0 * k),
            pos2(rect.center().x + 4.0 * k, strip.bottom() + 6.0 * k),
        ],
        colours.symbol,
        Stroke::NONE,
    ));
    if let Some(course) = course {
        let offset = wrap_180(course as f32 - yaw);
        if offset.abs() <= HEADING_SPAN {
            let x = x_of(course as f32);
            painter.add(Shape::convex_polygon(
                vec![
                    pos2(x, strip.top() + 8.0 * k),
                    pos2(x - 4.0 * k, strip.top()),
                    pos2(x + 4.0 * k, strip.top()),
                ],
                Color32::from_rgb(230, 80, 230),
                Stroke::NONE,
            ));
        }
    }
}

pub(super) fn draw_aircraft(painter: &egui::Painter, rect: Rect, colours: &Colours) {
    let c = rect.center();
    let k = scale(rect.width());
    let stroke = Stroke::new(width(3.0, k), colours.symbol);
    for sign in [-1.0, 1.0] {
        painter.line_segment(
            [
                c + vec2(sign * 44.0 * k, 0.0),
                c + vec2(sign * 16.0 * k, 0.0),
            ],
            stroke,
        );
        painter.line_segment(
            [
                c + vec2(sign * 16.0 * k, 0.0),
                c + vec2(sign * 16.0 * k, 7.0 * k),
            ],
            stroke,
        );
    }
    painter.circle_filled(c, 2.5 * k, colours.symbol);
}

fn draw_boxes(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    rect: Rect,
    colours: &Colours,
    data: &Data,
) {
    let k = scale(rect.width());
    let height = 26.0 * k;
    let boxes = [
        (
            Rect::from_min_size(
                pos2(rect.left() + 2.0 * k, rect.center().y - height / 2.0),
                vec2(66.0 * k, height),
            ),
            "ground speed",
            data.speed
                .map_or("--".into(), |v| format!("{} m/s", one_decimal(v))),
        ),
        (
            Rect::from_min_size(
                pos2(
                    rect.right() - 2.0 * k - 78.0 * k,
                    rect.center().y - height / 2.0,
                ),
                vec2(78.0 * k, height),
            ),
            "GPS alt MSL",
            data.altitude
                .map_or("--".into(), |v| format!("{} m", one_decimal(v))),
        ),
    ];
    for (area, caption, value) in boxes {
        painter.rect_filled(area, 2.0 * k, Color32::from_rgb(20, 20, 20));
        painter.rect_stroke(
            area,
            2.0 * k,
            Stroke::new(width(1.0, k), colours.line),
            egui::StrokeKind::Inside,
        );
        painter.text(
            pos2(area.center().x, area.top() - 2.0 * k),
            Align2::CENTER_BOTTOM,
            caption,
            FontId::proportional(font(9.0, k)),
            colours.text,
        );
        place(
            ui,
            area,
            Label::new(RichText::new(value).size(font(13.0, k)).color(colours.text))
                .wrap_mode(egui::TextWrapMode::Extend),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SQUARE: f32 = 240.0;

    fn rect() -> Rect {
        Rect::from_min_size(pos2(0.0, 0.0), vec2(SQUARE, SQUARE))
    }

    fn near(p: Pos2, x: f32, y: f32) {
        assert!(
            (p.x - x).abs() < 0.01 && (p.y - y).abs() < 0.01,
            "{p:?} is not ({x}, {y})"
        );
    }

    #[test]
    fn horizon_line_for_level_rolled_and_pitched() {
        let [a, b] = horizon_line(rect(), 0.0, 0.0);
        near(a, -120.0, 120.0);
        near(b, 360.0, 120.0);
        let [a, b] = horizon_line(rect(), 30.0_f32.to_radians(), 0.0);
        near(a, -87.846, 240.0);
        near(b, 327.846, 0.0);
        let [a, b] = horizon_line(rect(), 0.0, 10.0_f32.to_radians());
        near(a, -120.0, 150.0);
        near(b, 360.0, 150.0);
    }

    #[test]
    fn heading_wraps_into_0_to_359() {
        assert_eq!(heading_deg(90.0_f64.to_radians()), 90);
        assert_eq!(heading_deg(-90.0_f64.to_radians()), 270);
        assert_eq!(heading_deg(359.7_f64.to_radians()), 0);
        assert_eq!(heading_deg(0.0), 0);
    }

    #[test]
    fn a_zero_is_never_negative() {
        assert_eq!(one_decimal(-0.01), "0.0");
        assert_eq!(one_decimal(-10.04), "-10.0");
    }
}
