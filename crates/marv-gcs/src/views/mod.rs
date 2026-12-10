use std::time::Duration;

use eframe::egui;
use gcs_mavlink::{Access, Command, VehicleState};

mod actions;
mod compass;
mod compass_quad;
mod controls_lab;
mod development;
mod devices;
pub mod hud;
mod link;
mod log;
mod log_review;
mod map;
mod messages;
mod motors;
mod params;
mod plot;
pub mod presets;
pub mod radio;
pub mod sensors;
mod sidebar;

pub struct ViewCtx<'a> {
    pub state: &'a VehicleState,
    pub commands: &'a mut Vec<Command>,
    pub now: Option<Duration>,
    pub access: Access,
}

pub trait View {
    fn name(&self) -> &'static str;
    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut ViewCtx);
    fn scrolls(&self) -> bool {
        true
    }
    fn session_changed(&mut self) {}
    fn update(&mut self, _state: &VehicleState, _now: Option<Duration>) {}
}

pub fn all_with_tiles() -> Vec<Box<dyn View>> {
    registry(true)
}

pub fn all() -> Vec<Box<dyn View>> {
    registry(false)
}

pub fn map_with_store(store: Option<crate::missions::Store>) -> Box<dyn View> {
    Box::new(map::MapView::with_store(false, store))
}

fn registry(tiles: bool) -> Vec<Box<dyn View>> {
    let debug = presets::DebugFlag::default();
    let hub = development::Hub::new();
    vec![
        Box::<sensors::Sensors>::default(),
        Box::<radio::Radio>::default(),
        Box::<messages::Messages>::default(),
        Box::new(devices::Devices::new(debug.clone())),
        Box::new(params::Params::new(debug)),
        Box::<log::Log>::default(),
        Box::<link::Link>::default(),
        Box::new(map::MapView::new(tiles)),
        Box::<motors::Motors>::default(),
        Box::new(development::DevelopmentView::sharing(hub.clone())),
        Box::new(controls_lab::ControlsLab::sharing(hub)),
    ]
}
