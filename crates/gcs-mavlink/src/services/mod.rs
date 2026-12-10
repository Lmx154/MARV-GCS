use std::time::Duration;

use crate::rawdl::Lane;
use crate::session::SessionConfig;
use crate::{Command, Frame, Message, VehicleState};

pub mod commands;
pub mod heartbeat;
pub mod logs;
pub mod messages;
pub mod missions;
pub mod params;
pub mod texts;

pub struct Ctx<'a> {
    pub now: Duration,
    pub wall_time_us: u64,
    pub state: &'a mut VehicleState,
    pub out: &'a mut Vec<Message>,
    pub changed: bool,
}

pub trait Service: Send {
    fn on_frame(&mut self, _frame: &Frame, _cx: &mut Ctx) {}
    fn on_sent(&mut self, _raw: &[u8], _cx: &mut Ctx) {}
    fn on_tick(&mut self, _cx: &mut Ctx) {}
    fn on_command(&mut self, _command: &Command, _cx: &mut Ctx) {}
    fn on_close(&mut self, _cx: &mut Ctx) {}
    fn on_raw(&mut self, _bytes: &[u8], _cx: &mut Ctx) {}
    fn lane(&mut self, _out: &mut Vec<u8>) -> Option<Lane> {
        None
    }
}

pub fn default_services(config: &SessionConfig) -> Vec<Box<dyn Service>> {
    vec![
        Box::new(heartbeat::Heartbeat::new(config)),
        Box::new(commands::Commands::new(config)),
        Box::new(logs::Logs::new()),
        Box::new(messages::Messages::new()),
        Box::new(missions::Missions::new(config)),
        Box::new(params::Params::new(config)),
        Box::new(texts::Texts::new()),
        Box::new(crate::tlog::Recorder::new()),
    ]
}
