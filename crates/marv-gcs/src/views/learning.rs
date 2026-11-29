//! Motor learning view: the motor learner's saved and live map (the firmware's `MAV_CMD_USER_1`, the logic in
//! `gcs_mavlink::learn`, the same as `marv-cli learn`). Refresh reads the map (about 160 command round trips, one at
//! a time, driven frame by frame); Save and Clear read it, send their command, follow IN_PROGRESS to the final
//! answer, read the map again and check it. Only the record of the command this view sent counts as its answer.

use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use eframe::egui::{self, Color32, RichText};
use gcs_mavlink::dialect::MavCmd;
use gcs_mavlink::learn::{self, Maps};
use gcs_mavlink::{Command, CommandStatus, LinkStatus, VehicleState};

use super::actions;
use super::compass::{ARMED_REASON, is_armed};
use super::{View, ViewCtx};
use crate::status::{self, GREEN, GREY, RED, YELLOW};
use crate::theme;

/// How long one command may take (a save writes to flash): the CLI's deadline.
const DEADLINE: Duration = Duration::from_secs(90);
const BUSY: &str = "a learn command is running";
const SAVE: &str = "Save";
const CLEAR: &str = "Clear";

/// A command this view sent and waits for.
struct Pending {
    params: [f32; 7],
    /// `started` of the record before the send: the state holds that (finished) record until the session has made
    /// this command's own, which must not be taken for its answer.
    previous: Option<Duration>,
    /// COMMAND_ACKs seen before the send.
    acks: u64,
    since: Duration,
}

impl Pending {
    fn send(state: &VehicleState, now: Duration, params: [f32; 7], commands: &mut Vec<Command>) -> Pending {
        commands.push(Command::SendCommand { command: MavCmd::MAV_CMD_USER_1, params });
        Pending {
            params,
            previous: state.command.as_ref().map(|r| r.started),
            acks: ack_count(state),
            since: now,
        }
    }
}

/// The COMMAND_ACKs seen so far.
fn ack_count(state: &VehicleState) -> u64 {
    state.messages.entry("COMMAND_ACK", 0).map_or(0, |entry| entry.count)
}

/// `result_param2` of the latest COMMAND_ACK, if one arrived after `acks` were counted.
fn last_result_param2(state: &VehicleState, acks: u64) -> Option<i32> {
    let entry = state.messages.entry("COMMAND_ACK", 0).filter(|e| e.count > acks)?;
    entry.number("result_param2").map(|v| v as i32)
}

#[derive(Debug, PartialEq)]
enum Answer {
    Waiting,
    Progress(Option<u8>),
    /// Accepted, with the final ACK's `result_param2`.
    Done(Option<i32>),
    Failed(String),
}

/// How the command of `pending` stands: only its own record counts.
fn answer(state: &VehicleState, pending: &Pending, now: Duration) -> Answer {
    if let LinkStatus::Closed(why) = &state.link.status {
        return Answer::Failed(format!("the link is closed: {why}"));
    }
    let own = state
        .command
        .as_ref()
        .filter(|r| r.params == pending.params && Some(r.started) != pending.previous);
    let Some(record) = own else {
        return if now.saturating_sub(pending.since) > DEADLINE {
            Answer::Failed("gave up waiting".into())
        } else {
            Answer::Waiting
        };
    };
    let code = last_result_param2(state, pending.acks);
    match &record.status {
        CommandStatus::Waiting => Answer::Waiting,
        CommandStatus::InProgress { percent } => Answer::Progress(*percent),
        CommandStatus::Finished { accepted: true, .. } => Answer::Done(code),
        CommandStatus::Finished { text, .. } => {
            Answer::Failed(format!("{text}: {}", code.map_or("refused", learn::refusal_text)))
        }
        CommandStatus::NoAnswer => Answer::Failed("no answer from the vehicle".into()),
        CommandStatus::NoResult => Answer::Failed("no result (the vehicle stopped reporting)".into()),
        CommandStatus::Refused(why) => Answer::Failed(format!("refused: {why}")),
    }
}

/// Every value of the map, one read each.
struct Reader {
    queue: VecDeque<u16>,
    total: usize,
    values: HashMap<u16, i32>,
    pending: Option<(u16, Pending)>,
}

enum Read {
    Busy,
    Done(Maps),
    Failed(String),
}

impl Reader {
    fn new() -> Reader {
        let queue: VecDeque<u16> = learn::indices().into();
        Reader { total: queue.len(), queue, values: HashMap::new(), pending: None }
    }

    fn step(&mut self, state: &VehicleState, now: Duration, commands: &mut Vec<Command>) -> Read {
        if let Some((index, pending)) = &self.pending {
            match answer(state, pending, now) {
                Answer::Waiting | Answer::Progress(_) => return Read::Busy,
                Answer::Done(Some(v)) => {
                    self.values.insert(*index, v);
                    self.pending = None;
                }
                Answer::Done(None) => return Read::Failed(format!("learn read {index}: no value")),
                Answer::Failed(why) => return Read::Failed(format!("learn read {index}: {why}")),
            }
        }
        match self.queue.pop_front() {
            Some(index) => {
                let params = [learn::OP_READ, f32::from(index), 0.0, 0.0, 0.0, 0.0, 0.0];
                self.pending = Some((index, Pending::send(state, now, params, commands)));
                Read::Busy
            }
            None => Read::Done(learn::maps(|i| self.values.get(&i).copied().unwrap_or(0))),
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Op {
    Save,
    Clear,
}

impl Op {
    fn label(self) -> &'static str {
        match self {
            Op::Save => "learn save",
            Op::Clear => "learn clear",
        }
    }
}

enum Job {
    /// Refresh, or the read before `op`.
    Before(Option<Op>, Reader),
    Command { op: Op, before: Maps, pending: Pending },
    After { op: Op, before: Maps, written: Option<i32>, reader: Reader },
}

#[derive(Default)]
pub struct Learning {
    maps: Option<Maps>,
    job: Option<Job>,
    /// The last outcome in words and colour.
    outcome: Option<(String, Color32)>,
    /// What the running command reports.
    progress: String,
    confirm: actions::Confirm,
}

impl Learning {
    fn fail(&mut self, text: String) {
        self.outcome = Some((text, RED));
        self.job = None;
    }

    /// One frame of the running job.
    fn drive(&mut self, state: &VehicleState, now: Duration, commands: &mut Vec<Command>) {
        let Some(job) = self.job.take() else { return };
        self.job = match job {
            Job::Before(op, mut reader) => {
                self.progress = format!("Reading the map: {}/{}", reader.values.len(), reader.total);
                match reader.step(state, now, commands) {
                    Read::Busy => Some(Job::Before(op, reader)),
                    Read::Failed(why) => return self.fail(why),
                    Read::Done(maps) => match op {
                        None => {
                            self.outcome = Some(("Map read".to_string(), GREEN));
                            self.maps = Some(maps);
                            None
                        }
                        Some(op) => {
                            let params = [if op == Op::Save { learn::OP_SAVE } else { learn::OP_CLEAR }, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                            let pending = Pending::send(state, now, params, commands);
                            self.maps = Some(maps.clone());
                            Some(Job::Command { op, before: maps, pending })
                        }
                    },
                }
            }
            Job::Command { op, before, pending } => match answer(state, &pending, now) {
                Answer::Waiting => {
                    self.progress = format!("{}: waiting for the vehicle", op.label());
                    Some(Job::Command { op, before, pending })
                }
                Answer::Progress(percent) => {
                    self.progress = match percent {
                        Some(p) => format!("{}: {p} %", op.label()),
                        None => format!("{}: in progress", op.label()),
                    };
                    Some(Job::Command { op, before, pending })
                }
                Answer::Failed(why) => return self.fail(format!("{}: {why}", op.label())),
                Answer::Done(written) => {
                    Some(Job::After { op, before, written, reader: Reader::new() })
                }
            },
            Job::After { op, before, written, mut reader } => {
                self.progress = format!("Reading back: {}/{}", reader.values.len(), reader.total);
                match reader.step(state, now, commands) {
                    Read::Busy => Some(Job::After { op, before, written, reader }),
                    Read::Failed(why) => return self.fail(format!("{}: read-back failed: {why}", op.label())),
                    Read::Done(after) => {
                        let checked = match op {
                            Op::Save => learn::check_saved(&before, &after).map(|_| ()),
                            Op::Clear => learn::check_cleared(&after),
                        };
                        self.maps = Some(after);
                        match checked {
                            Ok(()) => {
                                let written = match (op, written) {
                                    (Op::Save, Some(n)) => format!(": {n} knots written"),
                                    _ => String::new(),
                                };
                                self.outcome = Some((format!("{}{written}, verified", op.label()), GREEN));
                            }
                            Err(why) => {
                                self.outcome = Some((format!("{}: read-back differs: {why}", op.label()), RED));
                            }
                        }
                        None
                    }
                }
            }
        };
    }
}

impl View for Learning {
    fn name(&self) -> &'static str {
        "Learning"
    }

    fn session_changed(&mut self) {
        *self = Self::default();
    }

    fn tick(&mut self, state: &VehicleState, now: Option<Duration>, commands: &mut Vec<Command>) {
        if let (Some(now), true) = (now, self.job.is_some()) {
            self.drive(state, now, commands);
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut ViewCtx) {
        if self.job.is_some() {
            ui.ctx().request_repaint_after(Duration::from_millis(20));
        }
        let busy = self.job.is_some();
        let gate = if busy {
            Some(BUSY)
        } else {
            status::command_gate(cx.access, cx.state, cx.now.is_some())
                .or(is_armed(&cx.state.messages).then_some(ARMED_REASON))
        };
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            theme::section_title(ui, "Motor learning");
            ui.horizontal(|ui| {
                if actions::button(ui, "Refresh", gate) {
                    self.outcome = None;
                    self.job = Some(Job::Before(None, Reader::new()));
                }
                if actions::button(ui, SAVE, gate) {
                    self.outcome = None;
                    self.job = Some(Job::Before(Some(Op::Save), Reader::new()));
                }
                if self.confirm.button(ui, cx.now, CLEAR, gate) {
                    self.outcome = None;
                    self.job = Some(Job::Before(Some(Op::Clear), Reader::new()));
                }
            });
            if let Some(reason) = gate.filter(|r| *r != BUSY) {
                ui.colored_label(YELLOW, reason);
            }
            if busy {
                ui.colored_label(YELLOW, &self.progress);
            } else if let Some((text, colour)) = &self.outcome {
                ui.colored_label(*colour, text);
            }
        });
        ui.add_space(theme::GAP);
        let Some(maps) = &self.maps else {
            ui.label("No map read yet: Refresh reads it (disarmed, about 160 command round trips)");
            return;
        };
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(format!("Saved map: {}", learn::status_text(maps.status)));
            ui.label(format!("K_F: {}", learn::kf_text(maps).replace('\t', "   ")));
            ui.add_space(4.0);
            table(ui, maps);
        });
    }
}

fn table(ui: &mut egui::Ui, maps: &Maps) {
    egui::Grid::new("learning_table").striped(true).num_columns(9).show(ui, |ui| {
        for head in ["Motor", "Knot", "Level", "Saved / prior θ", "Saved cov.", "Live θ", "Live cov.", "Δ %", ""] {
            ui.label(RichText::new(head).strong());
        }
        ui.end_row();
        for r in learn::rows(maps) {
            let colour = if r.flag { YELLOW } else if r.diff_frac.is_none() { GREY } else { theme::TEXT_SECONDARY };
            ui.label(theme::value(format!("M{}", r.motor)));
            ui.label(theme::value(r.knot.to_string()));
            ui.label(theme::value(r.level.to_string()));
            ui.label(theme::value(r.saved));
            ui.label(theme::value(r.saved_cov));
            ui.label(theme::value(r.live));
            ui.label(theme::value(r.live_cov));
            ui.label(RichText::new(r.diff).monospace().color(colour));
            ui.label(RichText::new(if r.flag { "*" } else { "" }).color(YELLOW));
            ui.end_row();
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use gcs_mavlink::CommandRecord;

    fn record(params: [f32; 7], started_ms: u64, status: CommandStatus) -> CommandRecord {
        CommandRecord {
            command: 31010,
            name: None,
            params,
            status,
            sends: 1,
            started: Duration::from_millis(started_ms),
            ended: None,
            refused: None,
            cancel: None,
        }
    }

    /// The state still holds the previous save's finished record (same parameters): it is not this save's answer.
    #[test]
    fn a_finished_record_of_an_earlier_command_is_not_the_answer() {
        let save = [learn::OP_SAVE, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut state = VehicleState::default();
        state.command = Some(record(save, 100, CommandStatus::Finished { text: "accepted", accepted: true }));
        let mut commands = Vec::new();
        let pending = Pending::send(&state, Duration::from_secs(1), save, &mut commands);
        assert_eq!(commands.len(), 1);
        assert_eq!(answer(&state, &pending, Duration::from_secs(2)), Answer::Waiting);
        state.command = Some(record(save, 200, CommandStatus::InProgress { percent: Some(30) }));
        assert_eq!(answer(&state, &pending, Duration::from_secs(3)), Answer::Progress(Some(30)));
        state.command = Some(record(save, 200, CommandStatus::Finished { text: "accepted", accepted: true }));
        assert_eq!(answer(&state, &pending, Duration::from_secs(4)), Answer::Done(None));
        // Another command's record (other parameters) is not the answer either.
        state.command = Some(record([learn::OP_READ, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0], 300, CommandStatus::Waiting));
        assert_eq!(answer(&state, &pending, Duration::from_secs(5)), Answer::Waiting);
        // No record of its own for too long: given up.
        state.command = None;
        assert!(matches!(answer(&state, &pending, Duration::from_secs(1000)), Answer::Failed(_)));
    }
}
