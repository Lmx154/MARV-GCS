//! Headless test of the Learning view against a scripted vehicle: reads answered at once with `result_param2`, a save
//! that goes Waiting, IN_PROGRESS, then final, and the refusals. The view must take only its own command's record.

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::Duration;

use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use gcs_mavlink::dialect::MavCmd;
use gcs_mavlink::learn::KNOTS;
use gcs_mavlink::services::messages::{Field, FieldValue, MessageEntry, MessageKey};
use gcs_mavlink::{Access, Command, CommandRecord, CommandStatus, VehicleState};
use marv_gcs::views::{self, ViewCtx};

fn knot(theta: f64, samples: u32) -> i32 {
    ((theta * 100.0).round() as u32 | (samples / 25) << 16) as i32
}

/// The value of read `i`: prior 10 + 4 k, live knot 6 covered at 1.07 x, knot 7 touched; saved knot 6 at `saved` x.
fn read(i: u16, saved: Option<f64>) -> i32 {
    let prior = |k: usize| 10.0 + 4.0 * k as f64;
    match i {
        0..=67 => match usize::from(i) % KNOTS {
            6 => knot(1.07 * prior(6), 4400),
            7 => knot(1.01 * prior(7), 100),
            k => knot(prior(k), 0),
        },
        68 => 3.93e-6f32.to_bits() as i32,
        100..=167 => match (saved, usize::from(i - 100) % KNOTS) {
            (Some(f), 6) => knot(f * prior(6), 3000),
            _ => 0,
        },
        168 => saved.map_or(0, |_| 3.9e-6f32.to_bits() as i32),
        169 => i32::from(saved.is_some()),
        200..=216 => knot(prior(usize::from(i - 200)), 0),
        217 => 4.04e-6f32.to_bits() as i32,
        _ => 0,
    }
}

/// What the scripted vehicle does with a save or clear.
#[derive(Clone, Copy, PartialEq)]
enum Plan {
    Accept,
    RefuseArmed,
}

struct Vehicle {
    state: VehicleState,
    saved: Option<f64>,
    plan: Plan,
    clock: u64,
    /// Frames until the save's record shows up, and the record that follows (the stale one stays meanwhile).
    delay: u32,
    script: Vec<(CommandRecord, Option<i32>, bool)>,
    sent: Vec<[f32; 7]>,
    /// Every status the save's record went through.
    seen: Vec<CommandStatus>,
}

fn ack(state: &mut VehicleState, value: i32) {
    let entry = state.messages.entries.entry(MessageKey { system_id: 1, component_id: 1, message_id: 77, instance: 0 });
    let e = entry.or_insert_with(|| MessageEntry {
        name: "COMMAND_ACK".into(),
        label: "COMMAND_ACK".into(),
        count: 0,
        rate_hz: 1.0,
        last_seen: Duration::ZERO,
        fields: vec![],
    });
    e.count += 1;
    e.fields = vec![Field { name: "result_param2".into(), value: FieldValue::Number(f64::from(value)) }];
}

impl Vehicle {
    fn new(plan: Plan) -> Vehicle {
        Vehicle { state: VehicleState::default(), saved: None, plan, clock: 1, delay: 0, script: vec![], sent: vec![], seen: vec![] }
    }

    fn record(&mut self, params: [f32; 7], status: CommandStatus) -> CommandRecord {
        self.clock += 1;
        CommandRecord {
            command: 31010,
            name: None,
            params,
            status,
            sends: 1,
            started: Duration::from_millis(self.clock),
            ended: None,
            refused: None,
            cancel: None,
        }
    }

    /// Takes the commands the view sent in the frame and advances the script one frame.
    fn tick(&mut self, sent: Vec<Command>) {
        for c in sent {
            let Command::SendCommand { command: MavCmd::MAV_CMD_USER_1, params } = c else { panic!("{c:?}") };
            self.sent.push(params);
            if params[0] == 1.0 {
                let value = read(params[1] as u16, self.saved);
                ack(&mut self.state, value);
                let r = self.record(params, CommandStatus::Finished { text: "accepted", accepted: true });
                self.state.command = Some(r);
                continue;
            }
            // A save or clear: the old (finished) record stays for `delay` frames, then Waiting, 50 %, final.
            let waiting = self.record(params, CommandStatus::Waiting);
            let mut r50 = waiting.clone();
            r50.status = CommandStatus::InProgress { percent: Some(50) };
            let (done, code) = match self.plan {
                Plan::Accept => (CommandStatus::Finished { text: "accepted", accepted: true }, 4),
                Plan::RefuseArmed => (CommandStatus::Finished { text: "denied", accepted: false }, 1),
            };
            let mut fin = waiting.clone();
            fin.status = done;
            let accept = self.plan == Plan::Accept;
            let op_save = params[0] == 2.0;
            self.script = vec![
                (waiting, None, false),
                (r50, None, false),
                (fin, Some(code), accept && op_save),
            ];
            self.script.reverse();
            self.delay = 3;
        }
        if self.delay > 0 {
            self.delay -= 1;
        } else if let Some((r, code, saves)) = self.script.pop() {
            self.seen.push(r.status.clone());
            if let Some(code) = code {
                if matches!(r.status, CommandStatus::Finished { .. }) {
                    ack(&mut self.state, code);
                    if saves {
                        self.saved = Some(1.07);
                    } else if self.plan == Plan::Accept {
                        self.saved = None;
                    }
                }
            }
            self.state.command = Some(r);
        }
    }
}

struct Rig {
    vehicle: Rc<RefCell<Vehicle>>,
    harness: Harness<'static>,
    /// While set, the frame calls the view's `tick` only: its tab is not shown.
    hidden: Rc<Cell<bool>>,
}

fn rig(plan: Plan, armed: bool, access: Access) -> Rig {
    let vehicle = Rc::new(RefCell::new(Vehicle::new(plan)));
    if armed {
        vehicle.borrow_mut().state.messages.entries.insert(
            MessageKey { system_id: 1, component_id: 1, message_id: 0, instance: 0 },
            MessageEntry {
                name: "HEARTBEAT".into(),
                label: "HEARTBEAT".into(),
                count: 1,
                rate_hz: 1.0,
                last_seen: Duration::ZERO,
                fields: vec![Field { name: "base_mode".into(), value: FieldValue::Number(128.0) }],
            },
        );
    }
    let mut view = views::all().into_iter().find(|v| v.name() == "Learning").expect("Learning view is registered");
    let tick = Rc::new(Cell::new(1u64));
    let v = Rc::clone(&vehicle);
    let hidden = Rc::new(Cell::new(false));
    let h = Rc::clone(&hidden);
    let harness = Harness::builder().with_size(eframe::egui::vec2(1000.0, 900.0)).build_ui(move |ui| {
        let mut commands = Vec::new();
        {
            let v = v.borrow();
            let now = Some(Duration::from_millis(20 * tick.get()));
            view.tick(&v.state, now, &mut commands);
            if !h.get() {
                let mut cx = ViewCtx { state: &v.state, commands: &mut commands, now, access };
                view.ui(ui, &mut cx);
            }
        }
        tick.set(tick.get() + 1);
        v.borrow_mut().tick(commands);
    });
    Rig { vehicle, harness, hidden }
}

impl Rig {
    fn click(&mut self, label: &str) {
        self.harness.get_by_label(label).click();
        self.harness.step();
    }

    /// Steps until `text` is shown; at most `frames`.
    fn until(&mut self, text: &str, frames: usize) {
        for _ in 0..frames {
            self.harness.step();
            if self.harness.query_by_label_contains(text).is_some() {
                return;
            }
        }
        let shown: Vec<_> = self.harness.query_all_by_label_contains("learn").map(|n| n.value().unwrap_or_default().to_string()).collect();
        panic!("never showed {text:?}: {shown:?}");
    }
}

#[test]
fn refresh_reads_every_index_once_and_shows_the_table() {
    let mut r = rig(Plan::Accept, false, Access::Configure);
    r.harness.run_steps(2);
    r.click("Refresh");
    r.until("Map read", 400);
    let v = r.vehicle.borrow();
    assert_eq!(v.sent.len(), gcs_mavlink::learn::indices().len());
    assert!(v.sent.iter().all(|p| p[0] == 1.0));
    drop(v);
    r.harness.get_by_label("Saved map: none saved (card prior)");
    r.harness.get_by_label_contains("K_F: card 4.040e-6");
    assert_eq!(r.harness.query_all_by_label("*").count(), 4, "knot 6 of four motors changed by 7 %");
    assert_eq!(r.harness.query_all_by_label("+7.00").count(), 4);
}

#[test]
fn save_goes_through_in_progress_to_verified_and_waits_for_its_own_record() {
    let mut r = rig(Plan::Accept, false, Access::Configure);
    r.harness.run_steps(2);
    r.click("Save");
    r.until("learn save: 50 %", 600);
    // The save is on the wire once, and nothing was concluded yet.
    assert_eq!(r.vehicle.borrow().sent.iter().filter(|p| p[0] == 2.0).count(), 1);
    assert!(r.harness.query_by_label_contains("verified").is_none());
    r.until("learn save: 4 knots written, verified", 600);
    let v = r.vehicle.borrow();
    assert_eq!(v.sent.iter().filter(|p| p[0] == 2.0).count(), 1);
    let n = gcs_mavlink::learn::indices().len();
    assert_eq!(v.sent.len(), 2 * n + 1, "read before, save, read back");
    assert_eq!(v.sent[n][0], 2.0);
    assert!(matches!(v.seen[1], CommandStatus::InProgress { percent: Some(50) }));
    drop(v);
    r.harness.get_by_label("Saved map: saved, in use from boot");
}

#[test]
fn a_refused_save_shows_the_vehicles_reason_and_reads_nothing_back() {
    let mut r = rig(Plan::RefuseArmed, false, Access::Configure);
    r.harness.run_steps(2);
    r.click("Save");
    r.until("learn save: denied: armed", 600);
    let n = gcs_mavlink::learn::indices().len();
    assert_eq!(r.vehicle.borrow().sent.len(), n + 1);
}

#[test]
fn clear_asks_for_confirmation_then_verifies() {
    let mut r = rig(Plan::Accept, false, Access::Configure);
    r.vehicle.borrow_mut().saved = Some(1.0);
    r.harness.run_steps(2);
    r.click("Clear");
    r.harness.run_steps(3);
    assert!(r.vehicle.borrow().sent.is_empty(), "the first click only arms the button");
    r.click("Confirm: Clear");
    r.until("learn clear, verified", 600);
    assert_eq!(r.vehicle.borrow().sent.iter().filter(|p| p[0] == 3.0).count(), 1);
}

#[test]
fn armed_and_operate_links_disable_the_buttons_with_the_reason() {
    let mut r = rig(Plan::Accept, true, Access::Configure);
    r.harness.run_steps(3);
    r.harness.get_by_label("the vehicle is armed");
    for b in ["Refresh", "Save", "Clear"] {
        assert!(r.harness.get_by_label(b).accesskit_node().is_disabled(), "{b}");
    }
    let mut r = rig(Plan::Accept, false, Access::Operate);
    r.harness.run_steps(3);
    r.harness.get_by_label_contains("Configure needs a serial or TCP link");
    assert!(r.harness.get_by_label("Save").accesskit_node().is_disabled());
    assert!(r.vehicle.borrow().sent.is_empty());
}

#[test]
fn a_save_goes_on_while_the_tab_is_not_shown() {
    let mut r = rig(Plan::Accept, false, Access::Configure);
    r.harness.run_steps(2);
    r.click("Save");
    r.until("learn save: 50 %", 600);
    r.hidden.set(true);
    r.harness.run_steps(1500);
    assert_eq!(r.vehicle.borrow().saved, Some(1.07));
    let n = gcs_mavlink::learn::indices().len();
    assert_eq!(r.vehicle.borrow().sent.len(), 2 * n + 1, "the read-back ran with no ui() call");
    r.hidden.set(false);
    r.until("learn save: 4 knots written, verified", 10);
}
