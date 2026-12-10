use std::collections::VecDeque;

use crate::reader::Record;

pub const EXCURSION_WINDOW_S: f64 = 0.5;
pub const EXCURSION_SEPARATION_S: f64 = 1.0;
pub const HOLD_TOL_DEG: f64 = 1.0;
pub const HOLD_MIN_S: f64 = 0.5;
pub const HOLD_MIN_DEG: f64 = 10.0;
pub const HOLD_SETTLE_S: f64 = 0.3;

pub const EVENTS: usize = 3;

fn us(s: f64) -> u64 {
    (s * 1e6).round() as u64
}

pub const AXES: [&str; 3] = ["roll", "pitch", "yaw"];

#[derive(Clone, Debug, PartialEq)]
pub struct AxisError {
    pub setpoint_min_deg: f64,
    pub setpoint_max_deg: f64,
    pub mean_error_deg: f64,
    pub rms_error_deg: f64,
    pub max_abs_error_deg: f64,
    pub max_abs_error_at_us: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Excursion {
    pub at_us: u64,
    pub value_deg: f64,
    pub estimate_deg: f64,
    pub bound_deg: f64,
    pub rate_deg_per_s: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ExcursionEvent {
    pub window: usize,
    pub number: usize,
    pub excursion: Excursion,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Hold {
    pub window: usize,
    pub number: usize,
    pub start_us: u64,
    pub duration_us: u64,
    pub mean_setpoint_deg: f64,
    pub mean_estimate_deg: f64,
    pub settled_error_deg: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct HoldStats {
    pub count: usize,
    pub median_abs_error_deg: Option<f64>,
    pub max_abs_error_deg: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FlightTracking {
    pub window: usize,
    pub number: usize,
    pub start_us: u64,
    pub end_us: u64,
    pub records: u64,
    pub axes: Option<[AxisError; 3]>,
    pub excursions: [Option<Excursion>; 2],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackingState {
    Done,
    NeedsPoles,
    NotInLog,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TrackingReport {
    pub state: TrackingState,
    pub other_kind_records: u64,
    pub flights: Vec<FlightTracking>,
    pub events: [Vec<ExcursionEvent>; 2],
    pub holds: [Vec<Hold>; 2],
    pub hold_stats: [HoldStats; 2],
}

impl TrackingReport {
    pub(crate) fn without_figures(state: TrackingState) -> TrackingReport {
        TrackingReport {
            state,
            other_kind_records: 0,
            flights: Vec::new(),
            events: [Vec::new(), Vec::new()],
            holds: [Vec::new(), Vec::new()],
            hold_stats: [HoldStats::none(), HoldStats::none()],
        }
    }
}

impl HoldStats {
    fn none() -> HoldStats {
        HoldStats {
            count: 0,
            median_abs_error_deg: None,
            max_abs_error_deg: None,
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct TrackSpec {
    pub window: usize,
    pub number: usize,
    pub start_us: u64,
    pub end_us: u64,
}

pub(crate) fn euler_deg(q_quat: [f64; 4]) -> [f64; 3] {
    let [w, x, y, z] = q_quat;
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw].map(f64::to_degrees)
}

pub(crate) fn wrap_deg(d_deg: f64) -> f64 {
    d_deg - 360.0 * (d_deg / 360.0).round()
}

struct Acc {
    min: f64,
    max: f64,
    sum: f64,
    sum_sq: f64,
    big: f64,
    big_at: u64,
}

impl Acc {
    fn new() -> Acc {
        Acc {
            min: f64::INFINITY,
            max: f64::NEG_INFINITY,
            sum: 0.0,
            sum_sq: 0.0,
            big: 0.0,
            big_at: 0,
        }
    }
}

struct Run {
    start: u64,
    first: f64,
    last: u64,
    settled: u64,
    sum_sp: f64,
    sum_est: f64,
}

#[derive(Default)]
struct Peak {
    best: Option<Excursion>,
    prev: Option<Excursion>,
    rising: bool,
}

struct Cur {
    index: usize,
    n: u64,
    acc: [Acc; 3],
    ring: VecDeque<(u64, [f64; 2])>,
    peaks: [Peak; 2],
    runs: [Option<Run>; 2],
}

struct Nav {
    t: u64,
    q: [f64; 4],
    rate_dps: [f64; 2],
}

struct Setp {
    t: u64,
    q: [f64; 4],
}

pub(crate) struct Tracker {
    specs: Vec<TrackSpec>,
    other: u64,
    nav: Option<Nav>,
    setp: Option<Setp>,
    cur: Option<Cur>,
    done: Vec<Option<FlightTracking>>,
    holds: [Vec<Hold>; 2],
    candidates: [Vec<ExcursionEvent>; 2],
}

fn quaternion(r: &Record<'_>, names: [&str; 4]) -> Option<[f64; 4]> {
    let mut q = [0.0; 4];
    for (v, n) in q.iter_mut().zip(names) {
        *v = r.number_of_meas(n).filter(|x| x.is_finite())?;
    }
    Some(q)
}

impl Tracker {
    pub fn new(specs: Vec<TrackSpec>) -> Tracker {
        let done = specs.iter().map(|_| None).collect();
        Tracker {
            specs,
            other: 0,
            nav: None,
            setp: None,
            cur: None,
            done,
            holds: [Vec::new(), Vec::new()],
            candidates: [Vec::new(), Vec::new()],
        }
    }

    fn flight_at(&self, t: u64) -> Option<usize> {
        let at = self.specs.partition_point(|sp| sp.end_us <= t);
        (at < self.specs.len() && self.specs[at].start_us <= t).then_some(at)
    }

    pub fn feed(&mut self, r: &Record<'_>) {
        let Some(t) = r.time_us() else { return };
        let Some(at) = self.flight_at(t) else { return };
        if r.type_name() == "NAV" {
            let Some(q) = quaternion(r, ["Q1", "Q2", "Q3", "Q4"]) else {
                return;
            };
            let (Some(gx), Some(gy)) = (r.number_of_meas("GX"), r.number_of_meas("GY")) else {
                return;
            };
            let nav = Nav {
                t,
                q,
                rate_dps: [gx.to_degrees(), gy.to_degrees()],
            };
            match self.setp.take_if(|s| s.t == t) {
                Some(setp) => self.pair(at, &setp, &nav),
                None => self.nav = Some(nav),
            }
        } else {
            let Some(kind) = r.number_of_meas("K") else {
                return;
            };
            if kind != 1.0 {
                self.other += 1;
                return;
            }
            let Some(q) = quaternion(r, ["Q1", "Q2", "Q3", "Q4"]) else {
                return;
            };
            let setp = Setp { t, q };
            match self.nav.take_if(|n| n.t == t) {
                Some(nav) => self.pair(at, &setp, &nav),
                None => self.setp = Some(setp),
            }
        }
    }

    fn pair(&mut self, at: usize, setp: &Setp, nav: &Nav) {
        if self.cur.as_ref().is_none_or(|c| c.index != at) {
            self.finish_cur();
            self.cur = Some(Cur {
                index: at,
                n: 0,
                acc: std::array::from_fn(|_| Acc::new()),
                ring: VecDeque::new(),
                peaks: Default::default(),
                runs: [None, None],
            });
        }
        let t = setp.t;
        let (sp, est) = (euler_deg(setp.q), euler_deg(nav.q));
        let window = us(EXCURSION_WINDOW_S);
        let spec = self.specs[at].clone();
        let Some(c) = self.cur.as_mut() else { return };
        c.n += 1;
        for a in 0..3 {
            let mut e = sp[a] - est[a];
            if a == 2 {
                e = wrap_deg(e);
            }
            let acc = &mut c.acc[a];
            acc.min = acc.min.min(sp[a]);
            acc.max = acc.max.max(sp[a]);
            acc.sum += e;
            acc.sum_sq += e * e;
            if c.n == 1 || e.abs() > acc.big.abs() {
                acc.big = e;
                acc.big_at = t;
            }
        }
        c.ring.push_back((t, [sp[0], sp[1]]));
        while c.ring.front().is_some_and(|f| f.0 + window < t) {
            c.ring.pop_front();
        }
        for a in 0..2 {
            let lo = c.ring.iter().map(|s| s.1[a]).fold(f64::INFINITY, f64::min);
            let hi = c
                .ring
                .iter()
                .map(|s| s.1[a])
                .fold(f64::NEG_INFINITY, f64::max);
            let (value, bound) = if est[a] > hi {
                (est[a] - hi, hi)
            } else if est[a] < lo {
                (lo - est[a], lo)
            } else {
                (0.0, est[a])
            };
            let now = Excursion {
                at_us: t,
                value_deg: value,
                estimate_deg: est[a],
                bound_deg: bound,
                rate_deg_per_s: nav.rate_dps[a],
            };
            let p = &mut c.peaks[a];
            let prev_value = p.prev.as_ref().map(|prev| prev.value_deg);
            if let Some(prev) = p
                .prev
                .take_if(|prev| p.rising && prev.value_deg > 0.0 && prev.value_deg >= value)
            {
                self.candidates[a].push(ExcursionEvent {
                    window: spec.window,
                    number: spec.number,
                    excursion: prev,
                });
            }
            p.rising = prev_value.is_none_or(|v| value > v);
            if value > 0.0 && p.best.as_ref().is_none_or(|b| value > b.value_deg) {
                p.best = Some(now.clone());
            }
            p.prev = Some(now);
            Self::hold(&mut c.runs[a], &mut self.holds[a], &spec, t, sp[a], est[a]);
        }
    }

    fn hold(
        run: &mut Option<Run>,
        out: &mut Vec<Hold>,
        spec: &TrackSpec,
        t: u64,
        sp: f64,
        est: f64,
    ) {
        if let Some(r) = run
            && (sp - r.first).abs() <= HOLD_TOL_DEG
        {
            r.last = t;
            if t - r.start >= us(HOLD_SETTLE_S) {
                r.settled += 1;
                r.sum_sp += sp;
                r.sum_est += est;
            }
            return;
        }
        Self::end_run(run.take(), out, spec);
        let mut r = Run {
            start: t,
            first: sp,
            last: t,
            settled: 0,
            sum_sp: 0.0,
            sum_est: 0.0,
        };
        if us(HOLD_SETTLE_S) == 0 {
            r.settled = 1;
            r.sum_sp = sp;
            r.sum_est = est;
        }
        *run = Some(r);
    }

    fn end_run(run: Option<Run>, out: &mut Vec<Hold>, spec: &TrackSpec) {
        let Some(r) = run else { return };
        if r.first.abs() >= HOLD_MIN_DEG && r.last - r.start >= us(HOLD_MIN_S) && r.settled > 0 {
            let n = r.settled as f64;
            let (sp, est) = (r.sum_sp / n, r.sum_est / n);
            out.push(Hold {
                window: spec.window,
                number: spec.number,
                start_us: r.start,
                duration_us: r.last - r.start,
                mean_setpoint_deg: sp,
                mean_estimate_deg: est,
                settled_error_deg: sp - est,
            });
        }
    }

    fn finish_cur(&mut self) {
        let Some(c) = self.cur.take() else { return };
        let spec = self.specs[c.index].clone();
        let n = c.n as f64;
        let mut excursions = [None, None];
        for (a, mut p) in c.peaks.into_iter().enumerate() {
            if let Some(prev) = p.prev.take_if(|prev| p.rising && prev.value_deg > 0.0) {
                self.candidates[a].push(ExcursionEvent {
                    window: spec.window,
                    number: spec.number,
                    excursion: prev,
                });
            }
            excursions[a] = p.best;
        }
        for (a, run) in c.runs.into_iter().enumerate() {
            Self::end_run(run, &mut self.holds[a], &spec);
        }
        self.done[c.index] = Some(FlightTracking {
            window: spec.window,
            number: spec.number,
            start_us: spec.start_us,
            end_us: spec.end_us,
            records: c.n,
            axes: Some(c.acc.map(|a| AxisError {
                setpoint_min_deg: a.min,
                setpoint_max_deg: a.max,
                mean_error_deg: a.sum / n,
                rms_error_deg: (a.sum_sq / n).sqrt(),
                max_abs_error_deg: a.big,
                max_abs_error_at_us: a.big_at,
            })),
            excursions,
        });
    }

    pub fn finish(mut self) -> TrackingReport {
        self.finish_cur();
        let flights = self
            .specs
            .iter()
            .zip(self.done)
            .map(|(spec, d)| {
                d.unwrap_or(FlightTracking {
                    window: spec.window,
                    number: spec.number,
                    start_us: spec.start_us,
                    end_us: spec.end_us,
                    records: 0,
                    axes: None,
                    excursions: [None, None],
                })
            })
            .collect();
        let separation = us(EXCURSION_SEPARATION_S);
        let events = self.candidates.map(|mut c| {
            c.sort_by(|a, b| {
                b.excursion
                    .value_deg
                    .total_cmp(&a.excursion.value_deg)
                    .then(a.excursion.at_us.cmp(&b.excursion.at_us))
            });
            let mut picked: Vec<ExcursionEvent> = Vec::new();
            for e in c {
                if picked.len() < EVENTS
                    && picked
                        .iter()
                        .all(|p| p.excursion.at_us.abs_diff(e.excursion.at_us) >= separation)
                {
                    picked.push(e);
                }
            }
            picked
        });
        let hold_stats = self.holds.each_ref().map(|h| {
            let mut errs: Vec<f64> = h.iter().map(|x| x.settled_error_deg.abs()).collect();
            errs.sort_by(f64::total_cmp);
            let n = errs.len();
            HoldStats {
                count: n,
                median_abs_error_deg: (n > 0).then(|| (errs[(n - 1) / 2] + errs[n / 2]) / 2.0),
                max_abs_error_deg: errs.last().copied(),
            }
        });
        TrackingReport {
            state: TrackingState::Done,
            other_kind_records: self.other,
            flights,
            events,
            holds: self.holds,
            hold_stats,
        }
    }
}
