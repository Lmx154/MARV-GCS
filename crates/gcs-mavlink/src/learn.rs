//! `learn show | save | clear`: the motor learner's saved and live map (firmware `docs/motor-learn.md`), read one
//! value per `MAV_CMD_USER_1` (31010) read, in `COMMAND_ACK.result_param2`. The pure part: the indices, the decoding,
//! the table and the save's check.

/// Knots per motor.
pub const KNOTS: usize = 17;
/// Motors (DShot lines).
pub const MOTORS: usize = 4;
/// Command levels between knots.
pub const KNOT_STEP: u32 = 125;
/// A knot changed by more than this fraction is flagged.
pub const FLAG_FRAC: f64 = 0.05;
/// After a save, a covered live knot must read back within this fraction (the saved form's resolution is 0.011 % of
/// the prior; the readout's 0.01 rad/s per volt).
pub const SAVE_TOLERANCE: f64 = 0.002;

/// `MAV_CMD_USER_1` param1.
pub const OP_READ: f32 = 1.0;
pub const OP_SAVE: f32 = 2.0;
pub const OP_CLEAR: f32 = 3.0;

/// Read indices (param2).
pub const LIVE_KF: u16 = 68;
pub const SAVED_AT: u16 = 100;
pub const SAVED_KF: u16 = 168;
pub const STATUS: u16 = 169;
pub const PRIOR_AT: u16 = 200;
pub const CARD_KF: u16 = 217;

/// One knot in the readout form: theta in rad/s per volt and the coverage count (25 samples each).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Knot {
    pub theta: f64,
    pub count: u32,
}

impl Knot {
    /// `None` for 0, "nothing".
    pub fn of(v: i32) -> Option<Knot> {
        let u = v as u32;
        (v != 0).then_some(Knot { theta: f64::from(u & 0xFFFF) * 0.01, count: (u >> 16) & 0xFF })
    }

    /// Weight at least 200 samples.
    pub fn covered(&self) -> bool {
        self.count >= 8
    }

    /// The weight in samples (to 25).
    pub fn samples(&self) -> u32 {
        self.count * 25
    }
}

/// What the vehicle holds: the live map, the saved map, the card prior, and the K_Fs.
#[derive(Debug, Clone, PartialEq)]
pub struct Maps {
    pub live: [[Option<Knot>; KNOTS]; MOTORS],
    pub saved: [[Option<Knot>; KNOTS]; MOTORS],
    pub prior: [Option<Knot>; KNOTS],
    pub live_kf: f32,
    pub saved_kf: f32,
    pub card_kf: f32,
    /// The stored map's status code.
    pub status: i32,
}

/// Every index `learn show` reads, in order.
pub fn indices() -> Vec<u16> {
    let n = (KNOTS * MOTORS) as u16;
    (0..=LIVE_KF).chain(SAVED_AT..SAVED_AT + n).chain([SAVED_KF, STATUS]).chain(PRIOR_AT..=CARD_KF).collect()
}

/// The maps from `read(index)` for every index of [`indices`].
pub fn maps(mut read: impl FnMut(u16) -> i32) -> Maps {
    let f = |v: i32| f32::from_bits(v as u32);
    let at = |base: u16, m: usize, k: usize| base + (m * KNOTS + k) as u16;
    let mut out = Maps {
        live: [[None; KNOTS]; MOTORS],
        saved: [[None; KNOTS]; MOTORS],
        prior: [None; KNOTS],
        live_kf: 0.0,
        saved_kf: 0.0,
        card_kf: 0.0,
        status: 0,
    };
    for m in 0..MOTORS {
        for k in 0..KNOTS {
            out.live[m][k] = Knot::of(read(at(0, m, k)));
            out.saved[m][k] = Knot::of(read(at(SAVED_AT, m, k)));
        }
    }
    for k in 0..KNOTS {
        out.prior[k] = Knot::of(read(PRIOR_AT + k as u16));
    }
    out.live_kf = f(read(LIVE_KF));
    out.saved_kf = f(read(SAVED_KF));
    out.card_kf = f(read(CARD_KF));
    out.status = read(STATUS);
    out
}

/// The stored map's status in words.
pub fn status_text(code: i32) -> &'static str {
    match code {
        0 => "none saved (card prior)",
        1 => "saved, in use from boot",
        2 => "saved map ignored at boot: schema version",
        3 => "saved map ignored at boot: card changed",
        4 => "saved map ignored at boot: knot out of range",
        5 => "saved map ignored at boot: KF out of range",
        _ => "unknown",
    }
}

/// The vehicle's refusal code (`result_param2` of a refused `learn` command) in words.
pub fn refusal_text(code: i32) -> &'static str {
    match code {
        1 => "armed",
        2 => "no live map yet",
        3 => "bad request",
        4 => "busy",
        5 => "the flash save failed",
        _ => "refused",
    }
}

/// The reference a live knot is compared with: the saved knot, else the prior.
fn reference(maps: &Maps, m: usize, k: usize) -> Option<(f64, &'static str)> {
    match (maps.saved[m][k], maps.prior[k]) {
        (Some(s), _) => Some((s.theta, "saved")),
        (None, Some(p)) => Some((p.theta, "prior")),
        _ => None,
    }
}

/// One knot of one motor in the table of `learn show`: the cells as text, and the difference as a fraction.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    pub motor: usize,
    pub knot: usize,
    /// The command level of the knot.
    pub level: u32,
    /// The saved theta, else the card prior with " prior", else "-".
    pub saved: String,
    pub saved_cov: String,
    pub live: String,
    pub live_cov: String,
    /// The live theta against the saved (else prior) one, in %, signed.
    pub diff: String,
    /// The same as a fraction; `None` with nothing to compare.
    pub diff_frac: Option<f64>,
    /// A covered live knot that differs by more than [`FLAG_FRAC`].
    pub flag: bool,
}

/// The table of `learn show`, motor by motor and knot by knot.
pub fn rows(maps: &Maps) -> Vec<Row> {
    let mut out = Vec::with_capacity(MOTORS * KNOTS);
    for m in 0..MOTORS {
        for k in 0..KNOTS {
            let saved = match (maps.saved[m][k], maps.prior[k]) {
                (Some(s), _) => (format!("{:.2}", s.theta), s.samples().to_string()),
                (None, Some(p)) => (format!("{:.2} prior", p.theta), "-".to_string()),
                _ => ("-".to_string(), "-".to_string()),
            };
            let (live, live_cov, diff, diff_frac, flag) = match (maps.live[m][k], reference(maps, m, k)) {
                (Some(l), Some((r, _))) => {
                    let d = (l.theta - r) / r;
                    let flag = l.covered() && d.abs() > FLAG_FRAC;
                    let cov = format!("{}{}", l.samples(), if l.covered() { "" } else { " (not covered)" });
                    (format!("{:.2}", l.theta), cov, format!("{:+.2}", 100.0 * d), Some(d), flag)
                }
                (Some(l), None) => (format!("{:.2}", l.theta), l.samples().to_string(), "-".to_string(), None, false),
                _ => ("-".to_string(), "-".to_string(), "-".to_string(), None, false),
            };
            out.push(Row {
                motor: m,
                knot: k,
                level: k as u32 * KNOT_STEP,
                saved: saved.0,
                saved_cov: saved.1,
                live,
                live_cov,
                diff,
                diff_frac,
                flag,
            });
        }
    }
    out
}

/// The K_F line of `learn show`: card, saved (`-` when none) and live.
pub fn kf_text(maps: &Maps) -> String {
    format!(
        "card {:.3e}\tsaved {}\tlive {:.3e}",
        maps.card_kf,
        if maps.saved_kf == 0.0 { "-".to_string() } else { format!("{:.3e}", maps.saved_kf) },
        maps.live_kf
    )
}

/// `learn show`: per motor and knot the saved (or prior) theta and coverage, the live theta and coverage, the
/// difference in %, and `*` on a covered live knot that differs by more than 5 %.
pub fn show_lines(maps: &Maps) -> Vec<String> {
    let mut out = vec![
        format!("saved map\t{}", status_text(maps.status)),
        format!("KF\t{}", kf_text(maps)),
        "motor\tknot\tlevel\tsaved\tsaved cov\tlive\tlive cov\tdiff %\tflag".to_string(),
    ];
    let mut flagged = 0;
    for r in rows(maps) {
        flagged += usize::from(r.flag);
        out.push(format!(
            "M{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            r.motor,
            r.knot,
            r.level,
            r.saved,
            r.saved_cov,
            r.live,
            r.live_cov,
            r.diff,
            if r.flag { "*" } else { "" }
        ));
    }
    out.push(format!("{flagged} covered knots changed by more than {:.0} %", FLAG_FRAC * 100.0));
    out
}

/// After `learn save`: the stored map is in use from boot, every knot the live map covered reads back within
/// [`SAVE_TOLERANCE`] and covered, every other knot reads back as before the save. `Err` names the first knot that
/// does not.
pub fn check_saved(before: &Maps, after: &Maps) -> Result<usize, String> {
    if after.status != 1 {
        return Err(format!("saved map: {}", status_text(after.status)));
    }
    let mut n = 0;
    for m in 0..MOTORS {
        for k in 0..KNOTS {
            let got = after.saved[m][k];
            match before.live[m][k].filter(Knot::covered) {
                Some(l) => {
                    let ok = got.is_some_and(|g| g.count >= 8 && ((g.theta - l.theta) / l.theta).abs() <= SAVE_TOLERANCE);
                    if !ok {
                        return Err(format!("M{m} knot {k}: live {:.2} covered, saved {got:?}", l.theta));
                    }
                    n += 1;
                }
                None if before.status == 1 && got != before.saved[m][k] => {
                    return Err(format!("M{m} knot {k}: not covered live, but the saved value changed"));
                }
                None if before.status != 1 && got.is_some() => {
                    return Err(format!("M{m} knot {k}: not covered live, but a value was saved"));
                }
                None => {}
            }
        }
    }
    Ok(n)
}

/// After `learn clear`: nothing saved.
pub fn check_cleared(after: &Maps) -> Result<(), String> {
    if after.status != 0 || after.saved.iter().flatten().any(Option::is_some) || after.saved_kf != 0.0 {
        return Err(format!("saved map: {}", status_text(after.status)));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn knot(theta: f64, samples: u32) -> i32 {
        ((theta * 100.0).round() as u32 | (samples / 25) << 16) as i32
    }

    /// A vehicle: prior 10 + 4 k, live knot 6 covered at 1.07 x on every motor, knot 7 touched (100 samples),
    /// nothing saved unless `saved`.
    fn vehicle(saved: Option<f64>) -> impl FnMut(u16) -> i32 {
        move |i: u16| {
            let prior = |k: usize| 10.0 + 4.0 * k as f64;
            match i {
                0..=67 => {
                    let k = usize::from(i) % KNOTS;
                    match k {
                        6 => knot(1.07 * prior(k), 4400),
                        7 => knot(1.01 * prior(k), 100),
                        _ => knot(prior(k), 0),
                    }
                }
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
    }

    #[test]
    fn the_readout_form_decodes() {
        let k = Knot::of(6253 | 176 << 16).unwrap();
        assert!((k.theta - 62.53).abs() < 1e-9);
        assert_eq!((k.count, k.samples(), k.covered()), (176, 4400, true));
        assert!(!Knot::of(5000 | 7 << 16).unwrap().covered());
        assert_eq!(Knot::of(0), None);
    }

    #[test]
    fn show_compares_live_with_the_saved_or_the_prior_and_flags_over_5_percent() {
        let maps = maps(vehicle(None));
        let lines = show_lines(&maps);
        assert_eq!(lines[0], "saved map\tnone saved (card prior)");
        let k6 = lines.iter().find(|l| l.starts_with("M0\t6\t750\t")).unwrap();
        assert_eq!(*k6, "M0\t6\t750\t34.00 prior\t-\t36.38\t4400\t+7.00\t*");
        let k7 = lines.iter().find(|l| l.starts_with("M2\t7\t875\t")).unwrap();
        assert!(k7.ends_with("\t100 (not covered)\t+1.00\t"), "{k7}");
        assert_eq!(lines.last().unwrap(), "4 covered knots changed by more than 5 %");
        // Against a saved knot at 1.05 x: 1.9 %, not flagged.
        let maps = maps_of(Some(1.05));
        let k6 = show_lines(&maps).into_iter().find(|l| l.starts_with("M3\t6\t")).unwrap();
        assert_eq!(k6, "M3\t6\t750\t35.70\t3000\t36.38\t4400\t+1.90\t");
    }

    #[test]
    fn rows_carry_the_cells_and_the_fraction_of_show() {
        let rows = rows(&maps_of(None));
        assert_eq!(rows.len(), MOTORS * KNOTS);
        let r = &rows[KNOTS + 6];
        assert_eq!((r.motor, r.knot, r.level, r.flag), (1, 6, 750, true));
        assert_eq!((r.saved.as_str(), r.live.as_str(), r.diff.as_str()), ("34.00 prior", "36.38", "+7.00"));
        assert!((r.diff_frac.unwrap() - 0.07).abs() < 1e-9);
        assert_eq!(rows.iter().filter(|r| r.flag).count(), 4);
        assert_eq!(kf_text(&maps_of(None)), "card 4.040e-6\tsaved -\tlive 3.930e-6");
    }

    fn maps_of(saved: Option<f64>) -> Maps {
        maps(vehicle(saved))
    }

    #[test]
    fn indices_cover_every_read_once() {
        let i = indices();
        assert_eq!(i.len(), 69 + 68 + 2 + 18);
        let mut seen = std::collections::HashSet::new();
        assert!(i.iter().all(|x| seen.insert(*x)));
    }

    #[test]
    fn the_save_check_wants_covered_knots_written_and_the_rest_unchanged() {
        let before = maps_of(None);
        // What a save of `before` gives: knot 6 at the live value, covered; the rest nothing saved.
        let mut after = maps_of(Some(1.07));
        assert_eq!(check_saved(&before, &after), Ok(4));
        // A covered knot not written.
        after.saved[1][6] = None;
        assert!(check_saved(&before, &after).unwrap_err().starts_with("M1 knot 6"));
        // An uncovered knot written.
        let mut after = maps_of(Some(1.07));
        after.saved[0][7] = Knot::of(knot(36.0, 100));
        assert!(check_saved(&before, &after).unwrap_err().starts_with("M0 knot 7"));
        // Not in use from boot.
        let after = Maps { status: 3, ..maps_of(Some(1.07)) };
        assert!(check_saved(&before, &after).is_err());
        // Clear.
        assert_eq!(check_cleared(&maps_of(None)), Ok(()));
        assert!(check_cleared(&maps_of(Some(1.0))).is_err());
    }

    /// The value comes back through the station's message store as the field `result_param2`.
    #[test]
    fn result_param2_is_a_field_of_the_stored_command_ack() {
        use crate::dialect::{COMMAND_ACK_DATA, MavCmd, MavResult};
        use crate::services::messages::{FieldValue, fields_of};
        let v = knot(62.53, 4400);
        let fields = fields_of(&crate::Message::COMMAND_ACK(COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_USER_1,
            result: MavResult::MAV_RESULT_ACCEPTED,
            progress: 0,
            result_param2: v,
            target_system: 255,
            target_component: 190,
        }));
        let got = fields.iter().find(|f| f.name == "result_param2").map(|f| f.value.clone());
        assert_eq!(got, Some(FieldValue::Number(f64::from(v))));
        let neg = (0xFABC_F123u32) as i32;
        assert_eq!(f64::from(neg) as i32, neg, "an f64 holds every i32");
    }
}
