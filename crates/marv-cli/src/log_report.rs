use std::fmt::Write as _;
use std::io::Write;

use gcs_dflog::{
    BinFigure, GROUND_REF_MIN_RECORDS, GROUND_REF_S, GroundState, WeightedStat, line_speed,
};
use gcs_dflog::{
    EXCURSION_SEPARATION_S, EXCURSION_WINDOW_S, Excursion, HOLD_MIN_DEG, HOLD_MIN_S, HOLD_SETTLE_S,
    HOLD_TOL_DEG, Hold, TRACKING_AXES, TrackingState,
};
use gcs_dflog::{
    FLIGHT_END_R_RATIO, FLIGHT_START_RATIO, FilteredShare, Flight, FlightReport,
    GROUND_RUN_MARGIN_MEAS, IntervalKind, IntervalVibration, MIN_FLIGHT_BINS, MIN_GROUND_RUN_BINS,
    MIN_SPECTRUM_RATE_HZ, MotorFit, MotorFitResult, NARROW_LEVEL_RANGE_RATIO, ONE_G_WINDOW_G,
    PolesSource, ReportInputs, SEGMENT, VibrationState, flight_report,
};
use serde_json::{Value, json};

use crate::args::{LevelRange, LogCommand};
use crate::exit;

pub const VALIDITY: &str =
    "valid only for the level range and the battery voltage seen in these bins";

pub const NEEDS_POLES: &str = "give --poles: the motor's magnet count";

pub fn run(command: &LogCommand, out: &mut dyn Write, err: &mut dyn Write) -> i32 {
    let LogCommand::Report {
        file,
        mass_kg_meas,
        kf_n_per_rads2,
        poles_count,
        accel_lpf_hz,
        level_range,
        json,
    } = command;
    let inputs = ReportInputs {
        mass_kg_meas: *mass_kg_meas,
        kf_n_per_rads2: *kf_n_per_rads2,
        poles_count: *poles_count,
        accel_lpf_hz: accel_lpf_hz.clone(),
    };
    let report = match flight_report(file, &inputs) {
        Ok(report) => report,
        Err(e) => {
            let _ = writeln!(
                err,
                "marv-cli: log report of {} failed: {e}",
                file.display()
            );
            return exit::FAILED;
        }
    };
    if let Some(path) = json {
        let text =
            serde_json::to_string_pretty(&to_json(&report, *level_range)).expect("a JSON value");
        let written = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .and_then(|mut f| writeln!(f, "{text}"));
        if let Err(e) = written {
            let _ = writeln!(err, "marv-cli: cannot write {}: {e}", path.display());
            return exit::FAILED;
        }
    }
    if out
        .write_all(to_text(&report, *level_range).as_bytes())
        .is_err()
    {
        return exit::FAILED;
    }
    exit::OK
}

fn secs(us: u64) -> String {
    format!("{:.3} s", us as f64 / 1e6)
}

fn opt(v: Option<f64>, decimals: usize, unit: &str, missing: &str) -> String {
    match v {
        Some(x) => format!("{x:.decimals$}{unit}"),
        None => missing.to_string(),
    }
}

fn gap(present: bool, name: &str) -> String {
    match (present, name.is_empty()) {
        (true, _) => "no records".to_string(),
        (false, true) => "not in this log".to_string(),
        (false, false) => format!("not in this log ({name})"),
    }
}

pub fn to_text(r: &FlightReport, level_range: Option<LevelRange>) -> String {
    let mut s = String::new();
    let p = &r.present;
    let _ = writeln!(
        s,
        "Flight-log report: {}",
        r.file_name.as_deref().unwrap_or("(stream)")
    );
    let _ = writeln!(
        s,
        "  size {} bytes, bad bytes {}, tail bytes {}, duration {}",
        r.bytes,
        r.bad_bytes,
        r.tail_bytes,
        r.duration_us().map_or("unknown".to_string(), secs)
    );
    let poles = match (r.poles_count, r.poles_source) {
        (Some(p), PolesSource::Parameter) => format!("poles {p} (from the log's MOT_POLES)"),
        (Some(p), _) => format!("poles {p} (from --poles)"),
        (None, _) => format!("poles unknown ({NEEDS_POLES}; no MOT_POLES in the log)"),
    };
    let _ = writeln!(
        s,
        "  inputs: mass {} kg, kf {:e} N/(rad/s)^2, {poles}",
        r.mass_kg_meas, r.kf_n_per_rads2
    );

    let h = &r.health;
    let _ = writeln!(s, "\nHealth");
    let drops = [(h.dropped_fds, "FDS", p.fds), (h.dropped_dsf, "DSF", p.dsf)];
    let _ = writeln!(
        s,
        "  dropped records: {}; total {}",
        drops
            .iter()
            .map(|(v, n, present)| format!(
                "{n} {}",
                v.map_or_else(|| gap(*present, ""), |x| x.to_string())
            ))
            .collect::<Vec<_>>()
            .join(", "),
        h.dropped_fds.unwrap_or(0) + h.dropped_dsf.unwrap_or(0)
    );
    let _ = writeln!(
        s,
        "  least free bytes of the ring: FDS {}, DSF {}",
        h.least_free_fds
            .map_or_else(|| gap(p.fds, ""), |x| x.to_string()),
        h.least_free_dsf
            .map_or_else(|| gap(p.dsf, ""), |x| x.to_string())
    );
    let _ = writeln!(
        s,
        "  largest NAV spacing while armed: {}",
        h.max_nav_gap_us
            .map_or_else(|| gap(p.nav, "NAV"), |x| format!("{x} us"))
    );
    let _ = writeln!(
        s,
        "  DMD records with Sat != 0 inside the flights: {}",
        if r.poles_count.is_none() {
            NEEDS_POLES.to_string()
        } else if p.dmd && p.esc {
            h.saturated_airborne.to_string()
        } else {
            "not in this log (DMD and ESC are needed)".to_string()
        }
    );
    let temps: Vec<String> = h
        .esc_temp_max_c
        .iter()
        .enumerate()
        .map(|(m, t)| format!("M{m} {}", opt(*t, 0, " degC", &gap(p.esc, "ESC"))))
        .collect();
    let _ = writeln!(s, "  highest ESC temperature: {}", temps.join(", "));
    let _ = writeln!(
        s,
        "  lowest battery voltage: {}",
        opt(h.battery_min_v, 2, " V", &gap(p.bat, "BAT"))
    );

    let _ = writeln!(s, "\nArmed windows (from MOT.Arm)");
    if !p.mot {
        let _ = writeln!(s, "  not in this log (MOT)");
    } else if r.windows.is_empty() {
        let _ = writeln!(s, "  never armed");
    }
    for (i, w) in r.windows.iter().enumerate() {
        let _ = writeln!(
            s,
            "  {}: {} to {}, {}{}",
            i + 1,
            secs(w.start_us),
            secs(w.end_us),
            secs(w.end_us - w.start_us),
            if w.open_at_end {
                " (the log ends armed)"
            } else {
                ""
            }
        );
    }

    let _ = writeln!(
        s,
        "\nFlights (bins of 0.5 s; r = kf x sum of speed^2 / (mass x g); a flight starts at the first bin with \
         r >= {FLIGHT_START_RATIO} and ends before the first later bin with r < {FLIGHT_END_R_RATIO} or at the end of the \
         armed window; its last bin is dropped; at least {MIN_FLIGHT_BINS} bins)"
    );
    if r.poles_count.is_none() {
        let _ = writeln!(s, "  {NEEDS_POLES}");
    } else if !(p.mot && p.esc) {
        let _ = writeln!(
            s,
            "  not in this log ({})",
            if p.mot { "ESC" } else { "MOT" }
        );
    }
    for (i, w) in r.windows.iter().enumerate() {
        if !p.esc || r.poles_count.is_none() {
            break;
        }
        if w.flights.is_empty() {
            let _ = writeln!(s, "  window {}: armed, not airborne", i + 1);
        }
        if i == 0
            && r.identification.thrust.is_none()
            && let Some(largest) = r.largest_r_ratio.filter(|x| *x >= FLIGHT_END_R_RATIO)
        {
            let _ = writeln!(
                s,
                "  no flight found with the given kf; if the vehicle flew, kf is probably too low \
                 (the largest r seen was {largest:.2})"
            );
        }
        for (j, f) in w.flights.iter().enumerate() {
            flight_text(&mut s, i + 1, j + 1, f, r);
        }
    }

    let _ = writeln!(s, "\nMotor identification (all armed time)");
    match (&r.identification.motors, r.poles_count) {
        (_, None) => {
            let _ = writeln!(s, "  {NEEDS_POLES}");
        }
        (None, _) => {
            let _ = writeln!(
                s,
                "  not in this log ({})",
                if p.mot { "ESC" } else { "MOT" }
            );
        }
        (Some(motors), _) => {
            let volts = |f: &MotorFit| opt(f.mean_volts_v, 2, " V", &gap(p.bat, "BAT"));
            for (m, fit) in motors.iter().enumerate() {
                match fit {
                    MotorFitResult::Fit(f) => {
                        let _ = writeln!(
                            s,
                            "  M{m}: speed = {:.3} + {:.5} x level rad/s; rms residual {:.3} rad/s; {} bins; \
                             level {:.0} to {:.0} (idle {:.0}); mean battery {}{}",
                            f.a_rads,
                            f.b_rads_per_meas,
                            f.rms_residual_rads,
                            f.bins,
                            f.level_min_meas,
                            f.level_max_meas,
                            f.idle_level_meas,
                            volts(f),
                            ill(f)
                        );
                    }
                    MotorFitResult::NotEnough(n) => {
                        let _ = writeln!(
                            s,
                            "  M{m}: not enough steady bins above idle ({n}; at least three, at two or more levels, are needed)"
                        );
                    }
                }
            }
            match &r.identification.pooled {
                Some(MotorFitResult::Fit(f)) => {
                    let _ = writeln!(
                        s,
                        "  all four motors pooled: speed = {:.3} + {:.5} x level rad/s; rms residual {:.3} rad/s; \
                         {} points; level {:.0} to {:.0}; mean battery {}{}",
                        f.a_rads,
                        f.b_rads_per_meas,
                        f.rms_residual_rads,
                        f.bins,
                        f.level_min_meas,
                        f.level_max_meas,
                        volts(f),
                        ill(f)
                    );
                }
                Some(MotorFitResult::NotEnough(n)) => {
                    let _ = writeln!(s, "  all four motors pooled: not enough steady bins ({n})");
                }
                None => {}
            }
        }
    }
    match (&r.identification.thrust, r.poles_count) {
        (_, None) => {
            let _ = writeln!(s, "  thrust constant k: {NEEDS_POLES}");
        }
        (Some(k), _) => {
            let _ = writeln!(
                s,
                "  thrust constant (mass x g over the time-mean of the sum of speed^2 over a whole flight; \
                 pooled over the flights, weighted by duration):"
            );
            let _ = writeln!(
                s,
                "    round 1, flights bounded with the given kf {:e}: flights {}, k1 = {:.4e} N/(rad/s)^2",
                r.kf_n_per_rads2, k.flights_round1, k.k1_n_per_rads2
            );
            match k.k2_n_per_rads2 {
                Some(k2) => {
                    let _ = writeln!(
                        s,
                        "    round 2, flights bounded with k1 (the flights above): k2 = {k2:.4e} N/(rad/s)^2 \
                         (given kf {:e}, ratio {:.3}); per flight {}; spread {:.2} %",
                        r.kf_n_per_rads2,
                        k2 / r.kf_n_per_rads2,
                        k.per_flight_n_per_rads2
                            .iter()
                            .map(|x| format!("{x:.4e}"))
                            .collect::<Vec<_>>()
                            .join(", "),
                        100.0 * (k.flights_max_n_per_rads2 - k.flights_min_n_per_rads2) / k2
                    );
                }
                None => {
                    let _ = writeln!(s, "    round 2, flights bounded with k1: no flight");
                }
            }
            if k.bounds_moved {
                let _ = writeln!(
                    s,
                    "    a flight bound moved by more than one bin between the rounds (or the number of \
                     flights changed): the constant depends on the given kf here"
                );
            }
        }
        (None, _) => {
            let _ = writeln!(
                s,
                "  thrust constant k: {}",
                if p.esc {
                    "no flight"
                } else {
                    "not in this log (ESC)"
                }
            );
        }
    }
    let _ = writeln!(s, "  These are {VALIDITY}.");

    let _ = writeln!(
        s,
        "\nVibration (IMU instance 0; each flight, and each ground run: armed, not in a flight, the mean level \
         of the motors at least {GROUND_RUN_MARGIN_MEAS} levels above the idle plateau for at least {MIN_GROUND_RUN_BINS} bins)"
    );
    match r.vibration.state {
        VibrationState::NeedsPoles => {
            let _ = writeln!(s, "  {NEEDS_POLES}");
        }
        VibrationState::NoImu => {
            let _ = writeln!(s, "  not in this log (IMU)");
        }
        VibrationState::Done => {
            if r.vibration.intervals.is_empty() {
                let _ = writeln!(s, "  no flight and no ground run");
            }
            for v in &r.vibration.intervals {
                vibration_text(&mut s, v);
            }
        }
    }

    let _ = writeln!(
        s,
        "\nTracking (NAV attitude against the SETP attitude setpoint, K = 1, inside each flight; degrees; \
         error = setpoint minus estimate)"
    );
    match r.tracking.state {
        TrackingState::NotInLog => {
            let _ = writeln!(
                s,
                "  {}",
                gap(
                    false,
                    match (p.nav, p.setp) {
                        (false, false) => "NAV, SETP",
                        (false, true) => "NAV",
                        _ => "SETP",
                    }
                )
            );
        }
        TrackingState::NeedsPoles => {
            let _ = writeln!(s, "  {NEEDS_POLES}");
        }
        TrackingState::Done => tracking_text(&mut s, r),
    }

    let _ = writeln!(
        s,
        "\nGround check of the tilt estimate (each ground run; reference: the {GROUND_REF_S} s before the run; \
         figures only, degrees)"
    );
    match r.ground.state {
        GroundState::NotInLog => {
            let _ = writeln!(
                s,
                "  {}",
                gap(
                    false,
                    match (p.nav, p.imu) {
                        (false, false) => "NAV, IMU",
                        (false, true) => "NAV",
                        _ => "IMU",
                    }
                )
            );
        }
        GroundState::NeedsPoles => {
            let _ = writeln!(s, "  {NEEDS_POLES}");
        }
        GroundState::Done => ground_text(&mut s, r),
    }
    values_text(&mut s, r, level_range);
    s
}

fn bin_text(b: &Option<BinFigure>) -> String {
    match b {
        None => "no bin".to_string(),
        Some(b) => format!("{:.2} at {}", b.value_deg, secs(b.at_us)),
    }
}

fn ground_text(s: &mut String, r: &FlightReport) {
    if r.ground.runs.is_empty() {
        let _ = writeln!(s, "  no ground run");
    }
    for run in &r.ground.runs {
        let _ = writeln!(
            s,
            "  window {} ground run {}: {} to {}",
            run.window + 1,
            run.number,
            secs(run.start_us),
            secs(run.end_us)
        );
        let Some(f) = &run.figures else {
            let _ = writeln!(
                s,
                "    the reference interval holds {} NAV and {} IMU records (at least {GROUND_REF_MIN_RECORDS} of each are needed): no figures",
                run.ref_nav_records, run.ref_imu_records
            );
            continue;
        };
        let _ = writeln!(
            s,
            "    reference: roll {:.2}, pitch {:.2} ({} NAV, {} IMU records); gyro bias x {:.3}, y {:.3} deg/s",
            f.reference_deg[0],
            f.reference_deg[1],
            run.ref_nav_records,
            run.ref_imu_records,
            f.gyro_bias_deg_per_s[0],
            f.gyro_bias_deg_per_s[1]
        );
        let _ = writeln!(
            s,
            "    largest estimate shift from the reference: roll {}; pitch {}",
            bin_text(&f.max_shift[0]),
            bin_text(&f.max_shift[1])
        );
        let _ = writeln!(
            s,
            "    gyro-integrated rotation at the end of the run: about x {:.2}, about y {:.2}",
            f.gyro_end_deg[0], f.gyro_end_deg[1]
        );
        let _ = writeln!(
            s,
            "    largest unexplained shift (estimate shift minus the mean gyro-integrated rotation over the same bin): roll {}; pitch {}",
            bin_text(&f.max_unexplained[0]),
            bin_text(&f.max_unexplained[1])
        );
        let _ = writeln!(
            s,
            "    largest shift of the accelerometer-implied tilt from its reference value: roll {}; pitch {}",
            bin_text(&f.max_accel_shift[0]),
            bin_text(&f.max_accel_shift[1])
        );
    }
}

fn stat_text(st: &Option<WeightedStat>, missing: &str, decimals: usize) -> String {
    match st {
        Some(w) => format!(
            "mean {:.decimals$} (per flight {:.decimals$} to {:.decimals$}, {} flights)",
            w.mean_meas, w.min_meas, w.max_meas, w.flights
        ),
        None => missing.to_string(),
    }
}

fn values_text(s: &mut String, r: &FlightReport, level_range: Option<LevelRange>) {
    let p = &r.present;
    let v = &r.supports;
    let volts = |f: &MotorFit| opt(f.mean_volts_v, 2, " V", &gap(p.bat, "BAT"));
    let _ = writeln!(
        s,
        "\nValues this log supports (valid only for the levels, speeds and battery voltage seen in this log)"
    );
    match (&v.thrust, r.poles_count) {
        (_, None) => {
            let _ = writeln!(s, "  thrust constant k: {NEEDS_POLES}");
        }
        (Some(t), _) => {
            let _ = writeln!(
                s,
                "  thrust constant k (round 2): {:.4e} N/(rad/s)^2; per flight {:.4e} to {:.4e}; {} flights",
                t.k2_n_per_rads2, t.flights_min_n_per_rads2, t.flights_max_n_per_rads2, t.flights
            );
        }
        (None, _) => {
            let _ = writeln!(
                s,
                "  thrust constant k: {}",
                if p.esc {
                    "no flight"
                } else {
                    "not in this log (ESC)"
                }
            );
        }
    }
    match (&v.line, r.poles_count) {
        (_, None) => {
            let _ = writeln!(s, "  motor line: {NEEDS_POLES}");
        }
        (Some(MotorFitResult::Fit(f)), _) => {
            let _ = writeln!(
                s,
                "  motor line (all four motors pooled): speed = {:.3} + {:.5} x level rad/s; level {:.0} to {:.0}; rms residual {:.3} rad/s; mean battery {}{}",
                f.a_rads,
                f.b_rads_per_meas,
                f.level_min_meas,
                f.level_max_meas,
                f.rms_residual_rads,
                volts(f),
                ill(f)
            );
            if let Some(range) = level_range {
                for level in [range.min_meas, range.max_meas] {
                    let line = line_speed(f, level);
                    let (speed, extra) = (line.speed_rads, line.extrapolated);
                    let _ = writeln!(
                        s,
                        "    at level {level}: {speed:.2} rad/s{}",
                        if extra { " (extrapolated)" } else { "" }
                    );
                }
            }
        }
        (Some(MotorFitResult::NotEnough(n)), _) => {
            let _ = writeln!(s, "  motor line: not enough steady bins ({n})");
        }
        (None, _) => {
            let _ = writeln!(s, "  motor line: {}", gap(p.mot && p.esc, "MOT, ESC"));
        }
    }
    match r.poles_count {
        None => {
            let _ = writeln!(s, "  hover: {NEEDS_POLES}");
        }
        Some(_) if v.hover.flights == 0 => {
            let _ = writeln!(s, "  hover: no flight");
        }
        Some(_) => {
            let h = &v.hover;
            let _ = writeln!(
                s,
                "  hover throttle stick (RCS.T): {}",
                stat_text(&h.stick, &gap(p.rcs, "RCS"), 3)
            );
            let _ = writeln!(
                s,
                "  hover commanded collective (SETP.Thr) over mass x g: {}",
                stat_text(&h.collective_fraction, &gap(p.setp, "SETP"), 3)
            );
            let _ = writeln!(
                s,
                "  lowest battery voltage per flight: {} to {}",
                opt(h.volts_min_lowest_v, 2, " V", &gap(p.bat, "BAT")),
                opt(h.volts_min_highest_v, 2, " V", &gap(p.bat, "BAT"))
            );
        }
    }
    match r.vibration.state {
        VibrationState::NeedsPoles => {
            let _ = writeln!(s, "  1 g window: {NEEDS_POLES}");
        }
        VibrationState::NoImu => {
            let _ = writeln!(s, "  1 g window: not in this log (IMU)");
        }
        VibrationState::Done => match &v.one_g {
            None => {
                let _ = writeln!(s, "  1 g window: no flight");
            }
            Some(g) => {
                let _ = writeln!(
                    s,
                    "  share of accelerometer samples with {:.1} g <= |a| <= {:.1} g over all flights ({} samples, weighted by sample count): raw {:.3}",
                    ONE_G_WINDOW_G[0], ONE_G_WINDOW_G[1], g.samples, g.raw_frac
                );
                for FilteredShare {
                    cutoff_hz: hz,
                    share_frac: share,
                } in &g.filtered
                {
                    let _ = writeln!(s, "    low-passed at {hz} Hz: {share:.3}");
                }
            }
        },
    }
}

fn exc_text(e: &Option<Excursion>) -> String {
    match e {
        None => "none".to_string(),
        Some(e) => format!(
            "{:.2} deg at {} (estimate {:.2}, past the setpoint bound {:.2}; body rate {:.1} deg/s)",
            e.value_deg,
            secs(e.at_us),
            e.estimate_deg,
            e.bound_deg,
            e.rate_deg_per_s
        ),
    }
}

fn tracking_text(s: &mut String, r: &FlightReport) {
    let t = &r.tracking;
    if t.flights.is_empty() {
        let _ = writeln!(s, "  no flight");
    }
    for f in &t.flights {
        let _ = writeln!(
            s,
            "  window {} flight {}: {} to {}, {} records",
            f.window + 1,
            f.number,
            secs(f.start_us),
            secs(f.end_us),
            f.records
        );
        let Some(axes) = &f.axes else {
            let _ = writeln!(s, "    no SETP record with K = 1");
            continue;
        };
        for (i, (name, a)) in TRACKING_AXES.iter().zip(axes).enumerate() {
            let wrap = if i == 2 {
                " (error wrapped to +-180)"
            } else {
                ""
            };
            let _ = writeln!(
                s,
                "    {name}{wrap}: setpoint {:.2} to {:.2}, error mean {:.2}, rms {:.2}, largest {:.2} at {}",
                a.setpoint_min_deg,
                a.setpoint_max_deg,
                a.mean_error_deg,
                a.rms_error_deg,
                a.max_abs_error_deg,
                secs(a.max_abs_error_at_us)
            );
        }
        for (name, e) in TRACKING_AXES.iter().zip(&f.excursions) {
            let _ = writeln!(s, "    {name} excursion, largest: {}", exc_text(e));
        }
    }
    let _ = writeln!(
        s,
        "  {} records with another setpoint kind, not analysed",
        t.other_kind_records
    );
    let _ = writeln!(
        s,
        "  Excursion: how far the estimate lies outside the range of the setpoint over the preceding \
         {EXCURSION_WINDOW_S} s. Largest events of the whole log (local maxima at least \
         {EXCURSION_SEPARATION_S} s apart)"
    );
    for (name, events) in TRACKING_AXES.iter().zip(&t.events) {
        if events.is_empty() {
            let _ = writeln!(s, "    {name}: none");
        }
        for e in events {
            let _ = writeln!(
                s,
                "    {name}: window {} flight {}: {}",
                e.window + 1,
                e.number,
                exc_text(&Some(e.excursion.clone()))
            );
        }
    }
    let _ = writeln!(
        s,
        "  Holds (setpoint within {HOLD_TOL_DEG} deg of its first value for at least {HOLD_MIN_S} s, first value \
         at least {HOLD_MIN_DEG} deg from 0; settled part from {HOLD_SETTLE_S} s after the start)"
    );
    for (i, name) in TRACKING_AXES.iter().take(2).enumerate() {
        let st = &t.hold_stats[i];
        let _ = writeln!(
            s,
            "    {name}: {} holds, settled error median {}, largest {} (magnitudes)",
            st.count,
            opt(st.median_abs_error_deg, 2, " deg", "-"),
            opt(st.max_abs_error_deg, 2, " deg", "-")
        );
        let mut holds: Vec<&Hold> = t.holds[i].iter().collect();
        holds.sort_by(|a, b| {
            b.settled_error_deg
                .abs()
                .total_cmp(&a.settled_error_deg.abs())
                .then(a.start_us.cmp(&b.start_us))
        });
        for h in holds.iter().take(10) {
            let _ = writeln!(
                s,
                "      at {}, {} long: setpoint {:.2}, estimate {:.2}, settled error {:.2}",
                secs(h.start_us),
                secs(h.duration_us),
                h.mean_setpoint_deg,
                h.mean_estimate_deg,
                h.settled_error_deg
            );
        }
    }
}

fn ill(f: &MotorFit) -> String {
    if f.ill_conditioned {
        format!(
            "; ill-conditioned: narrow level range (under {:.0} % of the mean level)",
            100.0 * NARROW_LEVEL_RANGE_RATIO
        )
    } else {
        String::new()
    }
}

fn vibration_text(s: &mut String, v: &IntervalVibration) {
    let what = match v.kind {
        IntervalKind::Flight => "flight",
        IntervalKind::GroundRun => "ground run",
    };
    let _ = writeln!(
        s,
        "  window {} {what} {}: {} to {}, {} IMU samples{}",
        v.window + 1,
        v.number,
        secs(v.start_us),
        secs(v.end_us),
        v.samples,
        v.rate_hz
            .map_or(String::new(), |f| format!(" at {f:.1} Hz (median spacing)"))
    );
    if v.samples == 0 {
        let _ = writeln!(s, "    no IMU samples");
        return;
    }
    let _ = writeln!(
        s,
        "    std: gyro (rad/s) X {:.4} Y {:.4} Z {:.4}; accelerometer (m/s^2) X {:.4} Y {:.4} Z {:.4}; \
         accelerometer magnitude {:.4}",
        v.gyro_std_rads[0],
        v.gyro_std_rads[1],
        v.gyro_std_rads[2],
        v.accel_std_mps2[0],
        v.accel_std_mps2[1],
        v.accel_std_mps2[2],
        v.accel_mag_std_mps2
    );
    match (&v.spectra, v.too_slow) {
        (_, true) => {
            let _ = writeln!(
                s,
                "    sample rate {:.1} Hz: too slow for spectra (below {MIN_SPECTRUM_RATE_HZ} Hz)",
                v.rate_hz.unwrap_or(0.0)
            );
        }
        (None, false) => {
            let _ = writeln!(
                s,
                "    fewer than {SEGMENT} samples (or no rate): no spectra"
            );
        }
        (Some(sp), false) => {
            let _ = writeln!(
                s,
                "    Welch spectra: {} segments of {SEGMENT} samples, Hann, 50 % overlap",
                sp.segments
            );
            match (v.rotor_hz, &sp.bands) {
                (Some([lo, hi]), Some(b)) => {
                    let _ = writeln!(
                        s,
                        "    rotor frequency of the four motors (mean): {lo:.1} to {hi:.1} Hz; band (10 % either \
                         side) {:.1} to {:.1} Hz{}; twice the band {:.1} to {:.1} Hz{}",
                        b[0].lo_hz,
                        b[0].hi_hz,
                        folded_text(&b[0]),
                        b[1].lo_hz,
                        b[1].hi_hz,
                        folded_text(&b[1])
                    );
                }
                _ => {
                    let _ = writeln!(s, "    rotor band: no ESC records in this interval");
                }
            }
            for (name, (axis, unit)) in [
                "gyro X", "gyro Y", "gyro Z", "accel X", "accel Y", "accel Z",
            ]
            .iter()
            .zip(
                sp.axes
                    .iter()
                    .zip(["rad/s"; 3].into_iter().chain(["m/s^2"; 3])),
            ) {
                let peaks: Vec<String> = axis
                    .peaks
                    .iter()
                    .map(|p| format!("{:.1} Hz (rms {:.4} {unit})", p.freq_hz, p.rms_meas))
                    .collect();
                let share = axis.band_share_frac.map_or(String::new(), |b| {
                    format!(
                        "; variance in the band {:.3}, in twice the band {:.3}",
                        b[0], b[1]
                    )
                });
                let _ = writeln!(s, "    {name}: peaks {}{share}", peaks.join(", "));
            }
        }
    }
    if let Some(g) = &v.one_g {
        let mut line = format!(
            "    accelerometer magnitude within {} g to {} g: raw {:.3}",
            ONE_G_WINDOW_G[0], ONE_G_WINDOW_G[1], g.raw_frac
        );
        for FilteredShare {
            cutoff_hz: fc,
            share_frac: share,
        } in &g.filtered
        {
            let _ = write!(line, "; low-passed at {fc} Hz {share:.3}");
        }
        let _ = writeln!(s, "{line}");
    }
}

fn folded_text(b: &gcs_dflog::RotorBand) -> String {
    if b.folded {
        format!(
            " (folded: seen at {:.1} to {:.1} Hz)",
            b.shown_lo_hz, b.shown_hi_hz
        )
    } else {
        String::new()
    }
}

fn flight_text(s: &mut String, window: usize, number: usize, seg: &Flight, r: &FlightReport) {
    let p = &r.present;
    let _ = writeln!(
        s,
        "  window {window} flight {number}: {} to {}, duration {}",
        secs(seg.start_us),
        secs(seg.end_us),
        secs(seg.end_us - seg.start_us)
    );
    let _ = writeln!(
        s,
        "    throttle stick (RCS.T) mean {}",
        opt(seg.stick_mean_norm, 3, "", &gap(p.rcs, "RCS"))
    );
    match (seg.collective_n, seg.collective_frac) {
        (Some(n), Some(f)) => {
            let _ = writeln!(
                s,
                "    commanded collective (SETP.Thr) mean {n:.3} N, {f:.3} of mass x g"
            );
        }
        _ => {
            let _ = writeln!(
                s,
                "    commanded collective (SETP.Thr): {}",
                gap(p.setp, "SETP")
            );
        }
    }
    let _ = writeln!(
        s,
        "    mean rpm per motor: {}",
        seg.rpm_meas
            .iter()
            .map(|x| format!("{x:.0}"))
            .collect::<Vec<_>>()
            .join(", ")
    );
    let _ = writeln!(
        s,
        "    kf x sum of speed^2 over mass x g: {:.3}",
        seg.thrust_ratio
    );
    let bat = gap(p.bat, "BAT");
    let _ = writeln!(
        s,
        "    battery: min {}, mean current {}, max current {}",
        opt(seg.volts_min_v, 2, " V", &bat),
        opt(seg.amps_mean_a, 2, " A", &bat),
        opt(seg.amps_max_a, 2, " A", &bat)
    );
    let dmd = gap(p.dmd, "DMD");
    let _ = writeln!(
        s,
        "    mean DMD torque: TX {}, TY {}, TZ {}",
        opt(seg.torque_nm[0], 4, "", &dmd),
        opt(seg.torque_nm[1], 4, "", &dmd),
        opt(seg.torque_nm[2], 4, "", &dmd)
    );
}

fn jn(v: Option<f64>) -> Value {
    v.map_or(Value::Null, |x| json!(x))
}

pub fn to_json(r: &FlightReport, level_range: Option<LevelRange>) -> Value {
    let p = &r.present;
    let h = &r.health;
    let missing: Vec<&str> = [
        (p.nav, "NAV"),
        (p.setp, "SETP"),
        (p.dmd, "DMD"),
        (p.mot, "MOT"),
        (p.esc, "ESC"),
        (p.rcs, "RCS"),
        (p.bat, "BAT"),
        (p.fds, "FDS"),
        (p.dsf, "DSF"),
        (p.imu, "IMU"),
    ]
    .into_iter()
    .filter(|(present, _)| !present)
    .map(|(_, n)| n)
    .collect();
    let windows: Vec<Value> = r
        .windows
        .iter()
        .map(|w| {
            let flights: Vec<Value> = w
                .flights
                .iter()
                .map(|g| {
                    json!({
                        "start_us": g.start_us,
                        "end_us": g.end_us,
                        "duration_s": (g.end_us - g.start_us) as f64 / 1e6,
                        "bins": g.bins,
                        "stick_mean": jn(g.stick_mean_norm),
                        "collective_n": jn(g.collective_n),
                        "collective_fraction_of_weight": jn(g.collective_frac),
                        "rpm": g.rpm_meas,
                        "thrust_ratio": g.thrust_ratio,
                        "speed_sq_sum": g.speed_sq_sum_meas2,
                        "k": g.k_n_per_rads2,
                        "volts_min": jn(g.volts_min_v),
                        "amps_mean": jn(g.amps_mean_a),
                        "amps_max": jn(g.amps_max_a),
                        "torque_mean": {"tx": jn(g.torque_nm[0]), "ty": jn(g.torque_nm[1]), "tz": jn(g.torque_nm[2])},
                    })
                })
                .collect();
            json!({
                "start_us": w.start_us,
                "end_us": w.end_us,
                "duration_s": (w.end_us - w.start_us) as f64 / 1e6,
                "ends_armed": w.open_at_end,
                "airborne": !w.flights.is_empty(),
                "flights": flights,
            })
        })
        .collect();
    let fit_json = |m: Option<usize>, f: &MotorFit| {
        json!({
            "motor": m,
            "a_rad_s": f.a_rads,
            "b_rad_s_per_level": f.b_rads_per_meas,
            "rms_residual_rad_s": f.rms_residual_rads,
            "bins": f.bins,
            "level_min": f.level_min_meas,
            "level_max": f.level_max_meas,
            "idle_level": f.idle_level_meas,
            "ill_conditioned": f.ill_conditioned,
            "ill_conditioned_note": f.ill_conditioned.then_some("ill-conditioned: narrow level range"),
            "mean_volts": jn(f.mean_volts_v),
        })
    };
    let needs_poles = r.poles_count.is_none().then_some(NEEDS_POLES);
    let motors = r.identification.motors.as_ref().map(|motors| {
        motors
            .iter()
            .enumerate()
            .map(|(m, fit)| match fit {
                MotorFitResult::Fit(f) => fit_json(Some(m), f),
                MotorFitResult::NotEnough(n) => json!({"motor": m, "fit": null, "usable_bins": n}),
            })
            .collect::<Vec<_>>()
    });
    let pooled = r.identification.pooled.as_ref().map(|fit| match fit {
        MotorFitResult::Fit(f) => fit_json(None, f),
        MotorFitResult::NotEnough(n) => json!({"fit": null, "usable_bins": n}),
    });
    let thrust = r.identification.thrust.as_ref().map(|k| {
        json!({
            "k1": k.k1_n_per_rads2,
            "flights_round1": k.flights_round1,
            "k2": k.k2_n_per_rads2,
            "per_flight": k.per_flight_n_per_rads2,
            "flights_min": k.flights_min_n_per_rads2,
            "flights_max": k.flights_max_n_per_rads2,
            "spread_fraction": k.k2_n_per_rads2.map(|k2| (k.flights_max_n_per_rads2 - k.flights_min_n_per_rads2) / k2),
            "bounds_moved_more_than_one_bin": k.bounds_moved,
        })
    });
    let band = |b: &gcs_dflog::RotorBand| {
        json!({
            "lo_hz": b.lo_hz,
            "hi_hz": b.hi_hz,
            "folded": b.folded,
            "shown_lo_hz": b.shown_lo_hz,
            "shown_hi_hz": b.shown_hi_hz,
        })
    };
    let intervals: Vec<Value> = r
        .vibration
        .intervals
        .iter()
        .map(|v| {
            let spectra = v.spectra.as_ref().map(|sp| {
                let axes: Vec<Value> = ["gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z"]
                    .iter()
                    .zip(&sp.axes)
                    .map(|(name, a)| {
                        json!({
                            "axis": name,
                            "peaks": a.peaks.iter().map(|p| json!({"hz": p.freq_hz, "rms": p.rms_meas})).collect::<Vec<_>>(),
                            "variance_share_in_band": a.band_share_frac.map(|b| b[0]),
                            "variance_share_in_twice_band": a.band_share_frac.map(|b| b[1]),
                        })
                    })
                    .collect();
                json!({
                    "segments": sp.segments,
                    "segment_samples": SEGMENT,
                    "rotor_band": sp.bands.as_ref().map(|b| band(&b[0])),
                    "rotor_band_twice": sp.bands.as_ref().map(|b| band(&b[1])),
                    "axes": axes,
                })
            });
            json!({
                "kind": match v.kind {
                    IntervalKind::Flight => "flight",
                    IntervalKind::GroundRun => "ground_run",
                },
                "window": v.window + 1,
                "number": v.number,
                "start_us": v.start_us,
                "end_us": v.end_us,
                "samples": v.samples,
                "rate_hz": v.rate_hz,
                "too_slow_for_spectra": v.too_slow,
                "gyro_std_rad_s": v.gyro_std_rads,
                "accel_std_m_s2": v.accel_std_mps2,
                "accel_magnitude_std_m_s2": v.accel_mag_std_mps2,
                "rotor_hz_min_max": v.rotor_hz,
                "spectra": spectra,
                "one_g_window": v.one_g.as_ref().map(|g| json!({
                    "low_g": ONE_G_WINDOW_G[0],
                    "high_g": ONE_G_WINDOW_G[1],
                    "raw_share": g.raw_frac,
                    "filtered": g.filtered.iter().map(|f| json!({"cutoff_hz": f.cutoff_hz, "share": f.share_frac})).collect::<Vec<_>>(),
                })),
            })
        })
        .collect();
    json!({
        "file": r.file_name,
        "bytes": r.bytes,
        "bad_bytes": r.bad_bytes,
        "tail_bytes": r.tail_bytes,
        "first_time_us": r.first_time_us,
        "last_time_us": r.last_time_us,
        "duration_s": r.duration_us().map(|d| d as f64 / 1e6),
        "inputs": {
            "mass_kg": r.mass_kg_meas,
            "kf": r.kf_n_per_rads2,
            "poles": r.poles_count,
            "poles_source": match r.poles_source {
                PolesSource::Argument => "argument",
                PolesSource::Parameter => "parameter MOT_POLES",
                PolesSource::Missing => "missing",
            },
            "needs_poles": needs_poles,
        },
        "not_in_this_log": missing,
        "health": {
            "dropped_fds": h.dropped_fds,
            "dropped_dsf": h.dropped_dsf,
            "dropped_total": h.dropped_fds.unwrap_or(0) + h.dropped_dsf.unwrap_or(0),
            "least_free_bytes_fds": h.least_free_fds,
            "least_free_bytes_dsf": h.least_free_dsf,
            "max_nav_gap_us_armed": h.max_nav_gap_us,
            "dmd_saturated_in_flights": r.poles_count.map(|_| h.saturated_airborne),
            "esc_temp_max_degc": h.esc_temp_max_c,
            "battery_min_v": jn(h.battery_min_v),
        },
        "armed_windows": windows,
        "motor_identification": {
            "needs_poles": needs_poles,
            "motors": motors,
            "pooled": pooled,
            "thrust_constant": thrust,
            "validity": VALIDITY,
        },
        "vibration": {
            "state": match r.vibration.state {
                VibrationState::Done => "done",
                VibrationState::NeedsPoles => "needs_poles",
                VibrationState::NoImu => "no_imu",
            },
            "needs_poles": needs_poles,
            "intervals": intervals,
        },
        "tracking": tracking_json(r),
        "ground_check": ground_json(r),
        "values_supported": values_json(r, level_range),
    })
}

fn excursion_json(e: &Excursion) -> Value {
    json!({
        "at_us": e.at_us,
        "excursion_deg": e.value_deg,
        "estimate_deg": e.estimate_deg,
        "bound_deg": e.bound_deg,
        "body_rate_deg_s": e.rate_deg_per_s,
    })
}

fn tracking_json(r: &FlightReport) -> Value {
    let t = &r.tracking;
    let flights: Vec<Value> = t
        .flights
        .iter()
        .map(|f| {
            let axes = f.axes.as_ref().map(|axes| {
                TRACKING_AXES
                    .iter()
                    .zip(axes)
                    .map(|(name, a)| {
                        json!({
                            "axis": name,
                            "setpoint_min_deg": a.setpoint_min_deg,
                            "setpoint_max_deg": a.setpoint_max_deg,
                            "mean_error_deg": a.mean_error_deg,
                            "rms_error_deg": a.rms_error_deg,
                            "largest_error_deg": a.max_abs_error_deg,
                            "largest_error_at_us": a.max_abs_error_at_us,
                        })
                    })
                    .collect::<Vec<_>>()
            });
            json!({
                "window": f.window + 1,
                "flight": f.number,
                "start_us": f.start_us,
                "end_us": f.end_us,
                "records": f.records,
                "axes": axes,
                "excursion_roll": f.excursions[0].as_ref().map(excursion_json),
                "excursion_pitch": f.excursions[1].as_ref().map(excursion_json),
            })
        })
        .collect();
    let events = |i: usize| -> Vec<Value> {
        t.events[i]
            .iter()
            .map(|e| {
                let mut v = excursion_json(&e.excursion);
                v["window"] = json!(e.window + 1);
                v["flight"] = json!(e.number);
                v
            })
            .collect()
    };
    let holds = |i: usize| -> Value {
        let st = &t.hold_stats[i];
        json!({
            "count": st.count,
            "median_abs_settled_error_deg": jn(st.median_abs_error_deg),
            "largest_abs_settled_error_deg": jn(st.max_abs_error_deg),
            "holds": t.holds[i].iter().map(|h| json!({
                "window": h.window + 1,
                "flight": h.number,
                "start_us": h.start_us,
                "duration_us": h.duration_us,
                "mean_setpoint_deg": h.mean_setpoint_deg,
                "mean_estimate_deg": h.mean_estimate_deg,
                "settled_error_deg": h.settled_error_deg,
            })).collect::<Vec<_>>(),
        })
    };
    json!({
        "state": match t.state {
            TrackingState::Done => "done",
            TrackingState::NeedsPoles => "needs_poles",
            TrackingState::NotInLog => "not_in_this_log",
        },
        "other_setpoint_kind_records": t.other_kind_records,
        "flights": flights,
        "excursion_events": {"roll": events(0), "pitch": events(1)},
        "holds": {"roll": holds(0), "pitch": holds(1)},
        "definitions": {
            "excursion_window_s": EXCURSION_WINDOW_S,
            "excursion_separation_s": EXCURSION_SEPARATION_S,
            "hold_tolerance_deg": HOLD_TOL_DEG,
            "hold_min_s": HOLD_MIN_S,
            "hold_min_deg": HOLD_MIN_DEG,
            "hold_settle_s": HOLD_SETTLE_S,
        },
    })
}

fn bin_json(b: &Option<BinFigure>) -> Value {
    b.as_ref().map_or(
        Value::Null,
        |b| json!({"deg": b.value_deg, "bin_start_us": b.at_us}),
    )
}

fn ground_json(r: &FlightReport) -> Value {
    let runs: Vec<Value> = r
        .ground
        .runs
        .iter()
        .map(|run| {
            let figures = run.figures.as_ref().map(|f| {
                json!({
                    "reference_roll_deg": f.reference_deg[0],
                    "reference_pitch_deg": f.reference_deg[1],
                    "gyro_bias_x_deg_s": f.gyro_bias_deg_per_s[0],
                    "gyro_bias_y_deg_s": f.gyro_bias_deg_per_s[1],
                    "bins": f.bins,
                    "largest_estimate_shift_roll": bin_json(&f.max_shift[0]),
                    "largest_estimate_shift_pitch": bin_json(&f.max_shift[1]),
                    "gyro_integrated_end_x_deg": f.gyro_end_deg[0],
                    "gyro_integrated_end_y_deg": f.gyro_end_deg[1],
                    "largest_unexplained_shift_roll": bin_json(&f.max_unexplained[0]),
                    "largest_unexplained_shift_pitch": bin_json(&f.max_unexplained[1]),
                    "largest_accel_tilt_shift_roll": bin_json(&f.max_accel_shift[0]),
                    "largest_accel_tilt_shift_pitch": bin_json(&f.max_accel_shift[1]),
                })
            });
            json!({
                "window": run.window + 1,
                "ground_run": run.number,
                "start_us": run.start_us,
                "end_us": run.end_us,
                "reference_nav_records": run.ref_nav_records,
                "reference_imu_records": run.ref_imu_records,
                "figures": figures,
            })
        })
        .collect();
    json!({
        "state": match r.ground.state {
            GroundState::Done => "done",
            GroundState::NeedsPoles => "needs_poles",
            GroundState::NotInLog => "not_in_this_log",
        },
        "reference_s": GROUND_REF_S,
        "reference_min_records": GROUND_REF_MIN_RECORDS,
        "runs": runs,
    })
}

fn stat_json(st: &Option<WeightedStat>) -> Value {
    st.as_ref().map_or(
        Value::Null,
        |w| json!({"mean": w.mean_meas, "min": w.min_meas, "max": w.max_meas, "flights": w.flights}),
    )
}

fn values_json(r: &FlightReport, level_range: Option<LevelRange>) -> Value {
    let v = &r.supports;
    let line = match &v.line {
        Some(MotorFitResult::Fit(f)) => {
            let speeds = level_range.map(|range| {
                [range.min_meas, range.max_meas]
                    .map(|level| {
                        let line = line_speed(f, level);
                        let (speed, extra) = (line.speed_rads, line.extrapolated);
                        json!({"level": level, "speed_rad_s": speed, "extrapolated": extra})
                    })
                    .to_vec()
            });
            json!({
                "a_rad_s": f.a_rads,
                "b_rad_s_per_level": f.b_rads_per_meas,
                "level_min": f.level_min_meas,
                "level_max": f.level_max_meas,
                "rms_residual_rad_s": f.rms_residual_rads,
                "points": f.bins,
                "mean_battery_v": jn(f.mean_volts_v),
                "ill_conditioned": f.ill_conditioned,
                "speed_at_level_range": speeds,
            })
        }
        Some(MotorFitResult::NotEnough(n)) => json!({"not_enough_bins": n}),
        None => Value::Null,
    };
    json!({
        "validity": "valid only for the levels, speeds and battery voltage seen in this log",
        "needs_poles": r.poles_count.is_none(),
        "thrust_constant": v.thrust.as_ref().map(|t| json!({
            "k_round2": t.k2_n_per_rads2,
            "per_flight_min": t.flights_min_n_per_rads2,
            "per_flight_max": t.flights_max_n_per_rads2,
            "flights": t.flights,
        })),
        "motor_line_pooled": line,
        "hover": {
            "flights": v.hover.flights,
            "throttle_stick": stat_json(&v.hover.stick),
            "collective_fraction_of_mass_g": stat_json(&v.hover.collective_fraction),
            "lowest_battery_v_per_flight_min": jn(v.hover.volts_min_lowest_v),
            "lowest_battery_v_per_flight_max": jn(v.hover.volts_min_highest_v),
        },
        "one_g_window": v.one_g.as_ref().map(|g| json!({
            "samples": g.samples,
            "raw_share": g.raw_frac,
            "filtered": g.filtered.iter().map(|f| json!({"cutoff_hz": f.cutoff_hz, "share": f.share_frac})).collect::<Vec<_>>(),
        })),
    })
}
